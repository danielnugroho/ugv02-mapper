"""Single-owner, rover-local mission sequencing. All deadlines use monotonic time.

A transport can stage validated numeric data and make explicit requests. Only
the bridge timer calls tick. Navigation must finish cancellation before any
new motion is permitted, even when the configured response is to skip a step.
"""
import math
import secrets

from . import mission_motion
from .exploration import Survey
from .hardware_profile import valid_mission_speed
from .utils import constants as c
from .rover_config import PROTECTION

RADIO_TIMEOUT = PROTECTION.radio_timeout_s
NAV_TIMEOUT = PROTECTION.nav2_goal_timeout_s
ACTIVE = ('running', 'waiting', 'stopping', 'paused')
RADIO_POLICIES = ('supervised', 'independent')
FAILURES = ('pause', 'abort', 'skip')


def validate(plan):
    if not isinstance(plan, dict) or set(plan) != {'radio', 'failure', 'steps'}:
        raise ValueError('Expected a mission with both policies')
    if plan['radio'] not in RADIO_POLICIES or plan['failure'] not in FAILURES:
        raise ValueError('Invalid mission policy')
    steps = plan['steps']
    if not isinstance(steps, list) or not 1 <= len(steps) <= 512:
        raise ValueError('Expected 1 to 512 steps')
    for i, row in enumerate(steps):
        error = ValueError(f'Invalid step {i+1}')
        if not isinstance(row, list) or not row or not isinstance(row[0], str):
            raise error
        op, *args = row
        if op not in ('D','T','P','S','G','W','R') or len(args) not in ((2,3) if op == 'G' else (1,)):
            raise error
        if not all(type(x) in (int, float) and abs(x) <= 1e6 and math.isfinite(x) for x in args):
            raise error
        v = args[0]
        if ((op in ('W','P') and v < 0) or (op == 'S' and not valid_mission_speed(v))
                or (op == 'T' and abs(v) > 180)):
            raise error
        if op == 'R' and (not i or i != len(steps)-1 or v < 0 or int(v) != v or i*(1+v) > 2048):
            raise error
    return plan


class Supervisor:
    def __init__(self, io, mode="mission"):
        self.io = io
        self.mode, self.switching = mode, ''
        self.relative = None
        self.plan = None
        self.survey = None
        self.state, self.reason, self.last_failure = 'idle', '', ''
        self.revision = secrets.token_hex(12)
        self.epoch = self.index = self.skipped = 0
        self.lap = 1
        self.link_until = self.settle = self.elapsed = 0.
        self.started = self.last_tick = self.origin = None
        self.retry = self.nav_sent = False
        self.after = self.deferred = None
        self.speed = c.MISSION_SPEED_LIMIT

    @property
    def active(self):
        return self.state in ACTIVE

    @property
    def row(self):
        return self.plan['steps'][self.index]

    def transition(self, state, reason=''):
        self.epoch += 1
        self.state, self.reason = state, reason

    def stage(self, plan):
        if self.mode != 'mission' or self.switching:
            raise ValueError('Select mission control before uploading')
        if self.active or self.io.nav_busy:
            raise ValueError('Finish or abort the active mission first')
        self.plan = validate(plan)
        self.survey = None
        self.revision = secrets.token_hex(12)
        self.index = self.skipped = 0
        self.lap = 1
        self.last_failure = ''
        self.deferred = None
        self.reset_step()
        self.transition('ready')

    def heartbeat(self, issued):
        self.link_until = max(self.link_until, issued + RADIO_TIMEOUT)

    def lost(self, now):
        self.link_until = 0.
        self.check_link(now)

    def check_link(self, now):
        if not self.active or now < self.link_until:
            return
        radio = self.survey.radio if self.survey else self.plan['radio']
        if radio != 'independent' and (self.state in ('running','waiting') or
                                      (self.state == 'stopping' and self.after in ('next','skip'))):
            self.stop('paused', 'Supervision lost. Reconnect and resume.', now)

    def distance_left(self):
        op, value = self.row
        target = abs(value) if self.relative is None else self.relative
        if self.origin is None:
            return target
        x, y, yaw = self.io.pose
        if op == 'D':
            moved = math.hypot(x-self.origin[0], y-self.origin[1])
        else:
            moved = abs(math.degrees(math.remainder(yaw-self.origin[2], 2*math.pi)))
        return max(0., target-moved)

    def handover(self, target, now):
        if self.switching or target == self.mode or now >= self.link_until:
            raise ValueError('Control change unavailable')
        self.switching = target
        if self.active and self.mode == 'mission':
            # Freeze once, before any manual odometry can enter this step.
            # Keep the original plan immutable for retry, repeat and restart.
            if not self.survey and self.row[0] in ('D', 'T') and not self.deferred:
                self.relative = self.distance_left()
                self.origin = None
            if self.state == 'stopping' and self.after == 'aborted':
                self.stop('aborted', self.reason, now)
            else:
                self.stop('paused', self.reason or 'Manual takeover', now)
        else:
            self.io.brake()
            self.io.cancel()
            self.settle = now + c.SETTLE_TIME
            self.epoch += 1

    def request(self, action, now, *, radio='supervised'):
        if action in ('manual', 'mission'):
            self.handover(action, now)
            return
        if self.mode != 'mission' or self.switching:
            raise ValueError('Mission control unavailable')
        if action == 'abort' and self.active:
            self.stop('aborted', 'Operator abort', now)
            return
        if action == 'pause' and (self.state in ('running','waiting') or
                                  (self.state == 'stopping' and self.after in ('next','skip'))):
            self.stop('paused', 'Operator pause', now)
            return
        if now >= self.link_until:
            raise ValueError('Waiting for a fresh operator heartbeat')
        if action == 'explore' or (self.survey and self.active):
            if action == 'explore' and self.active:
                raise ValueError('Finish or abort the current run first')
            if action != 'explore' and not (action == 'resume' and self.state == 'paused'):
                raise ValueError('Exploration only supports pause, resume and abort')
            if not getattr(self.io, 'explorer', None):
                raise ValueError('Exploration requires New map or Continue mapping')
            why = self.io.ready(True, now)
            if why:
                raise ValueError(why)
            if action == 'explore':
                if radio not in RADIO_POLICIES:
                    raise ValueError('Invalid exploration radio policy')
                if not self.io.map_pose():
                    raise ValueError('Waiting for map position')
                self.survey = Survey(radio)
                self.plan = self.deferred = None
                self.revision = secrets.token_hex(12)
                self.index = self.skipped = 0
                self.lap, self.last_failure = 1, ''
            self.reset_step()
            self.survey.begin(now, resume=action == 'resume')
            self.transition('running')
            return
        if self.state == 'waiting' and action == 'continue':
            self.stop('next', '', now)
            return
        if action == 'retry' and (self.state != 'paused' or self.deferred or self.row[0] not in ('D','T')):
            raise ValueError('No relative step to repeat')
        if action == 'skip' and self.deferred:
            raise ValueError('Step already finished')
        if not ((self.state == 'ready' and action == 'start') or
                (self.state == 'paused' and action in ('resume','skip','retry','restart'))):
            raise ValueError('Action unavailable in current state')
        why = self.io.ready(any(s[0] == 'G' for s in self.plan['steps']), now)
        if why:
            raise ValueError(why)
        if action == 'resume' and self.deferred:
            # A pause during the stop after a completed step must not send
            # the goal again or wait for a second operator acknowledgement.
            self.after, self.deferred = self.deferred, None
            self.transition('stopping')
            self.settle = now + c.SETTLE_TIME
            return
        if action == 'skip':
            self.deferred = None
            self.stop('skip', 'Operator skipped step', now)
            return
        if action in ('start','restart'):
            self.index = self.skipped = 0
            self.lap = 1
            self.last_failure = ''
            self.after = self.deferred = None
            self.speed = c.MISSION_SPEED_LIMIT
            self.reset_step()
        elif action == 'retry':
            self.reset_step()
        elif self.retry or self.row[0] == 'G' or self.relative is not None:
            # A new Nav2 attempt or rebased motion gets a full attempt timeout.
            self.elapsed = 0.
            self.retry = False
        self.transition('running')
        self.last_tick = now
        self.settle = now + c.SETTLE_TIME

    def reset_step(self):
        self.relative = self.origin = self.started = None
        self.nav_sent = self.retry = False
        self.elapsed = 0.

    def stop(self, after, reason, now):
        # Revoke permission synchronously, including during pending acceptance.
        if not self.survey and after == 'paused' and self.state == 'stopping' and self.after in ('next', 'skip'):
            self.deferred = self.after
        self.after = after
        self.transition('stopping', reason)
        if after == 'next' and not self.survey and self.row[0] in ('D','T'):
            self.io.coast(now)
        else:
            self.io.brake()
        self.io.cancel()
        self.nav_sent = False
        # Take the next grid only after the previous G has settled.
        self.settle = None if after == 'next' and self.survey else now + c.SETTLE_TIME

    def fail(self, reason, now):
        self.last_failure = f'Step {self.index+1} · {reason}'
        self.retry = True
        after = {'abort':'aborted', 'pause':'paused', 'skip':'skip'}[self.plan['failure']]
        self.stop(after, reason, now)

    def advance(self, now):
        if self.after == 'skip':
            self.skipped += 1
            self.last_failure = f'Step {self.index+1} skipped · {self.reason}'
        steps = self.plan['steps']
        repeat = steps[-1][0] == 'R'
        if self.index + 1 >= len(steps)-int(repeat):
            if not repeat or (steps[-1][1] and self.lap > steps[-1][1]):
                self.transition('completed', f'Finished with {self.skipped} skipped' if self.skipped else 'Complete')
                return
            self.index = 0
            self.lap += 1
            self.speed = c.MISSION_SPEED_LIMIT
        else:
            self.index += 1
        self.reset_step()
        self.transition('running')
        self.last_tick = now

    def tick(self, now):
        self.check_link(now)
        if self.switching:
            # An accepted change only ever ends locked, even if the peer
            # disappeared during cancellation. Neither input can drive here.
            if self.io.nav_busy or not self.io.still(now) or now < self.settle:
                return
            self.mode, self.switching = self.switching, ''
            self.transition(self.after if self.state == 'stopping' else self.state, self.reason)
            return
        if self.mode != 'mission':
            return
        if self.state == 'stopping':
            if self.after in ('next','skip'):
                fault = self.io.fault(self.survey is not None, now)
                if fault:
                    self.stop('paused', fault, now)
                    return
                self.io.coast(now)
            if self.io.nav_busy or not self.io.still(now):
                if self.after == 'next' and self.survey:
                    self.settle = None
                return
            if self.settle is None:
                self.settle = now + c.SETTLE_TIME
            if now < self.settle:
                return
            if (self.survey and self.after in ('next', 'completed')
                    and not self.survey.move and not self.survey.backtrack):
                problem = self.io.check_navigation(now, settled=True)
                if problem:
                    self.stop('paused', problem, now)
                    return
            if self.after in ('next','skip'):
                if self.survey:
                    self.reset_step()
                    self.survey.begin(now)
                    self.transition('running')
                else:
                    self.advance(now)
            else:
                self.transition(self.after, self.reason)
            return
        if self.state not in ('running','waiting'):
            return
        op = 'G' if self.survey else self.row[0]
        fault = self.io.fault(op == 'G', now)
        if fault:
            # A protective stop always overrides a permissive failure policy.
            self.stop('paused', fault, now)
            return
        if self.survey:
            if not self.nav_sent:
                reason = self.survey.select(self.io, now)
                if reason:
                    self.stop('paused', reason, now)
                    return
                if self.survey.target is None:
                    return
        elif now < self.settle:
            self.last_tick = now
            return
        if self.origin is None:
            self.origin = self.io.pose
        if self.started is None:
            self.started = now
        else:
            self.elapsed += now-self.last_tick
        self.last_tick = now
        if op == 'G':
            # Uploaded goals, frontier viewpoints and the return to origin
            # share dispatch, timing, navigation feedback and cancellation.
            move = self.survey.move if self.survey else 0.
            trail = self.survey.backtrack if self.survey else None
            if not self.nav_sent:
                if trail:
                    self.nav_sent = self.io.retrace(trail.poses)
                elif move:
                    self.nav_sent = self.io.reposition(move)
                else:
                    x, y, *bearing = self.survey.target if self.survey else self.row[1:]
                    self.nav_sent = self.io.navigate(x, y, bearing[0] if bearing else None)
            result = self.io.result if self.nav_sent else 'Nav2 goal unavailable'
            if self.survey and not move and not trail and result in (None, 'success'):
                reason = self.io.check_navigation(now)
                if reason:
                    self.stop('paused', reason, now)
                    return
            if trail and result in (None, 'success'):
                reason = self.survey.check_backtrack(self.io, now)
                if reason:
                    self.stop('paused', reason, now)
                    return
            elif self.survey and self.survey.checked_route and not move and not trail and not result:
                result = self.io.check_route(now)
            elif move and not result:
                reason = self.survey.check_exit(self.io, now, self.origin)
                if reason:
                    self.stop('paused', reason, now)
                    return
            if not result and self.elapsed >= NAV_TIMEOUT:
                result = 'Nav2 timeout'
            if result:
                if self.survey:
                    self.stop(*self.survey.finish(result), now)
                elif result == 'success':
                    self.stop('next', '', now)
                else:
                    self.fail(result, now)
            return
        v = self.row[1]
        if op == 'S':
            self.speed = v
        elif op in ('P', 'W'):
            if op == 'W' and self.state != 'waiting':
                self.transition('waiting', 'Waiting for operator')
            if self.elapsed < v or (op == 'W' and not v):
                return
        else:
            if self.elapsed >= c.COMMAND_TIMEOUT:
                self.fail('Motion timeout', now)
                return
            remaining = self.distance_left()
            if op == 'D':
                if remaining > c.DRIVE_TOLERANCE:
                    self.io.drive(*mission_motion.straight(remaining, v < 0, self.speed), now)
                    return
            else:
                if remaining > c.TURN_TOLERANCE_DEG:
                    self.io.drive(*mission_motion.turn(remaining, 1. if v < 0 else -1.), now)
                    return
        self.stop('next', '', now)

    def status(self, now):
        plan = self.plan
        relative = (self.distance_left() if not self.survey and self.state == 'paused' and not self.deferred
                    and self.row[0] in ('D','T') else None)
        return dict(mode=self.mode, switching=self.switching, relative=relative,
                    can_explore=bool(getattr(self.io, 'explorer', None)),
                    survey=self.survey.status() if self.survey else None,
                    state=self.state, reason=self.reason, revision=self.revision,
                    epoch=self.epoch, step=self.index+1 if plan else 0, lap=self.lap,
                    last_failure=self.last_failure, skipped=self.skipped,
                    deferred=bool(self.deferred), cancelling=self.state == 'stopping' and self.io.nav_busy,
                    inhibit=self.io.ready(bool(self.survey or (plan and any(s[0]=='G' for s in plan['steps']))), now)
                    if self.mode == 'mission' and not self.switching and self.state in ('ready','paused','idle') else '',
                    remaining=self.io.remaining if self.nav_sent else None)

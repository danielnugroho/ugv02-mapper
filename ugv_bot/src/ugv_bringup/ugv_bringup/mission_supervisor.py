"""Single-owner, rover-local mission sequencing. All deadlines use monotonic time.

A transport can stage validated numeric data and make explicit requests. Only
the bridge timer calls tick. Navigation must finish cancellation before any
new motion is permitted, even when the configured response is to skip a step.
"""
import math
import secrets

from . import mission_motion
from .utils import constants as c

RADIO_TIMEOUT = 1.0
NAV_TIMEOUT = 120.
ACTIVE = ('running', 'waiting', 'stopping', 'paused')
FAILURES = ('pause', 'abort', 'skip')


def validate(plan):
    if not isinstance(plan, dict) or set(plan) != {'radio', 'failure', 'steps'}:
        raise ValueError('Expected a mission with both policies')
    if plan['radio'] not in ('supervised', 'independent') or plan['failure'] not in FAILURES:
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
        if ((op in ('W','P') and v < 0) or (op == 'S' and not 1e-6 <= v <= 1.)
                or (op == 'T' and abs(v) > 180)):
            raise error
        if op == 'R' and (not i or i != len(steps)-1 or v < 0 or int(v) != v or i*(1+v) > 2048):
            raise error
    return plan


class Supervisor:
    def __init__(self, io):
        self.io = io
        self.plan = None
        self.state, self.reason, self.last_failure = 'idle', '', ''
        self.revision = secrets.token_hex(12)
        self.epoch = self.index = self.skipped = 0
        self.lap = 1
        self.link_until = self.settle = self.elapsed = 0.
        self.started = self.last_tick = self.origin = None
        self.retry = self.nav_sent = False
        self.after = self.deferred = None
        self.speed = c.SPEED_FORWARD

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
        if self.active or self.io.nav_busy:
            raise ValueError('Finish or abort the active mission first')
        self.plan = validate(plan)
        self.revision = secrets.token_hex(12)
        self.index = self.skipped = 0
        self.lap = 1
        self.last_failure = ''
        self.deferred = None
        self.transition('ready')

    def heartbeat(self, issued):
        self.link_until = max(self.link_until, issued + RADIO_TIMEOUT)

    def lost(self, now):
        self.link_until = 0.
        self.check_link(now)

    def check_link(self, now):
        if (self.active and self.plan['radio'] == 'supervised' and now >= self.link_until
                and (self.state in ('running','waiting') or
                     (self.state == 'stopping' and self.after in ('next','skip')))):
            self.stop('paused', 'Supervision lost. Reconnect and resume.', now)

    def request(self, action, now):
        if action == 'abort' and self.active:
            self.stop('aborted', 'Operator abort', now)
            return
        if action == 'pause' and (self.state in ('running','waiting') or
                                  (self.state == 'stopping' and self.after in ('next','skip'))):
            self.stop('paused', 'Operator pause', now)
            return
        if now >= self.link_until:
            raise ValueError('Waiting for a fresh operator heartbeat')
        if self.state == 'waiting' and action == 'continue':
            self.stop('next', '', now)
            return
        if (self.state, action) not in (('ready','start'), ('paused','resume'), ('paused','skip')):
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
        if action == 'start':
            self.speed = c.SPEED_FORWARD
            self.reset_step()
        elif self.retry:
            # Retry the remaining distance/angle from the original pose. Never
            # repeat a whole relative movement after its first part succeeded.
            self.elapsed = 0.
            self.retry = False
        self.transition('running')
        self.last_tick = now
        self.settle = now + c.SETTLE_TIME

    def reset_step(self):
        self.origin = self.started = None
        self.nav_sent = self.retry = False
        self.elapsed = 0.

    def stop(self, after, reason, now):
        # Revoke permission synchronously, including during pending acceptance.
        if after == 'paused' and self.state == 'stopping' and self.after in ('next', 'skip'):
            self.deferred = self.after
        self.after = after
        self.transition('stopping', reason)
        if after == 'next' and self.row[0] in ('D','T'):
            self.io.coast(now)
        else:
            self.io.brake()
        self.io.cancel()
        self.nav_sent = False
        self.settle = now + c.SETTLE_TIME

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
            self.speed = c.SPEED_FORWARD
        else:
            self.index += 1
        self.reset_step()
        self.transition('running')
        self.last_tick = now

    def tick(self, now):
        self.check_link(now)
        if self.state == 'stopping':
            if self.after in ('next','skip'):
                fault = self.io.fault(False, now)
                if fault:
                    self.stop('paused', fault, now)
                    return
                self.io.coast(now)
            if self.io.nav_busy or not self.io.still(now) or now < self.settle:
                return
            if self.after in ('next','skip'):
                self.advance(now)
            else:
                self.transition(self.after, self.reason)
            return
        if self.state not in ('running','waiting'):
            return
        op, v, *extra = self.row
        fault = self.io.fault(op == 'G', now)
        if fault:
            # A protective stop always overrides a permissive failure policy.
            self.stop('paused', fault, now)
            return
        if now < self.settle:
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
            if not self.nav_sent:
                if not self.io.navigate(v, extra[0], extra[1] if len(extra)>1 else None):
                    self.fail('Nav2 goal unavailable', now)
                    return
                self.nav_sent = True
            if self.io.result == 'success':
                self.stop('next', '', now)
            elif self.io.result:
                self.fail(self.io.result, now)
            elif self.elapsed >= NAV_TIMEOUT:
                self.fail('Nav2 timeout', now)
            return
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
            x, y, yaw = self.io.pose
            if op == 'D':
                remaining = abs(v)-math.hypot(x-self.origin[0], y-self.origin[1])
                if remaining > c.DRIVE_TOLERANCE:
                    self.io.drive(*mission_motion.straight(remaining, v < 0, self.speed), now)
                    return
            else:
                delta = math.remainder(yaw-self.origin[2], 2*math.pi)
                remaining = abs(v)-abs(math.degrees(delta))
                if remaining > c.TURN_TOLERANCE_DEG:
                    self.io.drive(*mission_motion.turn(remaining, 1. if v < 0 else -1.), now)
                    return
        self.stop('next', '', now)

    def status(self, now):
        plan = self.plan
        return dict(state=self.state, reason=self.reason, revision=self.revision,
                    epoch=self.epoch, step=self.index+1 if plan else 0, lap=self.lap,
                    last_failure=self.last_failure, skipped=self.skipped,
                    deferred=bool(self.deferred), cancelling=self.state == 'stopping' and self.io.nav_busy,
                    inhibit=self.io.ready(bool(plan and any(s[0]=='G' for s in plan['steps'])), now)
                    if self.state in ('ready','paused','idle') else '',
                    remaining=self.io.remaining if self.nav_sent else None)

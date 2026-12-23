"""Deterministic offline geometry and playback. No command or device output."""
from bisect import bisect_right
from dataclasses import dataclass
from math import cos, sin, hypot, radians, sqrt, ceil, pi

from mission import parse
from model import PROFILES, walkable

# Nominal preview inputs from ugv_bringup/utils/constants.py. Targets are ideal,
# with no odometry noise, slip, braking error, obstacle handling or Nav2 planner.
DEFAULT = PROFILES['W'][1]
ARC_LINEAR, ARC_ANGULAR = PROFILES['A'][1:]
DRIVE_SLOW_ZONE, DRIVE_SLOW_SPEED = .15, .10
TURN_SLOW_ZONE_DEG, TURN_SLOW_LINEAR, TURN_SLOW_ANGULAR = 90., .05, .03
ACCEL_LIMIT_LINEAR, ACCEL_LIMIT_ANGULAR = .5, .3
SETTLE_TIME, COMMAND_TIMEOUT = .25, 60.
ORIGIN = (0., 0., 0.)


def travel(pose, distance, angle):
    x, y, yaw = pose
    if angle:
        radius = distance / angle
        return (x + radius * (sin(yaw + angle) - sin(yaw)),
                y + radius * (cos(yaw) - cos(yaw + angle)), yaw + angle)
    return x + distance * cos(yaw), y + distance * sin(yaw), yaw


@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple
    distance: float
    seconds: float
    ramp: float = 0.
    goal: bool = False

    def at(self, t):
        if t >= self.seconds:
            return self.end
        # Initial constant-acceleration ramp followed by nominal cruise.
        scale = t*t/(2*self.ramp) if t < self.ramp else t - self.ramp/2
        fraction = scale / (self.seconds - self.ramp/2)
        if self.goal:
            return tuple(a + (b-a)*fraction for a, b in zip(self.start, self.end))
        return travel(self.start, self.distance*fraction, (self.end[2]-self.start[2])*fraction)


def motion(pose, distance, angle, speed, acceleration):
    size = abs(angle or distance)
    ramp = min(speed / acceleration, sqrt(2 * size / acceleration)) if acceleration else 0.
    duration = max(ramp, size / speed + ramp/2)
    return Leg(pose, travel(pose, distance, angle), distance, duration, ramp)


def legs(pose, step, speed):
    v = step.args[0]
    if step.op in ('D', 'T'):
        turn = step.op == 'T'
        zone = TURN_SLOW_ZONE_DEG if turn else DRIVE_SLOW_ZONE
        fast, slow = max(0, abs(v) - zone), min(abs(v), zone)
        for amount, reduced in ((fast, False), (slow, True)):
            if not amount:
                continue
            initial = not reduced or not fast
            if turn:
                linear, angular = ((TURN_SLOW_LINEAR, TURN_SLOW_ANGULAR) if reduced
                                   else (ARC_LINEAR, ARC_ANGULAR))
                arc = radians(amount)
                leg = motion(pose, arc * linear / angular, arc if v < 0 else -arc,
                             angular, ACCEL_LIMIT_ANGULAR if initial else 0.)
            else:
                leg = motion(pose, -amount if v < 0 else amount, 0.,
                             DRIVE_SLOW_SPEED if reduced else speed,
                             ACCEL_LIMIT_LINEAR if initial else 0.)
            yield leg
            pose = leg.end
    elif step.op == 'G':
        x, y, *bearing = step.args
        angle = -radians(bearing[0]) if bearing else pose[2]
        angle = pose[2] + (angle - pose[2] + pi) % (2*pi) - pi
        d = hypot(x - pose[0], y - pose[1])
        yield Leg(pose, (x, y, angle), d, d / DEFAULT, goal=True)
    elif step.op in ('P', 'W'):
        yield Leg(pose, pose, 0., v)


@dataclass
class Visit:
    row: int
    lap: int
    start: float
    end: float
    pose: tuple
    parts: tuple

    def at(self, clock):
        t = max(0., clock - self.start)
        for leg in self.parts:
            if t < leg.seconds:
                return leg.at(t)
            t -= leg.seconds
        return self.pose

    def points(self, spacing=None):
        for leg in self.parts:
            if not leg.distance:
                continue
            count = (min(400, ceil(abs(leg.distance) / spacing)) if spacing
                     else 1 if leg.goal else max(1, ceil(abs(leg.end[2] - leg.start[2]) * 24)))
            for i in range(count):
                yield leg.at(i * leg.seconds / count)[:2]
            yield leg.end[:2]


class Preview:
    def __init__(self, text, workshop=False):
        self.steps, self.errors = parse(text)
        self.visits, self.warnings, self.conflicts = [], [], set()
        self.seconds = self.metres = 0.
        self.forever = self.waits = self.goals = False
        self.laps = 1
        if self.errors:
            return
        body = self.steps[:]
        if body[-1].op == 'R':
            repeat = body.pop()
            self.laps += int(repeat.args[0])
            self.forever = not repeat.args[0]
            if self.forever:
                self.warnings.append((repeat.line, 'Infinite repeat. Preview shows one pass.'))
        pose = ORIGIN
        for lap in range(1, self.laps+1):
            speed = DEFAULT
            for row, s in enumerate(body):
                if s.op == 'S':
                    speed = s.args[0]
                    if not DRIVE_SLOW_SPEED <= speed <= DEFAULT:
                        self.warn(s, 'Speed outside the usual 0.10–0.30 m/s range.')
                if s.op == 'G' and not self.goals:
                    self.goals = True
                    self.warn(s, 'Dashed goals are estimates. Nav2 arrival heading may differ.')
                if s.op == 'W' and not s.args[0]:
                    self.waits = True
                    self.warn(s, 'Wait needs Continue. Estimate excludes operator time.')
                parts = tuple(legs(pose, s, speed))
                duration = sum(p.seconds for p in parts)
                if s.op in ('D', 'T') and duration > COMMAND_TIMEOUT:
                    self.warn(s, 'Estimate exceeds the 60 s per-command timeout.')
                if (s.op == 'D' and abs(s.args[0]) <= .03) or (s.op == 'T' and abs(s.args[0]) <= 1.5):
                    self.warn(s, 'Target is within the rover’s stopping tolerance.')
                start = self.seconds
                self.seconds += duration + SETTLE_TIME
                if row == len(body)-1 and lap < self.laps:
                    self.seconds += SETTLE_TIME
                self.metres += sum(abs(p.distance) for p in parts)
                pose = parts[-1].end if parts else pose
                visit = Visit(row, lap, start, self.seconds, pose, parts)
                self.visits.append(visit)
                if workshop and any(not walkable(x, y) for x, y in visit.points(.1)):
                    self.conflicts.add(len(self.visits)-1)
                    self.warn(s, 'Route leaves the sample floor or passes near a wall or fixture.')
        self.starts = [v.start for v in self.visits]

    def warn(self, step, text):
        if (step.line, text) not in self.warnings:
            self.warnings.append((step.line, text))


class Player:
    """Playback state for testing waits and hypothetical loss of supervision."""
    def __init__(self, preview, policy):
        self.plan, self.policy = preview, policy
        self.clock = 0.
        self.playing = self.lost = self.started = False

    @property
    def index(self):
        return max(0, bisect_right(self.plan.starts, self.clock)-1)

    @property
    def visit(self):
        return self.plan.visits[self.index]

    @property
    def finished(self):
        return self.clock >= self.plan.seconds

    @property
    def blocked(self):
        return self.lost and self.policy == 'supervised'

    @property
    def waiting(self):
        step = self.plan.steps[self.visit.row]
        return step.op == 'W' and self.clock < self.visit.start + (step.args[0] or SETTLE_TIME)

    @property
    def awaiting(self):
        return self.started and not self.finished and self.waiting

    def set_loss(self, lost):
        self.lost = lost
        if self.blocked:
            self.playing = False

    def seek(self, t):
        self.playing = False
        self.clock = min(max(0., t), self.plan.seconds)
        self.started = False

    def play(self):
        if self.blocked or not self.plan.visits:
            return
        if self.finished:
            self.clock = 0.
        self.playing = self.started = True
        self.advance(0.)

    def advance(self, dt, release_wait=False):
        if self.blocked or not self.plan.visits:
            return
        if release_wait and self.awaiting:
            self.playing = True
            self.clock = self.visit.end
        if not self.playing:
            return
        target = min(self.plan.seconds, self.clock + dt)
        while not self.finished:
            v = self.visit
            step = self.plan.steps[v.row]
            if step.op == 'W' and step.args[0] == 0:
                self.playing = False
                return
            if target < v.end:
                break
            self.clock = v.end
        self.clock = target
        if self.finished:
            self.playing = False

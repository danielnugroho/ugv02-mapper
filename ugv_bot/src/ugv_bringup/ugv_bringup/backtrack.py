"""Actual, recent Explore motion in map coordinates. Never replay motor commands."""
from collections import deque
from dataclasses import dataclass
from math import cos, hypot, isfinite, pi, remainder, sin
import time

from .frontiers import SETTINGS
from .rover_config import PROTECTION


SPACING = .03
STOP_RESERVE = .05  # Allow for travel after the controller reports arrival.
AVOID_RADIUS = .12


def gap(p, q):
    return hypot(p[0]-q[0], p[1]-q[1])


def project(p, a, b):
    """Distance to a segment and fraction along it, including both ends."""
    dx, dy = b[0]-a[0], b[1]-a[1]
    u, v = p[0]-a[0], p[1]-a[1]
    t = max(0., min(1., (u*dx+v*dy)/(dx*dx+dy*dy or 1.)))
    return hypot(u-t*dx, v-t*dy), t


def ahead(a, b):
    return (b[0]-a[0])*cos(a[2]) + (b[1]-a[1])*sin(a[2])


def yaw_change(a, b):
    return remainder(b[2]-a[2], 2*pi)


def agrees(a, b, odom_a, odom_b, tolerance):
    """Require the observed map displacement to agree with EKF motion."""
    # Compare the displacement vectors in a common frame. A map correction
    # can have the right length but the wrong direction.
    angle = a[2]-odom_a[2]
    x, y = odom_b[0]-odom_a[0], odom_b[1]-odom_a[1]
    error = hypot(b[0]-a[0]-cos(angle)*x+sin(angle)*y, b[1]-a[1]-sin(angle)*x-cos(angle)*y)
    angle_error = remainder(yaw_change(a, b)-yaw_change(odom_a, odom_b), 2*pi)
    return error < tolerance and abs(angle_error) < .15


def consistent(a, b, odom_a, odom_b):
    """Reject map jumps, discontinuous odometry and large heading changes."""
    return (gap(a, b) <= .10 and gap(odom_a, odom_b) <= .10
            and abs(yaw_change(a, b)) < .30 and agrees(a, b, odom_a, odom_b, .045))


def intersects(points, a, b):
    """Check segments as well as vertices, including sparse planner outputs."""
    if not points:
        return False
    x0, x1 = min(a[0], b[0])-AVOID_RADIUS, max(a[0], b[0])+AVOID_RADIUS
    y0, y1 = min(a[1], b[1])-AVOID_RADIUS, max(a[1], b[1])+AVOID_RADIUS
    return any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 and project(p, a, b)[0] <= AVOID_RADIUS
               for p in points)


@dataclass(frozen=True)
class Sample:
    stamp: float
    pose: tuple
    odom: tuple
    clear: bool


class Trail:
    def __init__(self):
        self.samples = deque(maxlen=96)
        self.last = None

    def record(self, now, pose, odom, view, current):
        if (not pose or not odom or not view or not view.known
                or not all(map(isfinite, (*pose, *odom)))):
            self.samples.clear()
            self.last = None
            return
        if self.last:
            t, p, o = self.last
            if not 0 <= now-t <= PROTECTION.sensor_timeout_s or not consistent(p, pose, o, odom):
                self.samples.clear()
        self.last = now, pose, odom
        while self.samples and now-self.samples[0].stamp > SETTINGS.backtrack_max_age_s:
            self.samples.popleft()
        if self.samples:
            prev = self.samples[-1]
            delta = gap(prev.pose, pose)
            if delta < SPACING:
                return
            if not consistent(prev.pose, pose, prev.odom, odom):
                self.samples.clear()
            elif ahead(prev.pose, pose) < 0:
                # A Nav2 backup can unwind a forward approach. Never follow a
                # reverse leg backwards by driving forwards during recovery.
                while len(self.samples) >= 2 and ahead(self.samples[-1].pose, pose) < 0:
                    b = self.samples.pop()
                    a = self.samples[-1]
                    if project(pose, a.pose, b.pose)[0] < SPACING and consistent(a.pose, pose, a.odom, odom):
                        if gap(a.pose, pose) < SPACING:
                            return
                        if ahead(a.pose, pose) >= .70*gap(a.pose, pose):
                            break
                else:
                    self.samples.clear()
            elif ahead(prev.pose, pose) < .70*delta:
                self.samples.clear()
        clear = bool(current and view.linked_cell(pose))
        self.samples.append(Sample(now, pose, odom, clear))

    def reverse(self, now, view, pose, room, avoid):
        """Most recent clear stop on a contiguous, forward-driven track."""
        self.reason = 'no clear stop'
        if not self.last or not 0 <= now-self.last[0] <= PROTECTION.sensor_timeout_s:
            self.reason = 'stale trail'
            return None
        path = [pose]
        length = 0.
        deadline = time.monotonic() + .25 / PROTECTION.control_rate_hz
        for sample in reversed(self.samples):
            p = sample.pose
            step = gap(path[-1], p)
            if step < .012:
                continue
            length += step
            if not 0 <= now-sample.stamp <= SETTINGS.backtrack_max_age_s or length > SETTINGS.backtrack_max_m:
                self.reason = 'trail limit'
                break
            if not length+STOP_RESERVE < room:
                self.reason = 'rear range'
                break
            # Individually small map corrections must not accumulate into
            # an apparent driven path when the wheels have barely moved.
            if not agrees(pose, p, self.last[2], sample.odom, SETTINGS.path_deviation):
                self.reason = 'odometry disagreement'
                return None
            if (step > .10 or ahead(path[-1], p) > -.70*step or ahead(p, path[-1]) < .70*step
                    or abs(yaw_change(p, path[-1])) > .35 or intersects(avoid, path[-1], p)):
                self.reason = 'invalid or excluded segment'
                return None
            if not view.line_clear(path[-1], p, start_allowance=SETTINGS.path_deviation):
                self.reason = 'blocked swept path'
                return None
            path.append(p)
            if time.monotonic() >= deadline:
                self.reason = 'path check timed out'
                return None
            # Leave a full selection radius plus the stopping allowance for
            # the tracks to turn onto a different path after the retreat.
            departure = view.clearance + STOP_RESERVE
            if sample.clear and gap(p, pose) >= departure+STOP_RESERVE and clear_stop(view, p):
                return ReturnPath(tuple(path), length, now, departure)


def clear_stop(view, p):
    tail = p[0]-STOP_RESERVE*cos(p[2]), p[1]-STOP_RESERVE*sin(p[2])
    return bool(view.linked_cell(p) and view.line_clear(p, tail))


class ReturnPath:
    def __init__(self, poses, length, now, departure):
        self.poses, self.length, self.started = poses, length, now
        self.departure = departure
        self.index = 0
        self.origin = None
        self.last = None

    def check(self, now, view, pose, odom, room):
        """Check progress in order. Never snap to a remote leg of a loop."""
        if self.last:
            t, p, o = self.last
            if not 0 <= now-t <= PROTECTION.sensor_timeout_s or not consistent(p, pose, o, odom):
                return 'pose jump'
            if not agrees(self.poses[0], pose, self.origin, odom, SETTINGS.path_deviation):
                return 'odometry disagreement'
        else:
            self.origin = odom
        self.last = now, pose, odom
        points = self.poses
        last = len(points)-1
        offset, i = min((project(pose, points[j], points[j+1])[0], j)
                        for j in range(self.index, min(last, self.index+4)))
        if offset > SETTINGS.path_deviation or abs(yaw_change(pose, points[i])) > .55:
            return 'left recorded path'
        # A sample abreast of the measured pose is no longer a useful
        # steering target. Check the full connection to the next recorded
        # point instead of demanding a sideways step to a near-coincident one.
        if i+1 < last and gap(pose, points[i+1]) < SPACING*.6:
            i += 1
        self.index = i
        remaining = points[i+1:]
        length = gap(pose, remaining[0]) + sum(gap(a, b) for a, b in zip(remaining, remaining[1:]))
        if not length+STOP_RESERVE < room:
            return 'rear range'
        if not clear_stop(view, points[-1]):
            return 'lost clear destination'
        deadline = time.monotonic() + .25 / PROTECTION.control_rate_hz
        prev = pose
        for p in remaining:
            if not view.line_clear(prev, p, start_allowance=SETTINGS.path_deviation):
                return 'lost swept path'
            if time.monotonic() >= deadline:
                return 'path check timed out'
            prev = p
        return ''

    def forbidden(self):
        # Keep space for departure at the clear end. Protect the whole
        # failed branch beyond that, including the original stuck position.
        return [p[:2] for p in self.poses if gap(p, self.poses[-1]) >= self.departure]

"""Extra checks for a supervised Nav2 front stop, independent of ROS."""
import math
from enum import Enum

from .drive_policy import SENSORS
from .utils import constants as c

ATTEMPTS = 3
WAIT = 2.
DISTANCE = .25
SPEED = min(.08, c.SPEED_REVERSE)
REAR_MARGIN = .40  # 35 cm stop threshold plus 5 cm reserve

# Measured fore-aft separation for comparing ranges only. The URDF joint
# origins differ by 17 cm. Keep their lateral offsets and outward yaw.
SONAR_FORWARD = .15
SONAR_OFFSET = .075
SONAR_YAW = .26
MATCH_HALF_ANGLE = math.radians(15)
MATCH_RANGE = .05
MATCH_RAYS = 3


class Phase(Enum):
    STOP = 'Stopping Nav2'
    WAIT = 'Waiting for obstacle'
    REVERSE = 'Backing up'
    CHECK = 'Checking clearance'
    READY = 'Replanning'


def _returns(scan):
    """Valid range samples with their original index and laser-frame angle."""
    lower = max(.05, scan.range_min)
    for i, distance in enumerate(scan.ranges):
        if lower <= distance < scan.range_max:
            yield i, math.remainder(scan.angle_min+i*scan.angle_increment, math.tau), distance


def scan_clearance(scan):
    """Require actual returns. The normal zone minima can default to range_max.

    The laser faces backwards. Require evidence in each 10 degree section
    of the rear safety zone, and include nearby oblique hits in the minimum.
    """
    if (scan.header.frame_id != c.FRAME_LASER or not scan.ranges
            or not all(map(math.isfinite, (scan.angle_min, scan.angle_increment,
                                           scan.range_min, scan.range_max)))
            or not scan.angle_increment or not 0 <= scan.range_min < scan.range_max):
        return None, None
    front = rear = math.inf
    sections = set()
    for _, radians, distance in _returns(scan):
        angle = math.degrees(radians)
        if abs(angle) >= 150:
            front = min(front, distance)
        elif abs(angle) <= 45:
            rear = min(rear, distance)
            if -30 <= angle < 30:
                sections.add(math.floor(angle / 10))
    return (front if math.isfinite(front) else None, rear if len(sections) == 6 else None)


def _matches_echo(scan, side, echo):
    """Look for adjacent front hits at the echo range from this sonar."""
    run, previous = 0, -2
    for index, angle, distance in _returns(scan):
        if abs(angle) < math.radians(150):
            continue
        # The laser points backwards. Mirror right-hand readings so both
        # sides use the same outward-facing sonar geometry.
        forward = -distance*math.cos(angle) - SONAR_FORWARD
        outward = -side*distance*math.sin(angle) - SONAR_OFFSET
        if (forward <= 0 or abs(math.atan2(outward, forward)-SONAR_YAW) > MATCH_HALF_ANGLE
                or abs(math.hypot(forward, outward)-echo) > MATCH_RANGE):
            continue
        run = run+1 if index == previous+1 else 1
        if run >= MATCH_RAYS:
            return True
        previous = index
    return False


def reverse_progress(origin, pose):
    """Reject a turn, lateral drift or travel in the wrong direction."""
    x, y, yaw = origin
    dx, dy = pose[0]-x, pose[1]-y
    along = -dx*math.cos(yaw) - dy*math.sin(yaw)
    across = -dx*math.sin(yaw) + dy*math.cos(yaw)
    if (along < -.01 or abs(across) > .04
            or abs(math.remainder(pose[2]-yaw, math.tau)) > math.radians(10)):
        return None
    return math.hypot(dx, dy)


class Recovery:
    """One bounded stop, optional straight retreat and handoff to Nav2."""
    def __init__(self, now):
        self.phase = Phase.STOP
        self.deadline = now + 4.
        self.origin = None
        self.scan = None

    def observe_scan(self, gate, scan, now, age):
        # Retain only the scan underlying the two expiring gate readings.
        # Compare it to current sonar ranges at the end of the stopped wait.
        self.scan = scan if 0 <= age <= SENSORS else None
        front, rear = scan_clearance(scan) if self.scan is not None else (None, None)
        gate.sample('recovery_front', front, now, age)
        gate.sample('recovery_rear', rear, now, age)

    def front_hold(self, g, now, front):
        if not g.front_blocked:
            return 'Front sensors disagree during recovery'
        if front < .35:
            return ''
        # A sonar can trip before the same obstacle enters the laser's
        # 35 cm stop zone. Require matching evidence for every blocked side.
        left, right = g.get('left_sonar', now), g.get('right_sonar', now)
        if left is None or right is None or min(left, right) <= 0:
            return 'Missing sonar during recovery'
        blocked = [(side, echo) for side, echo in ((1, left), (-1, right)) if echo <= .30]
        if (self.scan is not None and g.get('sonar_front', now) is False and blocked
                and all(_matches_echo(self.scan, side, echo) for side, echo in blocked)):
            return ''
        return f'No LiDAR match · front {front:.2f} m · sonar L {left:.2f} R {right:.2f} m'

    def tick(self, io, now):
        # The supervisor checks link, gate faults, EKF and Nav2 on every tick.
        g = io.gate
        if self.phase == Phase.STOP:
            if now >= self.deadline:
                return 'Recovery stop timed out'
            if io.nav_busy or not io.still(now):
                return
            if io.result != 'Nav2 cancelled':
                return 'Recovery cancellation unconfirmed'
            self.phase = Phase.WAIT
            self.deadline = now + max(WAIT, c.SETTLE_TIME)
            return

        if io.nav_busy:
            return 'Unexpected Nav2 motion during recovery'
        if self.phase == Phase.WAIT:
            if not io.still(now):
                return 'Lost standstill during recovery'
            if now < self.deadline:
                return
        elif self.phase == Phase.CHECK:
            if now >= self.deadline + 2.:
                return 'Recovery standstill timed out'
            if not io.still(now) or now < self.deadline:
                return
            moved = reverse_progress(self.origin, io.pose)
            if moved is None or moved > DISTANCE:
                return 'Unexpected recovery movement'

        front = g.get('recovery_front', now)
        rear = g.get('recovery_rear', now)
        if front is None or rear is None:
            return 'Incomplete or stale recovery scan'
        if not g.rear_ok or rear < REAR_MARGIN:
            return 'Rear blocked during recovery'
        if self.phase != Phase.REVERSE:
            if g.front_ok and front >= .35:
                self.phase = Phase.READY
                return
            if self.phase == Phase.CHECK:
                return 'Front still blocked after backing up'
            hold = self.front_hold(g, now, front)
            if hold:
                return hold
            self.origin = io.pose
            self.phase = Phase.REVERSE
            self.reverse_started = now
            self.deadline = now + min(4., DISTANCE/SPEED)

        moved = reverse_progress(self.origin, io.pose)
        if moved is None or moved > DISTANCE:
            return 'Unexpected recovery movement'
        if g.get('moving', now) is None:
            return 'Missing wheel feedback during recovery'
        if min(rear, g.get('rear', now)) < REAR_MARGIN + (DISTANCE-moved):
            return 'Insufficient space behind rover'
        if moved >= DISTANCE-.02:
            io.brake()
            self.phase = Phase.CHECK
            # Allow a 1 Hz global costmap update and require post-brake data.
            self.deadline = now + max(1.2, c.SETTLE_TIME)
            return
        if now >= self.deadline or (now-self.reverse_started >= 1. and moved < .015):
            return 'Recovery reverse timed out'
        io.drive(-SPEED, 0., now)

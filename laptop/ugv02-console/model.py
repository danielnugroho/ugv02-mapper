"""Offline interaction model for the UGV02 operator console.

There is deliberately no ROS, shell command or device I/O here. Distances
come from a small synthetic floor plan. Motion is illustrative, not a
calibrated model of the chassis or the serial bridge.
"""
from dataclasses import dataclass, field
from math import atan2, cos, degrees, hypot, pi, radians, sin

from hardware_profile import ORIGINAL
from gui_config import GUI, LASER_MOUNT, SONAR_MOUNTS
from rover_config import LASER, PROTECTION, Protection
from stop_distances import STOPS, StopDistances


def controls(p):
    return {
        'W': ('Forward', p.speed_forward, 0.),
        'S': ('Reverse', -p.speed_reverse, 0.),
        'A': ('Arc left', p.arc_linear, p.arc_angular),
        'D': ('Arc right', p.arc_linear, -p.arc_angular),
        'Q': ('Pivot left', 0., p.speed_pivot),
        'E': ('Pivot right', 0., -p.speed_pivot),
    }


PROFILES = controls(ORIGINAL)
SIDE_WARNING = GUI.side_warning_distance
ZONE_SAMPLES = int(LASER['zone_half_width'] / 2)  # one simulated ray every two degrees
SONAR_RAYS = tuple(radians(GUI.sonar_beam_half_deg * i / 5) for i in range(-5, 6))


def reported_stops(state):
    """A live Pi may run a different build or calibration from this checkout."""
    try:
        return StopDistances(**state['stop_distances'])
    except (KeyError, TypeError, ValueError):
        return None


def reported_protection(state):
    try:
        return Protection(**state['protection'])
    except (KeyError, TypeError, ValueError, OverflowError):
        return None


def lidar_near(stops, index, distance):
    if distance is None:
        return False
    if index in (1, 3):  # Side hints are local to the display.
        return distance < SIDE_WARNING
    if stops is None:
        return False
    return stops.front_blocked(distance) if index == 0 else stops.rear_blocked(distance)


# Exact six G: points of missions/nav2_test.txt.
NAV2_TEST = ((1., 0.), (1.5, 1.), (0.5, 2.), (0., 4.), (-.5, 1.5), (0., 0.))

# Metres, +Y up. These walls and fixtures define both the scan and the drawing.
OUTLINE = ((-4.65, 4.65), (-1.35, 4.65), (-1.35, 5.32), (3.45, 5.32),
           (3.45, 4.35), (6.95, 4.35), (6.95, 0.05), (6.38, 0.05),
           (6.38, -2.88), (2.8, -2.88), (2.8, -2.53), (-1.20, -2.53),
           (-1.2, -2.95), (-4.65, -2.95), (-4.65, -0.52), (-4.28, -0.52),
           (-4.28, 1.58), (-4.65, 1.58))
WALLS = (
    ((-1.35, 4.65), (-1.35, 2.15)), ((-4.65, 1.58), (-2.50, 1.58)),
    ((-1.35, 1.0), (-1.35, 1.58)), ((-1.35, 1.58), (-1.53, 1.58)),
    ((-1.20, -2.53), (-1.2, -2.07)), ((-1.20, -0.84), (-1.20, -0.50)),
    ((-1.20, -0.50), (-2.0, -0.50)), ((-3.28, -0.52), (-4.28, -0.52)),
    ((3.45, 4.35), (3.45, 3.49)), ((3.45, 2.38), (3.45, 0.05)),
    ((3.45, 0.05), (4.25, 0.05)), ((5.55, 0.05), (6.95, 0.05)),
    ((2.80, -2.53), (2.80, -1.78)), ((2.80, -0.57), (2.8, -0.26)),
    ((2.80, -0.26), (3.45, -0.26)), ((3.45, -0.26), (3.45, 0.05)),
)
# xmin, ymin, xmax, ymax
FIXTURES = ((-4.54, 3.98, -3.30, 4.54), (-4.53, 2.01, -4.0, 3.0),
            (-2.78, 2.56, -2.23, 3.67), (-4.15, -0.18, -3.85, 0.89),
            (-4.12, -2.81, -2.68, -2.27), (-1.94, -2.78, -1.37, -2.4),
            (0.74, 4.76, 2.22, 5.22), (1.66, 3.28, 2.22, 4.00),
            (4.54, 1.42, 5.17, 3.15), (6.26, 2.5, 6.82, 4.21),
            (5.88, 0.55, 6.83, 1.04), (3.98, -2.74, 5.53, -2.20),
            (5.73, -1.9, 6.28, -0.92), (-.95, -2.42, .41, -2.12))


def edges(points):
    return tuple(zip(points, points[1:] + points[:1]))


SEGMENTS = edges(OUTLINE) + WALLS
for x0, y0, x1, y1 in FIXTURES:
    SEGMENTS += edges(((x0, y0), (x0, y1), (x1, y1), (x1, y0)))
VERTICAL = [(x, min(a, b), max(a, b)) for (x, a), (xx, b) in SEGMENTS if x == xx]
HORIZONTAL = [(y, min(a, b), max(a, b)) for (a, y), (b, yy) in SEGMENTS if y == yy]


def cast(x, y, yaw):
    """Distance from the given origin to the first wall or fixture along a ray."""
    dx, dy = cos(yaw), sin(yaw)
    hit = 12.
    if abs(dx) > 1e-7:
        for xx, low, high in VERTICAL:
            t = (xx - x) / dx
            if 0 <= t < hit and low <= y + dy*t <= high:
                hit = t
    if abs(dy) > 1e-7:
        for yy, low, high in HORIZONTAL:
            t = (yy - y) / dy
            if 0 <= t < hit and low <= x + dx*t <= high:
                hit = t
    return hit


def walkable(x, y, margin):
    if sum(1 for xx, a, b in EXTERIOR if x < xx and a <= y < b) % 2 == 0:
        return False
    if any(a <= x <= c and b <= y <= d for a, b, c, d in FIXTURES):
        return False
    return all(hypot(x - min(max(x, min(a, c)), max(a, c)),
                     y - min(max(y, min(b, d)), max(b, d))) > margin
               for (a, b), (c, d) in SEGMENTS)


EXTERIOR = {(x, min(a, b), max(a, b)) for (x, a), (xx, b) in edges(OUTLINE) if x == xx}


def battery_pct(volts, limits=PROTECTION):
    span = limits.battery_full_v - limits.battery_empty_v
    return round(max(0., min(1., (volts - limits.battery_empty_v) / span)) * 100)


def elapsed(seconds):
    n = int(seconds)
    return f'{n//3600:02d}:{n//60 % 60:02d}:{n % 60:02d}'


@dataclass
class Rover:
    hardware: object = ORIGINAL
    stops: StopDistances = STOPS
    protection: Protection = PROTECTION
    running: bool = True
    slam: bool = True
    latched: bool = False
    observing: bool = False
    obstacle: bool = False
    undervolt: bool = False
    key: str = ''
    x: float = 2.16
    y: float = 1.24
    yaw: float = radians(67.0)
    left_m: float = 10.31
    right_m: float = 10.51
    seconds: float = 1122.
    # Previously travelled sample track in map coordinates.
    trail: list = field(default_factory=lambda: [
        (0., 0.), (-.66, .06), (-1.8, .08), (-2.17, .04), (-2.39, -.10),
        (-2.57, -.38), (-2.64, -.81), (-2.64, -1.17), (-2.49, -1.44),
        (-2.26, -1.56), (-1.54, -1.60), (-.65, -1.59), (.51, -1.60),
        (.96, -1.53), (1.22, -1.34), (1.36, -1.06), (1.52, -.53),
        (1.72, .20), (1.93, .72), (2.16, 1.24)])
    path: tuple = ()
    step: int = 0
    playing: bool = False
    log: list = field(default_factory=lambda: [
        ('00:00:00', 'Session', 'Sample pre-flight passed. No hardware connected.'),
        ('00:00:03', 'Launch', 'ugv_slam_launch.py started in the simulation.'),
        ('00:00:09', 'ROS 2', 'Sample scan, odometry and map transforms available.'),
        ('00:00:16', 'Nav2', 'Simulated navigator active. Manual control selected.')])

    def __post_init__(self):
        self.scan()

    def event(self, source, text):
        self.log.append((elapsed(self.seconds), source, text))
        self.log = self.log[-100:]

    @property
    def manual(self):
        return self.running and not (self.latched or self.observing or self.playing)

    @property
    def yaw_deg(self):
        return degrees(self.yaw) % 360

    @property
    def odom(self):
        return (self.x + .05, self.y - .04) if self.slam else (self.x, self.y)

    @property
    def blocked(self):
        if self.key in ('Q', 'E'):
            return self.front_block or self.rear_block
        return self.rear_block if self.key == 'S' else self.front_block

    @property
    def command(self):
        return controls(self.hardware)[self.key][1:] if self.key and self.manual and not self.blocked else (0., 0.)

    def sensor_xy(self, mount):
        x, y, _ = mount
        c, s = cos(self.yaw), sin(self.yaw)
        return self.x + c*x - s*y, self.y + s*x + c*y

    def scan(self):
        # Simulate rays in chassis directions, starting at the actual sensors.
        x, y = self.sensor_xy(LASER_MOUNT)
        self.rays = []
        for i in range(180):
            a = self.yaw + radians(2*i)
            r = cast(x, y, a)
            self.rays.append((x + r*cos(a), y + r*sin(a), r))
        offsets = range(-ZONE_SAMPLES, ZONE_SAMPLES + 1)
        zones = [[self.rays[(i + j) % 180][2] for j in offsets] for i in (0, 45, 90, 135)]
        self.ranges = list(map(min, zones))  # front, left, rear, right
        self.sonar = []
        for mount in SONAR_MOUNTS:
            x, y = self.sensor_xy(mount)
            nearest = min(cast(x, y, self.yaw + mount[2] + angle) for angle in SONAR_RAYS)
            self.sonar.append(min(self.protection.sonar_max_range, nearest))
        if self.obstacle:
            self.sonar[0] = self.stops.sonar * .7
        # The drive controller checks the nearest return even when fewer
        # than three rays trigger the separate LiDAR flag.
        self.front_block = (self.stops.front_blocked(self.ranges[0]) or
                            self.stops.sonar_blocked(min(self.sonar)))
        self.rear_block = self.stops.rear_blocked(self.ranges[2])

    def release(self):
        self.key = ''

    def halt(self):
        self.release()
        self.playing = False

    def lock(self):
        self.halt()
        if not self.latched:
            self.event('Drive', 'Motion stopped. Press Resume to unlock the simulation.')
        self.latched = True

    def mode(self, slam):
        self.halt()
        self.slam = slam
        self.path, self.step = (), 0
        self.event('Launch', 'Selected ' + ('ugv_slam_launch.py' if slam else 'ugv_core_lidar.launch.py'))

    def advance(self, dt):
        if dt < 0 or dt > .35:  # GUI stall or suspend: drop the active input.
            self.halt()
            return
        if not self.running:
            return
        self.seconds += dt
        if self.latched or self.observing:
            self.halt()
            return
        previous_yaw = self.yaw
        if self.playing:
            if not self.path or self.step >= len(self.path):
                self.playing = False
                return
            tx, ty = self.path[self.step]
            distance = hypot(tx - self.x, ty - self.y)
            self.yaw = atan2(ty - self.y, tx - self.x)
            ds = min(self.hardware.desired_linear_vel * dt, distance)
            if (self.obstacle or self.stops.front_blocked(cast(*self.sensor_xy(LASER_MOUNT), self.yaw)) or
                    not walkable(self.x + ds*cos(self.yaw), self.y + ds*sin(self.yaw),
                                 self.hardware.robot_radius + GUI.body_margin)):
                self.playing = False
                self.event('Missions', 'Preview paused at an obstacle. Choose another path.')
                self.scan()
                return
            if ds >= distance:
                self.step += 1
                if self.step == len(self.path):
                    self.playing = False
                    self.event('Missions', 'Route preview complete.')
        elif self.key:
            v, w = self.command
            self.yaw += w*dt
            # Approximate motion about the stationary inner track on Q/E.
            ds = (v + abs(w)*self.hardware.wheel_base/2 if self.key in ('Q', 'E') else v) * dt
        else:
            return
        x, y = self.x + ds*cos(self.yaw), self.y + ds*sin(self.yaw)
        if walkable(x, y, self.hardware.robot_radius + GUI.body_margin):
            turn = (self.yaw - previous_yaw + pi) % (2*pi) - pi
            self.left_m += ds - turn*self.hardware.wheel_base/2
            self.right_m += ds + turn*self.hardware.wheel_base/2
            self.x, self.y = x, y
        if hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > .04:
            self.trail.append((self.x, self.y))
            self.trail = self.trail[-1500:]
        self.scan()

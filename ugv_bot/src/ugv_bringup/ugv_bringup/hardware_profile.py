"""The rover and standalone GUI share this schema. No ROS, Qt or device I/O.

Files are the JSON subset of YAML 1.2. No tags, expressions, aliases or
implicit type conversion. Only a full, validated snapshot may be selected.
"""
import json
import math
import os
from pathlib import Path
import re
import tempfile
from collections import namedtuple

# Name, label, unit and allowed range. Limits are fixed in the software.
GROUPS = {
    'Drive': [
        ('speed_forward', 'Forward', 'm/s', .01, .5),
        ('speed_reverse', 'Reverse', 'm/s', .01, .5),
        ('arc_linear', 'Arc speed', 'm/s', .01, .5),
        ('arc_angular', 'Arc wheel offset', 'm/s', .001, .25),
        ('speed_pivot', 'Pivot input', 'm/s', .01, .4),
        ('accel_limit_linear', 'Linear acceleration', 'm/s²', .05, 2.),
        ('accel_limit_angular', 'Steering ramp', 'm/s²', .01, 2.),
    ],
    'Missions': [
        ('drive_tolerance', 'Drive tolerance', 'm', .001, .5),
        ('drive_slow_zone', 'Drive slowdown zone', 'm', .01, 2.),
        ('drive_slow_speed', 'Slow drive', 'm/s', .01, .5),
        ('turn_tolerance_deg', 'Turn tolerance', '°', .1, 20.),
        ('turn_slow_zone_deg', 'Turn slowdown zone', '°', .5, 180.),
        ('turn_slow_linear', 'Slow arc speed', 'm/s', .01, .5),
        ('turn_slow_angular', 'Slow arc offset', 'm/s', .001, .25),
        ('settle_time', 'Settling time', 's', .05, 10.),
        ('command_timeout', 'D / T time limit', 's', 1., 600.),
    ],
    'Chassis': [
        ('wheel_base', 'Wheel separation', 'm', .05, 1.),
        ('dist_scale', 'Encoder scale', 'm/count', .000001, .5),
        ('robot_radius', 'Physical body radius', 'm', .05, .5),
    ],
    'Nav2': [
        ('nav2_steering_gain', 'Steering gain', '×', .1, 6.),
        ('desired_linear_vel', 'Cruise speed', 'm/s', .01, .5),
        ('min_approach_linear_velocity', 'Minimum approach', 'm/s', .01, .5),
        ('approach_velocity_scaling_dist', 'Approach distance', 'm', .05, 5.),
        ('lookahead_time', 'Lookahead time', 's', .1, 10.),
        ('min_lookahead_dist', 'Minimum lookahead', 'm', .05, 3.),
        ('max_lookahead_dist', 'Maximum lookahead', 'm', .1, 6.),
        ('xy_goal_tolerance', 'Goal tolerance', 'm', .02, 1.),
    ],
}
FIELDS = {key: (label, unit, low, high)
          for group in GROUPS.values() for key, label, unit, low, high in group}
Profile = namedtuple('Profile', ['version', 'name', *FIELDS])
ORIGINAL_NAME = 'UGV02 Original'
MAX_FILE = 8192
MAX_CUSTOM = 64


def valid_mission_speed(value):
    """File and wire format range for S, independent of the selected profile."""
    return type(value) in (float, int) and 1e-6 <= value <= 1.


def mission_speed(profile, reverse, requested, *, slowing=False):
    """Positive D-step speed. Neither S nor entering the slow zone can raise it."""
    limit = profile.speed_reverse if reverse else profile.speed_forward
    speed = limit if requested is None else min(limit, requested)
    return min(speed, profile.drive_slow_speed) if slowing else speed


def unique(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError('Duplicate profile field')
    return data


def decode(raw):
    if len(raw) > MAX_FILE:
        raise ValueError('Profile is too large')
    try:
        return json.loads(raw, object_pairs_hook=unique)
    except (json.JSONDecodeError, UnicodeError, RecursionError) as exc:
        raise ValueError('Use a profile exported by the Hardware tab.') from exc


def validate(data, *, factory=False):
    if not isinstance(data, dict) or set(data) != set(Profile._fields):
        raise ValueError('Incomplete or unknown hardware profile fields')
    if type(data['version']) is not int or data['version'] != 1:
        raise ValueError('Unsupported hardware profile version')
    name = data['name']
    if (not isinstance(name, str) or name != name.strip()
            or not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9 _.-]{0,39}', name)):
        raise ValueError('Use 1–40 letters, digits, spaces, hyphens, dots or underscores. Start with a letter or digit.')
    values = {}
    for key, (label, unit, low, high) in FIELDS.items():
        v = data[key]
        if type(v) not in (int, float) or not low <= v <= high or not math.isfinite(v):
            raise ValueError(f'{label} must be between {low:g} and {high:g} {unit}.')
        values[key] = float(v)
    p = Profile(1, name, **values)
    if not factory and name.casefold() == ORIGINAL_NAME.casefold() and p != ORIGINAL:
        raise ValueError('UGV02 Original is protected. Create a copy to tune it.')
    if p.arc_angular >= p.arc_linear or p.turn_slow_angular >= p.turn_slow_linear:
        raise ValueError('Each arc offset must be smaller than its forward speed.')
    if p.turn_slow_linear > p.arc_linear or p.turn_slow_angular > p.arc_angular:
        raise ValueError('Slow arc settings cannot exceed the normal arc settings.')
    if p.drive_slow_speed > p.speed_forward:
        raise ValueError('Slow drive cannot exceed forward speed.')
    if p.drive_tolerance >= p.drive_slow_zone or p.turn_tolerance_deg >= p.turn_slow_zone_deg:
        raise ValueError('Each slowdown zone must exceed its stopping tolerance.')
    if p.robot_radius < p.wheel_base / 2:
        raise ValueError('Body radius must cover at least half the wheel separation.')
    if p.wheel_base * p.nav2_steering_gain / 2 > 1:
        raise ValueError('Steering gain is too high for this wheel separation.')
    if p.min_approach_linear_velocity > p.desired_linear_vel:
        raise ValueError('Minimum approach cannot exceed cruise speed.')
    if p.min_lookahead_dist > p.max_lookahead_dist:
        raise ValueError('Minimum lookahead cannot exceed maximum lookahead.')
    return p


def bundled():
    path = Path(__file__).with_name('ugv02_original.yaml')
    raw = path.read_bytes() if path.is_file() else __loader__.get_data(str(path))
    p = validate(decode(raw), factory=True)
    if p.name != ORIGINAL_NAME:
        raise ValueError('Missing protected hardware profile')
    return p


ORIGINAL = bundled()


def encode(profile):
    return json.dumps(profile._asdict(), indent=2, allow_nan=False) + '\n'


def read(path):
    if path.is_symlink():
        raise ValueError('Refusing a linked profile')
    with path.open('rb') as f:
        return validate(decode(f.read(MAX_FILE+1)))


def atomic(path, profile):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as f:
        try:
            f.write(encode(profile))
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


class Library:
    """Selection pins a complete copy. Editing a saved file never changes it."""
    def __init__(self, folder):
        self.folder = Path(folder)
        if self.folder.is_symlink():
            raise ValueError('Invalid profile folder')
        self.selection = self.folder / 'selected.yaml'

    def selected(self):
        if not self.folder.exists():
            return ORIGINAL
        try:
            return read(self.selection)
        except FileNotFoundError:
            return ORIGINAL

    def profiles(self):
        profiles = [ORIGINAL]
        for path in sorted(self.folder.glob('profile-*.yaml')):
            p = read(path)
            if p == ORIGINAL or path != self.path(p):
                raise ValueError('Invalid saved profile name')
            profiles.append(p)
        return profiles

    def path(self, profile):
        return self.folder / ('profile-' + profile.name.lower() + '.yaml')

    def request(self, data):
        if not isinstance(data, dict) or data.get('op') not in ('list', 'save', 'select'):
            raise ValueError('Invalid hardware request')
        op = data['op']
        if op != 'list':
            if set(data) != {'op','profile','previous'}:
                raise ValueError('Invalid profile update')
            p = validate(data['profile'])
            previous = None if data['previous'] is None else validate(data['previous'])
            self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            import fcntl
            with (self.folder / '.lock').open('a') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                profiles = self.profiles()
                old = next((q for q in profiles if q.name.casefold() == p.name.casefold()), None)
                if op == 'save':
                    if p == ORIGINAL:
                        raise ValueError('UGV02 Original is protected.')
                    if previous != old:
                        raise ValueError('Name in use or profile changed. Refresh and try again.')
                    if old is None and len(profiles) > MAX_CUSTOM:
                        raise ValueError('Profile library full')
                    atomic(self.path(p), p)
                else:
                    if old != p or previous != self.selected():
                        raise ValueError('Selection changed. Refresh and try again.')
                    atomic(self.selection, p)
        return dict(selected=self.selected()._asdict(), profiles=[p._asdict() for p in self.profiles()])

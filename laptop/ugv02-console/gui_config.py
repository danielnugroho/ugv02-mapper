"""Validated laptop settings for a checkout or packaged console."""
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree

import yaml
from rover_config import positive


@dataclass(frozen=True)
class GuiSettings:
    video_warning_ms: int
    video_stale_ms: int
    video_jitter_ms: int
    video_clock_lead_ms: int
    video_failure_ms: int
    video_connect_ms: int
    pose_warning_ms: int
    side_warning_distance: float
    battery_warning_pct: float
    stick_dead_zone: float
    goal_clearance: float
    body_margin: float
    sonar_beam_half_deg: float

    def __post_init__(self):
        for name, value in vars(self).items():
            positive(name, value)
            if name.endswith('_ms') and type(value) is not int:
                raise ValueError(f'{name} must be an integer number of milliseconds')
        if not self.video_warning_ms < self.video_stale_ms < self.video_failure_ms:
            raise ValueError('Video deadlines must increase from warning to stale to stream failure')
        if self.battery_warning_pct > 100 or self.stick_dead_zone >= 1 or self.sonar_beam_half_deg > 90:
            raise ValueError('Check battery_warning_pct, stick_dead_zone and sonar_beam_half_deg')


def bundled(name):
    path = Path(__file__).with_name(name)
    return path.read_bytes() if path.is_file() else __loader__.get_data(str(path))


def sensor_mounts():
    """Read planar offsets from the same fixed joints as robot_state_publisher."""
    robot = ElementTree.fromstring(bundled('ugv02.urdf'))
    for name in ('laser', 'sonar_left', 'sonar_right'):
        joint = robot.find(f"joint[@name='{name}_joint']")
        if joint.find('parent').get('link') != 'base_link':
            raise ValueError(f'Expected {name} mounted on base_link')
        origin = joint.find('origin')
        x, y, _ = map(float, origin.get('xyz').split())
        yield x, y, float(origin.get('rpy').split()[2])


GUI = GuiSettings(**yaml.safe_load(bundled('gui_params.yaml')))
LASER_MOUNT, *SONAR_MOUNTS = sensor_mounts()

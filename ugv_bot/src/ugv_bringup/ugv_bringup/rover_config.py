"""Read the installed rover settings once, before opening any devices."""
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

import yaml

if __package__:
    from .hardware_profile import FIELDS
else:
    from hardware_profile import FIELDS


def load_rover_params():
    name = 'rover_params.yaml'
    if not __package__:  # Standalone console checkout or zipapp.
        path = Path(__file__).with_name(name)
        raw = path.read_bytes() if path.is_file() else __loader__.get_data(str(path))
    else:
        root = Path(__file__).resolve().parents[1]
        if not (root / 'package.xml').is_file():  # Installed ROS package.
            from ament_index_python.packages import get_package_share_directory
            root = Path(get_package_share_directory('ugv_bringup'))
        raw = (root / 'config' / name).read_bytes()
    return yaml.safe_load(raw)


def positive(name, value):
    if type(value) not in (int, float) or not isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be a finite positive number')
    return value


def validate_hardware(params):
    bridge = params['ugv_serial_bridge']['ros__parameters']
    for key in ('serial_read_timeout_s', 'serial_write_timeout_s',
                'heading_odom_timeout_s', 'heading_angular_deadband'):
        positive(key, bridge[key])
    imu = params['bno085_imu']['ros__parameters']
    for key in ('publish_rate', 'reinit_cooldown_s', 'retry_delay_s'):
        positive(key, imu[key])
    positive('key_timeout_s', params['wasd_teleop']['ros__parameters']['key_timeout_s'])
    for name in ('mission_executor', 'straight_test', 'square_test', 'odometry_mover'):
        for key, value in params[name]['ros__parameters'].items():
            positive(f'{name}.{key}', value)
    if params['odometry_mover']['ros__parameters']['slow_fraction'] > 1:
        raise ValueError('slow_fraction must not exceed 1')
    dashboard = params['ugv_dashboard']['ros__parameters']
    for key, low, high in (('ina219_bus', 0, 255), ('ina219_address', 0x40, 0x4f),
                           ('battery_warning_pct', 1, 100), ('cpu_warning_pct', 1, 100)):
        if type(dashboard[key]) is not int or not low <= dashboard[key] <= high:
            raise ValueError(f'Invalid {key} for ugv_dashboard')
    positive('temperature_warning_c', dashboard['temperature_warning_c'])
    sonar = params['virtual_bumper']['ros__parameters']
    lidar = params['laser_safety']['ros__parameters']
    pins = [sonar[f'{side}_{pin}_gpio'] for side in ('left', 'right') for pin in ('trigger', 'echo')]
    if any(type(n) is not int or not 0 <= n <= 27 for n in pins) or len(set(pins)) != len(pins):
        raise ValueError('Use four distinct BCM GPIO numbers in the range 0–27')
    for section, keys in (
            (imu, ('max_consecutive_errors', 'max_reinit_attempts', 'i2c_frequency')),
            (sonar, ('queue_length', 'stuck_samples')), (lidar, ('min_blocked_points',)),
            (bridge, ('baud_rate',)), (params['sllidar_node']['ros__parameters'], ('serial_baudrate',))):
        for key in keys:
            if type(section[key]) is not int or section[key] <= 0:
                raise ValueError(f'{key} must be a positive integer')
    positive('publish_rate', sonar['publish_rate'])
    positive('min_range', params['slam_scan_filter']['ros__parameters']['min_range'])
    positive('antenna_mask_range', lidar['antenna_mask_range'])
    for key in ('front_center_deg', 'antenna_center_deg'):
        if type(lidar[key]) not in (int, float) or not -180 <= lidar[key] <= 180:
            raise ValueError(f'{key} must be between -180 and 180 degrees')
    for key in ('zone_half_width', 'antenna_half_width_deg'):
        if positive(key, lidar[key]) > 45:
            raise ValueError(f'{key} must not exceed 45 degrees')


@dataclass(frozen=True)
class Protection:
    """The bridge and console use the same units and field names on the wire."""
    command_timeout_s: float
    sensor_timeout_s: float
    pi_health_timeout_s: float
    pi_health_rate_hz: float
    radio_timeout_s: float
    nav2_goal_timeout_s: float
    control_rate_hz: float
    standstill_speed: float
    max_pivot_input: float
    max_motor_command: float
    min_track_ratio: float
    track_accel: float
    track_decel: float
    reversal_dwell_s: float
    stall_min_speed: float
    stall_grace_s: float
    stall_window_s: float
    stall_min_progress: float
    chassis_cutoff_v: float
    battery_empty_v: float
    battery_full_v: float
    sonar_max_range: float
    sonar_margin: float
    lidar_min_range: float

    @classmethod
    def from_params(cls, params):
        bridge = params['ugv_serial_bridge']['ros__parameters']
        sonar = params['virtual_bumper']['ros__parameters']
        lidar = params['laser_safety']['ros__parameters']
        return cls(**bridge['protection'], sonar_max_range=sonar['max_range'],
                   sonar_margin=sonar['max_range_margin'], lidar_min_range=lidar['min_valid_range'])

    def __post_init__(self):
        for name, value in vars(self).items():
            positive(name, value)
        if not self.battery_empty_v <= self.chassis_cutoff_v < self.battery_full_v:
            raise ValueError('Chassis cutoff must be within the battery voltage range')
        if not self.standstill_speed < self.stall_min_speed <= self.max_motor_command <= .5:
            raise ValueError('Require standstill_speed < stall_min_speed <= max_motor_command <= 0.5')
        if self.min_track_ratio >= 1 or self.stall_min_progress >= 1:
            raise ValueError('Track and stall ratios must be below one')
        if self.stall_window_s * self.control_rate_hz < 2:
            raise ValueError('Stall window must span at least two control periods')
        if self.track_decel < self.track_accel:
            raise ValueError('Track braking must be at least as fast as acceleration')
        if self.max_pivot_input > FIELDS['speed_pivot'][-1]:
            raise ValueError('max_pivot_input exceeds the protected pivot range')
        if self.sonar_margin >= self.sonar_max_range:
            raise ValueError('Sonar margin must be less than max_range')
        if 1 / self.control_rate_hz >= min(self.command_timeout_s, self.sensor_timeout_s, self.radio_timeout_s):
            raise ValueError('Control period must be shorter than command, sensor and radio deadlines')
        if 1 / self.pi_health_rate_hz >= self.pi_health_timeout_s:
            raise ValueError('Pi health poll period must be shorter than the health deadline')

    @property
    def sonar_warning(self):
        return self.sonar_max_range - self.sonar_margin


def declare_fixed(node, name, expected):
    """Expose shared startup settings to ROS without accepting a single-node override."""
    from rcl_interfaces.msg import ParameterDescriptor
    value = node.declare_parameter(name, expected, ParameterDescriptor(read_only=True)).value
    if value != expected:
        raise ValueError(f'Change {name} in rover_params.yaml for all consumers')


ROVER_PARAMS = load_rover_params()
validate_hardware(ROVER_PARAMS)
BRIDGE = ROVER_PARAMS['ugv_serial_bridge']['ros__parameters']
SONAR = ROVER_PARAMS['virtual_bumper']['ros__parameters']
LASER = ROVER_PARAMS['laser_safety']['ros__parameters']
SLAM_SCAN = ROVER_PARAMS['slam_scan_filter']['ros__parameters']
DASHBOARD = ROVER_PARAMS['ugv_dashboard']['ros__parameters']
PROTECTION = Protection.from_params(ROVER_PARAMS)

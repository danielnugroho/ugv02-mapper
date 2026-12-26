"""One startup configuration for the sensors, motor gate and offline console."""
from ctypes import c_float
from dataclasses import dataclass
from math import inf

if __package__:
    from .rover_config import PROTECTION, ROVER_PARAMS
else:  # Standalone console
    from rover_config import PROTECTION, ROVER_PARAMS

MIN_VALID_RANGE = c_float(PROTECTION.lidar_min_range).value


@dataclass(frozen=True)
class StopDistances:
    sonar: float
    lidar_front: float
    lidar_rear: float

    def __post_init__(self):
        for name, value in vars(self).items():
            if type(value) is not float or not 0 < c_float(value).value < inf:
                raise ValueError(f'{name} stop distance must be a finite positive decimal')

    @classmethod
    def from_params(cls, params):
        sonar = params['virtual_bumper']['ros__parameters']
        lidar = params['laser_safety']['ros__parameters']
        stops = cls(sonar['stop_distance'], lidar['front_stop_distance'], lidar['rear_stop_distance'])
        if c_float(stops.sonar).value >= c_float(sonar['max_range']).value:
            raise ValueError('Sonar stop distance must be less than max_range')
        if c_float(min(stops.lidar_front, stops.lidar_rear)).value <= c_float(lidar['min_valid_range']).value:
            raise ValueError('LiDAR stop distances must exceed min_valid_range')
        return stops

    # Compare at ROS Float32 precision on both sides. For example, an echo
    # of exactly 0.15 m arrives at the bridge as 0.15000000596 m.
    def sonar_blocked(self, distance):
        return c_float(distance).value <= c_float(self.sonar).value

    def front_blocked(self, distance):
        return c_float(distance).value < c_float(self.lidar_front).value

    def rear_blocked(self, distance):
        return c_float(distance).value < c_float(self.lidar_rear).value


STOPS = StopDistances.from_params(ROVER_PARAMS)

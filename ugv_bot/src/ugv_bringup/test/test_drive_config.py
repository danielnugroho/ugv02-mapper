"""Shared startup configuration and physical reference points, without ROS."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import unittest
from xml.etree import ElementTree

from ugv_bringup.rover_config import PROTECTION, ROVER_PARAMS, Protection, validate_hardware
from ugv_bringup.stop_distances import StopDistances


class ConfigurationTest(unittest.TestCase):
    def test_alternate_configuration_uses_its_own_sensor_calibration(self):
        params = deepcopy(ROVER_PARAMS)
        params['ugv_serial_bridge']['ros__parameters']['protection'].update(
            control_rate_hz=25., chassis_cutoff_v=10.1, command_timeout_s=.35)
        params['virtual_bumper']['ros__parameters'].update(max_range=2., max_range_margin=.02)
        params['laser_safety']['ros__parameters'].update(min_valid_range=.03, rear_stop_distance=.04)
        validate_hardware(params)
        limits = Protection.from_params(params)
        self.assertEqual((limits.control_rate_hz, limits.chassis_cutoff_v, limits.command_timeout_s),
                         (25., 10.1, .35))
        self.assertAlmostEqual(limits.sonar_warning, 1.98)
        self.assertEqual(StopDistances.from_params(params).lidar_rear, .04)

    def test_invalid_protections(self):
        for settings in (dict(sensor_timeout_s=0.), dict(command_timeout_s=float('nan')),
                         dict(control_rate_hz=1.), dict(pi_health_rate_hz=.1),
                         dict(battery_empty_v=11.), dict(chassis_cutoff_v=13.),
                         dict(standstill_speed=True), dict(max_motor_command=1.1),
                         dict(max_pivot_input=.41), dict(sonar_margin=PROTECTION.sonar_max_range)):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                replace(PROTECTION, **settings)

    def test_invalid_device_parameters(self):
        for node, key, value in (
                ('virtual_bumper', 'left_trigger_gpio', 19),
                ('virtual_bumper', 'right_echo_gpio', -1),
                ('virtual_bumper', 'queue_length', False),
                ('laser_safety', 'min_blocked_points', 0),
                ('laser_safety', 'front_center_deg', float('nan')),
                ('laser_safety', 'zone_half_width', 60.),
                ('slam_scan_filter', 'min_range', 0.),
                ('slam_scan_filter', 'min_range', float('nan')),
                ('ugv_serial_bridge', 'serial_write_timeout_s', 0.),
                ('bno085_imu', 'max_consecutive_errors', -1),
                ('wasd_teleop', 'key_timeout_s', 0.)):
            params = deepcopy(ROVER_PARAMS)
            params[node]['ros__parameters'][key] = value
            with self.subTest(node=node, key=key), self.assertRaises(ValueError):
                validate_hardware(params)

    def test_scanner_to_sonar_line(self):
        model = ElementTree.parse(Path(__file__).resolve().parents[1] / 'urdf' / 'ugv02.urdf')
        def origin(name):
            joint = model.find(f"joint[@name='{name}_joint']")
            self.assertEqual(joint.find('parent').get('link'), 'base_link')
            return tuple(map(float, joint.find('origin').get('xyz').split()))

        scanner = origin('laser')
        self.assertEqual(scanner, (-.09, 0., .205))
        for side in ('left', 'right'):
            self.assertAlmostEqual(origin('sonar_' + side)[0] - scanner[0], .15)

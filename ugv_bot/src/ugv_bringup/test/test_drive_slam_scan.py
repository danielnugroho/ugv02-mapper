"""SLAM scan filtering against float32 ranges, without ROS or hardware."""
from array import array
import math
from types import SimpleNamespace
import unittest

from ugv_bringup.slam_scan_filter import filtered_scan
from ugv_bringup.stop_distances import MIN_VALID_RANGE, STOPS


def scan(distances, start=0., step=1.):
    return SimpleNamespace(header=('laser', 1234), range_min=.05, range_max=12.,
                           angle_min=math.radians(start), angle_increment=math.radians(step),
                           ranges=array('f', distances), intensities=array('f', range(len(distances))))


class ScanTests(unittest.TestCase):
    def test_whole_scan_threshold_is_strict_and_raw_emergency_inputs_survive(self):
        original = scan([.07, .10, .119, .107, .12, .30, .07], -180., 60.)
        before = original.ranges[:]
        out = filtered_scan(original)
        self.assertEqual(original.ranges, before)
        self.assertTrue(all(math.isnan(out.ranges[i]) for i in (0, 1, 2, 3, 6)))
        self.assertEqual(out.ranges[4:6], before[4:6])
        self.assertGreater(original.ranges[0], MIN_VALID_RANGE)
        self.assertTrue(STOPS.front_blocked(original.ranges[0]))
        self.assertTrue(STOPS.rear_blocked(original.ranges[3]))
        for name in ('header', 'intensities', 'angle_min', 'angle_increment', 'range_min', 'range_max'):
            self.assertEqual(getattr(out, name), getattr(original, name))

    def test_configurable_at_all_angles_and_no_wedge_cut_from_later_returns(self):
        original = scan([.107, .12, .13, 1.70], 82., -.5)
        self.assertEqual(filtered_scan(original, .10).ranges, original.ranges)
        self.assertEqual(filtered_scan(original).ranges[1:], original.ranges[1:])
        self.assertTrue(math.isnan(filtered_scan(original).ranges[0]))

    def test_no_free_space_fabricated_from_missing_or_masked_ranges(self):
        for distances in ([], [.01, .07], [math.nan, math.inf, .06, 20.]):
            self.assertIsNone(filtered_scan(scan(distances)))
        out = filtered_scan(scan([math.nan, math.inf, .07, .48]))
        self.assertTrue(math.isnan(out.ranges[0]))
        self.assertEqual(out.ranges[1], math.inf)
        self.assertTrue(math.isnan(out.ranges[2]))

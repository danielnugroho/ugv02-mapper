"""Explore must have both a continuous driven path and present clearance."""
from dataclasses import replace
from math import cos, pi, sin
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from ugv_bringup.backtrack import Trail, gap, intersects
from ugv_bringup.exploration import Survey
from ugv_bringup.frontiers import SETTINGS, detect


STUCK = (0., 0., 0.)


def arc(n):
    a = n*.06
    return -sin(a)/1.65, (1-cos(a))/1.65, -a


def floor(pose=STUCK, *, clear=False, obstacle=0):
    data = bytearray(160*160)
    if not clear:
        data[79*160+73] = data[79*160+80] = 100
    data[88*160+72] = obstacle
    return detect((160,160,.050000000745,-3.98,-4.27,0.,data), pose, automatic=True)


class BacktrackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.floor = floor(clear=True)
        cls.corner = floor()

    def setUp(self):
        self.trail = Trail()
        for n in reversed(range(17)):
            self.trail.record(5.-n*.15, arc(n), arc(n), self.floor, True)

    def path(self, *, room=2., view=None, avoid=()):
        return self.trail.reverse(5., view or self.corner, STUCK, room, avoid)

    def test_follow_measured_bend_in_order_to_most_recent_usable_clear_point(self):
        self.assertEqual(self.corner.message, 'Low clearance')
        self.assertFalse(self.corner.moves)
        path = self.path()
        self.assertEqual(path.poses, tuple(arc(n) for n in range(13)))
        self.assertGreater(path.length, gap(STUCK, arc(12)))
        for i, pose in enumerate(path.poses):
            self.assertEqual(path.check(5.+i*.15, self.corner, pose, pose, 2.), '')
            self.assertEqual(path.index, min(i, len(path.poses)-2))
        self.assertIn(STUCK[:2], path.forbidden())
        self.assertFalse(intersects(path.forbidden(), arc(12), arc(12)))

    def test_historical_clearance_and_current_clearance_are_both_required(self):
        for i, sample in enumerate(self.trail.samples):
            self.trail.samples[i] = replace(sample, clear=(sample.pose == arc(14)))
        self.assertEqual(self.path().poses[-1], arc(14))
        for value in (100, 255):
            self.assertIsNone(self.path(view=floor(obstacle=value)))
        self.trail = Trail()
        for n in reversed(range(17)):
            self.trail.record(5.-n*.15, arc(n), arc(n), self.floor, False)
        self.assertIsNone(self.path())

    def test_distance_age_range_and_time_budget_limits(self):
        for limits in (dict(backtrack_max_m=.34), dict(backtrack_max_age_s=1.)):
            with patch('ugv_bringup.backtrack.SETTINGS', replace(SETTINGS, **limits)):
                self.assertIsNone(self.path())
        with self.assertRaises(ValueError):
            replace(SETTINGS, backtrack_max_m=0.)
        self.assertIsNone(self.path(room=.46))
        self.assertEqual(self.trail.reason, 'rear range')
        self.assertIsNone(self.path(room=float('nan')))
        with patch('ugv_bringup.backtrack.time.monotonic', side_effect=[0., 1.]):
            self.assertIsNone(self.path())
            self.assertEqual(self.trail.reason, 'path check timed out')

    def test_gap_or_localization_jump_breaks_the_trail(self):
        for t, pose, odom in [(5.1, None, STUCK), (6., STUCK, STUCK), (4., STUCK, STUCK),
                              (5.1, (.12,0.,0.), STUCK), (5.1, STUCK, (0.,.2,0.)),
                              (5.1, (.04,0.,0.), (-.04,0.,0.)), (5.1, (0.,0.,pi), STUCK)]:
            self.setUp()
            self.trail.record(t, pose, odom, self.floor, True)
            self.assertLessEqual(len(self.trail.samples), 1)

    def test_backup_unwinds_existing_trail_without_creating_a_forward_recovery(self):
        for i in (1, 2, 3):
            self.trail.record(5.+i*.15, arc(i), arc(i), self.floor, True)
        self.assertEqual(self.trail.samples[-1].pose, arc(3))
        p = (-.15, -.06, arc(3)[2])
        self.trail.record(5.5, p, p, self.floor, True)
        self.assertEqual(len(self.trail.samples), 1)

    def test_small_map_corrections_cannot_fake_a_driven_trail_or_reverse_progress(self):
        path = self.path()
        self.trail = Trail()
        for n in reversed(range(17)):
            self.trail.record(5.-n*.15, arc(n), STUCK, self.floor, True)
        self.assertIsNone(self.path())
        self.assertEqual(self.trail.reason, 'odometry disagreement')
        for i in (0, 1):
            self.assertFalse(path.check(5.+i*.15, self.corner, arc(i), STUCK, 2.))
        self.assertEqual(path.check(5.3, self.corner, arc(2), STUCK, 2.), 'odometry disagreement')

    def test_odometry_can_have_a_different_origin_and_rotation(self):
        self.trail = Trail()
        for n in reversed(range(17)):
            x, y, yaw = p = arc(n)
            odom = 5.-y, -2.+x, yaw+pi/2
            self.trail.record(5.-n*.15, p, odom, self.floor, True)
        self.assertEqual(self.path().poses[-1], arc(12))

    def test_progress_cannot_jump_cut_across_or_continue_with_lost_clearance(self):
        for pose in [arc(12), (0.,.08,0.), (0.,0.,.6)]:
            self.assertEqual(self.path().check(5., self.corner, pose, pose, 2.), 'left recorded path')
        path = self.path()
        self.assertFalse(path.check(5., self.corner, STUCK, STUCK, 2.))
        self.assertEqual(path.check(5.1, self.corner, arc(4), arc(4), 2.), 'pose jump')
        self.assertEqual(self.path().check(5., self.corner, STUCK, STUCK, .3), 'rear range')
        self.assertEqual(self.path().check(5., floor(obstacle=100), STUCK, STUCK, 2.),
                         'lost clear destination')

    def test_no_reentry_with_a_sparse_plan_or_another_reverse(self):
        forbidden = self.path().forbidden()
        self.assertTrue(intersects(forbidden, (-1.,.05), (1.,.05)))
        self.assertFalse(intersects(forbidden, (-1.,.2), (1.,.2)))
        self.assertIsNone(self.path(avoid=[arc(7)]))

    def start_return(self):
        observer = SimpleNamespace(current=True, stamp=20, latest=(5., self.corner))
        io = SimpleNamespace(explorer=observer, map_pose=Mock(return_value=STUCK),
                             still=Mock(return_value=True), nav_busy=False, pose=STUCK,
                             gate=SimpleNamespace(straight_room=lambda now: (2., 2.)),
                             record_clearance=Mock(), reverse_speed=.1)
        survey = Survey()
        survey.begin(4.)
        survey.previous_goal = (1., 0.)
        survey.trail = self.trail
        self.assertIsNone(survey.select(io, 5.))
        self.assertIsNone(survey.target)  # Stationary reassessment still comes first.
        observer.stamp, observer.latest = 21, (5.1, self.corner)
        self.assertIsNone(survey.select(io, 5.1))
        self.assertEqual(survey.target, arc(12)[:2])
        self.assertFalse(survey.check_backtrack(io, 5.1))
        return survey, io

    def test_reassess_on_new_grid_skip_failed_goal_and_keep_exclusions_on_resume(self):
        survey, io = self.start_return()
        self.assertEqual(survey.finish('success')[0], 'next')
        self.assertFalse(survey.visited)
        survey.begin(10.)
        io.map_pose.return_value = arc(12)
        view = replace(self.floor, goals=((1.,0.), (.1,.01), (-.4,1.)))
        io.explorer.latest = (10.1, view)
        self.assertIsNone(survey.select(io, 10.1))
        self.assertIsNone(survey.target)
        io.explorer.stamp += 1
        self.assertIsNone(survey.select(io, 10.2))
        self.assertEqual(survey.target, (-.4,1.))
        self.assertEqual(survey.finish('Excluded approach')[0], 'next')
        self.assertFalse(survey.visited)
        survey.trail = self.trail
        survey.begin(12., resume=True)
        self.assertFalse(survey.trail.samples)
        self.assertTrue(survey.avoid)
        self.assertEqual(survey.excluded, [(1.,0.), (-.4,1.)])
        self.assertFalse(Survey().avoid)

    def test_controller_success_does_not_override_stale_data_or_bad_arrival(self):
        survey, io = self.start_return()
        self.assertIn('lost map', survey.check_backtrack(io, 14.))
        self.assertEqual(survey.finish('success')[0], 'next')
        survey.begin(10.)
        io.explorer.latest = (10.1, self.floor)
        io.explorer.stamp += 1
        self.assertIn('outside verified', survey.select(io, 10.1))
        self.assertIsNone(survey.target)
        self.assertFalse(survey.visited)

    def test_failed_backtrack_or_unsafe_return_home_pauses(self):
        survey, _ = self.start_return()
        self.assertEqual(survey.finish('Nav2 aborted')[0], 'paused')
        survey = Survey()
        survey.coverage = 'incomplete'
        self.assertEqual(survey.finish('No alternate plan')[0], 'next')
        self.assertEqual(survey.finish('No alternate plan')[0], 'paused')
        self.assertEqual(survey.finish('Excluded approach')[0], 'paused')

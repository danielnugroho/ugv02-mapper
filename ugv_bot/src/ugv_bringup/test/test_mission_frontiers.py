"""Onboard frontier analysis on synthetic ROS grids."""
from dataclasses import replace
from math import dist, pi
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from ugv_bringup.exploration import Survey, checked_leg, closest_point, route_clear, tracking_limit
from ugv_bringup.frontiers import SETTINGS, Preview, detect


def sample(rows, resolution=.1, origin=(0., 0., 0.)):
    raw = bytes({'.': 0, '#': 100, '?': 255, '~': 50}[c] for row in rows for c in row)
    return len(rows[0]), len(rows), resolution, *origin, raw


HALL = ['?'*4 + '.'*33 + '?'*4]*17
POSE = (2.05, .85, 0.)


class DetectionTests(unittest.TestCase):
    def test_clear_known_floor_in_front_of_both_boundaries_and_heading_preference(self):
        m = sample(HALL)
        p = detect(m, POSE)
        self.assertEqual(len(p.edges), 34)
        self.assertEqual(len(p.goals), 2)
        self.assertAlmostEqual(p.goals[0][0], 3.35)
        self.assertAlmostEqual(p.goals[0][1], .85)
        self.assertAlmostEqual(p.goals[1][0], .75)
        self.assertEqual(detect(m, (2.05, .85, pi)).goals, p.goals[::-1])
        self.assertFalse(detect(m, POSE, replace(SETTINGS, frontier_min_distance=2., max_leg=2.)).goals)

    def test_rotated_translated_grid_uses_cell_centres_and_metric_thresholds(self):
        m = sample(HALL, .05, (3., -2., pi/2))
        p = detect(m, (3-.425, -2+1.025, pi/2), replace(SETTINGS, frontier_min_distance=.4))
        self.assertAlmostEqual(p.goals[0][0], 3-.425)
        self.assertAlmostEqual(p.goals[0][1], -2+1.525)
        self.assertTrue(all(round(y, 3) in (-1.775, -.175) for x, y in p.edges))

    def test_ignore_small_gaps_row_wrap_and_disconnected_floor(self):
        rows = ['?' + '.'*16 + '~' + '.'*20 + '?']*17
        p = detect(sample(rows), (.85, .85, 0.))
        self.assertEqual(len(p.edges), 17)
        self.assertTrue(all(x < 1 for x,y in p.edges))
        # The last unknown in one row must not touch the first cell of the next.
        rows = ['.'*30 + '#?']*17
        self.assertEqual(detect(sample(rows), POSE), Preview())
        rows = ['.'*31]*8 + ['.'*30 + '?'] + ['.'*31]*8
        self.assertEqual(detect(sample(rows), POSE), Preview())
        for pose in ((-1,0,0), (3.05,.85,0)):
            self.assertFalse(detect(sample(rows), pose).goals)

    def test_no_suggestion_through_a_slot_or_with_insufficient_clearance(self):
        rows = ['.'*14 + ('#' if i != 8 else '.') + '.'*19 + '?' for i in range(17)]
        m = sample(rows)
        p = detect(m, (.75,.85,0))
        self.assertEqual(len(p.edges), 17)
        self.assertFalse(p.goals)
        self.assertTrue(detect(m, (1.45,.85,0)).message)
        self.assertTrue(detect(m, (2.05,.85,0)).goals)

    def test_opening_accepted_for_original_body_but_not_larger_profile(self):
        m = sample(['.'*15 + ('.' if 5 <= y <= 13 else '#') + '.'*20 + '?' for y in range(19)])
        pose = (.75, .95, 0.)
        self.assertTrue(detect(m, pose).goals)
        self.assertTrue(detect(m, pose, SETTINGS.for_radius(.18), automatic=True).goals)
        wide = detect(m, pose, SETTINGS.for_radius(.30), automatic=True)
        self.assertTrue(wide.clear(pose))
        self.assertFalse(wide.clear((2.55, .95)))
        self.assertFalse(wide.goals)

    def test_survey_checks_six_cells_each_side_on_five_cm_map(self):
        limits = SETTINGS.for_radius(.18)
        self.assertAlmostEqual(limits.travel_clearance, .30)
        self.assertAlmostEqual(limits.path_deviation, .07)
        self.assertAlmostEqual(limits.max_path_deviation, .20)
        self.assertAlmostEqual(SETTINGS.for_radius(.25).travel_clearance, .37)
        self.assertAlmostEqual(replace(SETTINGS, path_deviation=.20).for_radius(.18).travel_clearance, .43)
        pose = (.525, .525, 0.)
        rows = ['.'*39+'?']*21
        for mark in ('#', '?', '~'):
            for offset in (7, 6):
                rows[10] = '.'*(10+offset)+mark+'.'*(28-offset)+'?'
                view = detect(sample(rows, .05), pose, limits, automatic=True)
                self.assertEqual(view.clear(pose), offset == 7)
                if offset == 6:
                    self.assertEqual(view.message, 'Unmapped nearby' if mark == '?' else 'Low clearance')

    def test_bad_limits_are_rejected(self):
        for change in (dict(travel_clearance=.2), dict(max_turn_deg=0), dict(max_turn_deg=90.01),
                       dict(max_replans=-1), dict(max_replans=4), dict(max_replans=True), dict(max_replans=1.5),
                       dict(path_deviation=.5), dict(body_margin=0.), dict(reverse_speed=-.1),
                       dict(max_path_deviation=.06), dict(max_path_deviation=.30),
                       dict(max_leg=.2), dict(max_legs=2.5), dict(progress_timeout_s=float('nan'))):
            with self.assertRaises(ValueError):
                replace(SETTINGS, **change)


class TrackingTests(unittest.TestCase):
    def test_measure_to_segments_including_corners_duplicates_and_ends(self):
        path = ((0., 0.), (0., 0.), (1., 0.), (1., 1.))
        for xy, nearest in (((.5, .04), (.5, 0.)), ((.98, .4), (1., .4)),
                            ((1.1, -.1), (1., 0.)), ((-.1, 0.), path[0]), ((1., 1.1), path[-1])):
            point, error = closest_point(xy, path)
            self.assertEqual(point, nearest)
            self.assertAlmostEqual(error, dist(xy, nearest))

    def test_only_complete_clear_rings_around_both_positions_count(self):
        # On this 5 cm grid the path and rover centres lie in rows 20 and 22.
        nearest, xy = (1.025, 1.025), (1.025, 1.125)
        for mark in ('#', '?', '~'):
            for offset, expected in ((7, .07), (8, .12), (9, .17), (10, .20)):
                for row in (20-offset, 22+offset):
                    rows = ['.'*41]*41
                    rows[row] = '.'*20+mark+'.'*20
                    view = detect(sample(rows, .05), (*xy, 0.), automatic=True)
                    self.assertTrue(view.clear(xy) and view.clear(nearest))
                    self.assertAlmostEqual(tracking_limit(view, xy, nearest), expected)

    def test_rotated_map_edge_and_larger_body_preserve_base_clearance(self):
        grid = sample(['.'*41]*41, .05, (3., -2., pi/2))
        xy = (3.-.425, -2.+1.025)
        pose = (*xy, 0.)
        view = detect(grid, pose, SETTINGS.for_radius(.18), automatic=True)
        self.assertAlmostEqual(tracking_limit(view, xy, xy), .17)
        larger = detect(grid, pose, SETTINGS.for_radius(.25), automatic=True)
        self.assertTrue(larger.clear(xy))
        self.assertAlmostEqual(tracking_limit(larger, xy, xy), .07)
        fixed = replace(SETTINGS, max_path_deviation=SETTINGS.path_deviation)
        self.assertAlmostEqual(tracking_limit(view, xy, xy, fixed), .07)


class SurveyTests(unittest.TestCase):
    def setUp(self):
        self.pose = (1.05, 1.05, 0.)
        self.view = detect(sample(['.'*40+'?'*4]*21), self.pose, automatic=True)
        self.goal, = self.view.goals
        self.path = tuple((1.05+i*.05, 1.05) for i in range(round((self.goal[0]-1.05)/.05)+1))
        self.io = Mock(nav_busy=False, result=None, planned=self.path)
        self.io.map_pose.return_value = self.pose
        self.io.explorer = SimpleNamespace(current=True, latest=(11., self.view))
        self.s = Survey(self.pose)
        self.s.begin(10.)

    def test_trim_and_reject_turns_reverse_short_and_misaligned_routes(self):
        leg = checked_leg(self.view, self.pose, self.path, self.goal)
        self.assertGreater(dist(self.pose[:2], leg[-1]), 1.)
        self.assertLessEqual(dist(self.pose[:2], leg[-1]), SETTINGS.max_leg)
        for path in (self.path[2:], self.path[:-2], (self.pose[:2], (.65, 1.05), self.goal),
                     (self.pose[:2], (1.35, 1.05), (1.35, 1.45), self.goal)):
            self.assertFalse(checked_leg(self.view, self.pose, path, self.goal))
        self.assertFalse(checked_leg(self.view, (*self.pose[:2], pi), self.path, self.goal))
        self.assertFalse(checked_leg(self.view, self.pose, self.path[:4], self.path[3]))

    def test_right_angle_approaches_and_bends_in_both_directions(self):
        self.assertEqual(SETTINGS.max_turn_deg, 90.)
        tighter = replace(SETTINGS, max_turn_deg=45.)
        for side in (-1, 1):
            y = self.pose[1] + side*.65
            for path in ((self.pose[:2], (1.05, y)),
                         (self.pose[:2], (1.45, 1.05), (1.45, y))):
                self.assertEqual(checked_leg(self.view, self.pose, path, path[-1]), path)
                self.assertFalse(checked_leg(self.view, self.pose, path, path[-1], tighter))
            past_perpendicular = (self.pose[:2], (1.049, y))
            self.assertFalse(checked_leg(self.view, self.pose, past_perpendicular, past_perpendicular[-1]))

        # Both segments point forward, but the change between them exceeds 90 degrees.
        switchback = (self.pose[:2], (1.4, 1.55), (1.75, 1.05))
        self.assertFalse(checked_leg(self.view, self.pose, switchback, switchback[-1]))

    def interrupted_view(self, column, mark='#'):
        rows = ['.'*40+'?'*4]*21
        rows[10] = '.'*column+mark+rows[10][column+1:]
        return detect(sample(rows), self.pose, automatic=True)

    def test_distant_blockage_preserves_the_first_leg_but_invalid_plans_do_not(self):
        view = self.interrupted_view(32)
        expected = checked_leg(self.view, self.pose, self.path, self.goal)
        self.assertTrue(expected)
        self.assertFalse(route_clear(view, self.pose[:2], self.path))
        self.assertEqual(checked_leg(view, self.pose, self.path, self.goal), expected)
        for bad in (float('nan'), float('inf')):
            path = self.path[:-2]+((bad, 1.05), self.goal)
            self.assertFalse(checked_leg(view, self.pose, path, self.goal))
        self.assertFalse(checked_leg(view, self.pose, self.path[:-2], self.goal))

    def test_stop_before_first_unclear_segment_in_either_direction(self):
        # The planner points themselves are clear, but the segment between
        # the last two crosses the blocked area. Never skip over it.
        path = (self.pose[:2], (1.70, 1.05), (2.53, 1.05))
        for mark in ('#', '?', '~'):
            view = self.interrupted_view(21, mark)
            self.assertTrue(all(view.clear(p) for p in path))
            self.assertFalse(route_clear(view, self.pose[:2], path))
            for reverse in (False, True):
                pose = (*self.pose[:2], pi if reverse else 0.)
                self.assertEqual(checked_leg(view, pose, path, path[-1], reverse=reverse), path[:2])
                self.assertFalse(checked_leg(view, pose, path[::2], path[-1], reverse=reverse))

    def test_too_little_clear_floor_cannot_start_motion(self):
        view = self.interrupted_view(19)
        self.assertTrue(view.clear(self.goal))
        self.io.explorer.latest = (11., view)
        self.s.tick(self.io, 11.)
        self.io.result = 'success'
        self.assertIn('No clear', self.s.tick(self.io, 11.1)[1])
        self.io.follow.assert_not_called()

    def test_shortened_leg_stops_and_discards_tail_before_new_plan(self):
        self.io.explorer.latest = (11., self.interrupted_view(24))
        self.start_leg()
        self.assertEqual(self.s.leg, self.path[:21])
        self.assertEqual(self.s.status()['target'], (2.05, 1.05))
        # Even if the path opens up, the active leg must end at its original stop.
        self.io.explorer.latest = (11.5, self.view)
        self.io.map_pose.return_value = (*self.s.leg[-1], 0.)
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        self.assertEqual((self.s.legs, self.s.visited), (0, []))
        self.s.begin(13.)
        self.assertIsNone(self.s.tick(self.io, 13.1))
        self.io.still.return_value = False
        self.io.explorer.latest = (14., replace(self.view, pose=self.io.map_pose.return_value))
        self.assertIsNone(self.s.tick(self.io, 14.))
        self.assertEqual(self.s.legs, 0)
        self.assertEqual(self.io.plan_to.call_count, 1)
        self.io.still.return_value = True
        self.assertIsNone(self.s.tick(self.io, 14.1))
        self.assertEqual(self.io.plan_to.call_count, 2)
        self.assertEqual(self.io.follow.call_count, 1)
        self.assertEqual(self.s.visited, [(2.05, 1.05)])

    def start_leg(self):
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.io.plan_to.assert_called_once_with(self.goal)
        self.io.follow.assert_not_called()
        self.io.result = 'success'
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.follow.assert_called_once_with(self.s.leg, reverse=False)
        self.io.result = None

    def test_no_motion_on_missing_stale_or_changed_map(self):
        self.io.explorer.latest = (9., self.view)
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.assertEqual(self.s.tick(self.io, 10.+SETTINGS.map_timeout_s)[0], 'paused')
        self.io.plan_to.assert_not_called()
        self.s.begin(20.)
        self.io.explorer.latest = (21., self.view)
        self.s.tick(self.io, 21.)
        self.io.result = 'success'
        self.io.explorer.current = False
        self.assertIsNone(self.s.tick(self.io, 21.1))
        self.io.explorer.current = True
        self.io.explorer.latest = (22., replace(self.view, goals=()))
        self.assertEqual(self.s.tick(self.io, 22.)[0], 'paused')
        self.io.follow.assert_not_called()

    def test_no_path_tries_an_alternative_only_while_stopped(self):
        second = (self.goal[0], 1.75)
        self.io.explorer.latest = (11., replace(self.view, goals=(self.goal, second)))
        self.s.tick(self.io, 11.)
        self.io.result = 'No path'
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.plan_to.assert_called_with(second)
        self.assertEqual(self.s.tick(self.io, 11.2)[0], 'paused')
        self.io.follow.assert_not_called()

    def choose(self, *paths):
        self.io.explorer.latest = (11., replace(self.view, goals=tuple(p[-1] for p in paths)))
        self.assertIsNone(self.s.tick(self.io, 11.))
        for i, path in enumerate(paths):
            self.io.plan_to.assert_called_with(path[-1])
            self.io.follow.assert_not_called()
            self.io.result, self.io.planned = 'success', path
            self.assertIsNone(self.s.tick(self.io, 11.1+i*.1))
        self.io.follow.assert_called_once()

    def test_prefer_initial_steering_over_frontier_rank_or_endpoint_bearing(self):
        # The first goal lies almost straight ahead, but reaching it starts
        # with a sharp left. The second path starts straight.
        sharp = (self.pose[:2], (1.15, 1.35), (2.05, 1.10))
        easy = (self.pose[:2], (1.45, 1.05), (1.65, 1.70))
        self.assertTrue(checked_leg(self.view, self.pose, sharp, sharp[-1]))
        self.choose(sharp, easy)
        self.io.follow.assert_called_once_with(easy, reverse=False)

    def test_shorten_near_an_old_stop_and_prefer_straight_reverse(self):
        self.pose = (2.55, 1.05, 0.)
        self.io.map_pose.return_value = self.pose
        self.view = replace(self.view, pose=self.pose)
        sharp = (self.pose[:2], (2.45, 1.70))
        straight = tuple((2.55-i*.05, 1.05) for i in range(44))
        self.s.visited = [(1.17, 1.05)]
        self.assertTrue(checked_leg(self.view, self.pose, sharp, sharp[-1], reverse=True))
        self.choose(sharp, straight)
        self.io.follow.assert_called_once_with(straight[:16], reverse=True)
        self.assertFalse(self.s.near_previous(self.s.leg[-1]))
        self.assertTrue(self.s.near_previous(straight[16]))

    def test_new_viewpoint_preferred_but_familiar_is_a_fallback(self):
        familiar = (self.pose[:2], (1.80, 1.05))
        new = (self.pose[:2], (1.75, 1.70))
        self.s.visited = [familiar[-1]]
        self.choose(familiar, new)
        self.io.follow.assert_called_once_with(new, reverse=False)
        self.s.begin(11.4)
        self.io.explorer.latest = (12., replace(self.view, goals=(familiar[-1],)))
        self.io.planned = familiar
        self.assertIsNone(self.s.tick(self.io, 12.))
        self.assertIsNone(self.s.tick(self.io, 12.1))
        self.io.follow.assert_called_with(familiar, reverse=False)

    def test_stored_forward_option_rechecked_on_latest_map(self):
        second = (1.05, 1.70)
        self.io.explorer.latest = (11., replace(self.view, goals=(self.goal, second)))
        self.s.tick(self.io, 11.)
        self.io.result = 'success'
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.follow.assert_not_called()
        self.io.explorer.latest = (11.2, replace(self.interrupted_view(19), goals=(self.goal, second)))
        self.io.result = 'No path'
        self.assertEqual(self.s.tick(self.io, 11.2)[0], 'paused')
        self.io.follow.assert_not_called()

    def plan_rear_first(self):
        # A higher-ranked rear frontier must wait for the forward candidate.
        rear = tuple((1.05-i*.05, 1.05) for i in range(14))
        self.view = replace(self.view, goals=(rear[-1], self.goal))
        self.io.explorer.latest = (11., self.view)
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.io.plan_to.assert_called_once_with(rear[-1])
        self.io.result, self.io.planned = 'success', rear
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.plan_to.assert_called_with(self.goal)
        self.io.follow.assert_not_called()
        return rear

    def test_forward_path_has_priority_and_cannot_reverse_mid_leg(self):
        self.plan_rear_first()
        self.io.planned = self.path
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.io.follow.assert_called_once_with(self.s.leg, reverse=False)
        self.assertTrue(self.s.permits_motion(.1))
        self.assertFalse(self.s.permits_motion(-.1))
        self.io.result = 'Nav2 aborted'
        self.assertEqual(self.s.tick(self.io, 11.3)[0], 'paused')
        self.assertEqual(self.io.follow.call_count, 1)

    def test_new_reverse_beats_familiar_forward_but_forward_wins_equal_history(self):
        forward = (self.pose[:2], (1.8, 1.05))
        rear = (self.pose[:2], (.4, 1.20))
        for history, expected in (([], forward), ([forward[-1]], rear),
                                  ([forward[-1], rear[-1]], forward)):
            with self.subTest(history=history):
                self.setUp()
                self.s.visited = history
                self.choose(rear, forward)
                self.io.follow.assert_called_once_with(expected, reverse=expected == rear)

    def test_new_reverse_must_still_be_clear_to_beat_familiar_forward(self):
        self.plan_rear_first()
        self.s.visited = [self.goal]
        self.io.planned = self.path
        self.io.explorer.latest = (11.2, replace(self.interrupted_view(1), goals=self.view.goals))
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.io.follow.assert_called_once_with(self.s.leg, reverse=False)

    def test_reverse_requires_checked_plan_then_standstill_and_fresh_map(self):
        rear = self.plan_rear_first()
        self.io.result = 'No path'
        self.io.still.return_value = False
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.io.follow.assert_not_called()
        self.io.still.return_value = True
        self.assertIsNone(self.s.tick(self.io, 11.3))
        self.io.follow.assert_called_once_with(rear, reverse=True)
        self.assertIn('Reversing', self.s.status()['detail'])
        self.assertTrue(self.s.permits_motion(-.15))
        for invalid in (-.16, 0., .1, float('nan')):
            self.assertFalse(self.s.permits_motion(invalid))
        self.io.result = None
        self.io.map_pose.return_value = (rear[4][0], 1.1315, 0.)
        self.assertIsNone(self.s.tick(self.io, 11.5))
        self.io.map_pose.return_value = (*rear[-1], 0.)
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        self.s.begin(13.)
        self.assertFalse(self.s.permits_motion(-.1))
        self.assertIsNone(self.s.tick(self.io, 13.1))
        self.assertEqual(self.io.plan_to.call_count, 2)
        self.assertEqual(self.io.follow.call_count, 1)

    def test_recheck_reverse_clearance_after_forward_planning(self):
        self.plan_rear_first()
        rows = ['.'*40+'?'*4]*21
        rows[10] = '.#'+rows[10][2:]
        blocked = detect(sample(rows), self.pose, automatic=True)
        self.io.explorer.latest = (11.2, replace(blocked, goals=self.view.goals))
        self.io.result = 'No path'
        self.assertEqual(self.s.tick(self.io, 11.3)[0], 'paused')
        self.io.follow.assert_not_called()

    def test_reverse_cannot_mix_travel_directions_or_exceed_turn_limit(self):
        goal = (.4, 1.35)
        path = (self.pose[:2], goal)
        self.assertTrue(checked_leg(self.view, self.pose, path, goal, reverse=True))
        self.assertFalse(checked_leg(self.view, self.pose, path, goal,
                                     replace(SETTINGS, max_turn_deg=15.), reverse=True))
        mixed = (self.pose[:2], (1.2, 1.05), goal)
        self.assertFalse(checked_leg(self.view, self.pose, mixed, goal, reverse=True))

    def test_same_deviation_allowed_in_open_space_then_stopped_as_clearance_shrinks(self):
        self.start_leg()
        # The observed offset at cancellation was 8.15 cm.
        self.io.map_pose.return_value = (1.05, 1.1315, 0.)
        self.assertIsNone(self.s.tick(self.io, 11.2))
        rows = ['.'*40+'?'*4]*21
        rows[15] = '.'*10+'#'+rows[15][11:]
        view = detect(sample(rows), self.io.map_pose.return_value, automatic=True)
        self.io.explorer.latest = (12., view)
        state, reason = self.s.tick(self.io, 12.)
        self.assertEqual(state, 'next')
        self.assertIn('Off course', reason)
        self.assertIn('limit 7 cm', reason)
        self.assertIn('Replanning 1/3', reason)
        self.assertEqual((self.s.legs, self.s.visited), (0, []))
        self.s.begin(13.)
        self.assertIn('Replan 1/3', self.s.status()['detail'])
        self.assertIsNone(self.s.tick(self.io, 13.1))
        self.assertEqual(self.io.plan_to.call_count, 1)
        self.assertFalse(self.s.leg)

    def test_replans_are_bounded_even_when_fresh_maps_offer_no_path(self):
        self.start_leg()
        self.io.map_pose.return_value = (1.05, 1.26, 0.)
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        for attempt in range(1, 4):
            now = 12.+attempt
            self.s.begin(now)
            self.assertEqual(self.s.replans, attempt)
            self.io.explorer.latest = (now, replace(self.view, pose=self.io.map_pose.return_value))
            self.assertIsNone(self.s.tick(self.io, now))
            self.io.result = 'No path'
            state, reason = self.s.tick(self.io, now+.1)
            self.assertEqual(state, 'next' if attempt < 3 else 'paused')
        self.assertIn('Replan limit', reason)
        self.assertEqual(self.io.follow.call_count, 1)
        self.assertEqual((self.s.legs, self.s.visited), (0, []))
        self.s.begin(18., resume=True)
        self.assertEqual(self.s.replans, 0)
        self.assertEqual(self.s.home, self.pose[:2])

    def test_replanning_does_not_reset_coverage_or_count_a_failed_leg(self):
        self.s.legs, self.s.stalled, self.s.area = 2, 2, self.view.area
        self.start_leg()
        self.io.map_pose.return_value = (1.05, 1.26, 0.)
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        self.s.begin(13.)
        self.assertEqual((self.s.legs, self.s.stalled, self.s.area), (2, 2, self.view.area))
        self.io.map_pose.return_value = self.pose
        self.io.explorer.latest = (14., self.view)
        self.s.tick(self.io, 14.)
        self.io.result = 'success'
        self.s.tick(self.io, 14.1)
        self.io.map_pose.return_value = (*self.s.leg[-1], 0.)
        self.assertEqual(self.s.tick(self.io, 15.)[0], 'next')
        self.assertEqual((self.s.legs, self.s.replans), (2, 1))
        self.s.begin(16.)
        self.io.explorer.latest = (17., replace(self.view, pose=self.io.map_pose.return_value))
        self.assertIn('coverage', self.s.tick(self.io, 17.)[1])
        self.assertEqual((self.s.legs, self.s.replans), (3, 0))

    def test_changed_route_reports_blockage_even_when_on_course(self):
        self.start_leg()
        rows = ['.'*40+'?'*4]*21
        rows[10] = '.'*22+'#'+rows[10][23:]
        self.io.explorer.latest = (12., detect(sample(rows), self.pose, automatic=True))
        self.assertEqual(self.s.tick(self.io, 12.), ('paused', 'Exploration path no longer clear'))

    def test_stalled_off_path_stale_and_failed_legs_stop(self):
        self.start_leg()
        self.assertIn('progress', self.s.tick(self.io, 11.2+SETTINGS.progress_timeout_s)[1])
        self.assertIn('stale', self.s.tick(self.io, 11.+SETTINGS.map_timeout_s)[1])
        self.io.map_pose.return_value = (1.05, 1.25, 0.)
        self.assertIsNone(self.s.tick(self.io, 12.))
        self.io.map_pose.return_value = (1.05, 1.26, 0.)
        with patch('ugv_bringup.exploration.SETTINGS', replace(SETTINGS, max_replans=0)):
            self.assertEqual(self.s.tick(self.io, 12.), ('paused', 'Off course by 21.0 cm (limit 20 cm)'))
        self.assertIn('progress', self.s.tick(self.io, 11.2+SETTINGS.progress_timeout_s)[1])
        self.io.result = 'Nav2 aborted'
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'paused')
        self.assertEqual(self.s.replans, 0)
        self.assertEqual(self.io.follow.call_count, 1)

    def test_driven_heading_limit_includes_90_degrees_across_yaw_wrap(self):
        self.io.map_pose.return_value = (*self.pose[:2], pi/2)
        self.start_leg()
        for yaw in (0., -pi):
            self.io.map_pose.return_value = (*self.pose[:2], yaw)
            self.assertIsNone(self.s.tick(self.io, 12.))
        for yaw in (-.0001, -pi+.0001):
            self.io.map_pose.return_value = (*self.pose[:2], yaw)
            self.assertEqual(self.s.tick(self.io, 12.), ('paused', 'Exploration turn limit reached'))

    def test_standstill_requires_new_map_and_little_gain_pauses(self):
        self.start_leg()
        self.io.map_pose.return_value = (*self.s.leg[-1], 0.)
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        endpoint = self.s.leg[-1]
        self.assertFalse(self.s.near_previous(endpoint))
        self.s.begin(13.)
        self.assertIsNone(self.s.tick(self.io, 13.))
        self.s.stalled = SETTINGS.no_gain_limit-1
        self.io.explorer.latest = (14., replace(self.view, pose=self.io.map_pose.return_value))
        self.assertIn('coverage', self.s.tick(self.io, 14.)[1])
        self.assertTrue(self.s.near_previous(endpoint))
        self.assertEqual(self.io.plan_to.call_count, 1)

    def test_reverse_arrival_uses_settled_slam_pose_and_same_30_cm_limit(self):
        for at_success, settled in ((.33, .29), (.24, .31)):
            with self.subTest(settled=settled):
                self.setUp()
                rear = self.plan_rear_first()
                self.io.result = 'No path'
                self.assertIsNone(self.s.tick(self.io, 11.2))
                self.io.result = 'success'
                x, y = rear[-1]
                self.io.map_pose.return_value = (x+at_success, y, 0.)
                self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
                self.s.begin(13.)
                self.assertFalse(self.s.permits_motion(-.1))
                self.assertIn('Checking arrival', self.s.status()['detail'])
                pose = (x+settled, y, 0.)
                view = detect(sample(['.'*80+'?'*8]*42, .05), pose, automatic=True)
                self.io.explorer.latest = (14., replace(view, edges=()))
                self.io.map_pose.return_value = None
                self.assertIsNone(self.s.tick(self.io, 14.))
                self.io.map_pose.assert_called_with(since=13.)
                self.assertEqual(self.s.legs, 0)
                self.io.map_pose.return_value = pose
                self.io.pose = (x+at_success, y, 0.)  # EKF disagrees in both cases.
                state, reason = self.s.tick(self.io, 14.1)
                if settled < .30:
                    self.assertEqual((state, self.s.visited), ('completed', [rear[-1]]))
                else:
                    self.assertEqual((state, self.s.visited), ('paused', []))
                    self.assertIn('ended short', reason)
                self.assertEqual(self.io.follow.call_count, 1)
                self.assertEqual(self.io.plan_to.call_count, 2)

    def test_settled_pose_still_needs_clear_route_and_tracking(self):
        for issue in ('blockage', 'tracking', 'heading'):
            with self.subTest(issue=issue):
                self.setUp()
                self.start_leg()
                x, y = self.s.leg[-1]
                self.io.map_pose.return_value = (x, y, 0.)
                self.io.result = 'success'
                self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
                self.s.begin(13.)
                pose = (x, y+.21 if issue == 'tracking' else y, pi if issue == 'heading' else 0.)
                view = self.interrupted_view(17) if issue == 'blockage' else self.view
                self.io.map_pose.return_value = pose
                self.io.explorer.latest = (14., replace(view, pose=pose))
                state, reason = self.s.tick(self.io, 14.)
                if issue == 'tracking':
                    self.assertEqual(state, 'next')
                    self.assertIn('Off course', reason)
                    self.assertFalse(self.s.arrival)
                else:
                    self.assertEqual(state, 'paused')
                    self.assertIn('turn limit' if issue == 'heading' else 'no longer clear', reason)
                self.assertEqual((self.s.legs, self.s.visited), (0, []))
                self.assertEqual(self.io.plan_to.call_count, 1)

    def test_run_limit_and_completion(self):
        self.start_leg()
        self.s.legs = SETTINGS.max_legs-1
        self.io.map_pose.return_value = (*self.s.leg[-1], 0.)
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        self.s.begin(13.)
        self.io.explorer.latest = (14., replace(self.view, pose=self.io.map_pose.return_value))
        self.assertEqual(self.s.tick(self.io, 14.)[0], 'completed')
        self.assertEqual(self.s.legs, SETTINGS.max_legs)
        self.assertEqual(self.io.plan_to.call_count, 1)

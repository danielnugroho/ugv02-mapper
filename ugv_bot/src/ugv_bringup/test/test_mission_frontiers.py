"""Onboard frontier analysis on synthetic ROS grids."""
from dataclasses import replace
from math import cos, pi, radians, sin
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from ugv_bringup.exploration import Survey
from ugv_bringup.frontiers import MAX_REPOSITION, SETTINGS, Preview, detect


def sample(rows, resolution=.1, origin=(0., 0., 0.)):
    raw = bytes({'.': 0, '#': 100, '?': 255, '~': 50}[c] for row in rows for c in row)
    return len(rows[0]), len(rows), resolution, *origin, raw


HALL = ['?'*4 + '.'*33 + '?'*4]*17
POSE = (2.05, .85, 0.)


def departure_grid():
    return sample(['.'*16 + '#' + '.'*47 + '?'*16]*80, .05)


def corner_grid(mark='#', yaw=0.):
    # A single obstacle corner at (1, 1) in the grid's local coordinates.
    rows = ['.'*44]*42 + ['?'*44]*2
    rows[19] = '.'*20 + mark + '.'*23
    return sample(rows, .05, (-.4, -.7, yaw))


class DetectionTests(unittest.TestCase):
    def test_protected_start_never_becomes_a_preferred_stop(self):
        for gap, usable in ((.22, False), (.2299, False), (.23, True), (.2625, True)):
            pose = (.85+gap, 2., 0.)
            view = detect(departure_grid(), pose, SETTINGS.for_radius(.18), True)
            self.assertEqual(view.minimum_clear(pose, pose), usable)
            self.assertEqual(bool(view.goals), usable)
            self.assertIsNone(view.linked_cell(pose))
            self.assertTrue(all(view.clear(goal) for goal in view.goals))
            self.assertFalse(detect(departure_grid(), pose).goals)
            if not usable:
                self.assertFalse(view.moves)
            self.assertEqual(view.line_clear(pose, (1.3, 2.), start_allowance=.20), usable)
        self.assertFalse(view.minimum_clear(pose, (1.07, 2.)))
        self.assertFalse(view.line_clear(pose, (1.10, 2.), start_allowance=.07))
        self.assertFalse(view.straight_exit(pose, .01))
        self.assertTrue(view.straight_exit(pose, .10))

    def test_minimum_checks_unknown_interiors_and_large_bodies(self):
        for mark in ('#', '?', '~'):
            grid = corner_grid(mark)
            view = detect(grid, (.2, .7, 0.), automatic=True)
            for gap, ok in ((.2299, False), (.2301, True)):
                x, y = .6-gap*cos(pi/4), .3+gap*sin(pi/4)
                self.assertEqual(view.minimum_clear((x-.1, y-.1), (x+.1, y+.1)), ok)
        limits = SETTINGS.for_radius(.26)
        self.assertAlmostEqual(limits.minimum_clearance, .31)
        self.assertAlmostEqual(limits.travel_clearance, .38)
        p = (1.14, 2., 0.)
        view = detect(departure_grid(), p, limits, True)
        self.assertFalse(view.minimum_clear(p, p) or view.goals or view.moves)

    def test_clear_known_floor_in_front_of_both_boundaries_and_heading_preference(self):
        m = sample(HALL)
        p = detect(m, POSE)
        self.assertEqual(len(p.edges), 34)
        self.assertEqual(len(p.goals), 2)
        self.assertAlmostEqual(p.goals[0][0], 3.35)
        self.assertAlmostEqual(p.goals[0][1], .85)
        self.assertAlmostEqual(p.goals[1][0], .75)
        self.assertEqual(detect(m, (2.05, .85, pi)).goals, p.goals[::-1])
        self.assertFalse(detect(m, POSE, replace(SETTINGS, frontier_min_distance=2.)).goals)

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

    def test_straight_exits_restore_full_clearance_on_either_heading(self):
        # Without a new frontier, recovery must still restore full clearance.
        rows = ['.'*43]*41
        rows[25] = '.'*20+'#'+'.'*22
        for yaw in (0., pi):
            pose = (1.025, 1., yaw)
            view = detect(sample(rows, .05), pose, automatic=True)
            self.assertEqual(view.message, 'Low clearance')
            self.assertFalse(view.goals)
            self.assertTrue(view.moves[0] > 0 > view.moves[1])
            for distance in view.moves:
                self.assertLessEqual(abs(distance), MAX_REPOSITION)
                end = view.straight_exit(pose, distance)
                self.assertTrue(view.linked_cell(end))
                self.assertFalse(detect(sample(rows, .05), (*end, yaw), automatic=True).message)
            self.assertFalse(detect(sample(rows, .05), pose).moves)
        # Only moving away from the corner will work from this offset.
        for yaw, sign in ((0., -1), (pi, 1)):
            view = detect(sample(rows, .05), (.925, 1., yaw), automatic=True)
            self.assertEqual(len(view.moves), 1)
            self.assertGreater(sign * view.moves[0], 0.)

    def test_no_move_through_tight_floor_unknown_cells_or_an_unmapped_start(self):
        pose = (1.025, 1., 0.)
        for mark in ('?', '#', '~'):
            rows = ['.'*42+'?']*41
            rows[25] = '.'*20+mark+'.'*21+'?'
            if mark == '?':
                view = detect(sample(rows, .05), pose, automatic=True)
                self.assertEqual(view.message, 'Unmapped nearby')
                self.assertFalse(view.moves)
            rows[25] = '.'*20+'#'+'.'*21+'?'
            rows[20] = '.'*16+mark+'.'*7+mark+'.'*17+'?'
            view = detect(sample(rows, .05), pose, automatic=True)
            self.assertEqual(view.message, 'Low clearance')
            self.assertFalse(view.moves)
            rows[20] = '.'*42+'?'
            self.assertFalse(detect(sample(rows, .05), pose, SETTINGS.for_radius(.22), True).moves)
            self.assertFalse(detect(sample(rows, .05), (1.025,1.025,0.), automatic=True).moves)
        rows[25] = '#'*42+'?'
        self.assertFalse(detect(sample(rows, .05), pose, automatic=True).moves)

    def test_bad_limits_are_rejected(self):
        for change in (dict(travel_clearance=.2),
                       dict(path_deviation=.5), dict(body_margin=0.),
                       dict(min_gain_m2=0.), dict(map_timeout_s=float('nan'))):
            with self.assertRaises(ValueError):
                replace(SETTINGS, **change)

    def test_ninety_cm_corridor_is_usable_at_any_heading(self):
        for angle in (0, 15, 30, 45, 60, 75, 90):
            with self.subTest(angle=angle):
                yaw = radians(angle)
                c, s = cos(yaw), sin(yaw)
                data = bytes(100 if abs((c*j-s*i)*.05) >= .45 else
                             255 if (c*i+s*j)*.05 > 1.75 else 0
                             for j in range(-60,61) for i in range(-60,61))
                pose = (0., 0., yaw)
                view = detect((121,121,.05,-3.025,-3.025,0.,data), pose, automatic=True)
                self.assertEqual(len(view.goals), 1)
                self.assertTrue(view.segment_clear(pose, view.goals[0]))
                self.assertFalse(view.clear((-.2*s, .2*c)))

    def test_even_a_short_corner_crossing_needs_clear_floor(self):
        view = detect(sample(['.'*41]*41, .05), (.5,.5,0.), automatic=True)
        cells = bytearray(view.reachable)
        cells[(20+1)*43+20+1] = 0
        view = replace(view, reachable=cells)
        a, b = (.95, 1.051), (1.05, .951)
        self.assertTrue(view.clear(a) and view.clear(b))
        self.assertFalse(view.segment_clear(a, b))
        self.assertFalse(view.segment_clear(b, a))

    def test_line_to_cell_distance_on_rotated_grids(self):
        # The closest cell corners are 29.15 cm apart, but the actual
        # centre line stays 34.28 cm from the obstacle.
        for yaw in (0., .5, pi/2):
            x, y = 1.0184, 1.39625
            pose = (x*cos(yaw)-y*sin(yaw)-.4, x*sin(yaw)+y*cos(yaw)-.7, yaw+.481)
            target = pose[0]-.3*cos(pose[2]), pose[1]-.3*sin(pose[2])
            grid = corner_grid(yaw=yaw)
            view = detect(grid, pose, automatic=True)
            self.assertFalse(view.segment_clear(pose, target))
            self.assertTrue(view.line_clear(pose, target))
            self.assertTrue(view.line_clear(target, pose))
            wider = detect(grid, pose, SETTINGS.for_radius(.23), automatic=True)
            self.assertFalse(wider.line_clear(pose, target))

    def test_exact_start_uses_a_short_checked_connection(self):
        for yaw in (0., .7, pi/2):
            def point(x, y):
                return (x*cos(yaw)-y*sin(yaw), x*sin(yaw)+y*cos(yaw))

            # Centre is 30.66 cm from this corner. The cell gap is 25.50 cm.
            grid = sample(['.'*40+'?']*32, .05, (*point(-.999, -.81), yaw))
            for mark in (100, 50, 255):
                pixels = bytearray(grid[-1])
                pixels[22*41+17] = mark
                m = (*grid[:-1], bytes(pixels))
                home = (0., 0., yaw)
                view = detect(m, home, automatic=True)
                self.assertFalse(view.clear(home))
                self.assertTrue(view.linked_cell(home))
                self.assertFalse(view.linked_cell(home, .01))
                self.assertTrue(view.goals and detect(m, home).goals)
                self.assertTrue(detect(m, (*point(.4, 0.), yaw), automatic=True).linked_cell(home))
                close = (*point(0., .01), yaw)
                updated = detect(m, close, automatic=True)
                self.assertFalse(updated.linked_cell(close))
                self.assertEqual(bool(updated.goals), mark != 255)
                larger = detect(m, home, SETTINGS.for_radius(.21), automatic=True)
                self.assertFalse(larger.linked_cell(home))
                self.assertTrue(all(larger.clear(p) for p in larger.goals))

    def test_line_checks_interior_endpoints_and_map_edges(self):
        for mark in ('#', '?', '~'):
            view = detect(corner_grid(mark), (.2, .7, 0.), automatic=True)
            for gap, allowed in ((.2999, False), (.3001, True)):
                # The obstacle is closest halfway down the diagonal.
                x, y = .6-gap*cos(pi/4), .3+gap*sin(pi/4)
                a, b = (x-.1, y-.1), (x+.1, y+.1)
                self.assertTrue(view.line_clear(a, a) and view.line_clear(b, b))
                self.assertEqual(view.line_clear(a, b), allowed)
                self.assertEqual(view.line_clear(b, a), allowed)
            self.assertFalse(view.line_clear((.6, .8), (.6, .5999)))
            self.assertFalse(view.line_clear((.6, .5999), (.6, .5999)))
            self.assertFalse(view.line_clear((.2, .7), (-.1001, .7)))
            self.assertFalse(view.line_clear((.2, .7), (-.5, .7)))

    def test_radial_clearance_uses_cell_edges_and_closed_map_borders(self):
        for dx, dy, allowed in ((6, 6, True), (5, 5, False), (6, 4, False), (6, 5, True)):
            for mark in ('#', '?', '~'):
                rows = ['.'*41]*41
                rows[20+dy] = '.'*(20+dx)+mark+'.'*(20-dx)
                view = detect(sample(rows, .05), (.5,.5,0.), automatic=True)
                self.assertEqual(view.clear((1.025,1.025)), allowed)
                self.assertTrue(view.clear((.325,.325)))
                self.assertFalse(view.clear((.275,.325)))

    def test_automatic_ranking_extends_beyond_three_preview_markers(self):
        # Five openings onto unknown space in one long, clear room.
        room = sample(['.'*25 + ('?' if j%16 < 10 else '#') for j in range(80)])
        pose = (.75, .85, 0.)
        preview = detect(room, pose)
        survey = detect(room, pose, automatic=True)
        self.assertEqual(len(survey.goals), 5)
        self.assertEqual(preview.goals, survey.goals[:3])
        self.assertTrue(all(survey.clear(goal) for goal in survey.goals))


class SurveyTests(unittest.TestCase):
    def setUp(self):
        self.survey = Survey()
        self.io = SimpleNamespace(explorer=SimpleNamespace(latest=None, current=True, stamp=10),
                                  map_pose=Mock(return_value=POSE), nav_busy=False,
                                  still=Mock(return_value=True), record_clearance=Mock(),
                                  gate=SimpleNamespace(straight_room=Mock(return_value=(.35, .35))))
        self.survey.begin(1.)
        self.a, self.b = (1., 2.), (3., 4.)

    def choose(self, *goals, area=10., edges=True):
        self.survey.begin(2.)
        view = Preview(edges=((1., 1.),) if edges else (), goals=goals, area=area)
        self.io.explorer.latest = 2.1, view
        self.assertIsNone(self.survey.select(self.io, 2.2))
        return self.survey.target

    def test_tight_goal_requires_checked_route_and_settled_pose(self):
        pose = (1.1125, 2., 0.)
        view = detect(departure_grid(), pose, automatic=True)
        self.io.explorer.latest = (2., view)
        self.io.map_pose.return_value = pose
        self.assertIsNone(self.survey.select(self.io, 2.1))
        self.assertTrue(self.survey.checked_route)
        self.assertEqual(self.survey.target, view.goals[0])
        self.assertFalse(self.survey.move)
        self.survey.trail.record(2.1, pose, pose, view, True)
        self.assertFalse(self.survey.trail.samples[-1].clear)
        self.assertEqual(self.survey.finish('Insufficient route clearance')[0], 'next')
        self.survey.begin(2.2)
        self.io.explorer.latest = (2.3, view)
        self.assertIsNone(self.survey.select(self.io, 2.4))
        self.assertTrue(self.survey.move)
        self.assertTrue(view.linked_cell(self.survey.target))

    def test_live_pose_below_minimum_overrides_clear_worker(self):
        view = detect(departure_grid(), (1.3, 2., 0.), automatic=True)
        self.assertTrue(view.goals)
        self.io.map_pose.return_value = (1.07, 2., 0.)
        self.io.explorer.latest = (2., view)
        self.assertIsNone(self.survey.select(self.io, 2.1))
        self.assertFalse(self.survey.target or self.survey.move)
        self.assertEqual(self.survey.recheck_stamp, 10)

    def test_stale_pending_invalid_and_missing_maps_are_not_completion(self):
        for latest in (None, (.5, Preview()), (99., Preview())):
            self.io.explorer.latest = latest
            self.assertIsNone(self.survey.select(self.io, 2.))
            self.assertIn('fresh', self.survey.select(self.io, 2.+SETTINGS.map_timeout_s))
            self.assertIsNone(self.survey.target)
        self.io.explorer.latest = 2., Preview(message='Check pose')
        self.assertEqual(self.survey.select(self.io, 2.1), 'Check pose')
        self.assertIsNone(self.survey.coverage)
        self.assertIsNone(self.survey.target)

    def shifted_corner(self):
        rows = ['.'*43]*41
        rows[25] = '.'*20+'#'+'.'*22
        view = detect(sample(rows, .05), (.925, 1., 0.), SETTINGS.for_radius(.18), True)
        self.assertEqual(view.moves, (-.10,))
        self.io.map_pose.return_value = (.945, 1., 0.)
        self.io.explorer.latest = 2., view
        return view

    def test_search_past_worker_estimate_from_live_pose(self):
        self.shifted_corner()
        self.assertIsNone(self.survey.select(self.io, 2.1))
        self.assertAlmostEqual(self.survey.move, -.15)
        self.assertAlmostEqual(self.survey.target[0], .795)
        checks = self.io.record_clearance.call_args.kwargs['checks']
        self.assertEqual(checks[3], (-.1, 'destination'))
        self.assertEqual(checks[-1][1], 'selected')
        self.assertEqual(self.survey.tried, {False})

    def test_empty_worker_estimates_do_not_hide_a_valid_move(self):
        self.io.explorer.latest = 2., replace(self.shifted_corner(), moves=())
        self.assertIsNone(self.survey.select(self.io, 2.1))
        self.assertAlmostEqual(self.survey.move, -.15)

    def test_distance_equal_to_available_room_fails_and_budget_fails_closed(self):
        view = self.shifted_corner()
        self.io.gate.straight_room.return_value = (.35, 3*.05)
        self.assertIsNone(self.survey.select(self.io, 2.1))
        self.assertIsNone(self.survey.target)
        self.assertEqual(self.io.record_clearance.call_args.kwargs['checks'][5][1], 'range')
        self.io.explorer.stamp += 1
        self.io.explorer.latest = 2.2, view
        self.io.gate.straight_room.return_value = (.35, .35)
        with patch('ugv_bringup.exploration.time.monotonic', side_effect=[0., 1.]):
            self.assertIn('timed out', self.survey.select(self.io, 2.3))
        self.assertFalse(self.survey.tried)
        self.assertIsNone(self.survey.target)

    def test_already_clear_live_pose_waits_for_normal_selection(self):
        self.shifted_corner()
        self.io.map_pose.return_value = (.75, 1., 0.)
        self.assertIsNone(self.survey.select(self.io, 2.1))
        self.assertEqual(self.io.record_clearance.call_args.kwargs['result'], 'start_now_clear')
        self.assertIsNone(self.survey.target)
        self.io.explorer.stamp += 1
        self.io.explorer.latest = 2.2, Preview(goals=(self.a,))
        self.assertIsNone(self.survey.select(self.io, 2.3))
        self.assertEqual(self.survey.target, self.a)
        self.assertFalse(self.survey.move or self.survey.tried or self.survey.recheck_used)

    def test_wait_for_matching_input_pose_and_standstill(self):
        self.io.explorer.latest = 2., Preview()
        self.io.explorer.current = False
        self.survey.select(self.io, 2.1)
        self.assertIsNone(self.survey.target)
        self.io.explorer.current = True
        self.io.map_pose.return_value = None
        self.survey.select(self.io, 2.1)
        self.assertIsNone(self.survey.target)
        self.io.map_pose.return_value = POSE
        self.io.still.return_value = False
        self.survey.select(self.io, 2.1)
        self.assertIsNone(self.survey.target)
        self.io.still.return_value = True
        self.io.nav_busy = True
        self.survey.select(self.io, 2.1)
        self.assertIsNone(self.survey.target)

    def test_retry_failed_viewpoint_only_after_useful_arrival(self):
        self.assertEqual(self.choose(self.a, self.b), self.a)
        self.survey.finish('Nav2 aborted')
        self.assertEqual(self.choose((1.05, 2.), self.b, area=15.), self.b)
        self.survey.finish('success')
        self.assertEqual(self.choose(self.a, self.b, area=16.), self.a)
        self.survey.finish('success')
        self.assertEqual(self.choose(self.b, self.a, area=17.), (0., 0.))
        self.assertEqual(self.survey.coverage, 'incomplete')

    def test_static_map_does_not_cycle_through_failed_or_reached_goals(self):
        self.assertEqual(self.choose(self.a, self.b), self.a)
        self.survey.finish('Nav2 aborted')
        self.assertEqual(self.choose(self.a, self.b), self.b)
        self.survey.finish('success')
        self.assertEqual(self.choose(self.b, self.a), (0., 0.))
        self.assertEqual(self.survey.status()['legs'], 1)
        self.assertEqual(self.survey.coverage, 'incomplete')

    def test_no_arbitrary_arrival_limit(self):
        for i in range(25):
            goal = (i+1., 1.)
            self.assertEqual(self.choose(goal), goal)
            self.survey.finish('success')
        self.assertEqual(self.choose(edges=False), (0., 0.))
        self.assertEqual(self.survey.coverage, 'complete')
        self.assertEqual(self.survey.finish('success')[0], 'completed')
        self.assertEqual(self.survey.status()['legs'], 25)

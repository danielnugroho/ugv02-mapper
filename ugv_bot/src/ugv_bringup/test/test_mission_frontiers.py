"""Onboard frontier analysis on synthetic ROS grids."""
from dataclasses import replace
from math import cos, dist, pi, radians, sin
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from ugv_bringup.exploration import Survey, along_heading, checked_leg, clear_prefix, turn_waypoint
from ugv_bringup.frontiers import SETTINGS, Preview, detect


def sample(rows, resolution=.1, origin=(0., 0., 0.)):
    raw = bytes({'.': 0, '#': 100, '?': 255, '~': 50}[c] for row in rows for c in row)
    return len(rows[0]), len(rows), resolution, *origin, raw


HALL = ['?'*4 + '.'*33 + '?'*4]*17
POSE = (2.05, .85, 0.)


def corner_grid(mark='#', yaw=0.):
    # A single obstacle corner at (1, 1) in the grid's local coordinates.
    rows = ['.'*44]*42 + ['?'*44]*2
    rows[19] = '.'*20 + mark + '.'*23
    return sample(rows, .05, (-.4, -.7, yaw))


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
        for change in (dict(travel_clearance=.2),
                       dict(max_backups=0), dict(max_backups=6), dict(max_backups=True), dict(max_backups=2.5),
                       dict(recovery_progress=0), dict(recovery_turn_deg=181),
                       dict(turnaround_deg=90), dict(turnaround_deg=190),
                       dict(max_replans=-1), dict(max_replans=4), dict(max_replans=True), dict(max_replans=1.5),
                       dict(path_deviation=.5), dict(body_margin=0.), dict(reverse_speed=-.1),
                       dict(backup_distance=0.), dict(backup_distance=.51),
                       dict(braking_margin=0.), dict(braking_margin=-.01), dict(braking_margin=.30),
                       dict(braking_margin=float('nan')), dict(backup_distance=.06),
                       dict(max_leg=.2), dict(max_legs=2.5), dict(leg_timeout_s=float('nan'))):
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

    def test_backup_uses_line_to_cell_distance_on_rotated_grids(self):
        # The closest cell corners are 29.15 cm apart, but the actual
        # centre line stays 34.28 cm from the obstacle.
        for yaw in (0., .5, pi/2):
            x, y = 1.0184, 1.39625
            pose = (x*cos(yaw)-y*sin(yaw)-.4, x*sin(yaw)+y*cos(yaw)-.7, yaw+.481)
            target = along_heading(pose, -.3)
            grid = corner_grid(yaw=yaw)
            view = detect(grid, pose, automatic=True)
            self.assertFalse(view.segment_clear(pose, target))
            self.assertTrue(view.line_clear(pose, target))
            self.assertTrue(view.line_clear(target, pose))
            wider = detect(grid, pose, SETTINGS.for_radius(.23), automatic=True)
            self.assertFalse(wider.line_clear(pose, target))

    def test_exact_start_and_original_exit_use_a_short_checked_connection(self):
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
                self.assertFalse(detect(m, (*point(0., .01), yaw), automatic=True).goals)
                self.assertFalse(detect(m, home, SETTINGS.for_radius(.21), automatic=True).goals)
                snapped = point(-.024, .015)
                path = (snapped, point(.026, -.035), point(.7, -.035))
                self.assertTrue(checked_leg(view, home, path, path[-1]))
                self.assertFalse(checked_leg(view, home, path[::2], path[-1]))

    def test_clear_pose_with_nav2_start_just_across_a_grid_boundary(self):
        # Run 3. The plan starts on the other side of a grid line.
        # The nearest cell corner has 29.15 cm, the snapped point 36.06 cm.
        pose = (1.024, 1.015, 0.)
        snapped = (1.-1e-9, 1.+1e-7)
        goal = (1.85, 1.15)
        for mark in ('#', '?', '~'):
            rows = ['.'*48+'?']*42
            rows[24] = '.'*13 + mark + '.'*34 + '?'
            view = detect(sample(rows, .05), pose, automatic=True)
            self.assertTrue(view.clear(pose))
            self.assertFalse(view.clear(snapped))
            self.assertTrue(view.line_clear(pose, snapped))
            for join in ((1.05, 1.032), (1.036, 1.035)):
                path = (snapped, join, goal)
                self.assertEqual(checked_leg(view, pose, path, goal), (pose[:2], join, goal))
            # Never bridge a longer gap or ignore an invalid start.
            self.assertFalse(checked_leg(view, pose, (snapped, (1.10, 1.015), goal), goal))
            self.assertFalse(checked_leg(view, pose, ((.95, 1.), pose[:2], goal), goal))

    def test_snapped_start_nearer_than_the_actual_margin_is_not_ignored(self):
        pose = (1.01, 1.025, 0.)
        goal = (1.85, 1.025)
        snapped = (.99, 1.025)
        for mark in ('#', '?', '~'):
            rows = ['.'*48+'?']*42
            rows[20] = '.'*13 + mark + '.'*34 + '?'
            view = detect(sample(rows, .05), pose, automatic=True)
            self.assertTrue(view.clear(pose))
            self.assertFalse(view.line_clear(pose, snapped))
            self.assertFalse(checked_leg(view, pose, (snapped, pose[:2], goal), goal))

    def test_backup_checks_interior_endpoints_and_map_edges(self):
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

    def test_corner_stop_only_when_both_sides_of_the_bend_are_clear(self):
        rows = ['.'*35+'#'*4]*18 + ['#'*17+'.'*18+'#'*4]*14 + ['?'*39]*3
        pose = (0., 0., 0.)
        for obstacle in (None, (19, 9), (26, 17)):
            with self.subTest(obstacle=obstacle):
                floor = rows.copy()
                if obstacle:
                    x, y = obstacle
                    floor[y] = floor[y][:x]+'#'+floor[y][x+1:]
                grid = sample(floor, .05, (-.60, -.45, 0.))
                target = (.675, .825)
                view = detect(grid, pose, automatic=True)
                path = (pose[:2], target)
                leg = checked_leg(view, pose, path, target)
                if obstacle:
                    self.assertFalse(leg)
                else:
                    self.assertEqual(leg, (pose[:2], (.675, 0.)))

    def test_radial_clearance_uses_cell_edges_and_closed_map_borders(self):
        for dx, dy, allowed in ((6, 6, True), (5, 5, False), (6, 4, False), (6, 5, True)):
            for mark in ('#', '?', '~'):
                rows = ['.'*41]*41
                rows[20+dy] = '.'*(20+dx)+mark+'.'*(20-dx)
                view = detect(sample(rows, .05), (.5,.5,0.), automatic=True)
                self.assertEqual(view.clear((1.025,1.025)), allowed)
                self.assertTrue(view.clear((.325,.325)))
                self.assertFalse(view.clear((.275,.325)))


class SurveyTests(unittest.TestCase):
    def setUp(self):
        self.pose = (1.05, 1.05, 0.)
        self.view = detect(sample(['.'*40+'?'*4]*21), self.pose, automatic=True)
        self.goal, = self.view.goals
        self.path = tuple((1.05+i*.05, 1.05) for i in range(round((self.goal[0]-1.05)/.05)+1))
        self.io = Mock(nav_busy=False, result=None, planned=self.path, moving_forward=True)
        self.io.map_pose.return_value = self.pose
        self.io.explorer = SimpleNamespace(current=True, latest=(11., self.view))
        self.s = Survey(self.pose)
        self.s.begin(10.)

    def test_trim_and_reject_short_and_misaligned_routes(self):
        leg = checked_leg(self.view, self.pose, self.path, self.goal)
        self.assertGreater(dist(self.pose[:2], leg[-1]), 1.)
        self.assertLessEqual(dist(self.pose[:2], leg[-1]), SETTINGS.max_leg)
        for path in (self.path[2:], self.path[:-2], (self.pose[:2], (.65, 1.05), self.goal),
                     (self.pose[:2], (1.35, 1.05), (1.35, 1.45), self.goal)):
            self.assertFalse(checked_leg(self.view, self.pose, path, self.goal))
        self.assertFalse(checked_leg(self.view, self.pose, self.path[:4], self.path[3]))

    def test_sideways_and_bent_paths_are_eligible(self):
        for side in (-1, 1):
            y = self.pose[1] + side*.65
            path = (self.pose[:2], (1.05, y))
            self.assertEqual(checked_leg(self.view, self.pose, path, path[-1]), path)
            around_corner = (self.pose[:2], (1.50, 1.05), (1.35, y))
            self.assertEqual(checked_leg(self.view, self.pose, around_corner, around_corner[-1]), around_corner)

    def test_large_initial_turn_after_backup_goes_to_nav2(self):
        for angle in (90.1, 152, -152, 180):
            with self.subTest(angle=angle):
                self.setUp()
                pose = (*self.pose[:2], radians(angle))
                self.io.map_pose.return_value = pose
                self.io.explorer.latest = (11., replace(self.view, pose=pose))
                self.s.backups.append(pose)
                self.start_leg()
                self.assertGreater(self.s.leg[-1][0], pose[0])
                self.assertFalse(self.s.reverse)
                self.io.back_up.assert_not_called()
                if angle == 180:
                    self.assertIn('Turning', self.s.detail)
                    self.assertGreater(abs(self.s.leg[-1][1]-pose[1]), .2)
                    self.assertTrue(self.view.segment_clear(*self.s.leg))
                else:
                    self.assertEqual(self.s.leg[-1][1], pose[1])

    def test_turn_waypoint_checks_both_sides_and_both_segments(self):
        target = (2.5, 1.05)
        pose = (*self.pose[:2], pi)
        for side in (-1, 1):
            floor = ['.'*40]*21
            row = 10+side*6
            floor[row] = '.'*13+'#'+'.'*26
            view = detect(sample(floor), pose, automatic=True)
            point = turn_waypoint(view, pose, target)
            self.assertLess((point[1]-pose[1])*side, 0.)
            self.assertTrue(view.segment_clear(pose, point) and view.segment_clear(point, target))
        self.assertIsNone(turn_waypoint(self.interrupted_view(21), pose, target))

    def interrupted_view(self, column, mark='#'):
        rows = ['.'*40+'?'*4]*21
        rows[10] = '.'*column+mark+rows[10][column+1:]
        return detect(sample(rows), self.pose, automatic=True)

    def test_distant_blockage_preserves_the_first_leg_but_invalid_plans_do_not(self):
        view = self.interrupted_view(32)
        expected = checked_leg(self.view, self.pose, self.path, self.goal)
        self.assertTrue(expected)
        self.assertNotEqual(clear_prefix(view, self.pose[:2], self.path), self.path)
        self.assertEqual(checked_leg(view, self.pose, self.path, self.goal), expected)
        for bad in (float('nan'), float('inf')):
            path = self.path[:-2]+((bad, 1.05), self.goal)
            self.assertFalse(checked_leg(view, self.pose, path, self.goal))
        self.assertFalse(checked_leg(view, self.pose, self.path[:-2], self.goal))

    def test_stop_before_first_unclear_segment(self):
        # The planner points themselves are clear, but the segment between
        # the last two crosses the blocked area. Never skip over it.
        path = (self.pose[:2], (1.70, 1.05), (2.53, 1.05))
        for mark in ('#', '?', '~'):
            view = self.interrupted_view(21, mark)
            self.assertTrue(all(view.clear(p) for p in path))
            self.assertFalse(view.segment_clear(path[1], path[2]))
            self.assertEqual(checked_leg(view, self.pose, path, path[-1]), path[:2])
            self.assertFalse(checked_leg(view, self.pose, path[::2], path[-1]))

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
        self.assertEqual(self.io.navigate.call_count, 1)
        self.assertEqual(self.s.visited, [(2.05, 1.05)])

    def start_leg(self):
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.io.plan_to.assert_called_once_with(self.goal)
        self.io.navigate.assert_not_called()
        self.io.result = 'success'
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.navigate.assert_called_once_with(*self.s.leg[-1], None)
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
        self.io.navigate.assert_not_called()

    def test_no_path_tries_an_alternative_only_while_stopped(self):
        second = (self.goal[0], 1.75)
        self.io.explorer.latest = (11., replace(self.view, goals=(self.goal, second)))
        self.s.tick(self.io, 11.)
        self.io.result = 'No path'
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.plan_to.assert_called_with(second)
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.io.navigate.assert_not_called()
        self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)

    def choose(self, *paths):
        self.io.explorer.latest = (11., replace(self.view, goals=tuple(p[-1] for p in paths)))
        self.assertIsNone(self.s.tick(self.io, 11.))
        for i, path in enumerate(paths):
            self.io.plan_to.assert_called_with(path[-1])
            self.io.navigate.assert_not_called()
            self.io.result, self.io.planned = 'success', path
            self.assertIsNone(self.s.tick(self.io, 11.1+i*.1))
        self.io.navigate.assert_called_once()

    def test_prefer_initial_steering_over_frontier_rank_or_endpoint_bearing(self):
        # The first goal lies almost straight ahead, but reaching it starts
        # with a sharp left. The second path starts straight.
        sharp = (self.pose[:2], (1.15, 1.35), (2.05, 1.10))
        easy = (self.pose[:2], (1.45, 1.05), (1.65, 1.70))
        self.assertTrue(checked_leg(self.view, self.pose, sharp, sharp[-1]))
        self.choose(sharp, easy)
        self.io.navigate.assert_called_once_with(*easy[-1], None)

    def test_shorten_near_an_old_stop(self):
        self.s.visited = [(2.55, 1.05)]
        self.start_leg()
        self.assertFalse(self.s.near_previous(self.s.leg[-1]))
        self.assertTrue(self.s.near_previous(self.path[len(self.s.leg)]))

    def test_new_viewpoint_preferred_but_familiar_is_a_fallback(self):
        familiar = (self.pose[:2], (1.80, 1.05))
        new = (self.pose[:2], (1.75, 1.70))
        self.s.visited = [familiar[-1]]
        self.choose(familiar, new)
        self.io.navigate.assert_called_once_with(*new[-1], None)
        self.s.begin(11.4)
        self.io.explorer.latest = (12., replace(self.view, goals=(familiar[-1],)))
        self.io.planned = familiar
        self.assertIsNone(self.s.tick(self.io, 12.))
        self.assertIsNone(self.s.tick(self.io, 12.1))
        self.io.navigate.assert_called_with(*familiar[-1], None)

    def test_familiar_forward_route_beats_an_almost_exact_u_turn(self):
        familiar = (self.pose[:2], (1.80, 1.05))
        behind = (self.pose[:2], (.40, 1.05))
        self.s.visited = [familiar[-1]]
        self.choose(behind, familiar)
        self.io.navigate.assert_called_once_with(*familiar[-1], None)

    def test_stored_forward_option_rechecked_on_latest_map(self):
        second = (1.05, 1.70)
        self.io.explorer.latest = (11., replace(self.view, goals=(self.goal, second)))
        self.s.tick(self.io, 11.)
        self.io.result = 'success'
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.navigate.assert_not_called()
        self.io.explorer.latest = (11.2, replace(self.interrupted_view(19), goals=(self.goal, second)))
        self.io.result = 'No path'
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.io.navigate.assert_not_called()
        self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)

    def plan_rear_first(self, result='success'):
        # A higher-ranked rear frontier must wait for the forward candidate.
        rear = tuple((1.05-i*.05, 1.05) for i in range(14))
        self.view = replace(self.view, goals=(rear[-1], self.goal))
        self.io.explorer.latest = (11., self.view)
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.io.plan_to.assert_called_once_with(rear[-1])
        self.io.result, self.io.planned = result, rear
        self.assertIsNone(self.s.tick(self.io, 11.1))
        self.io.plan_to.assert_called_with(self.goal)
        self.io.navigate.assert_not_called()
        return rear

    def test_gentler_start_wins_and_cannot_reverse_mid_leg(self):
        self.plan_rear_first()
        self.io.planned = self.path
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.assertGreater(self.s.leg[-1][0], self.pose[0])
        self.io.navigate.assert_called_once_with(*self.s.leg[-1], None)
        self.io.back_up.assert_not_called()
        self.io.result = 'Nav2 aborted'
        self.assertEqual(self.s.tick(self.io, 11.3)[0], 'paused')
        self.io.back_up.assert_not_called()

    def no_forward(self):
        self.plan_rear_first('No path')
        self.io.result = 'No path'
        self.io.still.return_value = False
        self.assertIsNone(self.s.tick(self.io, 11.2))
        self.io.back_up.assert_not_called()
        self.io.still.return_value = True

    def test_no_consecutive_backups_or_counting_reverse_as_an_arrival(self):
        self.no_forward()
        self.assertIsNone(self.s.tick(self.io, 11.3))
        self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)
        self.io.navigate.assert_not_called()
        self.assertTrue(self.s.reverse)
        self.assertEqual(self.s.leg, (self.pose[:2], (.75, 1.05)))
        self.io.result = None
        self.io.map_pose.return_value = (.90, 1.05, 0.)
        self.assertIsNone(self.s.tick(self.io, 11.5))
        self.io.map_pose.return_value = (.75, 1.05, 0.)
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        self.s.begin(13.)
        self.assertFalse(self.s.reverse)
        self.assertIsNone(self.s.tick(self.io, 13.1))
        self.assertEqual(self.io.plan_to.call_count, 2)
        self.io.explorer.latest = (14., replace(self.view, pose=self.io.map_pose.return_value, goals=(self.goal,)))
        self.assertIsNone(self.s.tick(self.io, 14.))
        self.io.result = 'No path'
        self.assertIn('after backup', self.s.tick(self.io, 14.1)[1])
        self.assertEqual((self.s.legs, self.s.visited), (0, []))
        self.io.back_up.assert_called_once()
        self.s.begin(15., resume=True)
        self.assertFalse(self.s.backups)
        self.assertEqual(self.s.home, self.pose[:2])

    def test_unsafe_rear_strip_blocks_backup_before_and_during_motion(self):
        for mark in ('#', '?', '~'):
            for started in (False, True):
                with self.subTest(mark=mark, started=started):
                    self.setUp()
                    self.no_forward()
                    if started:
                        self.assertIsNone(self.s.tick(self.io, 11.3))
                        self.io.result = None
                    # Within 30 cm of the backup's endpoint, clear of the start.
                    view = replace(self.interrupted_view(5, mark), goals=self.view.goals)
                    self.io.explorer.latest = (12., view)
                    state, reason = self.s.tick(self.io, 12.)
                    self.assertEqual(state, 'paused')
                    self.assertIn('backup', reason)
                    self.assertEqual(self.io.back_up.call_count, int(started))
                    self.io.navigate.assert_not_called()

    def test_repeat_recovery_needs_forward_motion_and_net_slam_progress(self):
        for forward, dx, turn, outcome in (
                (None, .2, 0, 'No forward approach'),
                ((.75, 1.05, 0.), .03, 3, 'No progress'),
                ((.75, 1.05, 0.), -.30, 0, 'No progress'),
                ((.75, 1.05, 0.), .12, 0, None),
                ((.75, 1.05, 0.), 0., 6, None),
                ((.75, 1.05, 0.), 0., 359, 'No progress')):
            with self.subTest(dx=dx, turn=turn, forward=forward):
                self.setUp()
                self.s.backups = [self.pose]
                self.s.forward_start = forward
                self.s.backup_requested = True
                pose = (1.05+dx, 1.05, radians(turn))
                self.io.map_pose.return_value = pose
                self.io.explorer.latest = (11., replace(self.view, pose=pose))
                result = self.s.tick(self.io, 11.)
                if outcome:
                    self.assertEqual(result[0], 'paused')
                    self.assertIn(outcome, result[1])
                    self.io.back_up.assert_not_called()
                else:
                    self.assertIsNone(result)
                    self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)
                    self.assertIsNone(self.s.forward_start)

    def test_five_progressing_cycles_each_require_a_fresh_map_and_a_forward_attempt(self):
        def fresh(pose):
            self.s.begin(10.)
            self.io.map_pose.return_value = pose
            self.io.explorer.latest = (11., replace(self.view, pose=pose))
            self.io.result = None

        def drive(pose):
            fresh(pose)
            self.assertIsNone(self.s.tick(self.io, 11.))
            self.io.planned = (pose[:2], (2., 1.05), self.goal)
            self.io.result = 'success'
            self.assertIsNone(self.s.tick(self.io, 11.1))
            self.io.result = None
            self.assertIsNone(self.s.tick(self.io, 11.2))

        pose = self.pose
        for cycle in range(1, 6):
            stop = (1.05, 1.05, radians(6*cycle))
            for attempt in (1, 2):
                drive(pose)
                self.io.map_pose.return_value = stop
                with patch('ugv_bringup.exploration.clear_ahead', return_value=False):
                    self.assertEqual(self.s.tick(self.io, 11.3)[0], 'next')
                self.assertEqual(self.s.ahead_stops, attempt)
                pose = stop
            fresh(pose)
            self.io.explorer.current = False
            self.assertIsNone(self.s.tick(self.io, 11.))
            self.assertEqual(self.io.back_up.call_count, cycle-1)
            self.io.explorer.current = True
            with patch('ugv_bringup.exploration.clear_ahead', return_value=False):
                self.assertIsNone(self.s.tick(self.io, 11.1))
            self.assertEqual(self.s.replans, 1)
            self.assertEqual(self.io.back_up.call_count, cycle)
            self.assertIn(f'{cycle}/5', self.s.detail)
            pose = (*self.s.leg[-1], pose[2])
            self.io.map_pose.return_value = pose
            self.io.result = 'success'
            self.assertEqual(self.s.tick(self.io, 11.2)[0], 'next')
        drive(pose)
        fresh((1.05, 1.05, radians(36)))
        self.s.backup_requested = True
        self.assertIn('backup limit', self.s.tick(self.io, 11.)[1])
        self.assertEqual(self.io.back_up.call_count, 5)
        self.assertEqual((self.s.legs, self.s.visited, self.s.stalled), (0, [], 0))
        self.s.begin(12., resume=True)
        self.assertFalse(self.s.backups)

    def test_repeat_cannot_revisit_a_blockage_or_use_a_newly_blocked_strip(self):
        self.s.backups = [self.pose, (1.4, 1.05, 0.)]
        self.s.forward_start = (1.1, 1.05, radians(20))
        self.s.backup_requested = True
        self.assertIn('No progress', self.s.tick(self.io, 11.)[1])
        self.s.backup_requested = True
        self.s.backups = self.s.backups[1:]
        self.io.explorer.latest = (11., self.interrupted_view(5, '?'))
        self.assertIn('No clear mapped space', self.s.tick(self.io, 11.)[1])
        self.io.back_up.assert_not_called()

    def test_progressing_backup_can_finish_with_no_ordinary_replans_left(self):
        for blocked in (True, False):
            with self.subTest(blocked=blocked):
                self.setUp()
                self.s.backups = [(1.4, 1.05, 0.), (1.2, 1.05, 0.)]
                self.s.forward_start = (.9, 1.05, 0.)
                self.s.replans = SETTINGS.max_replans
                for attempt in (1, 2):
                    self.assertEqual(self.s.replan('Mapped clearance ahead lost', ahead=True)[0], 'next')
                    self.assertEqual(self.s.ahead_stops, attempt)
                    self.s.begin(10.)
                with patch('ugv_bringup.exploration.clear_ahead', return_value=not blocked):
                    result = self.s.tick(self.io, 11.)
                if blocked:
                    self.assertIsNone(result)
                    self.io.back_up.assert_called_once()
                else:
                    self.assertEqual(result[0], 'paused')
                    self.assertIn('Replan limit', result[1])
                    self.io.back_up.assert_not_called()
                self.assertEqual(self.s.replans, SETTINGS.max_replans)
                self.io.plan_to.assert_not_called()

    def test_disabled_ahead_recovery_cannot_spend_a_backup(self):
        self.s.backups = [(1.4, 1.05, 0.)]
        for limit in (0, 1):
            with patch('ugv_bringup.exploration.SETTINGS', replace(SETTINGS, max_replans=limit)):
                self.s.replans = limit
                self.assertEqual(self.s.replan('Blocked', ahead=True)[0], 'paused')

    def test_never_back_up_on_stale_data_missing_goals_or_planner_failure(self):
        for cause in ('stale', 'gone', 'Nav2 rejected the goal', 'Invalid exploration path'):
            with self.subTest(cause=cause):
                self.setUp()
                self.no_forward()
                if cause == 'stale':
                    self.io.explorer.latest = (0., self.view)
                elif cause == 'gone':
                    self.io.explorer.latest = (12., replace(self.view, edges=(), goals=()))
                else:
                    self.io.result = cause
                now = 10.+SETTINGS.map_timeout_s if cause == 'stale' else 12.
                self.assertIn(self.s.tick(self.io, now)[0], ('paused','completed'))
                self.io.back_up.assert_not_called()

    def test_backup_uses_current_heading_and_stops_on_slam_limit_or_drift(self):
        self.s.backup_requested = True
        self.io.map_pose.return_value = (*self.pose[:2], pi/2)
        self.assertIsNone(self.s.tick(self.io, 11.3))
        self.assertEqual(self.s.leg[-1], (1.05, .75))
        self.io.result = None
        for p in ((1.13, .95, pi/2), (1.05, 1.05, pi)):
            self.io.map_pose.return_value = p
            self.assertEqual(self.s.tick(self.io, 11.5)[0], 'paused')
        self.io.map_pose.return_value = (1.05, .74, pi/2)
        self.assertEqual(self.s.tick(self.io, 11.6)[0], 'next')

    def test_backup_brakes_early_on_slam_or_nav2_and_keeps_full_checked_endpoint(self):
        self.assertAlmostEqual(SETTINGS.backup_command_distance, .23)
        for done in (True, False):
            with self.subTest(nav2_finished=done):
                self.setUp()
                self.s.backup_requested = True
                self.assertIsNone(self.s.tick(self.io, 11.))
                self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)
                self.assertEqual(self.s.leg[-1], (.75, 1.05))
                self.io.map_pose.return_value = (.821, 1.05, 0.)
                self.assertIsNone(self.s.tick(self.io, 11.1))
                if done:
                    self.io.result = 'success'
                else:
                    self.io.map_pose.return_value = (.819, 1.05, 0.)
                self.assertEqual(self.s.tick(self.io, 11.2)[0], 'next')

    def test_backup_checks_the_braking_margin_before_and_during_motion(self):
        # A wall at x=.50 leaves 32 cm at the brake point but only
        # 25 cm at the end of the reserved strip.
        floor = ['.'*80+'?']*42
        floor[21] = '.'*9+'#'+'.'*70+'?'
        blocked = detect(sample(floor, .05), self.pose, automatic=True)
        self.assertTrue(blocked.line_clear(self.pose, (.82, 1.05)))
        self.assertFalse(blocked.line_clear(self.pose, (.75, 1.05)))
        for started in (False, True):
            with self.subTest(started=started):
                self.setUp()
                self.s.backup_requested = True
                if started:
                    self.assertIsNone(self.s.tick(self.io, 11.))
                    self.io.map_pose.return_value = (.82, 1.05, 0.)
                self.io.explorer.latest = (11.1, blocked)
                self.assertEqual(self.s.tick(self.io, 11.1)[0], 'paused')
                self.assertEqual(self.io.back_up.call_count, int(started))

    def test_backup_crosses_cell_corner_but_checks_actual_pose(self):
        pose = (.6184, .69625, .481)
        view = detect(corner_grid(), pose, automatic=True)
        self.s = Survey(pose)
        self.s.begin(10.)
        self.s.backup_requested = True
        self.io.map_pose.return_value = pose
        self.io.explorer.latest = (11., view)
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)
        x, y = along_heading(pose, -.22)
        self.assertFalse(view.clear((x, y)))
        self.io.map_pose.return_value = (x, y, pose[2])
        self.assertIsNone(self.s.tick(self.io, 11.1))
        # A 5 cm lateral slip is within the alignment limit but would
        # bring the real centre within 30 cm of the occupied corner.
        self.io.map_pose.return_value = (x+.05*sin(pose[2]), y-.05*cos(pose[2]), pose[2])
        self.assertIn('no longer clear', self.s.tick(self.io, 11.2)[1])

    def test_forward_lookahead_after_backup_keeps_a_checked_link_to_home(self):
        start = (.6184, .69625, .481)
        pose = (*along_heading(start, -.3), start[2])
        self.s = Survey(start)
        self.s.begin(10.)
        self.s.backups.append(start)
        view = detect(corner_grid(), pose, automatic=True)
        self.goal, = view.goals
        self.io.explorer.latest = (11., view)
        self.io.map_pose.return_value = pose
        self.io.planned = (pose[:2], self.goal)
        self.start_leg()
        self.assertFalse(view.segment_clear(pose, along_heading(pose, .07)))
        for cm in (0, 5, 7, 9, 10):
            p = (*along_heading(pose, cm/100), pose[2])
            self.io.map_pose.return_value = p
            # Simulate fresh grids even while crossing the clipped square.
            view = detect(corner_grid(), self.s.anchor, automatic=True)
            self.io.explorer.latest = (12., view)
            self.assertIsNone(self.s.tick(self.io, 12.))
            self.assertEqual(view.clear(p), cm not in (7, 9))
            self.assertTrue(view.clear(self.s.anchor) and view.clear(self.s.home))
        self.assertEqual(self.s.anchor, p)
        self.io.back_up.assert_not_called()

    def test_misaligned_plan_is_not_a_reason_to_reverse(self):
        self.io.planned = self.path[6:]
        self.assertIsNone(self.s.tick(self.io, 11.))
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 11.1), ('paused', 'Invalid exploration path'))
        self.io.back_up.assert_not_called()

    def test_misaligned_candidate_does_not_hide_a_valid_approach(self):
        self.plan_rear_first()
        self.s.plans[0] = (self.view.goals[0], self.path[6:])
        self.io.planned = self.path
        self.assertIsNone(self.s.tick(self.io, 11.3))
        self.io.navigate.assert_called_once_with(*self.s.leg[-1], None)
        self.io.back_up.assert_not_called()

    def test_detour_range_measured_from_this_goal_start(self):
        self.start_leg()
        self.io.map_pose.return_value = (2.65, 1.05, 0.)
        state, reason = self.s.tick(self.io, 11.5)
        self.assertEqual(state, 'next')
        self.assertIn('range reached', reason)

    def test_lateral_slip_turn_and_stale_old_route_do_not_cancel_a_safe_goal(self):
        self.start_leg()
        view = self.interrupted_view(17)
        self.assertNotEqual(clear_prefix(view, self.pose[:2], self.s.leg), self.s.leg)
        self.io.explorer.latest = (12., view)
        self.io.map_pose.return_value = (1.15, 1.45, pi)
        self.assertIsNone(self.s.tick(self.io, 12.))
        self.io.navigate.assert_called_once_with(*self.s.leg[-1], None)
        self.assertEqual(self.s.replans, 0)

    def test_clearance_immediately_ahead_is_checked_during_a_detour(self):
        self.start_leg()
        self.io.explorer.latest = (12., self.interrupted_view(17))
        self.io.map_pose.return_value = (1.36, 1.05, 0.)
        state, reason = self.s.tick(self.io, 12.)
        self.assertEqual(state, 'next')
        self.assertIn('clearance ahead', reason)
        self.assertEqual(self.s.legs, 0)

    def test_forward_braking_lookahead_extends_only_the_direction_of_travel(self):
        self.start_leg()
        view = self.interrupted_view(17)
        pose = (1.30, 1.05, 0.)
        self.assertTrue(view.line_clear(pose, along_heading(pose, .07)))
        self.assertFalse(view.line_clear(pose, along_heading(pose, .14)))
        self.assertAlmostEqual(view.clearance, .30)
        self.io.map_pose.return_value = pose
        self.io.explorer.latest = (12., view)
        self.io.moving_forward = False
        self.assertIsNone(self.s.tick(self.io, 12.))
        self.io.moving_forward = True
        self.assertIn('clearance ahead', self.s.tick(self.io, 12.1)[1])

    def test_turn_towards_rear_goal_checks_floor_in_front_of_rover(self):
        # The path runs east, but the rover starts moving west into the turn.
        pose = (*self.pose[:2], pi)
        self.io.map_pose.return_value = pose
        self.io.explorer.latest = (11., replace(self.interrupted_view(6), pose=pose))
        self.start_leg()
        state, reason = self.s.tick(self.io, 11.2)
        self.assertEqual(state, 'next')
        self.assertIn('clearance ahead', reason)
        self.io.back_up.assert_not_called()

    def test_ahead_stops_must_be_consecutive_and_respect_replan_limit(self):
        self.s.replan('Mapped clearance ahead lost', ahead=True)
        self.s.replan('Exploration target no longer clear')
        self.assertEqual(self.s.ahead_stops, 0)
        self.s.replan('Mapped clearance ahead lost', ahead=True)
        self.assertEqual(self.s.replan('Mapped clearance ahead lost', ahead=True)[0], 'paused')
        self.s.begin(12., resume=True)
        self.assertEqual((self.s.replans, self.s.ahead_stops), (0, 0))

    def test_replanning_is_bounded_and_preserves_coverage(self):
        self.s.legs, self.s.stalled, self.s.area = 2, 2, self.view.area
        self.start_leg()
        for attempt in range(4):
            now = 12.+attempt*2
            self.io.explorer.latest = (now, self.interrupted_view(25))
            state, reason = self.s.tick(self.io, now)
            self.assertEqual(state, 'next' if attempt < 3 else 'paused')
            if attempt < 3:
                self.s.begin(now+1)
                self.io.explorer.latest = (now+1, self.view)
                self.s.tick(self.io, now+1)
                self.io.result = 'success'
                self.s.tick(self.io, now+1.1)
                self.io.result = None
        self.assertIn('Replan limit', reason)
        self.assertEqual((self.s.legs, self.s.stalled, self.s.area), (2, 2, self.view.area))
        self.assertEqual(self.s.replans, 3)
        self.s.begin(19., resume=True)
        self.assertEqual(self.s.replans, 0)

    def test_nav_timeout_stale_map_and_failed_goals_stop(self):
        self.start_leg()
        self.assertIn('stale', self.s.tick(self.io, 11.+SETTINGS.map_timeout_s)[1])
        self.io.explorer.latest = (18., self.view)
        self.assertIsNone(self.s.tick(self.io, 18.))  # Let the Nav2 progress checker recover.
        self.io.explorer.latest = (133., self.view)
        self.assertIn('timeout', self.s.tick(self.io, 133.)[1])
        self.io.result = 'Nav2 aborted'
        self.assertEqual(self.s.tick(self.io, 133.)[0], 'paused')
        self.assertEqual(self.s.replans, 0)
        self.assertEqual(self.io.navigate.call_count, 1)
        self.io.back_up.assert_not_called()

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

    def test_arrival_uses_settled_slam_pose_and_same_30_cm_limit(self):
        for at_success, settled in ((.33, .29), (.24, .31)):
            with self.subTest(settled=settled):
                self.setUp()
                self.start_leg()
                self.io.result = 'success'
                x, y = self.s.leg[-1]
                self.io.map_pose.return_value = (x+at_success, y, 0.)
                self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
                self.s.begin(13.)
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
                    self.assertEqual((state, self.s.visited), ('completed', [(x, y)]))
                else:
                    self.assertEqual((state, self.s.visited), ('paused', []))
                    self.assertIn('ended short', reason)
                self.assertEqual(self.io.navigate.call_count, 1)
                self.assertEqual(self.io.plan_to.call_count, 1)

    def test_connected_exit_required_even_after_arrival(self):
        self.start_leg()
        self.io.result = 'success'
        self.io.map_pose.return_value = (*self.s.leg[-1], pi)
        self.assertEqual(self.s.tick(self.io, 12.)[0], 'next')
        self.s.begin(13.)
        view = detect(sample(['.'*17+'#'+'.'*22+'?'*4]*21), self.io.map_pose.return_value, automatic=True)
        self.io.explorer.latest = (14., view)
        self.assertIn('route back', self.s.tick(self.io, 14.)[1])
        self.assertEqual(self.s.legs, 0)

    def test_reposition_and_resume_still_require_precise_clearance_at_original_start(self):
        home = (0., 0., 0.)
        pose = (.45, 0., 0.)
        grid = sample(['.'*60+'?']*32, .05, (-.999, -.81, 0.))
        pixels = bytearray(grid[-1])
        pixels[22*61+17] = 100
        self.s = Survey(home)
        self.io.map_pose.return_value = pose
        for blocked in (False, True):
            self.s.begin(10., resume=True)
            if blocked:
                pixels[21*61+17] = 100
            view = detect((*grid[:-1], bytes(pixels)), pose, automatic=True)
            self.assertTrue(view.clear(pose) and view.goals)
            self.assertFalse(view.clear(home))
            self.io.explorer.latest = (11., view)
            result = self.s.tick(self.io, 11.)
            if blocked:
                self.assertIn('route back', result[1])
            else:
                self.assertIsNone(result)
            self.assertEqual(self.s.home, home[:2])
        self.io.plan_to.assert_called_once()
        self.io.back_up.assert_not_called()

    def test_only_confirmed_arrival_resets_the_backup_allowance(self):
        self.s.backups = [self.pose]*SETTINGS.max_backups
        self.start_leg()
        self.io.result = 'success'
        self.assertEqual(self.s.tick(self.io, 11.2)[0], 'next')
        self.s.begin(12.)
        self.assertEqual(len(self.s.backups), SETTINGS.max_backups)
        pose = (*self.s.arrival, 0.)
        self.io.map_pose.return_value = pose
        self.io.explorer.latest = (13., replace(self.view, pose=pose, edges=()))
        self.assertEqual(self.s.tick(self.io, 13.)[0], 'completed')
        self.assertEqual(self.s.legs, 1)
        self.assertFalse(self.s.backups)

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

"""Managed mission tests with a deterministic monotonic clock and fake motion."""
import json
import math
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from ugv_bringup.drive_policy import Gate
from ugv_bringup.frontiers import SETTINGS, Preview, detect
from ugv_bringup.manual_input import ManualInput
from ugv_bringup.utils import constants as c
from ugv_bringup.mission_supervisor import Supervisor, validate
from ugv_bringup.mission_transport import MissionSocket, VERSION


class FakeIO:
    pose = (0.,0.,0.)
    problem = ''
    nav_busy = False
    result = remaining = None
    stationary = True
    cancelled = False
    target = (0.,0.)

    def fault(self, nav, now):
        assert type(nav) is bool and not isinstance(now, bool)
        return self.problem

    def ready(self, nav, now):
        return self.fault(nav, now) or ('' if self.stationary else 'Waiting for standstill')

    def check_navigation(self, now, *, settled=False):
        return ''

    def still(self, now):
        return self.stationary

    def drive(self, linear, angular, now):
        self.target = (linear,angular)

    def coast(self, now):
        self.brake()

    def brake(self):
        self.target = (0.,0.)

    def navigate(self, x, y, bearing):
        self.goal = (x, y, bearing)
        self.result = None
        self.nav_busy = True
        return True

    def reposition(self, distance):
        self.move = distance
        self.result = None
        self.nav_busy = True
        return True

    def cancel(self):
        self.cancelled = self.nav_busy


def plan(steps, radio='supervised', failure='pause'):
    return dict(radio=radio, failure=failure, steps=steps)


class Sequencing(unittest.TestCase):
    def setUp(self):
        self.io = FakeIO()
        self.io.record_clearance = Mock()
        self.s = Supervisor(self.io)
        self.now = 10.
        self.connected = True

    def tick(self, dt=.3, heart=True):
        self.now += dt
        if heart and self.connected:
            self.s.heartbeat(self.now)
        self.s.tick(self.now)

    def start(self, *args, **kwargs):
        self.s.stage(plan(*args, **kwargs))
        self.assertEqual(self.s.state, 'ready')
        self.s.heartbeat(self.now)
        self.s.request('start', self.now)
        self.tick()

    def test_validate_bad_uploads(self):
        for steps in ([], [['D',True]], [['G',0]], [['G',0,1,float('nan')]], [['R',0]],
                      [['P',-1]], [['W',-1]], [['S',0]], [['T',181]], [['D',1],['R',-1]],
                      [['X',1]], [['D',1],['R',.5]], [['D',1],['R',10000]]):
            with self.assertRaises(ValueError):
                validate(plan(steps))
        for policy in (dict(failure='retry'), dict(radio='autopilot')):
            with self.assertRaises(ValueError):
                validate(plan([['D',1]], **policy))

    def test_no_implicit_start(self):
        self.s.stage(plan([['D',1]]))
        with self.assertRaises(ValueError):
            self.s.request('start', self.now)
        self.io.stationary = False
        self.tick()
        with self.assertRaises(ValueError):
            self.s.request('start', self.now)
        self.assertEqual(self.io.target, (0.,0.))

    def test_exploration_only_from_idle_mapping_with_fresh_consent(self):
        self.assertFalse(self.s.status(self.now)['can_explore'])
        with self.assertRaisesRegex(ValueError, 'heartbeat'):
            self.s.request('explore', self.now)
        self.tick()
        with self.assertRaisesRegex(ValueError, 'mapping'):
            self.s.request('explore', self.now)
        self.io.explorer = Mock()
        self.io.stationary = False
        with self.assertRaisesRegex(ValueError, 'standstill'):
            self.s.request('explore', self.now)
        self.io.stationary = True
        self.start([['G',1.,0.]])
        with self.assertRaisesRegex(ValueError, 'current run'):
            self.s.request('explore', self.now)
        self.assertIsNone(self.s.survey)
        self.assertFalse(self.io.cancelled)

    def test_exploration_never_inherits_independent_or_skip_and_never_auto_resumes(self):
        self.s.stage(plan([['D',1.]], radio='independent', failure='skip'))
        self.io.explorer = SimpleNamespace(latest=None)
        self.io.map_pose = lambda **kw: self.io.pose
        self.tick()
        self.s.request('explore', self.now)
        self.assertIsNone(self.s.plan)
        self.assertEqual(self.s.status(self.now)['survey']['radio'], 'supervised')
        self.io.nav_busy = True
        self.tick(1.1, False)
        self.assertTrue(self.io.cancelled)
        self.assertEqual(self.s.state, 'stopping')
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        self.io.nav_busy = False
        self.tick()
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('Supervision', self.s.reason)
        for action in ('skip', 'retry', 'restart', 'start', 'continue', 'explore'):
            with self.assertRaises(ValueError):
                self.s.request(action, self.now)
        self.io.pose = (.2,.3,.4)
        self.s.request('resume', self.now)
        self.assertIsNone(self.s.survey.target)
        self.io.problem = 'Front blocked'
        self.tick()
        self.tick()
        self.assertEqual((self.s.state, self.s.reason), ('paused', 'Front blocked'))
        self.s.request('abort', self.now)
        self.tick()
        self.assertEqual(self.s.state, 'aborted')
        self.io.problem = ''
        self.start([['D',1.]])
        self.assertIsNone(self.s.survey)
        self.assertEqual(self.io.target, (.30,0.))

    def start_explore(self, view, radio='supervised'):
        self.io.pose = (1.05, 1.05, 0.)
        self.io.map_pose = lambda **kw: self.io.pose
        self.io.explorer = SimpleNamespace(latest=None, current=True, stamp=1)
        self.io.navigate = Mock(wraps=self.io.navigate)
        self.tick()
        self.s.request('explore', self.now, radio=radio)
        self.fresh_map(view)

    def fresh_map(self, view):
        self.io.explorer.latest = (self.now+.1, view)
        self.tick()
        self.assertEqual(self.s.state, 'running')
        self.assertTrue(self.s.nav_sent and self.io.nav_busy)

    def finish_goal(self, result):
        self.io.result, self.io.nav_busy = result, False
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        self.assertFalse(self.s.nav_sent)
        self.tick()
        self.tick()

    def tight_view(self):
        data = bytearray(44*42)
        data[26*44+20] = 100
        grid = (44, 42, .05, 0., 0., 0., data)
        view = detect(grid, (1.05, 1.05, 0.), automatic=True)
        self.assertTrue(view.moves[0] > 0 > view.moves[1])
        return view

    def start_tight(self, room=(1., 1.), radio='supervised'):
        view = self.tight_view()
        self.io.gate = Mock()
        self.io.gate.straight_room.return_value = room
        self.start_explore(view, radio)
        self.io.navigate.assert_not_called()
        return view

    def test_clearance_move_uses_live_direction_then_new_map_before_g(self):
        view = self.start_tight((.05, 1.), 'independent')
        self.assertEqual(self.io.move, view.moves[1])
        self.assertIn('Moving back', self.s.status(self.now)['survey']['detail'])
        self.connected = False
        self.s.lost(self.now)
        self.io.pose = (.95, 1.05, 0.)
        self.tick()
        self.assertFalse(self.io.cancelled)
        self.finish_goal('success')
        self.assertFalse(self.s.nav_sent)
        self.assertEqual(self.s.survey.visited, [])
        self.assertEqual(self.s.survey.failed, [])
        self.assertIsNone(self.s.survey.coverage)
        self.tick()
        self.io.navigate.assert_not_called()
        self.fresh_map(Preview(goals=((2., 1.),)))
        self.io.navigate.assert_called_once_with(2., 1., None)
        self.finish_goal('success')
        self.fresh_map(Preview())
        self.assertEqual(self.io.goal, (0., 0., None))
        self.finish_goal('success')
        self.assertEqual((self.s.state, self.s.survey.visited), ('completed', [(2., 1.)]))

    def test_avoid_repeating_clearance_moves_and_require_explicit_resume(self):
        view = self.start_tight()
        self.assertEqual(self.io.move, view.moves[0])
        self.finish_goal('Nav2 collision ahead')
        self.fresh_map(view)
        self.assertEqual(self.io.move, view.moves[1])
        self.finish_goal('success')
        self.io.explorer.latest = (self.now, view)
        self.tick()
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('Low clearance', self.s.reason)
        self.assertIsNone(self.s.survey.coverage)
        self.s.request('resume', self.now)
        self.fresh_map(view)
        self.assertEqual(self.io.move, view.moves[0])

    def test_no_unchecked_clearance_moves_after_input_changes(self):
        for reason in ('Front blocked', 'Waiting for chassis', 'Supervision lost',
                       'Operator pause', 'lost its clear path', 'lost map or pose'):
            with self.subTest(reason=reason):
                self.setUp()
                self.start_tight()
                if reason == 'Supervision lost':
                    self.s.lost(self.now)
                elif reason == 'Operator pause':
                    self.s.request('pause', self.now)
                elif reason == 'lost its clear path':
                    self.io.explorer.latest = self.now, Preview(message='Unmapped nearby')
                elif reason == 'lost map or pose':
                    self.io.explorer.latest = None
                else:
                    self.io.problem = reason
                self.tick()
                self.assertTrue(self.io.cancelled)
                self.assertEqual(self.s.state, 'stopping')
                self.io.nav_busy, self.io.problem = False, ''
                self.tick()
                self.tick()
                self.assertEqual(self.s.state, 'paused')
                self.assertIn(reason, self.s.reason)
                self.io.navigate.assert_not_called()

    def wait_for_clearance(self):
        self.start_explore(Preview(goals=((2., 1.),)))
        self.finish_goal('success')
        self.io.gate = Mock()
        self.io.gate.straight_room.return_value = (0., 0.)
        view = self.tight_view()
        self.io.explorer.latest = self.now, view
        self.tick()
        self.assertEqual(self.s.state, 'running')
        self.assertIn('rechecking', self.s.survey.detail)
        self.assertFalse(self.io.nav_busy or self.s.nav_sent or hasattr(self.io, 'move'))
        self.assertEqual(self.io.target, (0., 0.))
        self.assertEqual(self.io.record_clearance.call_args.args[0], 'waiting')
        return view

    def test_both_directions_blocked_stays_paused_with_no_goal(self):
        view = self.wait_for_clearance()
        self.io.explorer.stamp += 1
        self.io.explorer.latest = self.now+.1, view
        self.tick()
        self.tick()
        self.io.gate.straight_room.return_value = (1., 1.)
        self.io.explorer.stamp += 1
        self.io.explorer.latest = self.now+.1, view
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('No safe straight move', self.s.reason)
        self.assertFalse(hasattr(self.io, 'move'))
        self.assertIsNone(self.s.survey.coverage)
        self.assertEqual(self.io.record_clearance.call_args.args[0], 'exhausted')

    def test_retry_requires_new_grid_stamp_current_analysis_and_fresh_pose(self):
        view = self.wait_for_clearance()
        since = self.now
        self.io.gate.straight_room.return_value = (1., 1.)
        self.io.explorer.latest = self.now+.1, view
        self.tick()  # Same source stamp received a second time.
        self.io.explorer.stamp += 1
        self.io.explorer.latest = since, view
        self.tick()  # Already captured by the time we stopped.
        self.io.explorer.latest = self.now+.1, view
        self.io.explorer.current = False
        self.tick()
        self.io.explorer.current = True
        self.io.map_pose = Mock(return_value=None)
        self.tick()
        self.io.map_pose.assert_called_with(since=since)
        self.assertFalse(self.io.nav_busy or hasattr(self.io, 'move'))
        self.io.map_pose.return_value = self.io.pose
        self.tick()
        self.assertEqual(self.io.move, view.moves[0])
        self.assertEqual(self.s.survey.visited, [(2., 1.)])
        self.assertTrue(self.io.record_clearance.call_args.kwargs['reassessment'])

    def test_recheck_does_not_replenish_direction_or_wait_allowance(self):
        view = self.start_tight()
        self.finish_goal('Nav2 collision ahead')
        self.io.gate.straight_room.return_value = (1., 0.)
        self.io.explorer.latest = self.now+.1, view
        self.tick()
        self.assertEqual(self.io.record_clearance.call_args.args[0], 'waiting')
        self.io.explorer.stamp += 1
        self.io.gate.straight_room.return_value = (1., 1.)
        self.fresh_map(view)
        self.assertEqual(self.io.move, view.moves[1])
        self.finish_goal('success')
        self.io.explorer.latest = self.now+.1, view
        self.tick()
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertEqual(self.s.survey.tried, {False, True})
        self.assertEqual([c.args[0] for c in self.io.record_clearance.call_args_list],
                         ['selected', 'waiting', 'selected', 'exhausted'])

    def test_recheck_expires_even_if_a_late_map_clears_the_start(self):
        self.wait_for_clearance()
        self.io.explorer.stamp += 1
        self.io.explorer.latest = self.now+SETTINGS.map_timeout_s, Preview()
        self.tick(SETTINGS.map_timeout_s+.01)
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('Timed out', self.s.reason)
        self.assertIsNone(self.s.survey.coverage)
        self.assertFalse(self.io.nav_busy or hasattr(self.io, 'move'))

    def test_recheck_preserves_protective_stops_and_operator_control(self):
        for action in ('pause', 'abort', 'lost', 'moving', 'stall'):
            with self.subTest(action=action):
                self.setUp()
                view = self.wait_for_clearance()
                if action == 'moving':
                    self.io.stationary = False
                elif action == 'lost':
                    self.s.lost(self.now)
                elif action == 'stall':
                    self.io.problem = 'Suspected left track stall'
                else:
                    self.s.request(action, self.now)
                self.io.gate.straight_room.return_value = (1., 1.)
                self.io.explorer.stamp += 1
                self.io.explorer.latest = self.now+.1, view
                self.tick()
                self.io.stationary, self.io.problem = True, ''
                self.tick()
                self.assertEqual(self.s.state, 'aborted' if action == 'abort' else 'paused')
                self.assertFalse(self.io.nav_busy or hasattr(self.io, 'move'))
                self.io.navigate.assert_called_once()

    def test_independent_explore_continues_after_timeout_and_disconnect(self):
        view = Preview(edges=((0., 1.),), goals=((2., 3.), (4., 5.)))
        self.start_explore(view, 'independent')
        self.connected = False
        self.tick(1.1)
        self.assertFalse(self.io.cancelled)
        self.finish_goal('Nav2 aborted')
        self.s.lost(self.now)
        self.fresh_map(view)
        self.assertEqual(self.io.goal, (4., 5., None))
        self.finish_goal('success')
        self.fresh_map(Preview())
        self.assertEqual(self.io.goal, (0., 0., None))
        self.connected = True
        self.tick()
        self.s.lost(self.now)
        self.connected = False
        self.tick(2.)
        self.assertFalse(self.io.cancelled)
        self.finish_goal('success')
        self.assertEqual(self.s.state, 'completed')
        self.assertEqual(self.io.navigate.call_count, 3)
        survey = self.s.status(self.now)['survey']
        self.assertEqual((survey['radio'], survey['legs'], survey['coverage']), ('independent', 1, 'complete'))
        with self.assertRaisesRegex(ValueError, 'heartbeat'):
            self.s.request('explore', self.now, radio='independent')
        self.connected = True
        self.tick()
        self.s.request('explore', self.now)
        self.assertEqual(self.s.survey.radio, 'supervised')

    def test_independent_explore_faults_require_fresh_operator_consent(self):
        for view in (Preview(goals=((4., 5.),)), Preview(edges=((1., 0.),))):
            for fault in ('Front blocked', 'Rear blocked', 'Waiting for chassis', 'Lost pose'):
                with self.subTest(fault=fault, returning=not view.goals):
                    self.setUp()
                    self.start_explore(view, 'independent')
                    self.connected = False
                    self.s.lost(self.now)
                    self.io.problem = fault
                    self.tick()
                    self.assertTrue(self.io.cancelled)
                    self.io.problem, self.io.nav_busy = '', False
                    self.tick()
                    self.assertEqual((self.s.state, self.s.reason), ('paused', fault))
                    with self.assertRaisesRegex(ValueError, 'heartbeat'):
                        self.s.request('resume', self.now)
                    self.connected = True
                    self.tick()
                    self.assertEqual(self.s.state, 'paused')
                    self.assertEqual(self.io.navigate.call_count, 1)
                    self.s.request('resume', self.now)
                    self.assertEqual(self.s.survey.radio, 'independent')
                    self.fresh_map(Preview(goals=((3., 2.),)))
                    expected = (3., 2.) if view.goals else (0., 0.)
                    self.assertEqual(self.io.goal, (*expected, None))

    def test_independent_return_failure_offline_stays_paused_after_reconnect(self):
        self.start_explore(Preview(edges=((1., 0.),)), 'independent')
        self.connected = False
        self.s.lost(self.now)
        self.finish_goal('Nav2 aborted')
        self.connected = True
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('Return to origin failed', self.s.reason)
        self.assertEqual(self.io.navigate.call_count, 1)
        self.s.request('resume', self.now)
        self.fresh_map(Preview(goals=((4., 5.),)))
        self.assertEqual(self.io.goal, (0., 0., None))
        self.s.lost(self.now)
        self.connected = False
        self.finish_goal('success')
        self.assertEqual(self.s.state, 'completed')
        self.assertIn('Coverage incomplete', self.s.reason)

    def test_independent_takeover_while_settling_requires_resume_and_preserves_policy(self):
        self.start_explore(Preview(goals=((4., 5.),)), 'independent')
        self.io.result, self.io.nav_busy = 'success', False
        self.tick()
        self.assertEqual((self.s.state, self.s.after), ('stopping', 'next'))
        self.s.lost(self.now)
        self.tick(1.2, False)
        self.assertEqual(self.s.after, 'next')
        self.s.heartbeat(self.now)
        self.s.request('manual', self.now)
        self.s.lost(self.now)
        self.tick(.3, False)
        self.assertEqual((self.s.mode, self.s.state), ('manual', 'paused'))
        self.tick()
        self.switch('mission')
        self.assertEqual(self.s.state, 'paused')
        self.assertEqual(self.io.navigate.call_count, 1)
        self.s.request('resume', self.now)
        self.assertEqual(self.s.survey.radio, 'independent')
        self.fresh_map(Preview())
        self.s.request('abort', self.now)
        self.io.nav_busy = False
        self.tick()
        self.assertEqual(self.s.state, 'aborted')

    def test_exact_frontier_g_is_not_shortened_or_replaced_by_map_updates(self):
        grid = (44, 21, .1, 0., 0., 0., (bytes(40)+bytes([255])*4)*21)
        view = detect(grid, (1.05, 1.05, 0.), automatic=True)
        self.start_explore(view)
        goal = view.goals[0]
        self.assertGreater(goal[0]-1.05, 1.5)
        self.io.navigate.assert_called_once_with(*goal, None)
        self.io.explorer.latest = (self.now, Preview())
        self.tick(12.)
        self.assertTrue(self.s.nav_sent)
        self.assertFalse(self.io.cancelled)
        self.io.navigate.assert_called_once_with(*goal, None)
        self.finish_goal('success')
        self.assertEqual(self.s.survey.visited, [goal])
        self.assertFalse(self.s.nav_sent)
        self.fresh_map(Preview())
        self.assertEqual(self.io.goal, (0., 0., None))
        self.finish_goal('success')
        self.assertEqual(self.s.state, 'completed')
        self.assertIn('Coverage complete', self.s.reason)
        self.assertEqual(self.s.status(self.now)['survey']['legs'], 1)

    def test_stopped_position_can_veto_next_goal_and_completion(self):
        for view in (Preview(goals=((4., 5.),)), Preview()):
            with self.subTest(returning=not view.goals):
                self.setUp()
                self.start_explore(view)
                reason = 'Low clearance · Position below minimum'
                self.io.check_navigation = lambda now, settled=False: reason if settled else ''
                self.finish_goal('success')
                self.tick()
                self.assertEqual((self.s.state, self.s.reason), ('paused', reason))
                self.assertEqual(self.io.navigate.call_count, 1)
                self.assertFalse(self.s.nav_sent or self.io.nav_busy)

    def test_next_goal_requires_terminal_action_continuous_rest_and_a_later_map(self):
        self.start_explore(Preview(goals=((4., 5.),)))
        self.io.stationary = False
        self.io.result = 'success'
        self.tick()
        self.assertEqual((self.s.state, self.s.after), ('stopping', 'next'))
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        self.io.nav_busy = False
        self.tick()
        self.io.stationary = True
        self.tick()
        self.io.stationary = False
        self.tick(.1)
        self.io.stationary = True
        self.tick()
        view = Preview(goals=((6., 7.),))
        self.io.explorer.latest = (self.now, view)
        self.tick(c.SETTLE_TIME/2)
        self.assertEqual(self.s.state, 'stopping')
        self.tick(c.SETTLE_TIME)
        self.assertEqual(self.s.state, 'running')
        self.tick()
        self.assertFalse(self.s.nav_sent)
        self.assertEqual(self.io.navigate.call_count, 1)
        self.fresh_map(view)
        self.assertEqual(self.io.goal, (6., 7., None))

    def test_exhaust_all_alternatives_then_return_once_and_report_incomplete(self):
        goals = ((1., 2.), (3., 4.), (5., 6.), (7., 8.))
        view = Preview(edges=((0., 1.),), goals=goals)
        self.start_explore(view)
        for goal in goals:
            self.assertEqual(self.io.goal, (*goal, None))
            self.finish_goal('Nav2 aborted')
            self.assertEqual(self.s.state, 'running')
            self.fresh_map(view)
        self.assertEqual(self.io.goal, (0., 0., None))
        self.assertEqual(self.io.navigate.call_count, 5)
        self.assertEqual(self.s.survey.coverage, 'incomplete')
        self.finish_goal('success')
        self.tick()
        self.assertEqual(self.s.state, 'completed')
        self.assertIn('Coverage incomplete', self.s.reason)
        self.assertEqual(self.io.navigate.call_count, 5)
        self.assertEqual(self.s.status(self.now)['survey']['legs'], 0)

    def test_alternative_can_finish_mapping_without_retrying_an_obsolete_frontier(self):
        self.start_explore(Preview(edges=((0., 1.),), goals=((1., 2.), (3., 4.))))
        self.finish_goal('Nav2 rejected the goal')
        # SLAM replaced the second suggestion while the first G was active.
        self.fresh_map(Preview(edges=((0., 1.),), goals=((1., 2.), (5., 6.))))
        self.assertEqual(self.io.goal, (5., 6., None))
        self.finish_goal('success')
        self.fresh_map(Preview())
        self.assertEqual(self.io.goal, (0., 0., None))
        self.finish_goal('success')
        self.assertEqual(self.s.state, 'completed')
        self.assertEqual(self.s.survey.coverage, 'complete')
        self.assertEqual(self.io.navigate.call_count, 3)

    def test_navigation_unavailable_pauses_without_skipping_viewpoints(self):
        self.start_explore(Preview(goals=((1., 2.),)))
        self.finish_goal('success')
        self.io.navigate = Mock(return_value=False)
        self.io.explorer.latest = (self.now, Preview(goals=((3., 4.), (5., 6.))))
        self.tick()
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('Nav2 goal unavailable', self.s.reason)
        self.assertEqual(self.s.survey.failed, [])
        self.io.navigate.assert_called_once_with(3., 4., None)

    def test_failed_return_pauses_and_resume_retries_only_origin(self):
        self.start_explore(Preview(edges=((1., 0.),)))
        self.assertEqual(self.io.goal, (0., 0., None))
        self.finish_goal('Nav2 aborted')
        self.assertEqual(self.s.state, 'paused')
        self.assertIn('Return to origin failed', self.s.reason)
        self.tick()
        self.assertEqual(self.io.navigate.call_count, 1)
        self.s.request('resume', self.now)
        self.fresh_map(Preview(goals=((2., 3.),)))
        self.assertEqual(self.io.goal, (0., 0., None))
        self.finish_goal('success')
        self.assertEqual(self.s.state, 'completed')
        self.assertIn('Coverage incomplete', self.s.reason)

    def test_g_timeout_waits_for_cancellation_before_alternative(self):
        view = Preview(goals=((4., 5.), (2., 3.)))
        self.start_explore(view)
        self.tick(121.)
        self.assertTrue(self.io.cancelled)
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        self.io.nav_busy = False
        self.io.result = 'Nav2 cancelled'
        self.tick()
        self.tick()
        self.fresh_map(view)
        self.assertEqual(self.io.goal, (2., 3., None))
        self.tick()
        self.assertTrue(self.s.nav_sent)
        self.assertLess(self.s.elapsed, 1.)

    def test_protective_stops_and_interruption_prevent_alternatives_and_return(self):
        for view in (Preview(goals=((4., 5.), (2., 3.))), Preview()):
            for cause in ('Front blocked', 'Rear blocked', 'Waiting for chassis', 'Lost pose',
                          'disconnect', 'pause', 'manual', 'abort', 'Nav2 cancelled'):
                with self.subTest(cause=cause, returning=not view.goals):
                    self.setUp()
                    self.start_explore(view)
                    self.io.result = 'Nav2 aborted'
                    if cause in ('pause', 'manual', 'abort'):
                        self.s.request(cause, self.now)
                    elif cause == 'disconnect':
                        self.s.lost(self.now)
                    elif cause == 'Nav2 cancelled':
                        self.io.result = cause
                    else:
                        self.io.problem = cause
                    self.tick()
                    self.io.problem = ''
                    self.io.nav_busy = False
                    self.tick()
                    self.tick()
                    self.assertEqual(self.s.state, 'aborted' if cause == 'abort' else 'paused')
                    self.assertFalse(self.s.survey.failed)
                    self.assertEqual(self.io.navigate.call_count, 1)

    def test_stop_while_settling_after_failure_prevents_any_new_goal(self):
        for fault in ('Other velocity source', 'Supervision lost', 'Waiting for chassis'):
            with self.subTest(fault=fault):
                self.setUp()
                self.start_explore(Preview(goals=((4., 5.),)))
                self.io.result, self.io.nav_busy = 'Nav2 aborted', False
                self.tick()
                if fault == 'Supervision lost':
                    self.s.lost(self.now)
                else:
                    self.io.problem = fault
                self.tick()
                self.io.problem = ''
                self.tick()
                self.assertEqual(self.s.state, 'paused')
                self.assertEqual(self.io.navigate.call_count, 1)

    def test_resume_uses_remaining_distance(self):
        self.start([['D',1.]])
        self.assertEqual(self.io.target, (.30,0.))
        self.io.pose = (.8,0.,0.)
        self.tick(1.01, False)
        self.assertEqual(self.io.target, (0.,0.))
        self.tick()
        self.assertEqual(self.s.state,'paused')
        self.s.request('resume', self.now)
        self.io.pose = (.93,0.,0.)
        self.tick()
        self.assertEqual(self.io.target, (.10,0.))
        self.io.pose = (.99,0.,0.)
        self.tick()
        self.tick()
        self.assertEqual(self.s.state, 'completed')

    def test_independent_still_obeys_protective_stops(self):
        self.start([['T',-120]], 'independent','skip')
        self.s.lost(self.now)
        self.tick(1.5,False)
        self.assertEqual(self.io.target, (.15,.10))
        self.io.pose = (0.,0.,math.radians(45))
        self.tick(.1,False)
        self.assertEqual(self.io.target, (.05,.03))
        self.io.problem = 'Front blocked'
        self.tick(.1,False)
        self.tick()
        self.assertEqual(self.s.state,'paused')
        self.assertEqual(self.s.skipped,0)
        with self.assertRaises(ValueError):
            self.s.request('resume',self.now)

    def test_nav_failures(self):
        for policy, state in [('pause','paused'), ('abort','aborted'), ('skip','running')]:
            with self.subTest(policy=policy):
                self.setUp()
                self.start([['G',3,4,90],['D',1]], failure=policy)
                self.assertEqual(self.io.goal,(3,4,90))
                self.io.result, self.io.nav_busy = 'Nav2 rejected', False
                self.tick()
                self.tick()
                self.assertEqual(self.s.state,state)
                self.assertEqual(self.s.index, int(policy=='skip'))
                self.assertEqual(self.io.target,(0.,0.))
                if policy == 'pause':
                    self.s.request('resume', self.now)
                    self.tick()
                    self.assertTrue(self.io.nav_busy)

    def test_cancel_must_reach_terminal_result_before_skip(self):
        self.start([['G',1,0],['D',1]], failure='skip')
        self.tick(121.)
        self.assertTrue(self.io.cancelled)
        self.tick()
        self.assertEqual(self.s.state,'stopping')
        with self.assertRaises(ValueError):
            self.s.request('resume',self.now)
        self.io.nav_busy, self.io.stationary = False, False
        self.tick()
        self.assertEqual(self.s.state,'stopping')
        self.io.stationary = True
        self.tick()
        self.assertEqual(self.s.skipped,1)
        self.tick()
        self.assertEqual(self.io.target,(.30,0.))

    def test_pause_with_goal_in_flight_and_abort(self):
        self.start([['G',1,1]])
        self.s.lost(self.now)
        self.assertTrue(self.io.cancelled)
        self.s.request('abort', self.now)
        self.tick()
        self.assertEqual(self.s.state,'stopping')
        self.io.nav_busy = False
        self.tick()
        self.assertEqual(self.s.state,'aborted')
        with self.assertRaises(ValueError):
            self.s.request('resume', self.now)

    def test_wait_repeat_and_speed(self):
        self.start([['W',0],['S',.22],['D',-1.],['R',1]])
        for i in (1,2):
            self.assertEqual(self.s.state, 'waiting')
            self.assertEqual(self.s.lap,i)
            self.assertEqual(self.s.speed,.30)
            self.s.request('continue',self.now)
            for _ in range(4):
                self.tick()
            self.assertEqual(self.io.target,(-.22,0.))
            self.io.pose = (-i,0.,0.)
            for _ in range(3):
                self.tick()
        self.assertEqual(self.s.state,'completed')

    def test_speed_ceiling_and_slow_approach(self):
        self.start([['S', .05], ['D', 1.]])
        self.tick()
        self.tick()
        self.assertEqual(self.io.target, (.05, 0.))
        self.io.pose = (.91, 0., 0.)
        self.tick()
        self.assertEqual(self.io.target, (.05, 0.))

    def test_motion_timeout_and_skip(self):
        self.start([['D',3.],['P',1.]])
        self.tick(61.)
        self.tick()
        self.assertEqual(self.s.state,'paused')
        self.s.request('skip',self.now)
        self.tick()
        self.assertEqual(self.s.index,1)
        self.assertEqual(self.s.skipped,1)

    def test_no_replayed_start_or_stale_heartbeat(self):
        ch = SimpleNamespace(supervisor=self.s, manual=SimpleNamespace(owner='unit'), tickets=deque([10000000]), error='')
        msg = dict(version=VERSION,ticket=10000000,revision=self.s.revision,epoch=self.s.epoch,
                   action='stage',plan=plan([['D',1.]]))
        MissionSocket.receive(ch,msg,self.now)
        with self.assertRaises(ValueError):
            MissionSocket.receive(ch,msg,self.now)
        msg.update(revision=self.s.revision,epoch=self.s.epoch,action='start')
        MissionSocket.receive(ch,msg,self.now)
        with self.assertRaises(ValueError):
            MissionSocket.receive(ch,msg,self.now)
        self.tick(.3,False)
        msg.update(action='heartbeat')
        deadline = self.s.link_until
        MissionSocket.receive(ch,msg,self.now+1.)
        self.assertEqual(self.s.link_until, deadline)
        self.tick(.8,False)
        self.assertEqual(self.s.state,'stopping')
        self.assertEqual(self.io.target,(0.,0.))

    def test_radio_loss_during_settle_never_reissues_completed_goal(self):
        self.start([['G',1.,2.], ['W',0.]])
        self.io.nav_busy, self.io.result = False, 'success'
        self.tick()
        self.s.lost(self.now)
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.s.request('resume',self.now)
        self.tick()
        self.tick()
        self.assertEqual(self.s.state,'waiting')
        self.assertFalse(self.io.nav_busy)

    def switch(self, mode):
        self.s.request(mode,self.now)
        self.assertEqual(self.s.switching,mode)
        self.assertEqual(self.io.target,(0.,0.))
        self.tick()
        self.assertEqual(self.s.mode,mode)
        self.assertFalse(self.s.switching)

    def test_idle_and_staged_no_motion_or_automatic_run(self):
        self.tick()
        self.switch('manual')
        with self.assertRaises(ValueError):
            self.s.stage(plan([['D',1.]]))
        self.switch('mission')
        self.s.stage(plan([['D',1.]]))
        revision = self.s.revision
        self.switch('manual')
        self.switch('mission')
        self.assertEqual(self.s.state,'ready')
        self.assertEqual(self.s.revision,revision)
        self.assertEqual(self.io.target,(0.,0.))

    def test_takeover_waits_for_terminal_goal_and_standstill_despite_radio_loss(self):
        self.start([['G',1.,2.,-45]],'independent','skip')
        self.s.request('manual',self.now)
        self.assertTrue(self.io.cancelled)
        self.s.lost(self.now)
        self.tick(5.,False)
        self.assertEqual(self.s.mode,'mission')
        self.io.nav_busy = self.io.stationary = False
        self.tick(.3,False)
        for action in ('start','skip','restart','resume','mission','manual'):
            with self.assertRaises(ValueError):
                self.s.request(action,self.now)
        self.io.stationary = True
        self.tick(.3,False)
        self.assertEqual((self.s.mode,self.s.state),('manual','paused'))
        self.tick()
        with self.assertRaises(ValueError):
            self.s.request('resume',self.now)
        self.io.pose = (2.,-4.,1.)
        self.switch('mission')
        self.tick(30.)
        self.assertFalse(self.io.nav_busy)
        self.s.request('resume',self.now)
        self.tick()
        self.assertEqual(self.io.goal,(1.,2.,-45))
        self.assertTrue(self.io.nav_busy)

    def test_manual_reverse_odometry_excluded_across_two_takeovers(self):
        self.start([['D',-2.]])
        self.io.pose = (-.8,0.,0.)
        self.switch('manual')
        self.assertAlmostEqual(self.s.status(self.now)['relative'],1.2)
        self.io.pose = (3.,-1.,0.)
        self.tick(70.)
        self.switch('mission')
        self.s.request('resume',self.now)
        self.tick()
        self.assertEqual(self.io.target,(-.30,0.))
        self.io.pose = (2.,-1.,0.)
        self.tick()
        self.assertEqual(self.s.state,'running')
        self.switch('manual')
        self.assertAlmostEqual(self.s.relative,.2)
        self.io.pose = (-2.,10.,0.)
        self.switch('mission')
        self.s.request('resume',self.now)
        self.tick()
        self.io.pose = (-2.2,10.,0.)
        self.tick()
        self.tick()
        self.assertEqual(self.s.state,'completed')

    def test_turn_takeover_wrap_and_full_retry(self):
        for action in ('resume','retry'):
            self.setUp()
            self.io.pose = (0.,0.,math.radians(170))
            self.start([['T',-90]])
            self.io.pose = (0.,0.,math.radians(-160))
            self.switch('manual')
            self.assertAlmostEqual(self.s.relative,60.)
            self.io.pose = (5.,4.,0.)
            self.switch('mission')
            self.s.request(action,self.now)
            self.tick()
            self.assertGreater(self.io.target[1],0.)
            self.io.pose = (5.,4.,math.radians(60))
            self.tick()
            self.assertEqual(self.s.state,'stopping' if action=='resume' else 'running')
            self.assertEqual(self.s.row,['T',-90])

    def test_manual_pause_time_and_wait_are_preserved(self):
        self.start([['P',5.],['W',0.]])
        self.tick(2.)
        self.switch('manual')
        self.tick(15.)
        self.switch('mission')
        self.s.request('resume', self.now)
        self.tick()
        self.tick(2.)
        self.assertEqual(self.s.state,'running')
        self.tick(1.)
        self.tick()
        self.tick()
        self.assertEqual(self.s.state,'waiting')
        self.switch('manual')
        self.switch('mission')
        self.s.request('resume',self.now)
        self.tick()
        self.assertEqual(self.s.state,'waiting')
        self.s.request('continue',self.now)
        self.tick()
        self.assertEqual(self.s.state,'completed')

    def test_speed_skip_and_restart_from_step_one(self):
        self.start([['S',.17],['D',1.],['W',0.]])
        self.tick()
        self.tick()
        self.assertEqual(self.io.target,(.17,0.))
        self.switch('manual')
        self.switch('mission')
        self.assertEqual(self.s.speed,.17)
        self.s.request('skip',self.now)
        self.tick()
        self.tick()
        self.assertEqual((self.s.skipped,self.s.state),(1,'waiting'))
        self.switch('manual')
        self.switch('mission')
        self.s.request('restart',self.now)
        self.assertEqual((self.s.index,self.s.lap,self.s.speed,self.s.skipped),(0,1,.30,0))
        self.assertFalse(self.s.last_failure)

    def test_takeover_during_settle_cannot_repeat_finished_goal(self):
        self.start([['G',1.,2.],['W',0.]])
        self.io.result,self.io.nav_busy = 'success',False
        self.tick()
        self.switch('manual')
        self.switch('mission')
        self.assertTrue(self.s.deferred)
        for action in ('skip','retry'):
            with self.assertRaises(ValueError):
                self.s.request(action,self.now)
        self.s.request('resume',self.now)
        self.tick()
        self.tick()
        self.assertFalse(self.io.nav_busy)
        self.assertEqual(self.s.state,'waiting')

    def test_takeover_during_abort_stays_aborted(self):
        self.start([['D',1.]])
        self.s.request('abort',self.now)
        self.switch('manual')
        self.switch('mission')
        self.assertEqual(self.s.state,'aborted')
        with self.assertRaises(ValueError):
            self.s.request('resume',self.now)


class ConsoleOwnership(unittest.TestCase):
    def setUp(self):
        self.io = FakeIO()
        self.gate = self.io.gate = Gate(c,'manual')
        self.s = Supervisor(self.io,'manual')
        self.now = 10.
        self.io.brake = self.brake
        self.io.still = lambda now: self.gate.get("moving", now) is False
        self.sock = object.__new__(MissionSocket)
        self.sock.manual = ManualInput(self.gate)
        self.sock.supervisor = self.s
        self.sock.peer = None
        self.sock.sent = 0.
        self.sock.tickets = deque()
        self.sock.manual.attach('a'*32, False)
        self.tick()

    def brake(self):
        self.gate.lock('')
        self.gate.owner = None
        self.gate.inputs.pop('moving',None)

    def tick(self, dt=.05, moving=False):
        self.now += dt
        for key, value in dict(moving=moving, power=0, chassis=12., laser_front=True,
                               laser_rear=True, sonar_front=True, front=1., rear=1.,
                               left_sonar=1., right_sonar=1.).items():
            self.gate.sample(key,value,self.now)
        self.s.tick(self.now)
        self.sock.report(self.now)
        ticket = int(self.now*1e6)
        if self.gate.manual and not self.s.switching:
            self.gate.status(self.now)
        self.sock.tickets.append(ticket)
        self.packet = dict(version=VERSION,ticket=ticket,revision=self.s.revision,epoch=self.s.epoch)

    def send(self, action='drive', **kwargs):
        self.sock.receive(dict(self.packet, action=action, **kwargs), self.now)

    def test_old_console_cannot_authorise_exploration(self):
        for version in (2, 3):
            with self.assertRaisesRegex(ValueError, 'protocol mismatch'):
                self.send('explore', version=version, radio='independent')
        self.assertIsNone(self.s.survey)

    def test_explore_accepts_only_explicit_radio_policy_at_start_in_mission_mode(self):
        with self.assertRaisesRegex(ValueError, 'Mission control'):
            self.send('explore', radio='independent')
        self.send('mission')
        self.tick(.3)
        self.io.explorer = SimpleNamespace(latest=None)
        self.io.map_pose = lambda **kw: self.io.pose
        for extra in (dict(plan=plan([['D',1.]])), dict(goal=[1,2]), dict(failure='skip')):
            with self.assertRaisesRegex(ValueError, 'no plan'):
                self.send('explore', radio='independent', **extra)
        for extra in ({}, dict(radio=None), dict(radio='auto'), dict(radio=True)):
            with self.assertRaisesRegex(ValueError, 'radio policy'):
                self.send('explore', **extra)
        self.assertIsNone(self.s.survey)
        self.send('explore', radio='independent')
        self.tick()
        self.send('pause')
        self.tick(.3)
        with self.assertRaisesRegex(ValueError, 'Cannot change'):
            self.send('resume', radio='supervised')
        self.assertEqual(self.s.state, 'paused')
        self.send('resume')
        self.assertEqual(self.s.survey.radio, 'independent')

    def test_manual_age_reports_oldest_request_without_extending_lease(self):
        self.send(intent='ARM')
        self.tick()
        self.send(intent='W')
        old = dict(self.packet, action='drive', intent='W')
        self.tick(.26)
        self.tick(.25)
        self.sock.receive(old, self.now)
        self.send(intent='W')
        self.assertTrue(self.gate.paused)
        self.assertEqual(self.gate.reason, 'Command timed out')
        peer = self.sock.peer = Mock()
        self.sock.sent_plan = self.s.revision
        peer.send.side_effect = [BlockingIOError, None, None]
        self.sock.report(self.now)
        self.sock.report(self.now+.05)
        report = json.loads(peer.send.call_args.args[0])['drive']
        self.assertEqual(report['command_age_ms'], 510)
        self.assertEqual(report['why'], 'Command timed out')
        self.sock.report(self.now+.10)
        self.assertNotIn('command_age_ms', json.loads(peer.send.call_args.args[0])['drive'])

    def test_delay_and_owner_change_cannot_restore_drive(self):
        self.send(intent='ARM')
        self.tick()
        self.send(intent='W')
        self.assertEqual(self.gate.check(self.now),(.30,0.))
        old = dict(self.packet,action='drive',intent='W')
        self.send('mission')
        self.assertFalse(self.gate.armed)
        self.tick(.3,moving=True)
        self.assertEqual(self.s.switching,'mission')
        with self.assertRaises(ValueError):
            self.send(intent='ARM')
        self.tick()
        self.assertFalse(self.gate.manual)
        with self.assertRaises(ValueError):
            self.send(intent='W')
        self.send('manual')
        self.tick(.3)
        self.assertTrue(self.gate.manual)
        self.assertFalse(self.gate.armed)
        with self.assertRaises(ValueError):
            self.sock.receive(old,self.now)
        self.send(intent='ARM')
        self.tick()
        self.send(intent='W')
        self.sock.manual.drop()
        self.assertTrue(self.gate.paused)
        self.sock.manual.attach('b'*32,True)
        self.assertFalse(self.gate.armed)
        self.assertEqual(self.gate.check(self.now),(0.,0.))

    def test_disconnect_in_handover_never_transfers_consent(self):
        self.send(intent='ARM')
        self.tick()
        self.send(intent='A')
        self.send('mission')
        self.sock.manual.drop()
        self.s.lost(self.now)
        self.tick(.3)
        self.assertFalse(self.gate.manual or self.gate.armed)
        self.sock.manual.attach('a'*32,True)
        self.send('manual')
        self.tick(.3)
        self.assertFalse(self.gate.armed)
        self.send(intent='W')
        self.assertEqual(self.gate.check(self.now),(0.,0.))

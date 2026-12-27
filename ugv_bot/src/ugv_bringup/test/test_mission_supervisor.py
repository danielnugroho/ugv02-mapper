"""Managed mission tests with a deterministic monotonic clock and fake motion."""
import json
import math
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from ugv_bringup.drive_policy import Gate
from ugv_bringup.frontiers import SETTINGS, detect
from ugv_bringup.manual_input import ManualInput
from ugv_bringup.utils import constants as c
from ugv_bringup.mission_supervisor import Supervisor, validate
from ugv_bringup.mission_transport import MissionSocket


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

    def cancel(self):
        self.cancelled = self.nav_busy


def plan(steps, radio='supervised', failure='pause'):
    return dict(radio=radio, failure=failure, steps=steps)


class Sequencing(unittest.TestCase):
    def setUp(self):
        self.io = FakeIO()
        self.s = Supervisor(self.io)
        self.now = 10.

    def tick(self, dt=.3, heart=True):
        self.now += dt
        if heart:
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
        self.assertEqual(self.s.status(self.now)['max_backups'], SETTINGS.max_backups)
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
        self.io.explore_inhibit = lambda: ''
        self.io.map_pose = lambda **kw: self.io.pose
        self.tick()
        self.s.request('explore', self.now)
        self.assertIsNone(self.s.plan)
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
        self.assertEqual(self.s.survey.home, (0.,0.))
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

    def start_explore_leg(self):
        self.io.pose = (1.05, 1.05, 0.)
        self.io.map_pose = lambda **kw: self.io.pose
        self.io.explore_inhibit = Mock(return_value='')
        self.io.explorer = SimpleNamespace(latest=None, current=True)
        self.io.plan_to = Mock(return_value=True)
        self.io.navigate = Mock(return_value=True)
        self.io.moving_forward = True
        self.io.back_up = Mock(return_value=True)
        self.tick()
        self.s.request('explore', self.now)
        grid = (44, 21, .1, 0., 0., 0., (bytes(40)+bytes([255])*4)*21)
        self.floor = grid
        view = detect(grid, self.io.pose, automatic=True)
        self.io.explorer.latest = (self.now+.1, view)
        self.tick()
        self.io.planned = tuple((1.05+i*.05, 1.05) for i in range(53))
        self.io.result = 'success'
        self.tick()
        self.assertTrue(self.s.nav_sent)
        self.io.result = None
        self.io.nav_busy, self.io.stationary = True, False
        self.io.target = (.2, 0.)

    def test_explore_arrival_requires_continuous_rest_and_a_later_map(self):
        self.start_explore_leg()
        survey = self.s.survey
        goal = survey.leg[-1]
        self.io.pose = (goal[0]-.4, goal[1], 0.)
        self.io.result = 'success'
        self.tick()
        self.assertEqual((self.s.state, self.s.after), ('stopping', 'next'))
        self.assertEqual(self.io.target, (0., 0.))
        self.assertFalse(self.s.nav_sent)
        self.io.nav_busy = False
        self.tick()
        self.io.stationary = True
        self.tick()
        self.io.stationary = False
        self.tick(.1)
        self.io.stationary = True
        self.tick()
        self.io.pose = (*goal, 0.)
        view = detect(self.floor, self.io.pose, automatic=True)
        self.io.explorer.latest = (self.now, view)
        self.tick(c.SETTLE_TIME/2)
        self.assertEqual(self.s.state, 'stopping')
        self.tick(c.SETTLE_TIME)
        self.assertEqual(self.s.state, 'running')
        self.tick()
        self.assertFalse(self.s.nav_sent)
        self.assertEqual((survey.legs, self.io.plan_to.call_count), (0, 1))
        self.io.explorer.latest = (self.now, view)
        self.tick()
        self.assertEqual((survey.legs, survey.visited), (1, [goal]))
        self.assertEqual(self.io.plan_to.call_count, 2)
        self.io.navigate.assert_called_once_with(*goal, None)

    def test_interrupted_arrival_is_discarded_on_resume(self):
        self.start_explore_leg()
        self.io.pose = (*self.s.survey.leg[-1], 0.)
        self.io.result = 'success'
        self.tick()
        self.assertTrue(self.s.survey.arrival)
        self.s.lost(self.now)
        self.io.nav_busy, self.io.stationary = False, True
        self.tick()
        self.assertEqual(self.s.state, 'paused')
        self.s.request('resume', self.now)
        self.assertFalse(self.s.survey.arrival)
        self.assertEqual(self.s.survey.visited, [])
        self.assertFalse(self.s.nav_sent)

    def lost_clearance_stop(self):
        self.start_explore_leg()
        raw = bytearray(self.floor[-1])
        raw[10*44+25] = 100
        grid = (*self.floor[:-1], bytes(raw))
        self.io.explorer.latest = (self.now, detect(grid, self.io.pose, automatic=True))
        self.tick()
        self.assertEqual((self.s.state, self.s.after), ('stopping', 'next'))
        self.assertTrue(self.io.cancelled)
        self.assertFalse(self.s.nav_sent)
        self.assertEqual(self.io.target, (0., 0.))
        self.assertIn('target no longer clear', self.s.reason)

    def test_explore_replan_waits_for_terminal_cancel_stillness_and_a_new_map(self):
        self.lost_clearance_stop()
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        self.io.nav_busy, self.io.result = False, 'Nav2 cancelled'
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        view = detect(self.floor, self.io.pose, automatic=True)
        self.io.explorer.latest = (self.now, view)
        self.io.stationary = True
        self.tick()
        self.assertEqual(self.s.state, 'stopping')
        self.tick()
        self.assertEqual(self.s.state, 'running')
        self.tick()
        self.assertEqual(self.io.plan_to.call_count, 1)
        self.assertEqual(self.io.navigate.call_count, 1)
        self.io.explorer.latest = (self.now, view)
        self.tick()
        self.assertEqual(self.io.plan_to.call_count, 2)
        self.assertEqual(self.s.survey.home, (1.05, 1.05))
        self.assertIn('Replan 1/3', self.s.status(self.now)['survey']['detail'])

    def test_recovery_rechecks_new_map_before_any_reverse(self):
        for blocked in (True, False):
            with self.subTest(blocked=blocked):
                self.setUp()
                self.start_explore_leg()
                self.s.survey.backup_requested = True
                self.tick()
                self.assertTrue(self.io.cancelled)
                self.assertFalse(self.s.nav_sent)
                self.assertEqual(self.io.target, (0., 0.))
                self.io.nav_busy, self.io.result = False, 'Nav2 cancelled'
                self.tick()
                self.io.stationary = True
                self.tick()
                self.tick()
                self.tick()
                self.io.back_up.assert_not_called()
                raw = bytearray(self.floor[-1])
                if blocked:
                    raw[10*44+5] = 100
                view = detect((*self.floor[:-1], bytes(raw)), self.io.pose, automatic=True)
                self.io.explorer.latest = (self.now, view)
                self.tick()
                if blocked:
                    self.io.back_up.assert_not_called()
                    self.assertEqual(self.s.after, 'paused')
                else:
                    self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)
                    self.assertTrue(self.s.nav_sent and self.s.survey.reverse)

    def test_second_ahead_stop_rechecks_both_directions_after_cancellation(self):
        for change in ('blocked ahead', 'clear ahead', 'unknown behind', 'Rear blocked', 'disconnect'):
            with self.subTest(change=change):
                self.setUp()
                self.start_explore_leg()
                # West-facing start, eastward path. The rover needs room
                # to move west first. The obstacle leaves only 28 cm ahead.
                self.io.pose = (1.05, 1.05, math.pi)
                raw = bytearray(self.floor[-1])
                raw[10*44+6] = 100
                view = detect((*self.floor[:-1], bytes(raw)), self.io.pose, automatic=True)
                for attempt in (1, 2):
                    self.io.explorer.latest = (self.now, view)
                    self.tick()
                    self.assertIn('Mapped clearance ahead lost', self.s.reason)
                    self.assertEqual((self.s.state, self.s.after), ('stopping', 'next'))
                    self.assertEqual(self.s.survey.replans, 1)
                    self.assertEqual(self.s.survey.ahead_stops, attempt)
                    self.assertTrue(self.io.cancelled)
                    self.io.nav_busy, self.io.result = False, 'Nav2 cancelled'
                    self.tick()
                    self.assertEqual(self.s.state, 'stopping')
                    self.io.stationary = True
                    self.tick()
                    self.tick()
                    self.tick()
                    self.assertEqual(self.s.state, 'running')
                    self.assertEqual(self.io.plan_to.call_count, attempt)
                    self.io.back_up.assert_not_called()
                    if attempt == 1:
                        self.io.explorer.latest = (self.now, view)
                        self.tick()
                        self.io.result = 'success'
                        self.tick()
                        self.assertEqual(self.io.navigate.call_count, 2)
                        self.io.nav_busy, self.io.stationary, self.io.result = True, False, None
                        self.io.cancelled = False
                if change == 'clear ahead':
                    raw[10*44+6] = 0
                elif change == 'unknown behind':
                    raw[10*44+15] = 255
                elif change == 'Rear blocked':
                    self.io.explore_inhibit.return_value = change
                elif change == 'disconnect':
                    self.s.lost(self.now)
                self.io.explorer.latest = (self.now, detect((*self.floor[:-1], bytes(raw)), self.io.pose, automatic=True))
                self.tick()
                if change == 'blocked ahead':
                    self.assertEqual(self.s.survey.replans, 1)
                    self.io.back_up.assert_called_once_with(SETTINGS.backup_command_distance, .15)
                    self.assertTrue(self.s.survey.reverse)
                else:
                    self.io.back_up.assert_not_called()
                    if change == 'clear ahead':
                        self.assertEqual(self.s.survey.replans, 2)
                        self.assertEqual(self.io.plan_to.call_count, 3)
                    else:
                        self.assertEqual(self.s.after, 'paused')

    def test_explore_replan_never_overrides_a_stop_during_cancellation(self):
        for cause in ('Front blocked', 'Rear blocked', 'Nav2 aborted', 'Lost pose',
                      'disconnect', 'pause', 'manual', 'abort'):
            with self.subTest(cause=cause):
                self.setUp()
                self.lost_clearance_stop()
                if cause in ('pause', 'manual', 'abort'):
                    self.s.request(cause, self.now)
                elif cause == 'disconnect':
                    self.s.lost(self.now)
                elif cause == 'Nav2 aborted':
                    self.io.result = cause
                elif cause == 'Lost pose':
                    self.io.problem = cause
                else:
                    self.io.explore_inhibit.return_value = cause
                self.tick()
                self.io.problem = ''
                self.io.explore_inhibit.return_value = ''
                self.io.nav_busy, self.io.stationary = False, True
                self.tick()
                self.tick()
                self.assertEqual(self.s.state, 'aborted' if cause == 'abort' else 'paused')
                self.assertEqual(self.io.plan_to.call_count, 1)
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
        msg = dict(version=2,ticket=10000000,revision=self.s.revision,epoch=self.s.epoch,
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
        self.packet = dict(version=2,ticket=ticket,revision=self.s.revision,epoch=self.s.epoch)

    def send(self, action='drive', **kwargs):
        self.sock.receive(dict(self.packet, action=action, **kwargs), self.now)

    def test_no_exploration_payload_or_authority_in_manual_mode(self):
        with self.assertRaisesRegex(ValueError, 'Mission control'):
            self.send('explore')
        self.send('mission')
        self.tick(.3)
        for extra in (dict(plan=plan([['D',1.]])), dict(goal=[1,2]), dict(radio='independent')):
            with self.assertRaisesRegex(ValueError, 'no plan'):
                self.send('explore', **extra)
        self.assertIsNone(self.s.survey)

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

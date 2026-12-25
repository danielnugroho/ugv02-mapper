"""Managed mission tests with a deterministic monotonic clock and fake motion."""
import math
import unittest
from collections import deque
from types import SimpleNamespace

from ugv_bringup.drive_policy import Gate
from ugv_bringup.manual_input import ManualInput
from ugv_bringup.mission_recovery import scan_clearance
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


class ObstacleRecovery(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.io = FakeIO()
        self.io.gate = Gate(c, 'ros')
        self.io.can_recover = lambda now: self.io.nav_busy
        self.s = Supervisor(self.io)
        self.s.stage(dict(plan([['G',1,2,30],['D',1]], failure='skip'), recovery='auto'))
        self.s.heartbeat(self.now)
        self.s.request('start', self.now)
        self.tick(.3)

    def tick(self, dt=.05, *, scan=None, age=0., **samples):
        self.now += dt
        g = self.io.gate
        inputs = dict(front=.28, laser_front=False, sonar_front=True, left_sonar=1.,
                      right_sonar=1., rear=1., laser_rear=True, moving=False,
                      recovery_front=.28, recovery_rear=1.)
        inputs.update(samples)
        for name, value in inputs.items():
            g.sample(name, value, self.now)
        if scan is not None:
            self.s.recovery.observe_scan(g, scan, self.now, age)
        g.refresh(self.now)
        self.s.heartbeat(self.now)
        self.s.tick(self.now)

    def block(self):
        self.io.problem = 'Front blocked'
        self.tick()
        self.io.problem = ''
        self.assertTrue(self.io.cancelled)
        self.assertFalse(self.s.nav_sent)
        self.assertEqual(self.io.target, (0.,0.))

    def stopped(self):
        self.block()
        self.io.nav_busy, self.io.result = False, 'Nav2 cancelled'
        self.tick()

    def reverse(self):
        self.stopped()
        self.tick(2.01)
        self.assertEqual(self.io.target, (-.08,0.))
        self.assertTrue(self.s.status(self.now)['recovering'])

    def clear(self, dt):
        self.tick(dt, laser_front=True, front=1., recovery_front=1.)

    def held(self):
        self.assertEqual(self.io.target, (0.,0.))
        self.assertFalse(self.s.recovery or self.s.nav_sent)
        self.io.nav_busy = False
        self.tick(.3)
        self.assertEqual((self.s.state, self.s.index, self.s.skipped), ('paused',0,0))

    def test_strict_opt_in_only(self):
        for invalid in (dict(radio='independent'),dict(recovery=True),dict(recovery='always'),
                        dict(steps=[['T',90]]),dict(unknown=True)):
            with self.assertRaises(ValueError):
                validate(dict(self.s.plan, **invalid))
        for step, auto in (('G', False), ('D', True), ('T', True)):
            with self.subTest(step=step):
                self.s = Supervisor(self.io)
                self.io.nav_busy = False
                mission = plan([['G',1,2]] if step=='G' else [[step,1],['G',1,2]], failure='skip')
                if auto:
                    mission.update(recovery='auto')
                self.s.stage(mission)
                self.s.heartbeat(self.now)
                self.s.request('start', self.now)
                self.tick(.3)
                self.io.problem = 'Front blocked'
                self.tick()
                self.io.problem = ''
                self.held()

    def test_cancel_and_standstill_then_transient_clear(self):
        self.block()
        self.clear(1.)
        self.assertTrue(self.s.status(self.now)['cancelling'])
        self.io.nav_busy, self.io.result, self.io.stationary = False, 'Nav2 cancelled', False
        self.clear(1.)
        self.io.stationary = True
        self.clear(.05)
        self.clear(1.9)
        self.assertFalse(self.s.nav_sent)
        self.clear(.15)
        self.assertEqual(self.io.target, (0.,0.))
        self.assertTrue(self.s.nav_sent)
        self.assertEqual(self.io.goal, (1,2,30))

    def test_no_terminal_cancel_or_stuck_action(self):
        for busy, result in ((True, None), (False,'Nav2 aborted'), (False,None)):
            self.setUp()
            self.block()
            self.io.nav_busy, self.io.result = busy, result
            self.tick(4.1 if busy else .1)
            self.held()

    def test_sensor_failures_and_insufficient_rear_space(self):
        for data in (dict(rear=.64),dict(recovery_rear=.64),dict(recovery_rear=None),
                     dict(recovery_front=None),dict(laser_rear=False),
                     dict(laser_front=True,front=1.,recovery_front=1.,left_sonar=.24)):
            with self.subTest(data=data):
                self.setUp()
                self.stopped()
                self.tick(2.1, **data)
                self.held()

    @staticmethod
    def wall_scan(distance, degrees=range(361)):
        # A planar surface perpendicular to the rover, with all other
        # ranges at 2 m. The first rays point forward and to the left.
        ranges = [2.]*361
        for i in degrees:
            projection = math.cos(math.radians(i))
            if projection > .5:
                ranges[i] = distance/projection
        return SimpleNamespace(header=SimpleNamespace(frame_id='laser'), ranges=ranges,
                               range_min=.05, range_max=8., angle_min=-math.pi, angle_increment=math.pi/180)

    def sonar_stop(self, scan, left=.28, right=1., **samples):
        self.stopped()
        front, _ = scan_clearance(scan)
        self.assertGreater(front, .35)
        self.tick(2.1, scan=scan, laser_front=True, front=front, sonar_front=False,
                  left_sonar=left, right_sonar=right, **samples)

    def test_sonar_wall_seen_outside_laser_stop_distance(self):
        # Both the measured 15 cm gap and the nominal 17 cm joint spacing.
        for gap, echo in ((.15,.22), (.15,.28), (.15,.30), (.17,.20), (.17,.28), (.17,.30)):
            with self.subTest(gap=gap, echo=echo):
                self.setUp()
                wall = gap + echo*math.cos(.26)
                self.sonar_stop(self.wall_scan(wall), echo, echo)
                self.assertFalse(self.io.gate.front_ok)
                self.assertEqual(self.io.target, (-.08, 0.))
                self.io.pose = (-.233, 0., 0.)
                self.clear(3.)
                self.assertEqual(self.io.target, (0.,0.))
                self.clear(1.3)
                self.assertEqual(self.io.goal, (1,2,30))
                self.assertTrue(self.s.nav_sent)

    def test_each_blocked_sonar_needs_a_match_on_its_own_side(self):
        for degrees, left, right in ((range(15,22), .28, 1.), (range(339,346), 1., .28)):
            scan = self.wall_scan(.44, degrees)
            self.setUp()
            self.sonar_stop(scan, left, right)
            self.assertEqual(self.io.target, (-.08,0.))
            for echoes in ((right,left), (.28,.28)):
                self.setUp()
                self.sonar_stop(scan, *echoes)
                self.held()
                self.assertIn('No LiDAR match', self.s.reason)

    def test_distant_unrelated_or_isolated_laser_points_cannot_confirm_sonar(self):
        for scan in (self.wall_scan(1.), self.wall_scan(.44, range(6)),
                     self.wall_scan(.44, (14,16,18,20,22)), self.wall_scan(.44, (17,18))):
            self.setUp()
            self.sonar_stop(scan)
            self.held()
            self.assertIn('sonar L 0.28', self.s.reason)
        self.setUp()
        self.sonar_stop(self.wall_scan(.44), left=.12)
        self.held()

    def test_matching_echo_cannot_override_scan_age_or_rear_reserve(self):
        for samples in (dict(age=.46), dict(age=-.01), dict(rear=.64)):
            self.setUp()
            self.sonar_stop(self.wall_scan(.44), **samples)
            self.held()
        self.setUp()
        scan = self.wall_scan(.44)
        scan.ranges[180] = .5
        self.sonar_stop(scan)
        self.held()

    def test_expired_or_replaced_match_does_not_persist_through_wait(self):
        self.stopped()
        self.tick(1.85, scan=self.wall_scan(.44), laser_front=True, front=.44,
                  left_sonar=.28, sonar_front=False)
        self.assertEqual(self.io.target, (0.,0.))
        self.tick(.2, scan=self.wall_scan(1.), laser_front=True, front=1.,
                  left_sonar=.28, sonar_front=False)
        self.held()

    def test_reverse_must_stop_before_same_goal_reissued(self):
        self.reverse()
        self.io.pose = (-.14,0.,0.)
        self.clear(1.9)
        self.assertEqual(self.io.target, (-.08,0.))
        self.io.pose = (-.232,0.,0.)
        self.clear(1.1)
        self.assertEqual(self.io.target, (0.,0.))
        self.io.stationary = False
        self.clear(1.25)
        self.assertFalse(self.s.nav_sent)
        self.io.stationary = True
        self.clear(.1)
        self.assertTrue(self.s.nav_sent)
        self.assertEqual(self.io.goal, (1,2,30))
        self.io.nav_busy, self.io.result = False, 'Nav2 aborted'
        self.tick()
        self.held()

    def test_during_retreat_new_faults_always_brake(self):
        for why in ('Chassis battery low','Other velocity source','Waiting for fresh EKF odometry',
                    'Rear blocked','Command timed out','Front blocked','Waiting for map to base_link transform'):
            with self.subTest(why=why):
                self.setUp()
                self.reverse()
                self.io.problem = why
                self.tick()
                self.held()
        for samples in (dict(rear=.48),dict(recovery_rear=None),dict(moving=None)):
            self.setUp()
            self.reverse()
            self.tick(**samples)
            self.held()

    def test_bad_motion_or_timeout(self):
        for dt, pose in ((.1,(.03,0.,0.)),(.1,(-.02,.05,0.)),(.1,(0.,0.,.3)),
                         (1.1,(0.,0.,0.)),(3.2,(-.2,0.,0.)),(3.,(-.26,0.,0.))):
            self.setUp()
            self.reverse()
            self.io.pose = pose
            self.tick(dt)
            self.held()

    def test_persistent_block_after_retreat(self):
        self.reverse()
        self.io.pose = (-.234,0.,0.)
        self.tick(3.)
        self.tick(1.3)
        self.held()

    def test_manual_pause_abort_and_link_loss_preempt_reverse(self):
        for action in ('pause', 'manual', 'abort', 'disconnect', 'expired'):
            with self.subTest(action=action):
                self.setUp()
                self.reverse()
                if action == 'disconnect':
                    self.s.lost(self.now)
                elif action == 'expired':
                    self.now += 1.01
                    self.s.tick(self.now)
                else:
                    self.s.request(action, self.now)
                self.assertEqual(self.io.target, (0.,0.))
                self.clear(.3)
                self.assertEqual(self.s.state, 'aborted' if action=='abort' else 'paused')
                self.assertEqual(self.s.mode, 'manual' if action=='manual' else 'mission')
                self.assertFalse(self.s.nav_sent or self.s.recovery)

    def test_budget_and_original_goal_timeout(self):
        for number in (1,2,3):
            self.stopped()
            self.clear(2.1)
            self.assertTrue(self.s.nav_sent)
            self.assertEqual(self.s.attempts, number)
        self.block()
        self.held()
        self.s.request('resume', self.now)
        self.tick(.3)
        self.assertEqual(self.s.attempts, 0)
        self.s.elapsed = 119.
        self.stopped()
        self.clear(2.1)
        self.held()

    def test_legacy_console_can_stop_but_not_resume_auto_plan(self):
        self.s.request('pause', self.now)
        self.held()
        ticket = int(self.now*1e6)
        ch = SimpleNamespace(supervisor=self.s, manual=SimpleNamespace(owner='unit'), tickets=[ticket])
        msg = dict(version=2, action='resume', ticket=ticket, revision=self.s.revision, epoch=self.s.epoch)
        with self.assertRaises(ValueError):
            MissionSocket.receive(ch,msg,self.now)
        MissionSocket.receive(ch,dict(msg,recovery='auto'),self.now)
        self.assertEqual(self.s.state, 'running')
        MissionSocket.receive(ch,dict(msg,action='pause'),self.now)
        self.held()

    def test_raw_scan_requires_finite_rear_coverage(self):
        scan = SimpleNamespace(header=SimpleNamespace(frame_id='laser'), ranges=[2.]*361,
                               range_min=.05, range_max=10., angle_min=-math.pi, angle_increment=math.pi/180)
        scan.ranges[0], scan.ranges[142] = .24, .47
        self.assertEqual(scan_clearance(scan), (.24,.47))
        scan.ranges[160:187] = [math.inf]*27
        self.assertEqual(scan_clearance(scan), (.24,None))
        scan.ranges = [scan.range_max]*361
        self.assertEqual(scan_clearance(scan), (None,None))
        scan.header.frame_id = 'base_link'
        scan.ranges = [1.]*361
        self.assertEqual(scan_clearance(scan), (None,None))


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

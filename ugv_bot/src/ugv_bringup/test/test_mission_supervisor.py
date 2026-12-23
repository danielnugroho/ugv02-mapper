"""Managed mission tests with a deterministic monotonic clock and fake motion."""
import math
import unittest
from collections import deque
from types import SimpleNamespace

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
        ch = SimpleNamespace(supervisor=self.s, tickets=deque([10000000]), error='')
        msg = dict(version=1,ticket=10000000,revision=self.s.revision,epoch=self.s.epoch,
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
        with self.assertRaises(ValueError):
            MissionSocket.receive(ch,msg,self.now+1.)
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

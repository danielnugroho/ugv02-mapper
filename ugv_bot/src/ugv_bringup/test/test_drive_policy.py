"""Controller tests run on a workstation without ROS, Qt or a rover."""
import unittest
from array import array
from copy import deepcopy
from types import SimpleNamespace

from ugv_bringup.drive_policy import Gate, ZERO
from ugv_bringup.stop_distances import ROVER_PARAMS, STOPS, StopDistances

TUNING = SimpleNamespace(SPEED_FORWARD=.30, ARC_LINEAR=.15, ARC_ANGULAR=.10, SPEED_PIVOT=.25)


def update(g, now, moving=False):
    for k,v in dict(chassis=12.,moving=moving,power=0,laser_front=True,laser_rear=True,sonar_front=True,
                    front=1.,rear=1.,left_sonar=1.2,right_sonar=1.3).items():
        g.sample(k,v,now)


class DistanceTest(unittest.TestCase):
    def test_configured_boundaries_with_clear_sensor_flags(self):
        for mode in ('manual', 'ros'):
            for sensor, limit, at_limit in (
                    ('left_sonar', STOPS.sonar, True), ('right_sonar', STOPS.sonar, True),
                    ('front', STOPS.lidar_front, False), ('rear', STOPS.lidar_rear, False)):
                for offset, blocked in ((-.001, True), (0., at_limit), (.001, False)):
                    with self.subTest(mode=mode, sensor=sensor, offset=offset):
                        g = Gate(TUNING, mode)
                        update(g, 1.)
                        # Match the Float32 messages consumed by the bridge.
                        g.sample(sensor, array('f', [limit + offset])[0], 1.)
                        g.refresh(1.)
                        front_blocked = sensor != 'rear' and blocked
                        rear_blocked = sensor == 'rear' and blocked
                        self.assertEqual(g.front_ok, not front_blocked)
                        self.assertEqual(g.rear_ok, not rear_blocked)
                        self.assertEqual(bool(g.blocked('Q')), blocked)
                        self.assertEqual(bool(g.blocked('W')), front_blocked)
                        self.assertEqual(bool(g.blocked('S')), rear_blocked)

    def test_custom_parameters_change_both_directions_independently(self):
        params = deepcopy(ROVER_PARAMS)
        params['virtual_bumper']['ros__parameters']['stop_distance'] = .25
        params['laser_safety']['ros__parameters'].update(front_stop_distance=.18, rear_stop_distance=.40)
        g = Gate(TUNING, 'ros', stops=StopDistances.from_params(params))
        update(g, 1.)
        g.sample('front', .20, 1.)
        g.sample('rear', .20, 1.)
        g.refresh(1.)
        self.assertTrue(g.front_ok)
        self.assertTrue(g.rear_blocked)
        g.sample('right_sonar', .20, 1.)
        g.refresh(1.)
        self.assertTrue(g.front_blocked)

    def test_missing_or_invalid_distances_cannot_disable_protection(self):
        params = deepcopy(ROVER_PARAMS)
        del params['laser_safety']['ros__parameters']['rear_stop_distance']
        with self.assertRaises(KeyError):
            StopDistances.from_params(params)
        for field in vars(STOPS):
            for bad in (True, '0.1', None, 0., -.1, float('nan'), float('inf')):
                with self.subTest(field=field, bad=bad), self.assertRaises(ValueError):
                    StopDistances(**{**vars(STOPS), field: bad})
        params = deepcopy(ROVER_PARAMS)
        lidar = params['laser_safety']['ros__parameters']
        lidar['rear_stop_distance'] = lidar['min_valid_range'] + 1e-12
        with self.assertRaises(ValueError):
            StopDistances.from_params(params)  # No closer return at Float32 precision.


class PolicyTest(unittest.TestCase):
    def setUp(self):
        self.g=Gate(TUNING, 'manual')
        update(self.g,1.)
        self.t=self.g.status(1.)['ticket']

    def issue(self,key,now):
        self.g.receive([self.g.status(now)['ticket'],key],now+.002)

    def test_unarmed_and_expired(self):
        self.issue('W',1.01)
        self.assertEqual(self.g.check(1.02),ZERO)
        self.issue('ARM',1.04)
        self.issue('W',1.08)
        self.assertEqual(self.g.check(1.09),(.30,0.))
        update(self.g,1.4)  # Local sensor updates continue during a radio gap.
        self.assertEqual(self.g.check(1.579),(.30,0.))
        self.assertEqual(self.g.check(1.580),ZERO)
        self.assertEqual(self.g.reason,'Command timed out')
        self.assertTrue(self.g.armed and self.g.paused)
        self.issue('W',1.60)
        self.assertEqual(self.g.check(1.61),ZERO)
        self.issue('IDLE',1.62)
        self.assertTrue(self.g.paused)
        self.g.sample('moving',False,1.63)
        self.issue('NEUTRAL',1.64)
        self.assertEqual(self.g.check(1.65),ZERO)
        self.assertFalse(self.g.paused)
        self.issue('W',1.66)
        self.assertEqual(self.g.check(1.67),(.30,0.))

    def test_timestamp_age_limit_independent_of_sensor_freshness(self):
        for age,accepted in ((.300,True),(.499,True),(.500,False),(.501,False)):
            with self.subTest(age=age):
                g=Gate(TUNING, 'manual')
                update(g,1.)
                ticket=g.status(1.)['ticket']
                update(g,1.25)
                g.receive([ticket,'ARM'],1.+age)
                self.assertEqual(g.armed,accepted)
                if accepted:
                    self.assertEqual(g.until,1.5)

    def test_motions_and_release(self):
        self.issue('ARM',1.)
        for i,(k,(linear,angular)) in enumerate(self.g.profiles.items()):
            t = 1.02+i*.05
            self.issue(k,t)
            self.assertEqual(self.g.check(t+.005),(linear,angular))
            self.issue('IDLE',t+.015)
            self.assertEqual(self.g.check(t+.025),ZERO)
        self.issue('STOP',1.36)
        self.assertFalse(self.g.armed)

    def test_obstacles_cancel_without_resuming(self):
        for name,key,value in [('left_sonar','A',STOPS.sonar-.01), ('right_sonar','D',STOPS.sonar),
                               ('laser_rear','S',False), ('front','W',STOPS.lidar_front-.01),
                               ('rear','E',STOPS.lidar_rear-.01),
                               ('sonar_front','Q',False), ('laser_front','W',False)]:
            self.g=Gate(TUNING, 'manual')
            update(self.g,1.)
            self.issue('ARM',1.)
            self.issue(key,1.05)
            self.g.sample(name,value,1.08)
            update(self.g,1.09)
            self.assertFalse(self.g.armed)
            self.assertEqual(self.g.check(1.10),ZERO)

    def test_obstacle_during_release_and_reversal(self):
        for held,next_key,lin,ang,sensor in [('W','IDLE',.2,0.,'laser_front'),
                                             ('S','W',-.15,0.,'laser_rear'),
                                             ('Q','IDLE',.1,.1,'laser_rear')]:
            self.g = Gate(TUNING, 'manual')
            update(self.g,1.)
            self.issue('ARM',1.)
            self.issue(held,1.05)
            self.g.track_ramp(lin, ang)
            self.issue(next_key,1.10)
            self.g.sample(sensor,False,1.11)
            self.g.sample(sensor,True,1.12)
            self.assertFalse(self.g.armed)
            self.assertEqual(self.g.check(1.13),ZERO)

    def test_no_fixed_gui_profile(self):
        custom = SimpleNamespace(SPEED_FORWARD=.28, ARC_LINEAR=.18, ARC_ANGULAR=.09, SPEED_PIVOT=.21)
        g = Gate(custom, 'manual')
        self.assertEqual(g.profiles, {'W':(.28,0.), 'S':(-.28,0.), 'A':(.18,.09),
                                      'D':(.18,-.09), 'Q':(0.,.21), 'E':(0.,-.21)})
        self.assertEqual(g.status(1.)['forward'], .28)

    def test_delay_stale_sensors_and_competing_source(self):
        self.issue('ARM',1.32)
        self.issue('W',1.34)
        self.assertEqual(self.g.check(1.46),ZERO)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.reason,'Waiting for chassis')
        update(self.g,2.)
        self.issue('NEUTRAL',2.01)
        self.issue('A',2.03)
        self.assertEqual(self.g.check(2.04),(.15,.1))
        self.g.conflict_until=3.
        self.assertEqual(self.g.check(2.05),ZERO)
        self.assertTrue(self.g.armed and self.g.paused)

    def test_no_idle_limit(self):
        self.issue('ARM',1.)
        for idx in range(1,1301):
            t = 1. + .05*idx
            update(self.g,t)
            self.issue('IDLE',t)
        self.assertTrue(self.g.armed)
        self.assertFalse(self.g.paused)
        self.issue('A',66.05)
        self.assertEqual(self.g.check(66.06),(.15,.1))

    def test_late_input_cannot_mask_obstacle(self):
        self.issue('ARM',1.)
        self.issue('W',1.05)
        t=self.g.status(1.1)['ticket']
        self.g.sample('front',STOPS.lidar_front-.01,1.11)
        for intent in ('W','IDLE','NEUTRAL','BRAKE','STOP','ARM'):
            self.g.receive([t,intent],1.12)
        self.assertEqual(self.g.status(1.13)['why'],'Front blocked')
        self.assertFalse(self.g.armed)
        self.g.attach('other',True)
        self.assertFalse(self.g.armed)

    def test_obstacle_only_in_requested_direction(self):
        self.issue('ARM',1.)
        self.g.sample('rear',STOPS.lidar_rear-.01,1.02)
        self.issue('A',1.03)
        self.assertEqual(self.g.check(1.04),(.15,.10))
        self.issue('S',1.05)
        self.assertEqual(self.g.reason,'Rear blocked')
        self.assertFalse(self.g.armed)

    def test_stale_or_bad_sensor_data_is_a_hold(self):
        for name,val in [('front',None),('laser_front',None),('chassis',9.5),
                         ('rear',float('nan')),('left_sonar',0.)]:
            self.g=Gate(TUNING, 'manual')
            update(self.g,1.)
            self.issue('ARM',1.)
            self.issue('Q',1.02)
            self.g.sample(name,val,1.03)
            self.assertEqual(self.g.check(1.04),ZERO)
            self.assertTrue(self.g.armed and self.g.paused, name)

    def test_stale_traffic_cannot_extend_or_resume_motion(self):
        self.issue('ARM',1.)
        self.issue('W',1.04)
        old = self.g.ticket
        self.issue('A',1.08)
        expiry=self.g.until
        self.g.receive([old,'S'],1.1)
        self.assertEqual(self.g.until,expiry)
        self.assertEqual(self.g.check(1.15),(.15,.10))
        update(self.g,1.35)
        self.g.receive([old,'S'],1.59)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.reason,'Command timed out')
        self.assertEqual(self.g.check(1.60),ZERO)

    def test_reconnect_is_bound_to_armed_window(self):
        self.g.attach('first',False)
        self.issue('ARM',1.01)
        self.issue('W',1.06)
        self.g.pause('Link closed')
        self.g.attach('first',True)
        self.issue('W',1.08)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.check(1.09),ZERO)
        self.g.sample('moving',True,1.10)
        self.issue('NEUTRAL',1.11)
        self.assertTrue(self.g.paused)
        self.g.sample('moving',False,1.12)
        self.issue('NEUTRAL',1.13)
        self.assertFalse(self.g.paused)
        self.assertEqual(self.g.check(1.14),ZERO)
        self.g.attach('other',True)
        self.assertFalse(self.g.armed)
        self.g.attach('first',True)
        self.assertFalse(self.g.armed)

    def test_neutral_required_and_delayed_packets(self):
        self.g.sample('moving',True,1.01)
        self.issue('ARM',1.02)
        self.assertFalse(self.g.armed)
        self.g.sample('moving',False,1.04)
        self.issue('ARM',1.06)
        self.issue('W',1.07)
        old=self.g.ticket
        self.issue('STOP',1.10)
        self.g.receive([old,'ARM'],1.11)
        self.assertFalse(self.g.armed)


class RosDriveTest(unittest.TestCase):
    def setUp(self):
        self.g = Gate(TUNING, 'ros')
        update(self.g, 1.)

    def test_reposition_room_reserves_directional_stops_and_expires(self):
        g = self.g
        self.assertEqual(g.straight_room(1.), (1.-STOPS.lidar_front, 1.-STOPS.lidar_rear))
        g.sample('right_sonar', STOPS.sonar+.1, 1.01)
        self.assertAlmostEqual(g.straight_room(1.02)[0], .1)
        g.sample('laser_front', False, 1.03)
        self.assertEqual(g.straight_room(1.04), (0., 1.-STOPS.lidar_rear))
        g.sample('laser_rear', False, 1.05)
        self.assertEqual(g.straight_room(1.06), (0., 0.))
        update(g, 1.07)
        self.assertEqual(g.straight_room(2.), (0., 0.))

    def request(self, now, lin=.30, ang=0., source='drive/mission', age=0., writers=1, managed=False):
        stamp = int((now - age) * 1e9)
        self.g.ros_command(source, lin, ang, stamp, now, age, writers, managed_nav2=managed)
        return self.g.check(now)

    def coast_nav2(self, source='drive/nav2'):
        speed = .30 if source == 'drive/nav2' else -.15
        self.assertEqual(self.request(1.01, speed, source=source, managed=True), (speed, 0.))
        self.g.track_ramp(speed, 0.)
        self.assertEqual(self.request(1.02, 0., source=source, managed=True), ZERO)

    def test_managed_nav2_handover_needs_fresh_feedback_and_new_command(self):
        for old, new, speed in [('drive/nav2', 'drive/behavior', -.15),
                                ('drive/behavior', 'drive/nav2', .30)]:
            with self.subTest(old=old):
                self.setUp()
                self.coast_nav2(old)
                self.assertEqual(self.request(1.04, speed, source=new, managed=True), ZERO)
                self.assertEqual(self.g.owner, old)
                self.assertFalse(self.g.paused)
                # The last wheel sample said stationary, but predates ramp-down.
                self.g.track_ramp(0., 0.)
                self.assertEqual(self.request(1.08, speed, source=new, managed=True), ZERO)
                self.g.sample('moving', True, 1.09)
                self.assertEqual(self.request(1.10, speed, source=new, managed=True), ZERO)
                self.g.sample('moving', False, 1.15)
                self.assertIsNone(self.g.owner)
                self.assertEqual(self.g.check(1.16), ZERO)
                # An unseen packet published during braking arrives late.
                self.assertEqual(self.request(1.18, speed, source=new, age=.05, managed=True), ZERO)
                self.assertEqual(self.request(1.2, speed, source=new, managed=True), (speed, 0.))
                self.assertEqual(self.g.owner, new)

    def test_coasting_after_initial_zero_waits_for_fresh_stop_and_new_request(self):
        for old, new, speed in [('drive/nav2', 'drive/behavior', -.15),
                                ('drive/behavior', 'drive/nav2', .30)]:
            self.setUp()
            self.coast_nav2(old)
            self.g.track_ramp(0., 0.)
            self.g.sample('moving', False, 1.05)
            self.assertFalse(self.g.armed)
            self.g.sample('moving', True, 1.06)
            self.assertEqual(self.request(1.07, speed, source=new, managed=True), ZERO)
            self.assertFalse(self.g.paused)
            self.assertEqual(self.request(1.13, speed, source=new, managed=True), ZERO)
            self.g.sample('moving', False, 1.15)
            self.assertEqual(self.g.check(1.16), ZERO)
            self.assertEqual(self.request(1.18, speed, source=new, age=.04, managed=True), ZERO)
            self.assertEqual(self.request(1.20, speed, source=new, managed=True), (speed, 0.))

    def test_standstill_wait_never_renews_or_clears_a_protective_stop(self):
        self.g.sample('moving', True, 1.01)
        self.request(1.02, -.15, source='drive/behavior', managed=True)
        deadline = self.g.until
        update(self.g, 1.31, moving=True)
        self.request(1.4, -.15, source='drive/behavior', managed=True)
        self.assertEqual(self.g.until, deadline)
        self.assertEqual(self.g.check(deadline), ZERO)
        self.assertEqual(self.g.reason, 'Command timed out')
        update(self.g, deadline+.01)
        self.assertEqual(self.request(deadline+.02, -.15, source='drive/behavior', managed=True), ZERO)
        self.assertTrue(self.g.paused)
        for name, value, reason in [('chassis', None, 'Waiting for chassis'),
                                    ('moving', None, 'Waiting for standstill'),
                                    ('power', 8, 'Pi thermal limit')]:
            self.setUp()
            self.g.sample('moving', True, 1.01)
            self.g.sample(name, value, 1.02)
            self.assertEqual(self.request(1.03, -.15, source='drive/behavior', managed=True), ZERO)
            self.assertTrue(self.g.paused)
            self.assertEqual(self.g.reason, reason)
        self.setUp()
        self.g.sample('moving', True, 1.01)
        self.request(1.03, -.15, source='drive/mission')
        self.assertTrue(self.g.paused)

    def test_failed_backup_zero_cannot_cancel_or_restart_a_coasting_goal(self):
        self.coast_nav2()
        self.request(1.04, 0., source='drive/behavior', managed=True)
        self.assertEqual(self.request(1.07, .3, source='drive/nav2', managed=True), ZERO)
        self.assertFalse(self.g.paused)
        self.g.track_ramp(0., 0.)
        self.g.sample('moving', False, 1.11)
        self.assertEqual(self.request(1.12, .3, source='drive/nav2', managed=True), (.3, 0.))

    def test_only_active_braking_can_outlast_one_command_interval(self):
        self.coast_nav2()
        for t in (1.1, 1.3, 1.5, 1.65):
            update(self.g, t, moving=True)
            self.assertEqual(self.request(t, -.15, source='drive/behavior', managed=True), ZERO)
            self.assertFalse(self.g.paused)
        self.g.track_ramp(0., 0.)
        deadline = self.g.until
        update(self.g, 1.8, moving=True)
        self.request(1.8, -.15, source='drive/behavior', managed=True)
        self.assertEqual(self.g.until, deadline)
        self.assertEqual(self.g.check(deadline), ZERO)
        self.assertEqual(self.g.reason, 'Command timed out')
        update(self.g, deadline+.01)
        self.request(deadline+.02, 0., source='drive/behavior', managed=True)
        self.assertTrue(self.g.paused)  # Nav2 cannot clear a managed protective stop.

    def test_lost_or_replayed_backup_does_not_keep_braking_alive(self):
        self.coast_nav2()
        self.request(1.1, -.15, source='drive/behavior', managed=True)
        deadline = self.g.until
        update(self.g, 1.4, moving=True)
        self.request(1.4, -.15, source='drive/behavior', age=.35, managed=True)
        self.assertEqual(self.g.until, deadline)
        self.assertEqual(self.g.check(deadline), ZERO)
        self.assertEqual(self.g.reason, 'Command timed out')

    def test_handover_preserves_exclusivity(self):
        for other, managed, writers in [('drive/behavior', False, 1), ('drive/behavior', True, 2),
                                        ('cmd_vel', True, 1), ('drive/mission', True, 1)]:
            with self.subTest(other=other, managed=managed, writers=writers):
                self.setUp()
                self.coast_nav2()
                self.request(1.04, -.15, source=other, managed=managed, writers=writers)
                self.assertEqual(self.g.reason, 'Other velocity source')
        for braking in (False, True):
            self.setUp()
            if braking:
                self.coast_nav2()
                self.request(1.04, -.15, source='drive/behavior', managed=True)
                self.request(1.06, .30, source='drive/nav2', managed=True)
            else:
                self.request(1.02, .30, source='drive/nav2', managed=True)
                self.request(1.04, -.15, source='drive/behavior', managed=True)
            self.assertEqual(self.g.reason, 'Other velocity source')

    def test_handover_protects_both_directions(self):
        self.coast_nav2()
        self.request(1.04, -.15, source='drive/behavior', managed=True)
        self.g.sample('laser_front', False, 1.06)
        self.assertEqual(self.g.reason, 'Front blocked')
        self.setUp()
        self.coast_nav2()
        self.request(1.04, -.15, source='drive/behavior', managed=True)
        self.g.track_ramp(0., 0.)
        self.g.sample('moving', False, 1.1)
        self.g.sample('laser_rear', False, 1.11)
        self.assertEqual(self.request(1.12, -.15, source='drive/behavior', managed=True), ZERO)
        self.assertEqual(self.g.reason, 'Rear blocked')

    def test_nav2_yaw_rate_to_per_side_offset(self):
        for base, gain in ((.175, 1.), (.210, 1.5)):
            self.g = Gate(TUNING, 'ros', wheel_base=base, nav2_steering_gain=gain)
            update(self.g, 1.)
            for i, yaw in enumerate((.10, -.10, 0., .4)):
                now = 1.03 + .05*i
                linear, offset = self.request(now, ang=yaw, source='drive/nav2')
                self.assertEqual(linear, .30)
                self.assertAlmostEqual(offset, yaw*base*gain/2)
                self.assertEqual(self.g.check(now+.01), (linear, offset))
                self.assertEqual(self.g.key, 'W')
            self.assertEqual(self.request(1.3, 0., source='drive/nav2'), ZERO)

    def test_external_straight_mission_respects_each_direction(self):
        self.g = Gate(SimpleNamespace(**{**vars(TUNING), 'SPEED_FORWARD':.15, 'SPEED_REVERSE':.12}), 'ros')
        update(self.g, 1.)
        self.assertEqual(self.request(1.02, .30), (.15, 0.))
        self.assertEqual(self.request(1.04, -.30), (-.12, 0.))
        self.assertEqual(self.request(1.06, .05), (.05, 0.))

    def test_nav2_gain_does_not_change_other_profiles(self):
        for source in ('cmd_vel', 'drive/mission', 'drive/behavior'):
            self.g = Gate(TUNING, 'ros', wheel_base=.175, nav2_steering_gain=2.)
            update(self.g, 1.)
            for i, (v, w) in enumerate(((.30, 0.), (.15, .10), (.15, -.10), (-.15, 0.))):
                self.assertEqual(self.request(1.02+i*.05, v, w, source), (v, w))

    def test_nav2_turn_and_stop_protection(self):
        self.g = Gate(TUNING, 'ros', wheel_base=.175, nav2_steering_gain=1.)
        update(self.g, 1.)
        self.assertAlmostEqual(self.request(1.02, .10, 1.5, 'drive/nav2')[1], .13125)
        self.assertEqual(self.g.key, 'Q')
        self.g.sample('rear', STOPS.lidar_rear-.01, 1.03)
        self.assertEqual(self.g.check(1.04), ZERO)
        self.assertTrue(self.g.paused)
        self.assertEqual(self.g.reason, 'Rear blocked')

    def test_invalid_nav2_calibration_fails_before_motor_setup(self):
        for bad in (0., -.1, float('inf'), float('nan')):
            for key in ('wheel_base', 'nav2_steering_gain'):
                with self.assertRaises(ValueError):
                    Gate(TUNING, 'ros', **{key: bad})
        with self.assertRaises(ValueError):
            Gate(TUNING, 'ros', wheel_base=.175, nav2_steering_gain=12.)

    def test_expiry_includes_time_on_the_wire(self):
        self.assertEqual(self.request(1.20, age=.20), (.30, 0.))
        update(self.g, 1.35)
        self.assertEqual(self.g.check(1.499), (.30, 0.))
        self.assertEqual(self.g.check(1.500), ZERO)
        self.assertEqual(self.g.reason, 'Command timed out')
        self.assertEqual(self.request(1.51), ZERO)
        self.assertEqual(self.request(1.52, 0.), ZERO)
        self.assertTrue(self.g.paused)  # no post-stop wheel feedback yet
        update(self.g, 1.55)
        self.request(1.56, 0.)
        self.assertFalse(self.g.armed)
        self.assertEqual(self.request(1.60, age=.1), ZERO)  # pre-reset packet
        self.assertEqual(self.request(1.61), (.30, 0.))

    def test_rear_lidar_cannot_be_cleared_by_sonar(self):
        self.assertEqual(self.request(1.01, -.30), (-.30, 0.))
        self.g.sample('laser_rear', False, 1.03)
        self.g.sample('sonar_front', True, 1.04)
        self.assertEqual(self.g.check(1.05), ZERO)
        self.assertFalse(self.g.rear_ok)
        self.assertEqual(self.g.reason, 'Rear blocked')
        update(self.g, 1.06)
        self.assertEqual(self.request(1.07, -.30), ZERO)
        self.request(1.08, 0.)
        self.assertEqual(self.request(1.09, -.30), (-.30, 0.))

    def test_lidar_clear_cannot_erase_front_sonar(self):
        self.g.sample('sonar_front', False, 1.01)
        self.g.sample('laser_front', True, 1.02)
        self.assertEqual(self.request(1.03), ZERO)
        self.assertEqual(self.g.reason, 'Front blocked')

    def test_global_safety_during_reversal_and_pivot(self):
        self.request(1.01, -.30)
        self.g.track_ramp(-.1, 0.)
        self.request(1.02, .3)
        self.g.sample('rear', STOPS.lidar_rear-.01, 1.03)
        self.assertTrue(self.g.paused)
        self.g.track_ramp(0., 0.)
        self.g.sample('moving', False, 1.04)
        self.request(1.05, 0.)
        self.assertEqual(self.request(1.06, 0., .25), ZERO)
        self.assertEqual(self.g.reason, 'Rear blocked')

    def test_neutral_releases_only_at_standstill(self):
        self.request(1.01)
        self.g.track_ramp(.1, 0.)
        self.request(1.02, 0.)
        self.assertEqual(self.g.owner, 'drive/mission')
        self.g.track_ramp(0., 0.)
        self.g.sample('moving', True, 1.03)
        self.assertTrue(self.g.armed)
        self.g.sample('moving', False, 1.04)
        self.assertFalse(self.g.armed)
        self.assertEqual(self.request(1.05, source='drive/nav2'), (.30, 0.))

    def test_conflict_and_other_source_neutral_do_not_restart_motion(self):
        self.request(1.01)
        self.assertEqual(self.request(1.02, source='cmd_vel'), ZERO)
        self.assertEqual(self.g.reason, 'Other velocity source')
        update(self.g, 1.60)
        self.request(1.61)
        self.request(1.62, 0., source='cmd_vel')
        self.assertTrue(self.g.paused)
        self.request(1.63, 0.)
        self.assertFalse(self.g.paused)
        self.assertEqual(self.request(1.64, source='cmd_vel'), (.30, 0.))
        self.assertEqual(self.request(1.65, source='cmd_vel', writers=2), ZERO)

    def test_invalid_commands_and_missing_sensor_fail_closed(self):
        for kwargs in ({'lin': float('nan')}, {'ang': float('inf')},
                       {'age': .5}, {'age': -1}, {'writers': 2}):
            with self.subTest(kwargs=kwargs):
                self.setUp()
                self.request(1.)
                self.assertEqual(self.request(1.02, **kwargs), ZERO)
                self.assertTrue(self.g.paused)
        self.setUp()
        self.g.sample('front', None, 1.01)
        self.assertEqual(self.request(1.02), ZERO)
        update(self.g, 1.03)
        self.assertEqual(self.request(1.04), ZERO)
        self.assertTrue(self.g.paused)

    def test_ros_input_in_manual_mode_cannot_drive(self):
        self.g = Gate(TUNING, 'manual')
        update(self.g, 1.)
        for t, key in [(1.01,'ARM'), (1.02,'W')]:
            self.g.receive([self.g.status(t)['ticket'],key],t)
        self.assertEqual(self.request(1.03), ZERO)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.reason, 'Other velocity source')

    def test_manual_packet_cannot_arm_ros_mode(self):
        self.g.receive([self.g.status(1.)['ticket'], 'ARM'], 1.01)
        self.assertFalse(self.g.armed)
        with self.assertRaises(RuntimeError):
            self.g.attach('console', True)
        with self.assertRaises(ValueError):
            Gate(TUNING, 'both')

    def test_pi_warnings_do_not_interrupt_or_renew_drive(self):
        for mode in ('manual', 'ros'):
            with self.subTest(mode=mode):
                g = self.g = Gate(TUNING, mode)
                update(g, 1.)
                g.sample('power', 0x50005, 1.01)
                self.assertTrue(g.status(1.01)['ready'])
                if mode == 'manual':
                    for t, key in [(1.02, 'ARM'), (1.03, 'W')]:
                        g.receive([g.status(t)['ticket'],key],t)
                else:
                    self.request(1.03)
                deadline = g.until
                for i, flags in enumerate((1, 2, 4, 7, 0x50000, 0x50005, 0xF0000, 0)):
                    now = 1.04 + i*.02
                    g.sample('power', flags, now)
                    self.assertEqual(g.check(now), (.30, 0.))
                    self.assertTrue(g.armed and not g.paused)
                    self.assertEqual(g.until, deadline)
                update(g, 1.40)
                g.sample('power', 0x50005, 1.51)
                self.assertEqual(g.check(deadline), ZERO)
                self.assertEqual(g.reason, 'Command timed out')
                g.sample('power', 0, 1.55)
                self.assertTrue(g.paused)

    def test_thermal_limit_and_missing_health_still_pause(self):
        for mode in ('manual', 'ros'):
            for flags in (8, 0x5000D, None):
                self.g = Gate(TUNING, mode)
                update(self.g, 1.)
                self.g.sample('power', 0x50000, 1.01)
                if mode == 'manual':
                    for t, key in [(1.02,'ARM'), (1.03,'W')]:
                        self.g.receive([self.g.status(t)['ticket'],key],t)
                else:
                    self.request(1.03)
                self.assertEqual(self.g.check(1.04), (.30, 0.))
                self.g.sample('power', flags, 1.05)
                self.assertEqual(self.g.check(1.06), ZERO)
                self.assertTrue(self.g.paused)
                self.assertEqual(self.g.reason, 'Waiting for Pi health' if flags is None else 'Pi thermal limit')

    def test_freshness_limits_are_independent(self):
        self.request(1.01)
        self.g.sample('front', 1., 1.10, age=.46)
        self.assertEqual(self.g.check(1.11), ZERO)
        self.assertEqual(self.g.reason, 'Waiting for front')
        self.setUp()
        self.g.sample('power', 0, 1.05, age=2.1)
        self.assertEqual(self.request(1.06), ZERO)
        self.assertEqual(self.g.reason, 'Waiting for Pi health')

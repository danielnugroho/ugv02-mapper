"""Replay real console decisions through both modes with fake I/O, entirely offline."""
from collections import deque
from itertools import product
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch


ROOT = Path(os.environ.get('UGV02_REPO_PATH', Path(__file__).resolve().parents[2]))
PKG = ROOT/'ugv_bot'/'src'/'ugv_bringup'
KEYS = 'WSADQE'


def twist():
    return NS(linear=NS(x=0.), angular=NS(z=0.))


def load_drivers():
    """No ROS runtime, serial device, terminal, motor controller or socket is opened."""
    stubs = {'rclpy': NS(), 'rclpy.node': NS(Node=object), 'serial': NS(),
             'geometry_msgs.msg': NS(Twist=twist, TransformStamped=NS, Quaternion=NS),
             'std_msgs.msg': NS(Bool=NS, Float32=NS, String=NS),
             'nav_msgs.msg': NS(Odometry=NS), 'sensor_msgs.msg': NS(Imu=NS),
             'tf2_ros': NS(TransformBroadcaster=NS),
             'ugv_bringup.utils.math_helpers': NS(euler_to_quaternion=None)}
    with patch.dict(sys.modules, stubs), patch.object(sys, 'path', [str(PKG), *sys.path]):
        from ugv_bringup import wasd_teleop
        from ugv_bringup import serial_bridge
        return wasd_teleop, serial_bridge


def console_targets(teleop):
    # Run the unedited teleop loop. A space produces its neutral Twist.
    keys = deque((KEYS.lower() + ' ').encode())
    sent = []
    node = NS(settings=None, publisher_=NS(publish=sent.append))
    noop = lambda *args: None
    fake = dict(sys=NS(stdin=NS(fileno=lambda: 0)), tty=NS(setraw=noop),
                termios=NS(TCSADRAIN=0, tcsetattr=noop), print=noop,
                select=NS(select=lambda *_: ([1], [], [])), rclpy=NS(ok=lambda: bool(keys)),
                os=NS(read=lambda *_: bytes([keys.popleft()])), time=NS(time=lambda: 1., sleep=noop))
    with patch.dict(vars(teleop), fake):
        teleop.WASDTeleop.run(node)
    assert len(sent) == len(KEYS) + 2  # neutral, then the final cleanup Twist
    return dict(zip([*KEYS, 'IDLE'], sent))


def motor(mod, mode):
    b = object.__new__(mod.UGVSerialBridge)  # Skip hardware setup.
    b.frames = []
    b.ser = NS(write=b.frames.append)
    b.front_clear = b.rear_clear = True
    b.heading_correction_enabled = False
    b.heading_min_speed = .05
    b.ramped_linear = b.ramped_angular = 0.
    b.tracks = mod.TrackDrive(mod.constants.HARDWARE, mod.PROTECTION)
    b.progress = (mod.TrackProgress(mod.PROTECTION), mod.TrackProgress(mod.PROTECTION))
    b.gate = mod.Gate(mod.constants, mode)
    b.manual = None
    b.pub_f = b.pub_r = b.pub_state = NS(publish=lambda _: None)
    b.get_logger = lambda: NS(info=lambda _: None)
    b.last_reason = ''
    return b


@unittest.skipUnless((PKG/'ugv_bringup'/'serial_bridge.py').is_file(),
                     'Set UGV02_REPO_PATH to a local ugv02-mapper checkout')
class StockParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        teleop, cls.mod = load_drivers()
        cls.commands = console_targets(teleop)

    def setUp(self):
        self.stock = motor(self.mod, 'ros')
        self.gui = motor(self.mod, 'manual')
        self.now = 10.
        self.mod.time = NS(monotonic=lambda: self.now)
        self.tick('ARM')

    def tick(self, intent, check=True):
        self.now += .05
        b, s = self.gui, self.stock
        g = b.gate
        for name, value in dict(power=0, chassis=12., moving=False, front=1., rear=1.,
                                laser_front=True, laser_rear=True, sonar_front=True,
                                left_sonar=1., right_sonar=1.).items():
            g.sample(name, value, self.now)
            s.gate.sample(name, value, self.now)
        if intent:
            g.receive([g.status(self.now)['ticket'], intent], self.now)
        b.send_motor_command()
        if check:
            cmd = self.commands['IDLE' if intent == 'ARM' else intent]
            s.gate.ros_command('cmd_vel', cmd.linear.x, cmd.angular.z,
                               int(self.now*1e9), self.now, 0.)
            s.send_motor_command()
            self.assertTrue(g.armed, g.reason)
            self.assertEqual((b.target_linear, b.target_angular), (s.target_linear, s.target_angular))
            self.assertEqual((b.ramped_linear, b.ramped_angular), (s.ramped_linear, s.ramped_angular))
            self.assertEqual(b.frames[-1], s.frames[-1], (intent, self.now))

    def test_behavior_server_plugins_are_one_writer(self):
        from yaml import safe_load
        nav = safe_load((PKG/'config'/'nav2_params.yaml').read_text())
        plugins = nav['behavior_server']['ros__parameters']['behavior_plugins']
        self.assertCountEqual(plugins, ['spin', 'backup', 'wait', 'drive_on_heading'])
        bridge = self.stock
        server = ('behavior_server', '/')
        plugin = NS(node_name=server[0], node_namespace=server[1], topic_type='geometry_msgs/msg/Twist')
        foreign = NS(node_name='teleop', node_namespace='/', topic_type=plugin.topic_type)
        bridge.get_namespace = lambda: '/'
        bridge.count_publishers = lambda topic: 3
        self.assertEqual(bridge.drive_writer_count('cmd_vel'), 3)
        expected_writers = [plugin]*len(plugins)
        for writers, nodes, expected in (
                (expected_writers, [server], 1),
                (expected_writers, [server, server], 0),
                (expected_writers[:-1], [server], 0),
                (expected_writers+[foreign], [server], 0),
                (expected_writers[:-1]+[foreign], [server], 0),
                ([foreign], [server], 0)):
            with self.subTest(writers=writers, nodes=nodes):
                bridge.get_publishers_info_by_topic = lambda topic: writers
                bridge.get_node_names_and_namespaces = lambda: nodes
                self.assertEqual(bridge.drive_writer_count('drive/behavior'), expected)

    def test_every_transition_and_release(self):
        for a, b in product(KEYS, repeat=2):
            with self.subTest(first=a, second=b):
                for intent in (a, b, 'IDLE'):
                    for _ in range(40):
                        self.tick(intent)
                self.assertEqual((self.gui.ramped_linear, self.gui.ramped_angular), (0., 0.))
        self.assertEqual(self.gui.frames, self.stock.frames)
        self.assert_protected_frames()

    def assert_protected_frames(self):
        limits = self.mod.PROTECTION
        previous = (0., 0.)
        for frame in self.gui.frames:
            data = json.loads(frame)
            current = data['L'], data['R']
            self.assertGreaterEqual(current[0] * current[1], 0.)
            for old, speed in zip(previous, current):
                self.assertLessEqual(abs(speed), limits.max_motor_command)
                self.assertGreaterEqual(old * speed, 0.)
                self.assertLessEqual(abs(speed) - abs(old), limits.track_accel / limits.control_rate_hz + .001)
            previous = current
        self.assertTrue(any(json.loads(frame)['L'] > 0 for frame in self.gui.frames))

    def test_one_sided_pivots_with_configured_caps(self):
        from dataclasses import replace
        for limit, expected in ((.5, .30), (.25, .25)):
            settings = replace(self.mod.PROTECTION, max_pivot_input=.15, max_motor_command=limit)
            with patch.object(self.mod, 'PROTECTION', settings):
                self.gui = motor(self.mod, 'manual')
                self.stock = motor(self.mod, 'ros')
                self.tick('ARM')
                for key, left, right in [('Q', 0., expected), ('E', expected, 0.)]:
                    commands = []
                    for _ in range(35):
                        self.tick(key)
                        frame = json.loads(self.gui.frames[-1])
                        commands.append((frame['L'], frame['R']))
                    self.assertEqual(commands[-1], (left, right))
                    for wheels, peak in zip(zip(*commands), (left, right)):
                        self.assertGreaterEqual(min(wheels), 0.)
                        self.assertEqual(max(wheels), peak)
                    for _ in range(35):
                        self.tick('IDLE')

    def test_explore_and_ordinary_g_write_the_same_wheel_commands(self):
        # Recovery, steering and ramp-down use the same motor mixer.
        ordinary, explore = motor(self.mod, 'ros'), motor(self.mod, 'ros')
        for bridge, survey in ((ordinary, None), (explore, NS(target=(0., 0.)))):
            bridge.mission = NS(supervisor=NS(survey=survey, nav_sent=True),
                                update=lambda now: None, explorer=None, slam={},
                                can_save_map=lambda now: False)
            bridge.gate.armed = True
            bridge.gate.front_ok = bridge.gate.rear_ok = True
            for command in ((.22, .03), (0., 0.), (-.15, -.01), (0., 0.)):
                bridge.gate.check = lambda now: command
                for _ in range(25):
                    self.now += .05
                    bridge.gate.inputs['moving'] = (self.now, False)
                    bridge.send_motor_command()
        self.assertEqual(ordinary.frames, explore.frames)
        self.assertTrue(any(json.loads(frame)['L'] < 0 for frame in explore.frames))

    def test_nav2_only_steering_at_the_motor_writer(self):
        # Same inputs, different units. Check actual serial frames, including
        # the direction of the differential and the final protective stop.
        for source, expected in [('drive/nav2', (.193, .207)),
                                 ('drive/mission', (.16, .24)),
                                 ('cmd_vel', (.16, .24))]:
            b = motor(self.mod, 'ros')
            g = b.gate = self.mod.Gate(self.mod.constants, 'ros',
                                       wheel_base=.175, nav2_steering_gain=2.)
            for sign in (1, -1):
                for _ in range(22):
                    self.now += .05
                    for name, value in self.gui.gate.inputs.items():
                        g.sample(name, value[1], self.now)
                    g.ros_command(source, .20, sign*.04, int(self.now*1e9), self.now, 0.)
                    b.send_motor_command()
                left, right = expected if sign > 0 else reversed(expected)
                self.assertEqual(json.loads(b.frames[-1]), {'T': 1, 'L': left, 'R': right})
            g.sample('front', .1, self.now)
            b.send_motor_command()
            self.assertEqual(json.loads(b.frames[-1]), {'T': 1, 'L': 0., 'R': 0.})

    def test_quick_turns_and_short_neutral_gaps(self):
        for key in 'WWWWWWWWWWWWA DDAAWWWS QQEEEEDW ASDS EQQ W ' * 3:
            self.tick('IDLE' if key == ' ' else key)
        self.assert_protected_frames()

    def telemetry(self, b, **fields):
        # Exercise bridge validation and stall handling, stopping before ROS odometry.
        class Clock:
            def __sub__(self, other):
                return NS(nanoseconds=50000000)
        b.get_clock = lambda: NS(now=Clock)
        b.last_time = b.prev_odl = None
        b.dist_scale = .01003
        packet = dict(T=1001, v=1200, L=0., R=0., odl=100, odr=100)
        b.process_telemetry(json.dumps({**packet, **fields}))

    def test_stall_brakes_both_tracks_and_held_key_cannot_rearm(self):
        b = self.gui
        for tick in range(35):
            self.tick('W', check=False)
            self.telemetry(b, odl=100 + tick, L=.2)
            if not b.gate.armed:
                break
        self.assertEqual(b.gate.reason, 'Suspected right track stall')
        self.assertFalse(b.gate.armed)
        b.send_motor_command()
        self.assertEqual(json.loads(b.frames[-1]), dict(T=1, L=0., R=0.))
        for _ in range(10):
            self.tick('W', check=False)
            self.assertFalse(b.gate.armed)
        self.tick('ARM', check=False)
        self.assertTrue(b.gate.armed)

    def test_stall_in_ros_requires_operator_and_managed_navigation_pauses(self):
        for managed in (False, True):
            b = motor(self.mod, 'ros')
            g = b.gate
            if managed:
                b.mission = NS(supervisor=NS(nav_sent=False), update=lambda now: None,
                               explorer=None, slam={}, can_save_map=lambda now: False)
            for tick in range(40):
                self.now += .05
                for name, (stamp, value) in self.gui.gate.inputs.items():
                    if name not in ('chassis', 'moving'):
                        g.sample(name, value, self.now)
                self.telemetry(b, odr=100 + tick)
                g.ros_command('drive/nav2', .2, 0., int(self.now*1e9), self.now, 0., managed_nav2=managed)
                b.send_motor_command()
                if g.paused:
                    break
            self.assertEqual(g.reason, 'Suspected left track stall')
            self.assertTrue(g.paused)
            self.assertEqual(json.loads(b.frames[-1]), dict(T=1, L=0., R=0.))
            self.now += .05
            self.telemetry(b)
            g.ros_command('drive/nav2', 0., 0., int(self.now*1e9), self.now, 0., managed_nav2=managed)
            self.assertTrue(g.paused)

    def test_invalid_encoder_and_missing_feedback_brake_without_a_stall(self):
        self.tick('W')
        b = self.gui
        stamp = b.gate.inputs['chassis']
        self.telemetry(b, T=1002)
        self.assertEqual(b.gate.inputs['chassis'], stamp)
        self.telemetry(b, odl=float('nan'))
        self.assertEqual(b.gate.reason, 'Waiting for chassis')
        self.assertIsNone(b.gate.get('moving', self.now))
        b.send_motor_command()
        self.assertEqual(json.loads(b.frames[-1]), dict(T=1, L=0., R=0.))

    def test_one_delayed_zero_releases_nav2_before_command_expiry(self):
        b = self.stock
        g = b.gate
        for tick in range(42):
            self.now += .05
            for name, (_, value) in self.gui.gate.inputs.items():
                g.sample(name, bool(b.ramped_linear) if name == 'moving' else value, self.now)
            if tick <= 30:
                speed = .30 if tick < 30 else 0.
                g.ros_command('drive/nav2', speed, 0., int((self.now-.04)*1e9), self.now, .04)
            b.send_motor_command()
            if tick == 29:
                self.assertEqual(b.ramped_linear, self.mod.PROTECTION.max_motor_command)
            self.assertFalse(g.paused, g.reason)
        self.assertEqual(b.ramped_linear, 0.)
        self.assertIsNone(g.owner)

    def test_chassis_silence_stops_even_with_a_live_operator(self):
        b = self.gui
        g = b.gate
        self.tick('W')
        for _ in range(11):
            self.now += .05
            for name, (_, value) in list(g.inputs.items()):
                if name not in ('chassis', 'moving'):
                    g.sample(name, value, self.now)
            g.receive([g.status(self.now)['ticket'], 'W'], self.now)
            b.send_motor_command()
        self.assertEqual(g.reason, 'Waiting for chassis')
        self.assertEqual(json.loads(b.frames[-1]), dict(T=1, L=0., R=0.))
        self.telemetry(b)
        self.assertTrue(g.paused)

    def test_lock_and_timeout_during_ramp(self):
        for stop in ('STOP', 'BRAKE', None):
            for _ in range(15):
                self.tick('W')
            self.tick('IDLE')
            self.assertGreater(self.gui.ramped_linear, 0.)
            if not stop:
                # A silent controller with local sensor updates at 20 Hz.
                for _ in range(9):
                    self.tick(None, check=False)
                    self.assertFalse(self.gui.gate.paused)
                self.now = self.gui.gate.until - .05
            self.tick(stop, check=False)
            if not stop:
                self.assertEqual(self.gui.gate.reason,'Command timed out')
            self.assertEqual(self.gui.gate.armed, stop != 'STOP')
            self.assertEqual(self.gui.gate.paused, stop != 'STOP')
            self.assertEqual((self.gui.ramped_linear, self.gui.ramped_angular), (0., 0.))
            self.assertEqual(self.gui.frames[-1], self.stock.frames[0])
            self.stock = motor(self.mod, 'ros')
            self.tick('ARM' if stop == 'STOP' else 'NEUTRAL', check=False)
            self.tick('IDLE')

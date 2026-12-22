"""Replay real console decisions through both bridges with fake I/O, entirely offline."""
from collections import deque
from itertools import product
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from drive_policy import Gate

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
        import manual_bridge
        return wasd_teleop, manual_bridge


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


def motor(cls):
    b = object.__new__(cls)  # Skip hardware setup.
    b.frames = []
    b.ser = NS(write=b.frames.append)
    b.front_clear = b.rear_clear = True
    b.heading_correction_enabled = False
    b.heading_min_speed = .05
    b.ramped_linear = b.ramped_angular = 0.
    return b


@unittest.skipUnless((PKG/'ugv_bringup'/'serial_bridge.py').is_file(),
                     'Set UGV02_REPO_PATH to a local ugv02-mapper checkout')
class StockParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        teleop, cls.mod = load_drivers()
        cls.commands = console_targets(teleop)

    def setUp(self):
        self.stock = motor(self.mod.UGVSerialBridge)
        b = self.gui = motor(self.mod.ManualBridge)
        b.gate = Gate(self.mod.constants)
        b.manual_twist = twist()
        b.peer = None
        b.poll = lambda: None
        b.pub_f = b.pub_r = NS(publish=lambda _: None)
        self.now = 10.
        self.mod.time = NS(monotonic=lambda: self.now)
        self.tick('ARM')

    def tick(self, intent, check=True):
        self.now += .05
        b, s = self.gui, self.stock
        g = b.gate
        for name, value in dict(chassis=12., moving=False, front=1., rear=1.,
                                laser_front=True, laser_rear=True, sonar_front=True,
                                left_sonar=1., right_sonar=1.).items():
            g.sample(name, value, self.now)
        if intent:
            g.receive([g.status(self.now)['ticket'], intent], self.now)
        b.send_motor_command()
        if check:
            s.cmd_callback(self.commands['IDLE' if intent == 'ARM' else intent])
            s.send_motor_command()
            self.assertTrue(g.armed, g.reason)
            self.assertEqual((b.target_linear, b.target_angular), (s.target_linear, s.target_angular))
            self.assertEqual((b.ramped_linear, b.ramped_angular), (s.ramped_linear, s.ramped_angular))
            self.assertEqual(b.frames[-1], s.frames[-1], (intent, self.now))

    def test_every_transition_and_release(self):
        for a, b in product(KEYS, repeat=2):
            with self.subTest(first=a, second=b):
                for intent in (a, b, 'IDLE'):
                    for _ in range(40):
                        self.tick(intent)
                self.assertEqual((self.gui.ramped_linear, self.gui.ramped_angular), (0., 0.))
        self.assertEqual(self.gui.frames, self.stock.frames)

    def test_quick_turns_and_short_neutral_gaps(self):
        for key in 'WWWWWWWWWWWWA DDAAWWWS QQEEEEDW ASDS EQQ W ' * 3:
            self.tick('IDLE' if key == ' ' else key)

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
            self.stock = motor(self.mod.UGVSerialBridge)
            self.tick('ARM' if stop == 'STOP' else 'NEUTRAL', check=False)
            self.tick('IDLE')

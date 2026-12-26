"""Exercise the terminal file parser without loading ROS or opening devices."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch


class TerminalSpeeds(unittest.TestCase):
    def setUp(self):
        stubs = {
            'rclpy': NS(), 'rclpy.node': NS(Node=object), 'rclpy.action': NS(ActionClient=object),
            'rclpy.callback_groups': NS(MutuallyExclusiveCallbackGroup=object),
            'geometry_msgs.msg': NS(Twist=object, PoseStamped=object, Quaternion=object),
            'nav_msgs.msg': NS(Odometry=object), 'action_msgs.msg': NS(GoalStatus=object),
            'nav2_msgs.action': NS(NavigateToPose=object),
        }
        with patch.dict(sys.modules, stubs):
            from ugv_bringup.mission_executor import MissionExecutor
        self.executor = object.__new__(MissionExecutor)
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'plan.txt'

    def test_inline_comments_and_reverse(self):
        self.path.write_text('# Example\nS:0.05 # approach\nD:-1 # back\nR:2\n')
        commands, repeat = self.executor.parse_mission_file(self.path)
        self.assertEqual(commands, [dict(type='SPEED', value=.05), dict(type='DRIVE', value=-1.)])
        self.assertEqual(repeat, 2)

    def test_invalid_ceiling_cannot_be_skipped(self):
        for value in ('', 'bad', '-0.1', '0', '0.0000001', '1.1', 'nan', 'inf'):
            self.path.write_text(f'D:1\ns:{value}\nD:1\n')
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'Line 2'):
                self.executor.parse_mission_file(self.path)

"""Shared schema, immutable factory calibration and next-launch semantics."""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from ugv_bringup.hardware_profile import (Library, ORIGINAL, Profile, decode, encode, validate)
from ugv_bringup.profile_store import SNAPSHOT, launch_settings, publish_running, running


def request(lib, op, p, previous=None):
    return lib.request(dict(op=op, profile=p._asdict(),
                            previous=previous._asdict() if previous else None))


class Profiles(unittest.TestCase):
    def test_nav_and_explore_share_one_protected_radius(self):
        from ugv_bringup.frontiers import SETTINGS
        from yaml import safe_load
        nav = safe_load((Path(__file__).resolve().parents[1]/'config/nav2_params.yaml').read_text())
        for p, radius in ((ORIGINAL, .23), (self.p, .31), (self.p._replace(robot_radius=.14), .23)):
            _, params, env = launch_settings(p)
            self.assertEqual(float(params['robot_radius']), radius)
            self.assertEqual(SETTINGS.for_radius(p.robot_radius).minimum_clearance, radius)
            self.assertEqual(json.loads(env[SNAPSHOT])['robot_radius'], p.robot_radius)
        for name in ('global_costmap', 'local_costmap'):
            settings = nav[name][name]['ros__parameters']
            self.assertEqual(settings['robot_radius'], .23)
            self.assertEqual(settings['inflation_layer']['inflation_radius'], .50)

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.lib = Library(self.root)
        self.p = ORIGINAL._replace(name='Second rover', speed_reverse=.17, speed_forward=.22,
                                   wheel_base=.24, dist_scale=.005, nav2_steering_gain=1.4,
                                   robot_radius=.26, desired_linear_vel=.21, accel_limit_linear=.35)

    def test_preserved_617fa67(self):
        self.assertEqual(ORIGINAL, Profile(
            1, 'UGV02 Original', .30,.30,.15,.10,.25,.50,.30,
            .03,.15,.10,1.5,90.,.05,.03,.25,60.,
            .175,.01003,.18,2.,.30,.15,.8,3.,.25,1.5,.25))
        self.assertEqual(self.lib.selected(), ORIGINAL)
        self.assertEqual(self.lib.profiles(), [ORIGINAL])
        self.assertEqual(validate(decode(encode(ORIGINAL))), ORIGINAL)
        with self.assertRaises(ValueError):
            request(self.lib, 'save', ORIGINAL, ORIGINAL)

    def test_invalid_data_never_writes(self):
        for change in (dict(speed_forward=True), dict(name='../escape'), dict(version=2),
                       dict(name='ugv02 original'), dict(name=ORIGINAL.name),
                       dict(speed_pivot=.401), dict(arc_angular=.15),
                       dict(turn_tolerance_deg=8, turn_slow_zone_deg=5),
                       dict(drive_tolerance=.16), dict(dist_scale=0),
                       dict(robot_radius=.08), dict(min_approach_linear_velocity=.3),
                       dict(nav2_steering_gain=float('nan')), dict(lookahead_time=float('inf')),
                       dict(accel_limit_angular=-1), dict(lease=100), dict(chassis_cutoff=1)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.lib.request(dict(op='save',profile=dict(self.p._asdict(), **change), previous=None))
        self.assertEqual(list(self.root.iterdir()), [])
        with self.assertRaises(ValueError):
            decode('{"name":"a","name":"b"}')

    def test_snapshots_stale_updates_and_rollback(self):
        request(self.lib,'save',self.p)
        self.assertEqual(self.lib.selected(), ORIGINAL)
        request(self.lib,'select',self.p,ORIGINAL)
        changed = self.p._replace(arc_linear=.18)
        request(self.lib,'save',changed,self.p)
        self.assertEqual(Library(self.root).selected(), self.p)
        for op, p, previous in [('save',self.p,self.p),('select',changed,ORIGINAL),
                                ('select',self.p,self.p),('save',changed,None)]:
            with self.assertRaises(ValueError):
                request(self.lib,op,p,previous)
        request(self.lib,'select',changed,self.p)
        self.assertEqual(self.lib.selected(),changed)
        request(self.lib,'select',ORIGINAL,changed)
        self.assertEqual(self.lib.selected(),ORIGINAL)
        self.lib.selection.write_text('{}')
        with self.assertRaises(ValueError):
            self.lib.selected()

    def test_running_disappears_on_exit(self):
        path = self.root/'running.yaml'
        self.assertIsNone(running(path))
        with publish_running(self.p,path):
            self.assertEqual(running(path),self.p)
            with self.assertRaises(BlockingIOError):
                publish_running(ORIGINAL,path)
        self.assertIsNone(running(path))

    def test_custom_snapshot_reaches_controller_and_missions(self):
        bridge, nav, env = launch_settings(self.p)
        self.assertEqual(bridge,dict(wheel_base=.24,dist_scale=.005,nav2_steering_gain=1.4))
        self.assertEqual(nav['robot_radius'],'0.31')
        self.assertEqual(nav['desired_linear_vel'],'0.21')
        self.assertEqual(nav['Retrace.desired_linear_vel'], '0.1')
        _, slow, _ = launch_settings(self.p._replace(speed_reverse=.04))
        self.assertEqual(slow['Retrace.desired_linear_vel'], '0.04')
        self.assertEqual(slow['Retrace.min_approach_linear_velocity'], '0.04')
        self.assertEqual(slow['Retrace.regulated_linear_scaling_min_speed'], '0.04')
        from ugv_bringup.frontiers import SETTINGS
        self.assertEqual(SETTINGS.for_radius(self.p.robot_radius).minimum_clearance, .31)
        self.assertAlmostEqual(SETTINGS.for_radius(self.p.robot_radius).travel_clearance, .38)
        self.assertEqual(validate(json.loads(env[SNAPSHOT])), self.p)
        code = """
from ugv_bringup import mission_motion as motion
from ugv_bringup.drive_policy import teleop_profiles, LEASE
from ugv_bringup.utils import constants as c
assert c.ACCEL_LIMIT_LINEAR == .35 and LEASE == .5
assert teleop_profiles(c)['S'] == (-.17, 0.)
assert teleop_profiles(c)['W'] == (.22, 0.)
assert motion.straight(1., False, c.SPEED_FORWARD) == (.22,0.)
assert motion.straight(1., True, c.MISSION_SPEED_LIMIT) == (-.17,0.)
assert motion.straight(1., False, .9) == (.22,0.)
assert motion.straight(1., True, .9) == (-.17,0.)
assert motion.straight(.09, True, .05) == (-.05,0.)
assert motion.straight(.09, False, .05) == (.05,0.)
assert motion.turn(95., 1) == (.15,.1)
"""
        subprocess.run([sys.executable, '-B', '-c', code], env={**os.environ, **env}, check=True)

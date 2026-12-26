"""No ROS runtime, network or real map directory required."""
from array import array
import base64
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
import zlib

import yaml

from ugv_bringup import drive_relay, map_store as maps


class Snapshots(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)/'library'
        self.origin = NS(position=NS(x=-.5, y=-.5), orientation=NS(x=0., y=0., z=0., w=1.))
        self.grid = NS(header=NS(frame_id='map'),
                       info=NS(width=3, height=2, resolution=.5, origin=self.origin),
                       data=array('b', [0, -1, 100, 100, 0, -1]))
        self.choice = dict(mode='continue', name='Test room', pose=[0, 0, 0])

    def capture(self, prefix):
        prefix.with_suffix('.data').write_bytes(b'data')
        prefix.with_suffix('.posegraph').write_bytes(b'graph')
        return self.grid

    def test_save_and_preview_match_ros_rows_and_preserve_unknown_cells(self):
        maps.save('Test room', self.capture, self.root)
        folder = self.root/'Test room'
        self.assertTrue((self.root/'COLCON_IGNORE').is_file())
        self.assertEqual((folder/'map.pgm').read_bytes(), b'P5\n3 2\n255\n'+bytes([0,254,205,254,205,0]))
        meta = yaml.safe_load((folder/'map.yaml').read_text())
        self.assertLess(meta['free_thresh'], 1.-205/255)
        self.assertGreater(meta['occupied_thresh'], 1.-205/255)
        *geom, payload = maps.preview('Test room', self.root)
        self.assertEqual(geom, [3, 2, .5, -.5, -.5, 0.])
        self.assertEqual(zlib.decompress(base64.b64decode(payload)), bytes(self.grid.data))
        with self.assertRaisesRegex(ValueError, 'already exists'):
            maps.save('Test room', self.fail, self.root)
        (self.root/'.saving-partial').mkdir()
        with patch.object(maps, 'FOLDER', self.root), patch('ugv_bringup.drive_relay.active_launch') as active:
            active.return_value = False
            self.assertEqual(maps.request({'op':'list'}), dict(names=['Test room'], active=False))
            active.return_value = True
            self.assertEqual(maps.request({'op':'list'}), dict(names=[], active=True))

    def test_three_launch_modes(self):
        self.assertEqual(maps.slam_settings({'mode':'new'}, self.root),
                         ('sync_slam_toolbox_node', {'mode':'mapping'}))
        maps.save('Test room', self.capture, self.root)
        for mode in ('continue', 'localize'):
            node, params = maps.slam_settings(dict(self.choice, mode=mode), self.root)
            self.assertEqual(node, ('sync' if mode == 'continue' else 'localization')+'_slam_toolbox_node')
            self.assertEqual(params['mode'], 'mapping' if mode == 'continue' else 'localization')
            self.assertEqual(params['map_file_name'], str(self.root/'Test room'/'graph'))
            self.assertFalse(params['map_start_at_dock'])
            self.assertTrue(all(type(x) is float for x in params['map_start_pose']))
            self.assertEqual(params['map_start_pose'], [0., 0., 0.])
            if mode == 'localize':
                self.assertFalse(params['use_map_saver'])

    def test_launch_started_while_choosing_a_map(self):
        with patch.object(drive_relay, 'ROOT') as runtime, patch.object(
                drive_relay, 'active_launch', return_value=True), patch.object(
                drive_relay.socket, 'socket') as sock, patch.object(drive_relay.subprocess, 'Popen') as run:
            runtime.is_symlink.return_value = False
            runtime.stat.return_value = NS(st_uid=0, st_mode=0o700)
            runtime.__truediv__.return_value = self.root.parent/'start.lock'
            with self.assertRaisesRegex(RuntimeError, 'already started'):
                drive_relay.connect(True, 'fake.sock', 'manual', self.choice)
            sock.assert_not_called()
            run.assert_not_called()
            self.assertIs(drive_relay.connect(False, 'fake.sock', 'manual'), sock.return_value)
            run.assert_not_called()

    def test_invalid_load_never_becomes_a_new_map(self):
        with self.assertRaises(ValueError):
            maps.slam_settings(self.choice, self.root)
        maps.save('Test room', self.capture, self.root)
        for pose in ([0., -.3, 0.], [-.25, .2, .1], [.5, .5, 0.], [0,0,math.inf],
                     [0,0,4], [0,0], [0,True,0], [-.501,-.25,0]):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                maps.slam_settings(dict(self.choice, pose=pose), self.root)
        for params in (None, {}, dict(self.choice, mode='new'), dict(self.choice, name='../test')):
            with self.assertRaises(ValueError):
                maps.slam_settings(params, self.root)
        (self.root/'Test room'/'graph.data').write_bytes(b'changed')
        with self.assertRaisesRegex(ValueError, 'changed'):
            maps.slam_settings(self.choice, self.root)

    def test_rotated_map_and_heading(self):
        self.origin.orientation.z = self.origin.orientation.w = math.sqrt(.5)
        maps.save('Test room', self.capture, self.root)
        pose = [-1.25, .25, -math.pi/2]
        _, params = maps.slam_settings(dict(self.choice, pose=pose), self.root)
        self.assertEqual(params['map_start_pose'], pose)

    def test_no_partial_saves_or_path_names(self):
        for name in ('', 'a/b', 'x ', '..', '/map', 'a;exit', 'a'*49, 'room\n', None):
            with self.assertRaises(ValueError):
                maps.save(name, self.fail, self.root)
        with self.assertRaisesRegex(ValueError, 'Incomplete'):
            maps.save('Missing files', lambda prefix: self.grid, self.root)
        self.grid.header.frame_id = 'odom'
        with self.assertRaisesRegex(ValueError, 'usable SLAM'):
            maps.save('Invalid frame', self.capture, self.root)
        self.assertEqual(list(self.root.iterdir()), [self.root/'COLCON_IGNORE'])
        (self.root/'Link').symlink_to(self.root)
        with self.assertRaises(ValueError):
            maps.read_grid('Link', self.root)
        with self.assertRaises(ValueError):
            maps.save('Link', self.fail, self.root)

"""Synthetic ROS grids and the live map panel, without a rover or network."""
import base64
import os
import time
import unittest
from unittest.mock import patch
import zlib

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt6.QtCore import QPointF
from PyQt6.QtWidgets import QApplication

from console import Console
from live import FrontierOverlay, ssh_args

APP = QApplication.instance() or QApplication([])


def grid(rows, resolution=.1, origin=(0., 0., 0.)):
    # As on /map, the first row is at the bottom.
    raw = bytes({'.': 0, '#': 100, '?': 255, '~': 50}[c] for row in rows for c in row)
    return [len(rows[0]), len(rows), resolution, *origin, base64.b64encode(zlib.compress(raw)).decode()]


HALL = ['?'*4 + '.'*33 + '?'*4]*17  # odd row width exercises QImage padding
POSE = (2.05, .85, 0.)
MANUAL = {'mode':'manual', 'slam':{'mode':'new'}, 'frontiers':'manual'}


class PreviewTests(unittest.TestCase):
    def test_read_only_observer_and_invalid_points(self):
        command = ssh_args('unused.invalid','ros')[-1]
        self.assertIn('/ugv/frontiers',command)
        self.assertNotIn('create_publisher',command)
        for edges in ([[float('nan'),0]], [[1]], [[0,0]]*4097):
            with self.assertRaises(ValueError):
                FrontierOverlay.decode(dict(stamp=1, mode='survey', message='', edges=edges, goals=[]))

    def test_only_matching_grid_mode_and_live_pose_show_the_onboard_result(self):
        with patch('live.Reader.open'), patch('video.Camera.open'):
            w = Console('unused.invalid')
            self.addCleanup(w.close)
            w.timer.stop()
            w.connect_live()
            f = w.live
            hints = dict(stamp=42, mode='manual', message='', edges=[[3.65,.85]], goals=[[3.35,.85]])
            f.accept('ros', dict(sent=time.time(), grid=grid(HALL), pose=POSE, grid_stamp=41,
                                 drive_state=MANUAL, frontiers=hints))
            self.assertIsNone(f.overlay()[1])
            f.accept('ros', dict(sent=time.time(), grid_stamp=42))
            self.assertEqual(f.overlay()[1].goals, hints['goals'])
            for full in ('', 'map'):
                w.full = full
                w.grab()
                self.assertIn('frontiers', w.zones)
                tx, ty, scale = w.map_transform
                self.assertEqual(w.target(QPointF(tx+3.35*scale, ty-.85*scale)), 'map_body')
            w.action('frontiers')
            self.assertIsNone(f.overlay()[1])
            w.action('frontiers')
            for state in [dict(MANUAL, mode='mission'), dict(MANUAL, slam=dict(mode='localize'))]:
                f.accept('ros', dict(sent=time.time(), drive_state=state))
                w.grab()
                self.assertNotIn('frontiers', w.zones)
            state = dict(mode='mission', slam=dict(mode='continue'),frontiers='survey', explore_goal=[2.9,.85])
            f.accept('ros', dict(sent=time.time(), drive_state=state))
            self.assertEqual(f.overlay(), ('survey',None,[2.9,.85]))
            f.accept('ros', dict(sent=time.time(), frontiers=dict(hints,mode='survey')))
            self.assertIsNotNone(f.overlay()[1])
            w.grab()
            f.values['pose'] = (time.monotonic()-2., POSE)
            self.assertEqual(f.overlay(), ('survey',None,None))
            f.expire('ros')
            self.assertEqual(f.overlay(), ('',None,None))

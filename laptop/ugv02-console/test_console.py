"""Offline tests. These never contact a rover, even when UGV_HOST is set."""
import math
import os
import shutil
import subprocess
import time
import unittest
from unittest.mock import patch
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt6.QtCore import QEvent, QPointF, Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication

from console import Console
from model import NAV2_TEST, PROFILES, Rover, battery_pct
from instruments import DIRECTIONS
from video import Camera, FRAME_BYTES, ffmpeg_args

APP = QApplication.instance() or QApplication([])
LEFT = Qt.MouseButton.LeftButton


class ModelTest(unittest.TestCase):
    def test_pack_conversion(self):
        self.assertEqual([battery_pct(v) for v in (8, 9, 11.95, 11.63, 12.6, 13)], [0, 0, 82, 73, 100, 100])

    def test_sonar_block(self):
        r = Rover(obstacle=True)
        for k in 'WADQE':
            r.key = k
            self.assertEqual(r.command, (0., 0.))
        r.key = 'S'
        self.assertEqual(r.command, (-.30, 0.))
        r.advance(.4)
        self.assertEqual(r.key, '')

    def test_lidar_block_and_reverse(self):
        r = Rover(x=2.9, y=1.0, yaw=0., key='W')
        for _ in range(60):
            r.advance(.05)
        self.assertTrue(r.front_block)
        self.assertEqual(r.command, (0., 0.))
        self.assertGreater(r.ranges[0], .30)
        r.key = 'S'
        r.advance(.1)
        self.assertFalse(r.front_block)
        r = Rover(x=3.14, y=1.0, yaw=math.pi, key='S')
        self.assertTrue(r.rear_block)
        self.assertEqual(r.command, (0., 0.))

    def test_route(self):
        r = Rover(path=NAV2_TEST, playing=True)
        for _ in range(1500):
            r.advance(.05)
        self.assertFalse(r.playing)
        self.assertAlmostEqual(math.hypot(r.x, r.y), 0.)
        self.assertEqual(r.step, 6)


class UITest(unittest.TestCase):
    def setUp(self):
        self.w = Console('rover.invalid')
        self.w.timer.stop()
        self.w.show()
        self.w.activateWindow()
        APP.processEvents()
        self.r = self.w.rover

    def tearDown(self):
        self.w.close()
        APP.processEvents()

    def pos(self, x, y):
        return (QPointF(x, y)*self.w.scale+self.w.offset).toPoint()

    def click(self, name):
        w = self.w
        APP.processEvents()
        self.assertIn(name, w.zones)
        center = w.zones[name][0].center()
        self.assertEqual(w.target(center), name)
        QTest.mouseClick(w, LEFT, pos=self.pos(center.x(), center.y()))
        APP.processEvents()

    def test_shortcuts(self):
        self.assertFalse(self.w.photo.isNull())
        for letter, (_, v, z) in PROFILES.items():
            key = Qt.Key(ord(letter))
            QTest.keyPress(self.w, key)
            self.assertEqual(self.r.command, (v, z))
            QTest.keyRelease(self.w, key)
            self.assertEqual(self.r.command, (0., 0.))
        QTest.keyPress(self.w, Qt.Key.Key_W)
        APP.sendEvent(self.w, QEvent(QEvent.Type.WindowDeactivate))
        self.assertEqual(self.r.command, (0., 0.))
        QTest.keyRelease(self.w, Qt.Key.Key_W)

    def test_stick(self):
        for width, height in ((1440, 900), (1280, 720), (1024, 768), (1920, 1080)):
            self.w.resize(width, height)
            APP.processEvents()
            cx, cy, radius = self.w.stick
            for key, a in DIRECTIONS.items():
                t = math.radians(a)
                start = self.pos(cx, cy)
                end = self.pos(cx+math.cos(t)*radius*.9, cy+math.sin(t)*radius*.9)
                QTest.mousePress(self.w, LEFT, pos=start)
                QTest.mouseMove(self.w, end)
                self.assertEqual(self.r.key, key)
                QTest.mouseRelease(self.w, LEFT, pos=end)
                self.assertEqual(self.r.key, '')

    def test_stop(self):
        QTest.keyPress(self.w, Qt.Key.Key_W)
        QTest.keyClick(self.w, Qt.Key.Key_Space)
        QTest.keyRelease(self.w, Qt.Key.Key_W)
        self.assertTrue(self.r.latched)
        self.assertEqual(self.r.command, (0., 0.))
        QTest.keyPress(self.w, Qt.Key.Key_S)
        self.assertEqual(self.r.command, (0., 0.))
        QTest.keyRelease(self.w, Qt.Key.Key_S)
        self.click('resume')
        self.assertFalse(self.r.latched)
        self.assertEqual(self.r.command, (0., 0.))
        self.click('stop')
        self.assertTrue(self.r.latched)

    def test_missions(self):
        self.click('goal')
        tx, ty, k = self.w.map_transform
        QTest.mouseClick(self.w, LEFT, pos=self.pos(tx+k, ty-k))
        APP.processEvents()
        self.assertEqual(len(self.r.path), 1)
        self.click('preview')
        self.assertTrue(self.r.playing)
        self.click('abort')
        self.click('test_route')
        self.assertEqual(self.r.path, NAV2_TEST)
        self.click('preview')
        self.click('Drive')
        QTest.keyPress(self.w, Qt.Key.Key_W)
        self.assertTrue(self.r.playing)
        self.assertFalse(self.r.key)
        QTest.keyRelease(self.w, Qt.Key.Key_W)
        self.click('stop')
        self.assertFalse(self.r.playing)

    def test_session(self):
        self.click('health_detail')
        self.click('preflight')
        self.assertIn('checks passed', self.r.log[-1][2])
        self.click('low_power')
        self.click('preflight')
        self.assertEqual(self.r.log[-1][1], 'Warning')
        self.click('obstacle')
        self.click('core')
        self.assertFalse(self.r.slam)
        self.click('Drive')
        self.assertNotIn('goal', self.w.zones)
        self.assertTrue(self.r.front_block)
        self.click('Session')
        self.click('run')
        self.assertFalse(self.r.running)
        self.click('run')
        self.assertTrue(self.r.running)
        self.click('reset')
        self.assertFalse(self.w.rover.undervolt)
        self.assertTrue(self.w.rover.slam)

    def test_map_layers_and_panels(self):
        self.click('zoom_in')
        self.assertGreater(self.w.zoom, 1)
        self.click('centre')
        self.assertEqual(self.w.zoom, 1)
        self.click('layers')
        self.click('layer_Grid')
        self.assertFalse(self.w.layers['Grid'])
        for key in ('map', 'camera'):
            self.click('expand_'+key)
            self.assertEqual(self.w.full, key)
            QTest.keyClick(self.w, Qt.Key.Key_Escape)
            self.assertFalse(self.w.full)
        self.click('keys')
        self.click('dismiss_x')
        self.click('details')
        self.click('dismiss_x')
        self.click('sim_info')
        self.click('go_session')
        self.assertEqual(self.w.tab, 'Session')

    def test_camera_simulation_interlock(self):
        self.assertIsNone(self.w.camera.proc)
        self.click('source')
        with patch('video.shutil.which', return_value=None):
            self.click('cam_live')
        self.assertEqual(self.w.camera.state, 'failed')
        self.assertTrue(self.r.observing)
        QTest.keyPress(self.w, Qt.Key.Key_W)
        self.assertEqual(self.r.command, (0., 0.))
        QTest.keyRelease(self.w, Qt.Key.Key_W)
        self.click('cam_sample')
        self.assertFalse(self.r.observing)
        self.assertTrue(self.r.manual)


class CameraTest(unittest.TestCase):
    def test_low_delay_options_apply_to_input_and_output(self):
        args = ffmpeg_args('ugv02.local')
        i = args.index('-i')
        self.assertEqual(args[i+1], 'rtsp://ugv02.local:8554/cam')
        for opts in (args[:i], args[i+2:]):
            self.assertEqual(opts[opts.index('-threads:v')+1], '1')
        self.assertIn('+low_delay', args[:i])
        self.assertEqual(args[args.index('-fps_mode')+1], 'passthrough')
        self.assertEqual(args[args.index('-flush_packets')+1], '1')
        with self.assertRaises(ValueError):
            ffmpeg_args('invalid/path')

    @unittest.skipUnless(shutil.which('ffmpeg'), 'Optional FFmpeg unavailable')
    def test_h264_first_frame_without_waiting_for_future_video(self):
        # A short burst, followed by an open but silent pipe. A decoder
        # buffering a second at 15 fps will never output its first frame.
        exe = shutil.which('ffmpeg')
        encoders = subprocess.check_output([exe,'-hide_banner','-encoders'],timeout=5)
        if b' libx264 ' not in encoders:
            self.skipTest('Test source needs libx264')
        burst = subprocess.check_output([
            exe, '-loglevel','error','-f','lavfi','-i','testsrc2=size=320x240:rate=15',
            '-frames:v','7','-c:v','libx264','-preset','ultrafast','-tune','zerolatency',
            '-f','h264','pipe:1'], timeout=5)
        args = ffmpeg_args('test.invalid')
        i = args.index('-rtsp_transport')
        args[i:i+2] = ['-f','h264']
        args[args.index('-i')+1] = 'pipe:0'
        c = Camera('test.invalid')
        try:
            c._run(exe,args)
            self.assertEqual(c.proc.write(burst),len(burst))
            for _ in range(100):
                QTest.qWait(20)
                if c.state != 'connecting':
                    break
            self.assertEqual(c.state,'live',c.detail)
            self.assertEqual(c.frame.sizeInBytes(),FRAME_BYTES)
        finally:
            c.close()

    def test_partial_and_stale_frames(self):
        c = Camera('rover.invalid')
        c.feed(b'\x00'*3)
        self.assertTrue(c.frame.isNull())
        c.feed(bytes(FRAME_BYTES-3)+b'\xff\0\0'*(FRAME_BYTES//3)+b'abc')
        self.assertEqual(c.frame.pixelColor(100, 120).red(), 255)
        self.assertEqual(c.buffer, b'abc')
        c.last = time.monotonic()-5
        c.check()
        self.assertEqual(c.state, 'failed')
        self.assertTrue(c.frame.isNull())

    @unittest.skipUnless(shutil.which('ffmpeg'), 'Optional FFmpeg unavailable')
    def test_ffmpeg_local_frames(self):
        c = Camera('test.invalid')
        try:
            # Local synthetic video input only. No socket or network transport.
            c._run(shutil.which('ffmpeg'), ['-nostdin', '-hide_banner', '-loglevel', 'error',
                  '-re', '-f', 'lavfi', '-i', 'color=red:size=320x240:rate=15',
                  '-pix_fmt', 'rgb24', '-f', 'rawvideo', 'pipe:1'])
            for i in range(100):
                QTest.qWait(25)
                if c.state in ('live', 'failed'):
                    break
            self.assertEqual(c.state, 'live', c.detail)
            self.assertGreater(c.frame.pixelColor(2, 2).red(), 240)
        finally:
            c.close()
        self.assertIsNone(c.proc)


if __name__ == '__main__':
    unittest.main()

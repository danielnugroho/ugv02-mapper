"""Offline tests. These never contact a rover, even when UGV_HOST is set."""
import math
import os
import select
import shutil
import struct
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt6.QtCore import QEvent, QPointF, Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication

from console import Console
from model import NAV2_TEST, PROFILES, Rover, battery_pct
from instruments import DIRECTIONS
from video import Camera, Receiver
from video_sources import (FRAME_BYTES, NTP_EPOCH, SenderClock, ffmpeg_args, ffmpeg_frames, gst_frames,
                           gst_pipeline, gstreamer)

APP = QApplication.instance() or QApplication([])
LEFT = Qt.MouseButton.LeftButton


class ModelTest(unittest.TestCase):
    def test_invalid_gui_settings(self):
        from dataclasses import replace
        from gui_config import GUI
        for settings in (dict(video_stale_ms=GUI.video_warning_ms), dict(video_jitter_ms=-10),
                         dict(video_failure_ms=GUI.video_stale_ms),
                         dict(pose_warning_ms=1.5), dict(stick_dead_zone=1.),
                         dict(battery_warning_pct=101), dict(side_warning_distance=float('inf'))):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                replace(GUI, **settings)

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

    def test_ranges_start_at_the_sensor_mounts(self):
        from gui_config import LASER_MOUNT, SONAR_MOUNTS
        r = Rover(x=3.24, y=1., yaw=0.)  # wall at x=3.45
        self.assertAlmostEqual(r.ranges[0], .30)
        for distance in r.sonar:
            self.assertAlmostEqual(distance, .15, delta=.001)
        r.yaw = math.pi / 2
        _, laser_y = r.sensor_xy(LASER_MOUNT)
        for mount in SONAR_MOUNTS:
            self.assertAlmostEqual(r.sensor_xy(mount)[1] - laser_y, .15)

    def test_lidar_block_and_reverse(self):
        r = Rover(x=2.9, y=1.0, yaw=0., key='W')
        for _ in range(60):
            r.advance(.05)
        self.assertTrue(r.front_block)
        self.assertEqual(r.command, (0., 0.))
        self.assertLess(r.ranges[0], r.stops.lidar_front)
        self.assertGreaterEqual(r.ranges[0], r.stops.lidar_front - r.hardware.speed_forward * .05)
        r.key = 'S'
        r.advance(.1)
        self.assertFalse(r.front_block)
        r = Rover(x=3.14, y=1.0, yaw=math.pi, key='S')
        self.assertFalse(r.rear_block)
        r = Rover(x=3.31, y=1.0, yaw=math.pi, key='S')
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
        self.assertIsNone(self.w.camera.reader)
        self.click('source')
        with patch('video.gstreamer', return_value=None), patch('video.shutil.which', return_value=None):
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
        args = ffmpeg_args('rtsp://ugv02.local:8554/cam', 'udp')
        i = args.index('-i')
        self.assertEqual(args[i+1], 'rtsp://ugv02.local:8554/cam')
        for opts in (args[:i], args[i+2:]):
            self.assertEqual(opts[opts.index('-threads:v')+1], '1')
        self.assertIn('+low_delay', args[:i])
        self.assertEqual(args[args.index('-fps_mode')+1], 'passthrough')
        self.assertEqual(args[args.index('-flush_packets')+1], '1')
        self.assertIn('udp', args)
        self.assertEqual(args[args.index('-max_delay')+1], '80000')
        self.assertIn('-reorder_queue_size', args)
        tcp = ffmpeg_args('rtsp://example.invalid:8554/cam', 'tcp')
        self.assertIn('tcp', tcp)
        self.assertNotIn('-max_delay', tcp)

    def test_invalid_source_never_opens(self):
        for host, env in [('invalid/path', {}), ('ok', {'UGV_VIDEO_TRANSPORT':'other'}),
                          ('ok', {'UGV_VIDEO_BACKEND':'other'})]:
            c = Camera(host)
            with patch.dict(os.environ, env), patch('video.Receiver.start') as start:
                c.open()
                start.assert_not_called()
                self.assertEqual(c.state, 'failed')

    def test_transport_fallback_only_during_startup(self):
        def quiet(stop, command):
            stop.wait(3.)
            yield b'', None
        with patch('video.ffmpeg_frames', quiet), patch('video.gstreamer',return_value=None), \
             patch('video.shutil.which',return_value='ffmpeg'), \
             patch.dict(os.environ, UGV_VIDEO_BACKEND='auto', UGV_VIDEO_TRANSPORT='auto'):
            c = Camera('unused.invalid')
            self.addCleanup(c.close)
            c.open()
            self.assertEqual((c.backend,c.transport),('FFmpeg','tcp'))
            first = c.reader
            c.last -= 10
            c.check()
            self.assertFalse(first.is_alive())
            self.assertEqual((c.transport,c.state),('udp','connecting'))
            c.last -= 10
            c.check()
            self.assertEqual(c.state,'failed')
            with patch.dict(os.environ, UGV_VIDEO_TRANSPORT='tcp'):
                c.open()
                c.last -= 10
                c.check()
                self.assertEqual(c.state,'failed')
            c.open()
            c.state = 'live'
            c.last -= 3
            c.check()
            self.assertEqual(c.state,'failed')

    @unittest.skipUnless(shutil.which('ffmpeg'), 'Optional FFmpeg unavailable')
    def test_h264_first_frame_without_waiting_for_future_video(self):
        # A short burst, followed by an open but silent pipe. A decoder
        # buffering a second at 10 fps will never output its first frame.
        exe = shutil.which('ffmpeg')
        encoders = subprocess.check_output([exe,'-hide_banner','-encoders'],timeout=5)
        if b' libx264 ' not in encoders:
            self.skipTest('Test source needs libx264')
        burst = subprocess.check_output([
            exe, '-loglevel','error','-f','lavfi','-i','color=red:size=320x240:rate=10',
            '-frames:v','7','-c:v','libx264','-preset','ultrafast','-tune','zerolatency',
            '-f','h264','pipe:1'], timeout=5)
        args = ffmpeg_args('rtsp://test.invalid:8554/cam', 'tcp')
        i = args.index('-rtsp_transport')
        args[i:i+2] = ['-f','h264']
        args[args.index('-i')+1] = 'pipe:0'
        with subprocess.Popen([exe,*args], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
            try:
                proc.stdin.write(burst)
                proc.stdin.flush()
                deadline = time.monotonic()+3
                size = 0
                while size < FRAME_BYTES:
                    readable, _, _ = select.select([proc.stdout], [], [], max(0.,deadline-time.monotonic()))
                    self.assertTrue(readable)
                    chunk = os.read(proc.stdout.fileno(), FRAME_BYTES-size)
                    self.assertTrue(chunk)
                    size += len(chunk)
            finally:
                proc.kill()

    def test_stalled_gui_takes_only_latest_complete_frame(self):
        # Large writes force multiple pipe reads. Leave a partial next frame.
        producer = ('import sys,time; b=sys.stdout.buffer; '
                    f'[b.write(bytes([i])*{FRAME_BYTES}) for i in range(16)]; '
                    'b.write(b"abc"); b.flush(); time.sleep(5)')
        reader = Receiver(ffmpeg_frames, [sys.executable, '-c', producer])
        c = Camera('unused.invalid')
        self.addCleanup(c.close)
        c._start(reader)
        # No Qt event processing while the worker drains the pipe.
        deadline = time.monotonic()+3
        while reader.skipped < 15 and time.monotonic()<deadline:
            time.sleep(.01)
        c.check()
        self.assertEqual(c.skipped,15)
        self.assertEqual(c.fps,16)
        self.assertEqual(c.frame.pixelColor(100,120).red(),15)
        self.assertIsNone(reader.take())
        self.assertTrue(c.status.startswith('Local'))
        changes = []
        c.changed.connect(lambda: changes.append(c.status))
        with patch('video.time.monotonic',return_value=c.last+.250):
            c.check()
            c.check()
        with patch('video.time.monotonic',return_value=c.last+.999):
            c.check()
            self.assertFalse(c.issue)
        with patch('video.time.monotonic',return_value=c.last+1.000):
            c.check()
            c.check()
        self.assertEqual(changes, ['Delayed · Local 250 ms', 'Stale video'])
        c.last -= 3
        c.check()
        self.assertEqual(c.state,'failed')
        self.assertTrue(c.frame.isNull())
        self.assertFalse(reader.is_alive())

    def test_sender_age_and_future_timing(self):
        def frames(stop):
            for stamp in stamps:
                yield bytes(FRAME_BYTES), stamp
        for stamps, issue in [([time.time()-1.5], 'Stale video'),
                              ([time.time()+10], 'Check clocks')]:
            c = Camera('unused.invalid')
            reader = Receiver(frames)
            c._start(reader)
            reader.join(1.)
            c.check()
            self.assertEqual(c.issue, issue)
            self.assertTrue(c.timed)
            c.close()
            self.assertEqual((c.skipped,c.timed,c.state),(0,False,'sample'))

    def test_missing_metadata_does_not_replace_or_refresh_verified_frame(self):
        def frames(stop):
            yield bytes(FRAME_BYTES), time.time()-.1
            yield b'\xff'*FRAME_BYTES, None
            stop.wait(3.)
        c = Camera('unused.invalid')
        self.addCleanup(c.close)
        reader = Receiver(frames)
        c._start(reader)
        deadline = time.monotonic()+1
        while not reader.skipped and time.monotonic() < deadline:
            time.sleep(.005)
        c.check()
        self.assertTrue(c.timed)
        self.assertEqual(c.frame.pixelColor(0,0).red(), 0)
        self.assertFalse(c.issue)
        with patch('video.time.monotonic', return_value=c.source_time+1.000):
            c.check()
            self.assertEqual(c.issue,'Stale video')

    def test_legacy_sender_fraction_and_real_backlog(self):
        # The Pi's observed v1.9.3 report has a 629 ms encoding error.
        sec, frac, ssrc = 4007163463, 820086714, 123
        report = Mock()
        report.get_size.return_value = 28
        report.extract_dup.return_value = struct.pack('!BBHIII',128,200,6,ssrc,sec,frac)
        clock = SenderClock()
        clock.report(None,report,ssrc)
        # A normal sender can legitimately use the same low 32 bits. Only
        # apply the workaround when the Pi has identified its binary.
        for offset in (0., .45, 1.25):
            ns = round((sec + frac/2**32 + offset) * 1e9)
            for version in ('', 'v1.12.0', 'v1.9.3'):
                clock.version = version
                divisor = 1e9 if version=='v1.9.3' else 2**32
                expected = sec - NTP_EPOCH + frac/divisor + offset
                self.assertAlmostEqual(clock.unix_time(ns), expected, places=5)
        # A real 750 ms delay is still visible after correcting the report.
        now = sec - NTP_EPOCH + frac/1e9 + 2
        self.assertAlmostEqual(now-clock.unix_time(ns), .75, places=5)
        report.extract_dup.return_value = struct.pack('!BBHIII',128,200,6,ssrc,sec,2**31)
        clock.report(None,report,ssrc+1)
        self.assertGreater(clock.correction,.62)
        clock.report(None,report,ssrc)
        self.assertEqual(clock.correction,0.)

    def test_gstreamer_sender_timestamp(self):
        gst = gstreamer()
        if not gst:
            self.skipTest('GStreamer RTSP receiver unavailable')
        for transport in ['udp', 'tcp']:
            desc = gst_pipeline('rtsp://unused.invalid:8554/cam', transport)
            pipe = gst.parse_launch(desc)  # never set PLAYING with a network source
            self.assertEqual(pipe.get_by_name('stream').get_property('drop-on-latency'), transport=='udp')
            self.assertEqual(pipe.get_by_name('frames').get_property('max-buffers'), 1)
        pipe = gst.parse_launch('appsrc name=source ! appsink name=frames sync=false')
        data = gst.Buffer.new_allocate(None, FRAME_BYTES, None)
        expected = time.time()-.125
        data.add_reference_timestamp_meta(gst.Caps.from_string('timestamp/x-ntp'),
                                          round((expected+NTP_EPOCH)*gst.SECOND), gst.CLOCK_TIME_NONE)
        pipe.get_by_name('source').emit('push-buffer',data)
        pipe.get_by_name('source').emit('end-of-stream')
        with patch.object(gst,'parse_launch',return_value=pipe):
            samples = list(gst_frames(threading.Event(),gst,'local test',SenderClock()))
        self.assertEqual(len(samples),1)
        self.assertEqual(len(samples[0][0]), FRAME_BYTES)
        self.assertAlmostEqual(samples[0][1], expected, places=5)

    @unittest.skipUnless(shutil.which('ffmpeg'), 'Optional FFmpeg unavailable')
    def test_ffmpeg_local_frames(self):
        c = Camera('test.invalid')
        try:
            # Local synthetic video input only. No socket or network transport.
            c._start(Receiver(ffmpeg_frames, [shutil.which('ffmpeg'), '-nostdin', '-hide_banner', '-loglevel', 'error',
                  '-re', '-f', 'lavfi', '-i', 'color=red:size=320x240:rate=10',
                  '-pix_fmt', 'rgb24', '-f', 'rawvideo', 'pipe:1']))
            for i in range(100):
                QTest.qWait(25)
                if c.state in ('live', 'failed'):
                    break
            self.assertEqual(c.state, 'live', c.detail)
            self.assertGreater(c.frame.pixelColor(2, 2).red(), 240)
        finally:
            c.close()
        self.assertIsNone(c.reader)


if __name__ == '__main__':
    unittest.main()

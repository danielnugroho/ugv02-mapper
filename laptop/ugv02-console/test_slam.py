"""Offline checks for the read-only Pi observer, session CSV and live panels."""
import csv
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt6.QtWidgets import QApplication

from console import Console
from live import Feed, ssh_args
from ros_reader import SlamStats, delay_ms
from slam_log import FIELDS, HEADER, metrics

APP = QApplication.instance() or QApplication([])


def queue_warning(depth):
    return SimpleNamespace(name='slam_toolbox', msg=f'Queue size has grown to: {depth}. Pause.')


class ObserverTests(unittest.TestCase):
    def test_ros_clock_delay_and_invalid_stamps(self):
        stamp = SimpleNamespace(sec=15, nanosec=975000000)
        self.assertEqual(delay_ms(stamp, 16125000000), 150.)
        self.assertIsNone(delay_ms(stamp, 14000000000))
        self.assertIsNone(delay_ms(SimpleNamespace(sec=0, nanosec=0), 16125000000))

    def test_callback_rates_and_late_correction_before_coalescing(self):
        stats = SlamStats(100)
        for i in range(12):
            stats.scan(90 + i)
        stats.correction(100.2, 1450.)
        stats.correction(101, 140.)
        stats.correction(101.1, 105.)
        self.assertIsNone(stats.sample(100.8))
        report = stats.sample(101.2)
        self.assertEqual(set(report), set(FIELDS))
        self.assertEqual(report['scan_hz'], 10)
        self.assertEqual(report['pose_hz'], 2.5)
        self.assertEqual(report['scan_ms'], 101)
        self.assertEqual(report['pose_ms'], 105)
        self.assertEqual(report['pose_peak_ms'], 1450)
        self.assertEqual(report['pose_gap_s'], .1)
        self.assertEqual(report['poses'], 3)
        # A pause in corrections is normal at rest. Do not inflate latency.
        idle = stats.sample(112.)
        self.assertEqual(idle['poses'], 3)
        self.assertEqual(idle['pose_hz'], 0)
        self.assertEqual(idle['pose_gap_s'], 10.9)
        for key in ('pose_ms', 'pose_peak_ms', 'scan_ms'):
            self.assertIsNone(idle[key])

    def test_actual_map_period_and_queue_warning_history(self):
        stats = SlamStats(0)
        stats.grid(.5)
        for other in (queue_warning('unknown'), queue_warning(10),
                      SimpleNamespace(name='camera', msg=queue_warning(50).msg)):
            stats.warning(other)
        first = stats.sample(1)
        self.assertIsNone(first['map_interval_s'])
        self.assertIsNone(first['queue_peak'])
        for n in (11, 44, 12):
            stats.warning(queue_warning(n))
        stats.grid(3.65)
        report = stats.sample(4)
        self.assertEqual(report['map_interval_s'], 3.15)
        self.assertEqual(report['queue_warnings'], 3)
        self.assertEqual(report['queue_max'], 44)
        stats.warning(queue_warning(13))
        self.assertEqual(stats.sample(5)['queue_max'], 13)
        later = stats.sample(15)
        self.assertEqual(later['queue_peak'], 44)
        self.assertIsNone(later['queue_max'])
        self.assertIsNone(later['map_interval_s'])

    def test_tf_fallback_only_counts_successful_map_projections(self):
        stats = SlamStats(0)
        lookup = Mock(side_effect=['exact', None, 'latest', None, None, None, 'odom'])
        for expected in ('exact', 'latest', None, 'odom'):
            frame = 'odom' if expected == 'odom' else 'map'
            self.assertEqual(stats.project(lookup, frame, 'laser', 123), expected)
        self.assertEqual(lookup.call_args_list[0].args, ('map', 'laser', 123))
        self.assertEqual(lookup.call_args_list[2].args, ('map', 'laser'))
        report = stats.sample(1)
        self.assertEqual(report['map_projections'], 2)
        self.assertEqual(report['tf_fallbacks'], 1)
        self.assertEqual(report['tf_misses'], 1)

    def test_observer_is_standalone_and_read_only(self):
        command = ssh_args('example.invalid', 'ros')[-1]
        for name in ('/pose', '/rosout', 'PoseWithCovarianceStamped', 'class SlamStats'):
            self.assertIn(name, command)
        for name in ('create_publisher', 'create_client', 'slam_log', 'send_goal'):
            self.assertNotIn(name, command)
        for invalid in ([], {'scan_hz': float('nan')}, {'pose_ms': -1}, {'queue_max': 'bad'}):
            with self.assertRaises(ValueError):
                metrics(invalid)


class SessionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        env = patch.dict(os.environ, XDG_STATE_HOME=temp.name, UGV_SLAM_LOG='1')
        env.start()
        self.addCleanup(env.stop)

    def test_console_timing_windows_and_missing_observer(self):
        f = Feed('example.invalid')
        t = f.timing
        for duration in (.003, .017):
            t.paint(duration)
        for gap in (.050, .160, .052):
            t.control(gap)
        t.write(.119)
        t.command_age(235)
        t.command_age(74)
        f.record(t.start+1, dict(poses=5))
        f.timing.control(.051)
        with patch('live.Reader.tick'), patch('live.time.monotonic', return_value=t.start+2.6):
            f.tick(Mock(issue=''))
        f.close()
        with f.slam_log.path.open() as stream:
            normal, offline = list(csv.DictReader(stream))
        self.assertEqual(normal['poses'], '5')
        self.assertEqual(normal['gui_paints'], '2')
        self.assertEqual(float(normal['paint_mean_ms']), 10)
        self.assertEqual(float(normal['paint_max_ms']), 17)
        self.assertEqual(normal['control_ticks'], '3')
        self.assertEqual(float(normal['control_gap_max_ms']), 160)
        self.assertEqual(normal['drive_writes'], '1')
        self.assertEqual(float(normal['write_gap_max_ms']), 119)
        self.assertEqual(normal['pi_command_age_max_ms'], '235')
        self.assertEqual(float(offline['gui_window_s']), 1.6)
        self.assertEqual(float(offline['control_gap_max_ms']), 51)
        for name in ('poses', 'paint_max_ms', 'write_gap_max_ms', 'pi_command_age_max_ms'):
            self.assertEqual(offline[name], '')

    def test_log_expires_and_omits_locations_and_untrusted_strings(self):
        f = Feed('example.invalid')
        stats = SlamStats(0)
        stats.correction(.5, 89.5)
        stats.warning(queue_warning(11))
        f.accept('host', dict(sent=time.time(), host=dict(cpu=44, temp=58, flags=0,
                                                          net='private', rail='=unsafe')))
        f.accept('ros', dict(sent=time.time(), slam=stats.sample(1), ekf=[456,789,0,.12,.01]))
        self.assertEqual(f.get('slam')['pose_ms'], 89.5)
        self.assertIn('11 scans', f.events[0][2])
        f.values['slam'] = time.monotonic()-3, f.get('slam')
        self.assertIsNone(f.get('slam'))
        f.accept('ros', dict(sent=time.time()-7, slam=stats.sample(2)))
        self.assertIsNone(f.get('slam'))
        f.accept('ros', dict(sent=time.time(), slam=stats.sample(3)))
        f.close()
        self.assertFalse(f.slam_log.worker.is_alive())
        self.assertEqual(f.slam_log.path.parent, self.folder/'ugv02'/'slam')
        with f.slam_log.path.open() as stream:
            reader = csv.DictReader(stream)
            self.assertEqual(reader.fieldnames, list(HEADER))
            one, two = list(reader)
        self.assertEqual(one['pose_ms'], '89.5')
        self.assertEqual(one['linear_m_s'], '0.12')
        self.assertEqual(one['cpu_pct'], '44')
        self.assertEqual(one['rail_v'], '')
        self.assertEqual(two['pose_ms'], '')
        self.assertEqual(two['linear_m_s'], '')
        self.assertEqual(two['queue_peak'], '11')
        self.assertFalse({'456', '789', 'private', '=unsafe'}.intersection(one.values()))

    def test_disabled_and_unwritable_logs_leave_telemetry_live(self):
        with patch.dict(os.environ, UGV_SLAM_LOG='0'):
            f = Feed('example.invalid')
            f.accept('ros', dict(sent=time.time(), slam=SlamStats(0).sample(1)))
            self.assertIsNone(f.slam_log.worker)
            self.assertIsNotNone(f.get('slam'))
            f.close()
        (self.folder/'ugv02').touch()
        f = Feed('example.invalid')
        f.accept('ros', dict(sent=time.time(), slam=SlamStats(0).sample(1)))
        f.slam_log.worker.join(1)
        self.assertTrue(f.slam_log.error)
        self.assertIsNotNone(f.get('slam'))
        f.close()

    def test_live_views_and_log_controls_with_warnings(self):
        with patch('live.Reader.open'), patch('video.Camera.open'):
            w = Console('example.invalid')
            self.addCleanup(w.close)
            w.timer.stop()
            w.connect_live()
            stats = SlamStats(0)
            stats.correction(.9, 1245.)
            stats.warning(queue_warning(44))
            w.live.accept('ros', dict(sent=time.time(), slam=stats.sample(1),
                                      pose=[0,0,0,0], scan=['map', [1,2]]))
            w.live.accept('host', dict(sent=time.time(), host={'sync': None}))
            self.assertFalse(w.grab().isNull())
            w.action('Session')
            for size in ((960,570), (1440,900)):
                w.resize(*size)
                self.assertFalse(w.grab().isNull())
                for key in ('logs', 'logs_up', 'logs_down', 'logs_now'):
                    self.assertLess(w.zones[key][0].right(), 1013)


if __name__ == '__main__':
    unittest.main()

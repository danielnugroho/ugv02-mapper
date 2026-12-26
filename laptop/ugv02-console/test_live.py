"""No network or rover required. Live reader and mode boundary checks."""
import base64
import os
import time
import unittest
from unittest.mock import patch
import zlib
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')

from PyQt6.QtCore import Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication
from console import Console
from host_reader import camera_version, parse
from live import Feed, decode_grid, ssh_args
from ros_reader import chassis

APP = QApplication.instance() or QApplication([])


class LiveTests(unittest.TestCase):
    def test_read_only_ups_uses_configured_bus_and_address(self):
        import shlex
        from host_reader import battery
        from rover_config import DASHBOARD
        args = shlex.split(ssh_args('ugv02.local', 'host')[-1])
        self.assertEqual(list(map(int, args[-2:])), [DASHBOARD['ina219_bus'], DASHBOARD['ina219_address']])
        with patch('host_reader.smbus') as driver:
            bus = driver.SMBus.return_value
            bus.read_i2c_block_data.side_effect = [bytes.fromhex('5dc0'), bytes.fromhex('03e8')]
            self.assertEqual(battery(3, 0x42), [12., 1., 12.])
            driver.SMBus.assert_called_once_with(3)
            self.assertTrue(all(call.args[0] == 0x42 for call in bus.read_i2c_block_data.call_args_list))
            bus.close.assert_called_once()

    def test_pack_units(self):
        self.assertAlmostEqual(chassis('{"v":1217}')['v'],12.17)
        self.assertAlmostEqual(chassis('{"v":12.17}')['v'],12.17)
        self.assertNotIn('v',chassis('{"v":0}'))

    def test_health_fields(self):
        h = parse("POWER   throttled=0x50005  -> PROBLEM NOW\n        5V input 4.67 V\n"
                  "CPU     temp 45.0'C   arm 1800 MHz\nWIFI    wlan0 192.0.2.42/24  signal -57 dBm  tx 72.2 MBit/s\n"
                  "DOCKER  ugv_brain: running   launch: ugv_slam_launch.py\n")
        self.assertEqual(h['flags'],0x50005)
        self.assertEqual(h['net'][0][2],-57)
        self.assertEqual(h['rail'],4.67)
        self.assertEqual(h['launch'],'ugv_slam_launch.py')

    def test_media_version_follows_host_connection(self):
        with patch('host_reader.subprocess.check_output', return_value='v1.9.3\n'):
            self.assertEqual(camera_version(), 'v1.9.3')
        with patch('host_reader.subprocess.check_output', side_effect=OSError):
            self.assertEqual(camera_version(), '')
        from video import Camera
        c = Camera('unused.invalid')
        f = Feed('unused.invalid')
        with patch('live.Reader.open'):
            f.accept('host', {'sent':time.time(), 'host':{'mediamtx':'v1.9.3'}})
            f.tick(c)
            self.assertEqual(c.clock.version,'v1.9.3')
            f.accept('host', {'sent':time.time(), 'host':{'mediamtx':'v1.12.0'}})
            f.tick(c)
            self.assertEqual(c.clock.version,'v1.12.0')
        c.close()
        self.assertEqual(c.clock.version,'')
        f.close()

    def test_telemetry_stale_and_link_loss(self):
        f=Feed('example.invalid')
        f.accept('ros',{'sent':time.time(),'front':2.4,'telemetry':{'v':11.5}})
        f.accept('host',{'sent':time.time(),'host':{'cpu':22}})
        self.assertEqual(f.get('front'),2.4)
        f.values['front']=(time.monotonic()-2,3.)
        self.assertIsNone(f.get('front'))
        f.accept('ros',{'sent':time.time()-6,'front':3.})
        self.assertIsNone(f.get('front'))
        self.assertIsNone(f.get('telemetry'))
        self.assertEqual(f.get('host')['cpu'],22)
        f.expire('host')
        self.assertIsNone(f.get('host'))
        f.close()

    def test_grid_dimensions_and_unknowns(self):
        g=[2,2,.05,-1,-1,0,base64.b64encode(zlib.compress(bytes((0,100,0,255)))).decode()]
        img=decode_grid(g)[0]
        self.assertEqual(img.pixelColor(1,1).alpha(),0)
        self.assertEqual(img.pixelColor(0,0).alpha(),255)
        with self.assertRaises(ValueError):
            decode_grid([1]+g[1:])

    def test_target_and_commands(self):
        with self.assertRaises(ValueError):
            ssh_args('-bad','ros')
        with patch.dict(os.environ,{'UGV_USER':'operator'}):
            args=ssh_args('ugv02.local','ros')
        self.assertIn('BatchMode=yes',args)
        self.assertIn('StrictHostKeyChecking=yes',args)
        self.assertNotIn('create_publisher',args[-1])
        self.assertNotIn('send_goal',args[-1])

    def test_live_mode_isolation(self):
        with patch('live.Reader.open'), patch('video.Camera.open', lambda c: setattr(c,'state','connecting')):
            w=Console('example.invalid')
            w.timer.stop()
            w.show()
            APP.processEvents()
            w.action('connect_live')
            APP.processEvents()
            for k in (Qt.Key.Key_W,Qt.Key.Key_Q,Qt.Key.Key_Space):
                QTest.keyClick(w,k)
            self.assertFalse(w.rover.key)
            self.assertFalse(w.rover.latched)
            for name in ('stick','preview','stop','goal','source','run'):
                self.assertNotIn(name,w.zones)
            for key in ('Sensors','Session','Monitor','expand_map','expand_map','expand_camera','expand_camera'):
                w.action(key)
                APP.processEvents()
                self.assertIn('disconnect',w.zones)
            w.action('disconnect')
            APP.processEvents()
            self.assertIsNone(w.live)
            self.assertEqual(w.camera.state,'sample')
            self.assertTrue(w.rover.manual)
            w.close()

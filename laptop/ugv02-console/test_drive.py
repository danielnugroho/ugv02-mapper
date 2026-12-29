"""Offline tests. No ROS graph, SSH process or serial device is used."""
import os
import time
import unittest
from unittest.mock import patch, Mock

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt6.QtCore import QEvent, Qt, QPointF
from PyQt6.QtWidgets import QApplication
from PyQt6.QtTest import QTest
from model import PROFILES
from mission_client import MissionLink, VERSION
from console import Console

APP = QApplication.instance() or QApplication([])


class LocalControls(unittest.TestCase):
    def setUp(self):
        logs = patch.dict(os.environ, UGV_SLAM_LOG='0')
        logs.start()
        self.addCleanup(logs.stop)
        self.w=Console('unused.invalid')
        self.w.timer.stop()
        self.w.show()
        self.w.activateWindow()
        APP.processEvents()
        self.out=[]
        self.obj=Mock()
        with patch('live.Reader.open'), patch('video.Camera.open',lambda c:setattr(c,'state','connecting')), patch.object(MissionLink,'open'):
            self.w.connect_live(manual=True)
        self.link = self.w.mission_link
        self.obj.bytesToWrite.return_value = 0
        self.link.proc = self.obj
        self.link.accept(dict(version=VERSION, mode='manual', switching='', state='idle', plan=None,
                              revision='unit', epoch=0, step=0, lap=1, reason='', inhibit='',
                              ticket=12, error='', last_failure='', drive=dict(ticket=12, ready=True,
                                                                             armed=False, paused=False)))
        self.c=self.w.controller
        self.c.send=lambda intent:self.out.append(intent) or True
        self.c.last=self.c.sent=self.w.camera.last=t=time.monotonic()
        self.w.camera.state='live'
        self.c.state={'ticket':12,'ready':True,'armed':False}
        f = self.w.live
        for k in ('front','rear','sonar_left','sonar_right'):
            f.values[k]=(t,1.)
        f.values.update(host=(t,{'flags':0}),telemetry=(t,{'v':12}),scan=(t,['odom',[0.,1.]]),
                        wheel=(t,[0.,0.,0.,0.,0.]))
        APP.processEvents()

    def tearDown(self):
        self.link.proc=None
        self.w.close()
        APP.processEvents()

    def arm(self):
        self.w.action('arm_drive')
        self.assertEqual(self.out[-1],'ARM')
        self.status()
        self.assertTrue(self.c.armed)
        self.w.update()
        APP.processEvents()

    def status(self, armed=True, paused=False, ready=True, why=''):
        self.c.accept(dict(ticket=self.c.state.get('ticket',12)+1, ready=ready, armed=armed,
                           paused=paused, why=why))

    def test_arm_and_keys(self):
        QTest.keyClick(self.w,Qt.Key.Key_W)
        self.assertEqual(self.out,[])
        self.arm()
        for key in PROFILES:
            QTest.keyPress(self.w,Qt.Key(ord(key)))
            self.assertEqual(self.out[-1],key)
            QTest.keyRelease(self.w,Qt.Key(ord(key)))
            self.assertEqual(self.out[-1],'IDLE')
        QTest.keyClick(self.w,Qt.Key.Key_Space)
        self.assertEqual(self.out[-1],'STOP')
        self.assertFalse(self.c.armed)

    def test_frontiers_leave_manual_control_in_charge(self):
        from test_frontiers import grid, HALL, MANUAL, POSE
        w = self.w
        w.live.accept('ros', dict(sent=time.time(), grid=grid(HALL), drive_state=MANUAL, pose=POSE))
        self.arm()
        with patch('live.Reader.tick'), patch.object(self.link, 'send') as mission:
            # The test stops the GUI timer. Exclude window setup from this control interval.
            w.last_tick = time.monotonic()
            QTest.keyPress(w, Qt.Key.Key_W)
            w.tick()
            w.repaint()
            self.assertIn('frontiers', w.zones)
            self.assertEqual(self.out, ['ARM', 'W', 'W'])
            w.action('frontiers')
            self.assertEqual(self.out[-1], 'IDLE')
            self.assertTrue(self.c.armed)
            self.assertFalse(w.live.show_frontiers)
            mission.assert_not_called()

    def test_camera_updates_are_coalesced_and_preserve_controls(self):
        from live_ui import LiveView
        self.arm()
        w = self.w
        controls = dict(w.zones)
        with patch.object(LiveView, 'draw', autospec=True, side_effect=LiveView.draw) as full, \
             patch.object(LiveView, 'camera_panel', autospec=True, side_effect=LiveView.camera_panel) as video:
            for _ in range(5):
                w.camera.changed.emit()
            APP.processEvents()
            self.assertEqual(video.call_count, 1)
            full.assert_not_called()
            self.assertEqual(controls, w.zones)
            w.camera.state = 'failed'
            w.camera.changed.emit()
            APP.processEvents()
            self.assertIn('cam_live', w.zones)
            w.camera.state = 'live'
            w.camera.changed.emit()
            APP.processEvents()
            self.assertNotIn('cam_live', w.zones)
        w.action('expand_map')
        APP.processEvents()
        with patch.object(w, 'update') as repaint:
            w.camera.changed.emit()
            repaint.assert_not_called()

    def test_panel_cache_tracks_data_controls_and_layout(self):
        self.arm()
        w = self.w
        w.repaint()
        before = dict(w.panels)
        w.repaint()
        for name in ('map', 'stick', 'near', 'health', 'power'):
            self.assertIs(before[name], w.panels[name])
        QTest.keyPress(w, Qt.Key.Key_W)
        w.repaint()
        self.assertIsNot(before['stick'], w.panels['stick'])
        self.assertIs(before['map'], w.panels['map'])
        stick = w.panels['stick']
        w.live.accept('ros', dict(sent=time.time(), wheel=[0.,0.,0.,.3,.1],
                                  sonar_left=.08, telemetry={'v':10.5}))
        w.repaint()
        self.assertIs(stick, w.panels['stick'])
        self.assertIsNot(before['near'], w.panels['near'])
        self.assertIsNot(before['power'], w.panels['power'])
        w.live.values['scan'] = (time.monotonic()-2, ['odom',[0.,1.]])
        w.repaint()
        self.assertIsNot(before['map'], w.panels['map'])
        old = w.map_transform
        w.action('zoom_in')
        w.repaint()
        self.assertGreater(w.map_transform[2], old[2])
        old = w.panels['map']
        w.resize(1100,720)
        w.repaint()
        self.assertIsNot(old, w.panels['map'])
        self.status(armed=False)
        w.repaint()
        self.assertNotIn('stick', w.zones)
        self.assertIn('arm_drive', w.zones)

    def test_control_precedes_display_and_stalled_gui_brakes(self):
        self.arm()
        w = self.w
        QTest.keyPress(w, Qt.Key.Key_W)
        w.last_tick = time.monotonic() - .12
        w.last_refresh = time.monotonic() - .2
        self.out.clear()
        with patch.object(w.live, 'tick', side_effect=lambda _:self.out.append('feed')), \
             patch.object(w.dock, 'refresh', side_effect=lambda:self.out.append('dock')):
            w.tick()
            self.assertEqual(self.out, ['W','feed'])
            w.tick()
            self.assertEqual(self.out[-3:], ['W','feed','dock'])
            w.last_tick = time.monotonic() - self.c.link_timeout
            w.tick()
        self.assertEqual(self.out[-2:], ['BRAKE', 'feed'])
        self.assertEqual(self.c.hold_reason, 'GUI delayed')
        self.assertFalse(self.c.key)
        self.assertGreaterEqual(w.live.timing.control_gap, self.c.link_timeout)
        with patch.object(w, 'update') as repaint:
            self.status(paused=True, why='Command timed out')
            self.status(paused=True, why='Command timed out')
            repaint.assert_not_called()

    def test_diagnostics_count_successful_writes_and_optional_pi_ages(self):
        self.arm()
        del self.c.send  # Use the real DriveLink with the in-memory QProcess.
        self.obj.write.side_effect = lambda data:len(data)
        t = self.link.last
        for i, age in enumerate((153, 20, None, 'invalid')):
            self.c.accept(dict(ticket=20+i, armed=True, paused=False, ready=True, command_age_ms=age))
        with patch('drive_client.time.monotonic', return_value=t+.05):
            self.assertTrue(self.c.send('W'))
        self.obj.write.return_value = -1
        self.obj.write.side_effect = None
        with patch('drive_client.time.monotonic', return_value=t+.10):
            self.assertFalse(self.c.send('W'))
        self.obj.write.side_effect = lambda data:len(data)
        with patch('drive_client.time.monotonic', return_value=t+.25):
            self.assertTrue(self.c.send('IDLE'))
        timing = self.w.live.timing
        self.assertEqual(timing.writes, 2)
        self.assertAlmostEqual(timing.write_gap, .20)
        self.assertEqual(timing.pi_age, 153)

    def test_live_thresholds_follow_pi_and_expire(self):
        from hardware_ui import HardwarePanel
        from live_ui import LiveView
        from rover_config import PROTECTION
        w = self.w
        data = dict(sonar=.24, lidar_front=.18, lidar_rear=.40)
        limits = dict(vars(PROTECTION), command_timeout_s=.35, control_rate_hz=15., chassis_cutoff_v=10.1,
                      min_track_ratio=.35, stall_window_s=.42, stall_min_progress=.15)
        state = dict(stop_distances=data, protection=limits, one_sided_pivot=True)
        w.live.accept('ros', dict(sent=time.time(), drive_state=state,
                                  front=.20, rear=.20, left=1., right=1.,
                                  front_flags=[1,True], rear_flags=[1,True]))
        self.assertEqual(LiveView(None, w).near_status()[0], 'Rear  ·  0.20 m')
        w.live.accept('ros', dict(sent=time.time(), sonar_right=.22))
        self.assertEqual(LiveView(None, w).near_status()[0], 'Front alert')
        with patch.object(HardwarePanel, 'request'):
            w.action('Hardware')
        h = w.hardware
        self.assertEqual(h.limits['lidar'].text(), '0.18 / 0.4 m')
        self.assertEqual(h.limits['sonar'].text(), '0.24 m')
        self.assertEqual(h.limits['cutoff'].text(), '10.1 V')
        self.assertEqual(h.limits['command'].text(), '350 ms')
        self.assertEqual(h.limits['rate'].text(), '15 Hz')
        self.assertEqual(h.limits['pivot'].text(), 'One side only')
        self.assertEqual(h.limits['ratio'].text(), '35%')
        self.assertEqual(h.limits['window'].text(), '0.15 / 0.42 s')
        self.assertEqual(h.limits['progress'].text(), '15%')
        w.live.values['drive_state'] = (time.monotonic()-2, state)
        h.sync()
        self.assertEqual(h.limits['sonar'].text(), '—')
        self.assertEqual(h.limits['command'].text(), '—')
        self.assertEqual(h.limits['cutoff'].text(), '—')
        w.live.accept('ros', dict(sent=time.time(), drive_state={}, front_flags=[1,False]))
        self.assertEqual(LiveView(None, w).near_status()[0], 'Front alert')
        h.sync()
        self.assertEqual(h.limits['lidar'].text(), '—')

    def test_hardware_locks_drive_and_only_queues_next_launch(self):
        from hardware_profile import ORIGINAL
        from hardware_ui import HardwarePanel, QMessageBox
        w, link = self.w, self.link
        p = ORIGINAL._asdict()
        other = ORIGINAL._replace(name='Crawler', speed_reverse=.19)._asdict()
        link.accept(dict(link.status, ticket=13, drive=dict(link.status['drive'], ticket=13), hardware=p))
        self.arm()
        with patch.object(HardwarePanel, 'request'):
            w.action('Hardware')
        self.assertEqual(self.out[-1], 'STOP')
        self.assertFalse(self.c.armed)
        before = self.out[:]
        QTest.keyClick(w,Qt.Key.Key_W)
        self.assertEqual(self.out, before)
        self.status(armed=False)
        h = w.hardware
        reply = dict(profiles=[p,other], running=p, selected=p)
        h.receive(reply, dict(op='list'))
        h.list.setCurrentRow(1)
        self.assertTrue(h.apply.isEnabled())
        with patch.object(HardwarePanel,'request') as request, patch.object(
                QMessageBox, 'question', return_value=QMessageBox.StandardButton.Yes):
            h.apply.click()
            data = dict(op='select', profile=other, previous=p)
            request.assert_called_once_with(data)
            h.receive(dict(reply, selected=other),data)
        self.assertEqual(w.profile, ORIGINAL)
        self.assertEqual(h.selected.name, 'Crawler')
        self.assertEqual(h.running, ORIGINAL)
        self.assertEqual(self.out, before)
        link.status['state'] = 'paused'
        self.assertFalse(h.writable())
        link.status['state'] = 'idle'
        h.receive(dict(reply, running=other),dict(op='list'))
        self.assertFalse(h.writable())
        w.action('Monitor')
        self.assertFalse(w.hardware_open or self.c.armed)

    def test_lease_and_radio_deadlines_follow_the_pi(self):
        link = self.link
        packet = dict(link.status, ticket=15, radio_timeout_s=1.4)
        packet['drive'] = dict(packet['drive'], ticket=15, lease=.35)
        link.accept(packet)
        self.assertEqual(self.c.link_timeout, .35)
        with patch('mission_client.time.monotonic', return_value=link.last+1.3):
            self.assertTrue(link.online)
        with patch('mission_client.time.monotonic', return_value=link.last+1.5):
            self.assertFalse(link.online)

    def test_drive_link_waits_for_500_ms(self):
        self.arm()
        QTest.keyPress(self.w,Qt.Key.Key_W)
        t = self.c.last
        self.w.camera.last = t+.4  # Keep video fresh while testing only the drive lease.
        with patch('drive_client.time.monotonic',return_value=t+.499):
            self.c.tick(t+.499)
            self.assertEqual(self.out[-1],'W')
        with patch('drive_client.time.monotonic',return_value=t+.500):
            self.c.tick(t+.500)
            self.assertEqual(self.out[-1],'BRAKE')
        self.assertTrue(self.c.armed)
        self.assertEqual(self.c.key,'')
        QTest.keyRelease(self.w,Qt.Key.Key_W)

    def test_mouse_focus_and_video(self):
        self.arm()
        cx,cy,r=self.w.stick
        pt=(QPointF(cx,cy-r*.84)*self.w.scale+self.w.offset).toPoint()
        QTest.mousePress(self.w,Qt.MouseButton.LeftButton,pos=pt)
        self.assertEqual(self.out[-1],'W')
        QTest.mouseRelease(self.w,Qt.MouseButton.LeftButton,pos=pt)
        self.assertEqual(self.out[-1],'IDLE')
        QTest.keyPress(self.w,Qt.Key.Key_Q)
        APP.sendEvent(self.w,QEvent(QEvent.Type.WindowDeactivate))
        self.assertEqual(self.out[-1],'STOP')
        self.assertFalse(self.c.armed)
        self.arm()
        self.w.camera.last = time.monotonic()-.3
        self.c.tick(time.monotonic())
        self.assertTrue(self.c.armed)
        self.assertFalse(self.c.hold_reason)
        self.assertEqual(self.out[-1],'IDLE')

    def test_stale_sender_pauses_and_requires_new_input(self):
        self.arm()
        self.c.move('W')
        cam = self.w.camera
        cam.timed = True
        for age in (.249, .250, .500, .999, 1.000):
            cam.last = self.c.last = 100.
            cam.source_time = 100.-age
            with patch('drive_client.time.monotonic',return_value=100.):
                self.c.tick(100.)
                self.assertEqual(self.out[-1], 'W' if age < 1. else 'BRAKE')
                self.assertEqual('Delayed' in cam.status, .25 <= age < 1.)
        self.assertEqual(self.c.hold_reason,'Stale video')
        self.assertEqual(self.c.key,'')
        self.status(paused=True)
        cam.last = time.monotonic()
        cam.source_time = cam.last - 1
        self.c.tick(time.monotonic())
        self.assertNotIn('NEUTRAL',self.out)
        cam.source_time = cam.last
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1],'NEUTRAL')
        self.status()
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1],'IDLE')

    def test_local_stale_prevents_arm_and_late_ack(self):
        cam = self.w.camera
        cam.last -= 1.
        self.c.arm()
        self.assertFalse(self.out)
        cam.last = time.monotonic()
        self.c.arm()
        cam.last -= 1.
        self.status()
        self.assertEqual(self.out,['ARM','STOP'])
        self.assertFalse(self.c.armed or self.c.pending)

    def test_missions_disarm_and_remain_local(self):
        self.arm()
        self.w.action('Missions')
        self.assertEqual(self.out[-1], 'STOP')
        self.assertFalse(self.c.armed)
        self.out.clear()
        self.w.editor.play.click()
        self.w.editor.loss.click()
        self.w.editor.source.click()
        QTest.keyClicks(self.w.editor.script, '# WASD ')
        self.w.editor.script.undo()
        self.w.editor.saved = self.w.editor.document
        self.assertFalse(self.out)
        self.w.action('Monitor')
        self.assertFalse(self.c.armed)
        self.w.action('arm_drive')
        self.assertTrue(self.c.pending)
        self.w.action('Missions')
        self.assertFalse(self.c.pending)
        self.assertEqual(self.out[-1], 'STOP')

    def test_only_leaving_monitor_locks(self):
        for tab in ('Session','Sensors','health_detail','details','Missions'):
            self.arm()
            self.w.action(tab)
            self.assertFalse(self.c.armed)
            self.w.action('Monitor')
        self.arm()
        for key in ('Monitor','expand_map','expand_map','zoom_in','centre','expand_camera','expand_camera'):
            self.w.action(key)
            self.c.tick(time.monotonic())
            self.assertTrue(self.c.armed, key)
        self.w.live.expire('ros')
        self.c.tick(time.monotonic())
        self.assertTrue(self.c.armed)
        QTest.keyClick(self.w,Qt.Key.Key_Escape)
        self.assertFalse(self.c.armed)

    def test_camera_outage_requires_new_input_only(self):
        self.arm()
        QTest.keyPress(self.w,Qt.Key.Key_W)
        self.w.camera.state='failed'
        self.c.tick(time.monotonic())
        self.assertTrue(self.c.armed)
        self.assertEqual(self.c.key,'')
        self.assertEqual(self.out[-1],'BRAKE')
        self.status(paused=True)
        self.c.tick(time.monotonic())
        self.assertNotIn('NEUTRAL',self.out)
        self.w.camera.state='live'
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1],'NEUTRAL')
        self.status()
        self.c.tick(time.monotonic())
        self.assertTrue(self.c.armed)
        self.assertFalse(self.c.hold_reason)
        self.assertEqual(self.out[-1],'IDLE')
        QTest.keyRelease(self.w,Qt.Key.Key_W)
        QTest.keyPress(self.w,Qt.Key.Key_D)
        self.assertEqual(self.out,['ARM','W','BRAKE','NEUTRAL','IDLE','D'])

    def test_late_command_clears_held_stick(self):
        self.arm()
        cx,cy,r=self.w.stick
        pt=(QPointF(cx,cy-r*.84)*self.w.scale+self.w.offset).toPoint()
        QTest.mousePress(self.w,Qt.MouseButton.LeftButton,pos=pt)
        self.status(paused=True,why='Command timed out')
        self.assertTrue(self.c.armed)
        self.assertEqual((self.c.key,self.w.pressed,self.w.input),('','',''))
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1],'NEUTRAL')
        self.status()
        APP.processEvents()
        QTest.mouseMove(self.w,pt)
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1],'IDLE')
        QTest.mouseRelease(self.w,Qt.MouseButton.LeftButton,pos=pt)
        QTest.mousePress(self.w,Qt.MouseButton.LeftButton,pos=pt)
        self.assertEqual(self.out[-1],'W')
        self.status(armed=False,why='Front blocked')
        self.assertFalse(self.c.armed)
        self.assertEqual(self.c.problem,'Front blocked')
        QTest.mouseRelease(self.w,Qt.MouseButton.LeftButton,pos=pt)

    def test_radio_loss_and_reconnect(self):
        self.arm()
        QTest.keyPress(self.w,Qt.Key.Key_A)
        self.link.end(self.obj)
        self.assertTrue(self.c.armed)
        self.assertFalse(self.c.key)
        with patch.object(self.link,'open') as reconnect:
            self.link.tick(self.link.retry+.1)
            reconnect.assert_called_once_with()
        self.link.proc = self.obj
        self.status(paused=True,ready=False,why='Link closed')
        self.c.tick(time.monotonic())
        self.assertNotIn('NEUTRAL',self.out)
        self.status(paused=True,ready=True,why='Link closed')
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1],'NEUTRAL')
        self.status()
        self.c.tick(time.monotonic())
        self.assertEqual(self.out,['ARM','A','NEUTRAL','IDLE'])
        self.assertTrue(self.c.armed)
        QTest.keyRelease(self.w,Qt.Key.Key_A)

    def test_focus_lost_while_offline_never_rearms(self):
        self.arm()
        self.link.end(self.obj)
        APP.sendEvent(self.w,QEvent(QEvent.Type.WindowDeactivate))
        self.link.proc = self.obj
        self.status(paused=True,why='Link closed')
        self.assertFalse(self.c.armed)
        self.assertEqual(self.out,['ARM','STOP'])

    def test_red_button_stops_without_locking(self):
        self.arm()
        QTest.keyPress(self.w,Qt.Key.Key_W)
        pt=self.w.zones['drive_stop'][0].center()
        QTest.mouseClick(self.w,Qt.MouseButton.LeftButton,pos=(pt*self.w.scale+self.w.offset).toPoint())
        self.assertEqual(self.out[-1],'BRAKE')
        self.assertTrue(self.c.armed)
        self.assertEqual(self.c.key,'')
        QTest.keyClick(self.w,Qt.Key.Key_Space)
        self.assertFalse(self.c.armed)
        self.assertEqual(self.out[-1],'STOP')
        QTest.keyRelease(self.w,Qt.Key.Key_W)

    def test_session_save_only_with_fresh_permission(self):
        self.w.action('Session')
        self.w.repaint()
        self.assertNotIn('save_map', self.w.zones)
        state = dict(slam=dict(mode='continue', name='Room 1'), can_save_map=True)
        self.w.live.values['drive_state'] = (time.monotonic(), state)
        self.w.repaint()
        self.assertIn('save_map', self.w.zones)
        with patch('map_ui.MapDialog') as dialog:
            self.w.action('save_map')
            dialog.assert_called_once_with(self.w, saving=True)
            self.w.live.values['drive_state'] = (time.monotonic()-3, state)
            self.w.repaint()
            self.assertNotIn('save_map', self.w.zones)
            self.w.action('save_map')
            self.assertEqual(dialog.call_count, 1)

    def test_no_uploaded_controller_or_laptop_power_gate(self):
        import json
        transport = MissionLink(self.w, manual=True)
        with patch('mission_client.QProcess') as process:
            transport.open(start=True)
            args = process.return_value.start.call_args.args[1]
            self.assertIn('ugv_bringup.mission_relay --start --manual', args[-1])
            self.assertNotIn('python3 -u -c', args[-1])
            data = json.loads(process.return_value.write.call_args.args[0])
            self.assertEqual(set(data), {'version','owner','resume','action'})
            self.assertEqual(data['action'], 'hello')
            self.assertFalse(data['resume'])
        self.w.live.expire('host')
        self.arm()
        self.c.tick(time.monotonic())
        self.assertEqual(self.out[-1], 'IDLE')
        self.status(paused=True,ready=False,why='Pi thermal limit')
        self.assertEqual(self.c.hold_reason,'Pi thermal limit')

    def test_pi_warnings_visible_while_holding_direction(self):
        from live_ui import LiveView
        self.arm()
        QTest.keyPress(self.w,Qt.Key.Key_W)
        for flags, label in ((0x50005,'Low voltage'), (2,'Throttled'), (4,'Throttled'),
                             (0x50000,'Past flags'), (0,'Power OK')):
            now = time.monotonic()
            self.w.live.values['host'] = (now, {'flags': flags, 'rail': 4.68})
            self.assertEqual(LiveView(None,self.w).power_state()[0], label)
            self.c.tick(now)
            self.assertTrue(self.c.armed)
            self.assertFalse(self.c.hold_reason)
            self.assertEqual(self.out[-1], 'W')
        QTest.keyRelease(self.w,Qt.Key.Key_W)

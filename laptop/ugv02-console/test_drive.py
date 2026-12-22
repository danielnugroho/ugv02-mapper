"""Offline tests. No ROS graph, SSH process or serial device is used."""
import os
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch, Mock

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt6.QtCore import QEvent, Qt, QPointF
from PyQt6.QtWidgets import QApplication
from PyQt6.QtTest import QTest
from drive_policy import Gate, ZERO
from model import PROFILES
from drive_relay import launch_source
from drive_client import DriveLink
from console import Console

APP = QApplication.instance() or QApplication([])
TUNING = SimpleNamespace(SPEED_FORWARD=.30, ARC_LINEAR=.15, ARC_ANGULAR=.10, SPEED_PIVOT=.25)


def update(g, now):
    for k,v in dict(chassis=12.,moving=False,laser_front=True,laser_rear=True,sonar_front=True,
                    front=1.,rear=1.,left_sonar=1.2,right_sonar=1.3).items():
        g.sample(k,v,now)


class PolicyTest(unittest.TestCase):
    def setUp(self):
        self.g=Gate(TUNING)
        update(self.g,1.)
        self.t=self.g.status(1.)['ticket']

    def issue(self,key,now):
        self.g.receive([self.g.status(now)['ticket'],key],now+.002)

    def test_unarmed_and_expired(self):
        self.issue('W',1.01)
        self.assertEqual(self.g.check(1.02),ZERO)
        self.issue('ARM',1.04)
        self.issue('W',1.08)
        self.assertEqual(self.g.check(1.09),(.30,0.))
        update(self.g,1.4)  # Local sensor updates continue during a radio gap.
        self.assertEqual(self.g.check(1.579),(.30,0.))
        self.assertEqual(self.g.check(1.580),ZERO)
        self.assertEqual(self.g.reason,'Command timed out')
        self.assertTrue(self.g.armed and self.g.paused)
        self.issue('W',1.60)
        self.assertEqual(self.g.check(1.61),ZERO)
        self.issue('IDLE',1.62)
        self.assertTrue(self.g.paused)
        self.issue('NEUTRAL',1.64)
        self.assertEqual(self.g.check(1.65),ZERO)
        self.assertFalse(self.g.paused)
        self.issue('W',1.66)
        self.assertEqual(self.g.check(1.67),(.30,0.))

    def test_timestamp_age_limit_independent_of_sensor_freshness(self):
        for age,accepted in ((.300,True),(.499,True),(.500,False),(.501,False)):
            with self.subTest(age=age):
                g=Gate(TUNING)
                update(g,1.)
                ticket=g.status(1.)['ticket']
                update(g,1.25)
                g.receive([ticket,'ARM'],1.+age)
                self.assertEqual(g.armed,accepted)
                if accepted:
                    self.assertEqual(g.until,1.5)

    def test_motions_and_release(self):
        self.issue('ARM',1.)
        for i,(k,(_,linear,angular)) in enumerate(PROFILES.items()):
            t = 1.02+i*.05
            self.issue(k,t)
            self.assertEqual(self.g.check(t+.005),(linear,angular))
            self.issue('IDLE',t+.015)
            self.assertEqual(self.g.check(t+.025),ZERO)
        self.issue('STOP',1.36)
        self.assertFalse(self.g.armed)

    def test_obstacles_cancel_without_resuming(self):
        for name,key,value in [('left_sonar','A',.26), ('right_sonar','D',.25),
                               ('laser_rear','S',False), ('front','W',.34), ('rear','E',.28),
                               ('sonar_front','Q',False), ('laser_front','W',False)]:
            self.g=Gate(TUNING)
            update(self.g,1.)
            self.issue('ARM',1.)
            self.issue(key,1.05)
            self.g.sample(name,value,1.08)
            update(self.g,1.09)
            self.assertFalse(self.g.armed)
            self.assertEqual(self.g.check(1.10),ZERO)

    def test_obstacle_during_release_and_reversal(self):
        for held,next_key,lin,ang,sensor in [('W','IDLE',.2,0.,'laser_front'),
                                             ('S','W',-.15,0.,'laser_rear'),
                                             ('Q','IDLE',.1,.1,'laser_rear')]:
            self.g = Gate(TUNING)
            update(self.g,1.)
            self.issue('ARM',1.)
            self.issue(held,1.05)
            self.g.track_ramp(lin, ang)
            self.issue(next_key,1.10)
            self.g.sample(sensor,False,1.11)
            self.g.sample(sensor,True,1.12)
            self.assertFalse(self.g.armed)
            self.assertEqual(self.g.check(1.13),ZERO)

    def test_no_fixed_gui_profile(self):
        custom = SimpleNamespace(SPEED_FORWARD=.28, ARC_LINEAR=.18, ARC_ANGULAR=.09, SPEED_PIVOT=.21)
        g = Gate(custom)
        self.assertEqual(g.profiles, {'W':(.28,0.), 'S':(-.28,0.), 'A':(.18,.09),
                                      'D':(.18,-.09), 'Q':(0.,.21), 'E':(0.,-.21)})
        self.assertEqual(g.status(1.)['forward'], .28)

    def test_delay_stale_sensors_and_competing_source(self):
        self.issue('ARM',1.32)
        self.issue('W',1.34)
        self.assertEqual(self.g.check(1.46),ZERO)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.reason,'Waiting for chassis')
        update(self.g,2.)
        self.issue('NEUTRAL',2.01)
        self.issue('A',2.03)
        self.assertEqual(self.g.check(2.04),(.15,.1))
        self.g.conflict_until=3.
        self.assertEqual(self.g.check(2.05),ZERO)
        self.assertTrue(self.g.armed and self.g.paused)

    def test_no_idle_limit(self):
        self.issue('ARM',1.)
        for idx in range(1,1301):
            t = 1. + .05*idx
            update(self.g,t)
            self.issue('IDLE',t)
        self.assertTrue(self.g.armed)
        self.assertFalse(self.g.paused)
        self.issue('A',66.05)
        self.assertEqual(self.g.check(66.06),(.15,.1))

    def test_late_input_cannot_mask_obstacle(self):
        self.issue('ARM',1.)
        self.issue('W',1.05)
        t=self.g.status(1.1)['ticket']
        self.g.sample('front',.2,1.11)
        for intent in ('W','IDLE','NEUTRAL','BRAKE','STOP','ARM'):
            self.g.receive([t,intent],1.12)
        self.assertEqual(self.g.status(1.13)['why'],'Front blocked')
        self.assertFalse(self.g.armed)
        self.g.attach('other',True)
        self.assertFalse(self.g.armed)

    def test_obstacle_only_in_requested_direction(self):
        self.issue('ARM',1.)
        self.g.sample('rear',.12,1.02)
        self.issue('A',1.03)
        self.assertEqual(self.g.check(1.04),(.15,.10))
        self.issue('S',1.05)
        self.assertEqual(self.g.reason,'Rear blocked')
        self.assertFalse(self.g.armed)

    def test_stale_or_bad_sensor_data_is_a_hold(self):
        for name,val in [('front',None),('laser_front',None),('chassis',9.5),
                         ('rear',float('nan')),('left_sonar',0.)]:
            self.g=Gate(TUNING)
            update(self.g,1.)
            self.issue('ARM',1.)
            self.issue('Q',1.02)
            self.g.sample(name,val,1.03)
            self.assertEqual(self.g.check(1.04),ZERO)
            self.assertTrue(self.g.armed and self.g.paused, name)

    def test_stale_traffic_cannot_extend_or_resume_motion(self):
        self.issue('ARM',1.)
        self.issue('W',1.04)
        old = self.g.ticket
        self.issue('A',1.08)
        expiry=self.g.until
        self.g.receive([old,'S'],1.1)
        self.assertEqual(self.g.until,expiry)
        self.assertEqual(self.g.check(1.15),(.15,.10))
        update(self.g,1.35)
        self.g.receive([old,'S'],1.59)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.reason,'Command timed out')
        self.assertEqual(self.g.check(1.60),ZERO)

    def test_reconnect_is_bound_to_armed_window(self):
        self.g.attach('first',False)
        self.issue('ARM',1.01)
        self.issue('W',1.06)
        self.g.pause('Link closed')
        self.g.attach('first',True)
        self.issue('W',1.08)
        self.assertTrue(self.g.armed and self.g.paused)
        self.assertEqual(self.g.check(1.09),ZERO)
        self.g.sample('moving',True,1.10)
        self.issue('NEUTRAL',1.11)
        self.assertTrue(self.g.paused)
        self.g.sample('moving',False,1.12)
        self.issue('NEUTRAL',1.13)
        self.assertFalse(self.g.paused)
        self.assertEqual(self.g.check(1.14),ZERO)
        self.g.attach('other',True)
        self.assertFalse(self.g.armed)
        self.g.attach('first',True)
        self.assertFalse(self.g.armed)

    def test_neutral_required_and_delayed_packets(self):
        self.g.sample('moving',True,1.01)
        self.issue('ARM',1.02)
        self.assertFalse(self.g.armed)
        self.g.sample('moving',False,1.04)
        self.issue('ARM',1.06)
        self.issue('W',1.07)
        old=self.g.ticket
        self.issue('STOP',1.10)
        self.g.receive([old,'ARM'],1.11)
        self.assertFalse(self.g.armed)

    def test_reject_unknown_layout(self):
        with self.assertRaises(ValueError):
            launch_source('pass',None)


class LocalControls(unittest.TestCase):
    def setUp(self):
        self.w=Console('unused.invalid')
        self.w.timer.stop()
        self.w.show()
        self.w.activateWindow()
        APP.processEvents()
        self.out=[]
        self.obj=Mock()
        with patch('live.Reader.open'), patch('video.Camera.open',lambda c:setattr(c,'state','connecting')), patch('drive_client.DriveLink.open'):
            self.w.connect_live(manual=True)
        self.c=self.w.controller
        self.c.proc=self.obj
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
        self.c.proc=None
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

    def test_drive_link_waits_for_500_ms(self):
        self.arm()
        QTest.keyPress(self.w,Qt.Key.Key_W)
        t = self.c.last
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
        self.w.camera.last-=1.
        self.c.tick(time.monotonic())
        self.assertTrue(self.c.armed)
        self.assertFalse(self.c.hold_reason)
        self.assertEqual(self.out[-1],'IDLE')

    def test_only_leaving_monitor_locks(self):
        for tab in ('Session','Sensors','health_detail','details'):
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
        self.c.ended(self.obj)
        self.assertTrue(self.c.armed)
        self.assertFalse(self.c.key)
        with patch.object(self.c,'open') as reconnect:
            self.c.tick(self.c.retry+.1)
            reconnect.assert_called_once_with(start=False)
        self.c.proc = self.obj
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
        self.c.ended(self.obj)
        APP.sendEvent(self.w,QEvent(QEvent.Type.WindowDeactivate))
        self.c.proc = self.obj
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

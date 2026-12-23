"""Qt live mission controls with an in-memory relay. No SSH or ROS network."""
import json
import os
import time
import unittest
from unittest.mock import patch, Mock

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt6.QtCore import Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication

from console import Console
from mission import pack, unpack, FAILURES
from mission_client import MissionLink

APP = QApplication.instance() or QApplication([])


class LiveMission(unittest.TestCase):
    def setUp(self):
        self.w = Console('unused.invalid')
        self.w.timer.stop()
        with patch('live.Reader.open'), patch('video.Camera.open'), patch.object(MissionLink, 'open'):
            self.w.connect_missions()
        self.w.show()
        self.w.activateWindow()
        APP.processEvents()
        self.e = self.w.editor
        self.link = self.w.mission_link
        self.dock = self.w.dock
        self.raw = []
        self.link.proc = Mock()
        self.link.proc.bytesToWrite.return_value = 0
        self.link.proc.write.side_effect = lambda data: self.raw.append(json.loads(data)) or len(data)
        self.ticket = 0
        self.status('idle', plan=None)

    def status(self, state, **extras):
        self.ticket += 1
        packet = dict(ticket=self.ticket, epoch=self.ticket, revision='empty' if state=='idle' else 'rev', version=1,
                      error='', state=state, step=1, lap=1, reason='', last_failure='', inhibit='')
        packet.update(extras)
        self.link.accept(packet)
        self.dock.refresh()
        APP.processEvents()

    def tearDown(self):
        self.link.proc = None
        self.link.status = {}
        self.e.saved = self.e.document
        self.w.close()
        APP.processEvents()

    def test_policy_persistence_and_new_defaults(self):
        for setting in FAILURES:
            self.e.failure.setCurrentIndex(FAILURES.index(setting))
            doc = self.e.document
            text = pack(*doc)
            self.assertIn('# UGV02 on_failure='+setting, text)
            self.assertEqual(unpack(text, with_failure=True), doc)
        for invalid in ('# UGV02 on_failure=fly', '# UGV02 on_failure=abort\n# UGV02 on_failure=skip'):
            with self.assertRaises(ValueError):
                unpack(invalid, with_failure=True)
        self.e.load('D:1')
        self.assertEqual(self.e.document, ('D:1','supervised','pause'))
        self.assertEqual(unpack('D:1', with_failure=True), self.e.document)

    def test_upload_and_start_are_distinct(self):
        e, d = self.e, self.dock
        e.load('G:1,2,90\nW:0', 'independent', failure='abort')
        d.buttons['stage'].click()
        payload = self.raw[-1]['plan']
        self.assertEqual(payload, dict(steps=[['G',1,2,90],['W',0]],radio='independent',failure='abort'))
        self.assertFalse(d.buttons['start'].isEnabled())
        self.status('ready', plan=payload, revision='staged')
        self.assertTrue(d.buttons['start'].isEnabled())
        with patch.object(d, 'ask', return_value=False):
            d.buttons['start'].click()
        self.assertNotIn('start',[p['action'] for p in self.raw])
        e.failure.setCurrentIndex(0)
        d.refresh()
        self.assertFalse(d.buttons['start'].isEnabled())
        e.failure.setCurrentIndex(1)
        d.refresh()
        with patch.object(d, 'ask', return_value=True):
            d.buttons['start'].click()
        self.assertEqual(self.raw[-1]['action'],'start')
        self.assertEqual(self.raw[-1]['revision'],'staged')

    def test_reconnect_never_resumes_and_uses_uploaded_snapshot(self):
        self.e.load('D:2')
        original = self.e.document
        self.status('paused', plan=dict(radio='supervised', failure='pause', steps=[['G',1,1],['D',1]]),
                    step=2, reason='Supervision lost')
        self.assertEqual(self.e.run.steps.count(),2)
        self.assertEqual(self.e.run.steps.currentRow(),1)
        self.assertTrue(self.e.work.isHidden())
        self.assertTrue(all(p['action']=='heartbeat' for p in self.raw))
        self.link.last = time.monotonic()-2
        self.dock.refresh()
        self.assertFalse(self.dock.buttons['resume'].isEnabled())
        self.assertFalse(self.link.send('resume'))
        self.status('paused',inhibit='Waiting for standstill')
        self.assertFalse(self.dock.buttons['resume'].isEnabled())
        self.status('aborted')
        self.assertTrue(self.e.work.isVisible())
        self.assertEqual(self.e.document,original)

    def test_keyboard_pause_and_abort_across_tabs(self):
        self.status('running', plan=self.e.payload())
        for tab in ('Monitor','Sensors','Session','Missions'):
            self.w.action(tab)
            APP.processEvents()
            self.assertIsNone(self.w.controller)
            self.assertTrue(self.dock.isVisible())
            QTest.keyClick(self.w, Qt.Key.Key_Space)
            self.assertEqual(self.raw[-1]['action'],'pause')
            self.dock.buttons['abort'].click()
            self.assertEqual(self.raw[-1]['action'],'abort')
        QTest.keyClick(self.w, Qt.Key.Key_Escape)
        self.assertEqual(self.raw[-1]['action'],'pause')

    def test_confirmation_cannot_apply_to_a_different_step(self):
        self.status('waiting', plan=self.e.payload())
        def change(*args):
            self.status('waiting',step=2)
            return True
        with patch.object(self.dock,'ask',side_effect=change):
            self.dock.buttons['continue'].click()
        self.assertTrue(all(p['action']=='heartbeat' for p in self.raw))

    def test_abort_stays_available_during_cancel(self):
        self.status('stopping', plan=self.e.payload(), cancelling=True)
        self.assertTrue(self.dock.buttons['abort'].isEnabled())
        self.assertFalse(self.dock.buttons['resume'].isEnabled())
        self.w.resize(960,654)
        APP.processEvents()
        self.assertFalse(self.w.grab().isNull())
        self.assertLessEqual(self.e.geometry().bottom(),self.dock.geometry().top())

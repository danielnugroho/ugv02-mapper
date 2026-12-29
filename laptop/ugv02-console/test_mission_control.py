"""Qt live mission controls with an in-memory relay. No SSH or ROS network."""
import json
import os
import time
import unittest
from unittest.mock import patch, Mock

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt6.QtCore import QPointF, Qt, QTimer
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QLabel, QPushButton, QRadioButton

from console import Console
from mission import pack, unpack, FAILURES
from mission_client import MissionLink, VERSION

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
        packet = dict(ticket=self.ticket, epoch=self.ticket, revision='empty' if state=='idle' else 'rev', version=VERSION, mode='mission', switching='',
                      error='', state=state, step=1, lap=1, reason='', last_failure='', inhibit='')
        packet.update(extras)
        self.link.accept(packet)
        self.dock.refresh()
        APP.processEvents()

    def tearDown(self):
        self.link.proc = None
        self.link.status = {}
        self.link.pending_explore = None
        self.e.saved = self.e.document
        self.w.close()
        APP.processEvents()

    def choose_explore(self, independent=False, confirm=True, change=None):
        result = {}

        def choose():
            dialog = APP.activeModalWidget()
            buttons = {b.text(): b for b in dialog.findChildren(QPushButton)}
            result['text'] = ' '.join(w.text() for w in dialog.findChildren(QLabel))
            result['clipped'] = [w.text() for w in dialog.findChildren(QLabel)
                                 if w.wordWrap() and w.height() < w.heightForWidth(w.width())]
            result['default'] = [b.text() for b in dialog.findChildren(QRadioButton) if b.isChecked()]
            result['cancel'] = buttons['Cancel'].isDefault()
            if independent:
                dialog.independent.click()
            if change:
                change()
            buttons['Start Explore' if confirm else 'Cancel'].click()

        QTimer.singleShot(0, choose)
        self.dock.buttons['explore'].click()
        self.assertEqual(len(result['default']), 1)
        self.assertIn('Supervised', result['default'][0])
        self.assertTrue(result['cancel'])
        self.assertFalse(result['clipped'])
        return result['text']

    def test_exploration_defaults_to_supervised_requires_confirmation_and_preserves_draft(self):
        e, d = self.e, self.dock
        e.load('G:1,2', 'independent', failure='skip')
        draft = e.document
        self.assertTrue(d.buttons['explore'].isHidden())
        self.status('idle', plan=None, can_explore=True)
        prompt = self.choose_explore(independent=True, confirm=False)
        for text in ('may reverse', '50 cm', 'curved path in reverse', '1.20 m', 'G 0 0', 'incomplete coverage',
                     'other viewpoints', 'cannot pause or abort'):
            self.assertIn(text, prompt)
        self.assertNotIn('explore',[p['action'] for p in self.raw])
        self.choose_explore()
        self.assertEqual(self.raw[-1]['action'], 'explore')
        self.assertEqual(self.raw[-1]['radio'], 'supervised')
        self.assertNotIn('plan', self.raw[-1])
        running = dict(plan=None, step=0, revision='survey', can_explore=True,
                       survey=dict(radio='supervised', legs=1, detail='Navigating to frontier', target=None))
        self.status('running', **running)
        self.assertEqual(self.w.live_view, 'Monitor')
        self.assertIn('Supervised', d.detail.text())
        self.status('stopping', cancelling=True, reason='Nav2 timeout · Checking alternative viewpoints', **running)
        self.assertIn('Checking alternative viewpoints', d.detail.text())
        self.assertIn('cancellation', d.note.text())
        self.assertTrue(d.buttons['pause'].isEnabled())
        running['survey']['detail'] = 'Waiting for a fresh map'
        self.status('running', **running)
        self.assertIn('Waiting for a fresh map', d.detail.text())
        self.assertTrue(d.buttons['stage'].isHidden())
        QTest.keyClick(self.w, Qt.Key.Key_Space)
        self.assertEqual(self.raw[-1]['action'], 'pause')
        self.status('paused', **running)
        self.w.live_action('Missions')
        self.assertFalse(e.survey.isHidden())
        self.assertTrue(e.work.isHidden())
        for key in ('skip','restart','retry','start','explore'):
            self.assertTrue(d.buttons[key].isHidden())
        with patch.object(d, 'ask', return_value=True) as ask:
            d.buttons['resume'].click()
            self.assertIn('may reverse', ask.call_args.args[1])
            self.assertIn('G 0 0', ask.call_args.args[1])
            self.assertIn('Supervised mode pauses', ask.call_args.args[1])
        self.assertEqual(self.raw[-1]['action'], 'resume')
        running['survey'].update(detail='Returning to origin · Coverage incomplete', coverage='incomplete')
        self.status('running', **running)
        self.assertIn('Returning to origin', d.detail.text())
        d.buttons['abort'].click()
        self.assertEqual(self.raw[-1]['action'], 'abort')
        self.status('aborted', **running)
        self.assertEqual(e.document,draft)
        self.assertFalse(e.work.isHidden())

    def test_pause_reason_survives_changing_readiness(self):
        d = self.dock
        for run in (dict(plan=None, revision='survey', step=0,
                         survey=dict(radio='independent', legs=2, detail='Navigating to frontier')),
                    dict(plan=dict(radio='supervised', failure='pause', steps=[['G', 1, 1]]),
                         revision='plan')):
            self.status('paused', reason='Front blocked', inhibit='Waiting for standstill', **run)
            self.assertTrue(d.note.text().startswith('Front blocked'))
            self.assertIn('Waiting for standstill', d.note.text())
            self.assertFalse(d.buttons['resume'].isEnabled())
            self.status('paused', reason='Front blocked', inhibit='Front blocked', **run)
            self.assertEqual(d.note.text(), 'Front blocked')
            self.status('paused', reason='Front blocked', **run)
            self.assertEqual(d.note.text(), 'Front blocked')
            self.assertTrue(d.buttons['resume'].isEnabled())

    def test_independent_explore_warns_before_ack_and_rejoins_without_resuming(self):
        d, link = self.dock, self.link
        self.status('idle', plan=None, can_explore=True)
        self.choose_explore(independent=True)
        self.assertEqual(self.raw[-1]['action'], 'explore')
        self.assertEqual(self.raw[-1]['radio'], 'independent')
        self.assertNotIn('plan', self.raw[-1])
        self.assertNotIn('failure', self.raw[-1])
        run = dict(plan=None, step=0, revision='survey', can_explore=True,
                   survey=dict(radio='independent', legs=2, detail='Returning to origin', coverage='incomplete'))
        for before_ack in (True, False):
            with self.subTest(before_ack=before_ack):
                link.last = 0.
                d.refresh()
                self.assertIn('Independent Explore may continue', d.note.text())
                with patch.object(d, 'ask', return_value=False) as ask:
                    self.assertFalse(d.confirm_exit())
                    self.assertIn('keep driving', ask.call_args.args[1])
                count = len(self.raw)
                self.status('running', remaining=1.3, **run)
                self.assertEqual([msg['action'] for msg in self.raw[count:]], ['heartbeat'])
                self.assertIsNone(link.pending_explore)
                self.assertIn('Independent', d.detail.text())
                self.assertIn('1.30 m left', d.note.text())
                self.assertIn('Independent exploration', self.e.survey.text())
        QTest.keyClick(self.w, Qt.Key.Key_Escape)
        self.assertEqual(self.raw[-1]['action'], 'pause')
        self.status('paused', reason='Return to origin failed', **run)
        with patch.object(d, 'ask', return_value=True) as ask:
            d.buttons['resume'].click()
            self.assertIn('Independent mode', ask.call_args.args[1])
            self.assertIn('Retry the return', ask.call_args.args[1])
        self.assertEqual(self.raw[-1]['action'], 'resume')
        self.assertNotIn('radio', self.raw[-1])
        self.status('completed', reason='Coverage incomplete · Returned to origin', **run)
        self.assertTrue(d.confirm_exit())
        self.assertIn('Independent', d.detail.text())
        self.choose_explore()
        self.assertEqual(self.raw[-1]['radio'], 'supervised')

    def test_explore_confirmation_expires_on_state_change(self):
        self.status('idle', plan=None, can_explore=True)
        self.choose_explore(independent=True, change=lambda: self.status('idle', plan=None, can_explore=True))
        self.assertTrue(all(msg['action'] == 'heartbeat' for msg in self.raw))

    def test_explore_requires_a_valid_radio_policy_in_status(self):
        for value in (None, True, 'auto', 'Independent'):
            with self.assertRaises(ValueError):
                self.status('running', plan=None, survey=dict(radio=value, legs=1, detail=''))

    def test_return_failure_and_incomplete_coverage_are_distinct_from_success(self):
        d = self.dock
        run = dict(plan=None, step=0, revision='survey', can_explore=True,
                   survey=dict(radio='supervised', legs=2, detail='Returning to origin', coverage='incomplete'))
        self.status('paused', reason='Return to origin failed', **run)
        self.assertEqual(d.buttons['resume'].text(), 'Retry return')
        with patch.object(d, 'ask', return_value=False) as ask:
            d.buttons['resume'].click()
            self.assertIn('Retry the return', ask.call_args.args[1])
        self.status('completed', reason='Coverage incomplete · Returned to origin', **run)
        self.assertIn('INCOMPLETE COVERAGE', d.title.text())
        self.assertIn('Returned to origin', d.note.text())
        self.assertIn('2 viewpoints reached', d.detail.text())
        run['survey']['coverage'] = 'complete'
        self.status('completed', reason='Coverage complete · Returned to origin', **run)
        self.assertIn('COMPLETED', d.title.text())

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

    def test_missions_tab_click_from_live_views(self):
        w = self.w
        for view in ('Monitor', 'Sensors', 'Session'):
            with self.subTest(view=view):
                w.action(view)
                APP.processEvents()
                # Click the painted tab itself. A duplicate shortcut used to
                # overwrite its registered rectangle with the top-right one.
                pos = (QPointF(369, 36)*w.scale + w.offset).toPoint()
                QTest.mouseClick(w, Qt.MouseButton.LeftButton, pos=pos)
                APP.processEvents()
                self.assertEqual(w.live_view, 'Missions')
                self.assertTrue(self.e.isVisible())
                self.assertTrue(self.dock.isVisible())
        self.assertTrue(all(p['action'] == 'heartbeat' for p in self.raw))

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
        self.w.resize(960,660)
        APP.processEvents()
        self.assertFalse(self.w.grab().isNull())
        self.assertLessEqual(self.e.geometry().bottom(),self.dock.geometry().top())

    def manual_status(self, armed=False):
        self.status('paused', mode='manual', relative=.62,
                    drive=dict(ticket=self.ticket+1, ready=True, paused=False, armed=armed))

    def reconnect(self):
        self.link.end(self.link.proc)
        self.assertFalse(self.link.requested)
        with patch('mission_client.QProcess') as process:
            proc = process.return_value
            proc.bytesToWrite.return_value = 0
            proc.write.side_effect = lambda data: self.raw.append(json.loads(data)) or len(data)
            self.link.tick(self.link.retry + .1)
            self.assertEqual(self.raw[-1]['action'], 'hello')
            self.assertFalse(self.raw[-1]['resume'])

    def test_takeover_confirmed_after_reconnect_opens_monitor_once(self):
        plan = self.e.payload()
        self.status('running', plan=plan)
        self.dock.buttons['manual'].click()
        self.assertEqual(self.raw[-1]['action'], 'manual')
        self.status('stopping', switching='manual', cancelling=True)
        self.reconnect()
        self.assertEqual(self.w.live_view, 'Missions')
        self.status('paused', plan=plan, mode='manual',
                    drive=dict(ticket=self.ticket+1, ready=True, paused=False, armed=False))
        self.assertEqual(self.w.live_view, 'Monitor')
        self.assertFalse(self.e.isVisible())
        self.assertFalse(self.w.controller.armed)
        self.w.action('Sensors')
        self.manual_status()
        self.assertEqual(self.w.live_view, 'Sensors')
        self.assertEqual([m['action'] for m in self.raw if m['action'] != 'heartbeat'],
                         ['manual', 'hello'])

    def test_return_to_missions_waits_through_reconnect_without_resuming(self):
        plan = self.e.payload()
        self.status('paused', plan=plan)
        self.manual_status()
        self.w.action('Monitor')
        self.dock.buttons['mission'].click()
        self.assertEqual(self.raw[-1]['action'], 'mission')
        self.reconnect()  # No switching status arrived before the link dropped.
        self.status('paused', plan=plan, mode='manual', switching='mission')
        self.assertEqual(self.w.live_view, 'Monitor')
        self.assertIsNone(self.w.controller)
        self.reconnect()
        self.status('paused', plan=plan)
        self.assertEqual(self.w.live_view, 'Missions')
        self.assertTrue(self.e.isVisible())
        self.assertTrue(self.dock.buttons['resume'].isEnabled())
        actions = [m.get('intent', m['action']) for m in self.raw if m['action'] != 'heartbeat']
        self.assertEqual(actions, ['STOP', 'mission', 'hello', 'hello'])

    def test_unconfirmed_handover_cannot_redirect_later_mode_changes(self):
        plan = self.e.payload()
        self.status('paused', plan=plan)
        self.dock.buttons['manual'].click()
        self.reconnect()
        self.status('paused', plan=plan)  # Rejoined in the original mode.
        self.assertTrue(self.dock.buttons['manual'].isEnabled())
        self.manual_status()
        self.assertEqual(self.w.live_view, 'Missions')

    def test_new_plan_after_reconnect_does_not_inherit_view_request(self):
        plan = self.e.payload()
        self.status('paused', plan=plan)
        self.dock.buttons['manual'].click()
        self.reconnect()
        self.status('idle', plan=None, revision='new-session', mode='manual',
                    drive=dict(ticket=self.ticket+1, ready=True, paused=False, armed=False))
        self.assertEqual(self.w.live_view, 'Missions')
        self.assertFalse(self.w.controller.armed)

    def test_takeover_keeps_readers_and_excludes_manual_keys_during_switch(self):
        w, d = self.w, self.dock
        readers = (w.live, w.camera, self.link.proc)
        self.status('running', plan=dict(radio='independent', failure='skip', steps=[['D',1.]]))
        d.buttons['manual'].click()
        self.assertEqual(self.raw[-1]['action'], 'manual')
        self.status('stopping', switching='manual', cancelling=True)
        self.assertIn('Nav2', d.note.text())
        self.assertIsNone(w.controller)
        self.assertFalse(any(b.isEnabled() for b in d.buttons.values()))
        self.manual_status()
        self.assertEqual(w.live_view,'Monitor')
        self.assertFalse(w.controller.armed)
        self.assertFalse(d.buttons['resume'].isEnabled())
        self.assertIn('0.62 m',d.detail.text())
        w.camera.last = time.monotonic()
        w.camera.state = 'live'
        w.action('arm_drive')
        self.assertEqual(self.raw[-1]['intent'],'ARM')
        self.manual_status(armed=True)
        QTest.keyPress(w, Qt.Key.Key_W)
        self.assertEqual(self.raw[-1]['intent'],'W')
        QTest.keyClick(w, Qt.Key.Key_Space)
        self.assertEqual(self.raw[-1]['intent'],'STOP')
        self.assertFalse(w.controller.armed)
        QTest.keyRelease(w, Qt.Key.Key_W)
        self.manual_status()
        d.buttons['mission'].click()
        self.assertEqual(self.raw[-1]['action'],'mission')
        self.status('paused', mode='manual', switching='mission')
        self.assertIsNone(w.controller)
        self.status('paused', relative=.62)
        self.assertEqual(w.live_view,'Missions')
        self.assertEqual((w.live,w.camera,self.link.proc),readers)
        self.assertEqual(d.buttons['resume'].text(),'Finish remaining')
        self.assertTrue(d.buttons['retry'].isEnabled())
        self.assertTrue(d.buttons['restart'].isEnabled())
        self.assertNotIn('resume',[m['action'] for m in self.raw])
        for action in ('resume','retry','skip','restart'):
            with patch.object(d,'ask',return_value=False):
                before=len(self.raw)
                d.buttons[action].click()
                self.assertEqual(len(self.raw),before)
            with patch.object(d,'ask',return_value=True):
                d.buttons[action].click()
                self.assertEqual(self.raw[-1]['action'],action)

    def test_session_join_respects_owner_without_implicit_switch(self):
        self.status('paused',plan=dict(radio='supervised', failure='pause',steps=[['D',1.]]))
        self.manual_status()
        self.assertTrue(self.w.controller)
        self.assertTrue(all(p['action']=='heartbeat' for p in self.raw))
        self.assertEqual(self.w.live_view,'Missions')
        self.assertFalse(self.dock.buttons['resume'].isEnabled())
        self.assertTrue(self.dock.buttons['mission'].isEnabled())
        self.w.action('Monitor')
        self.w.action('Missions')
        self.assertFalse(any(p['action']=='mission' for p in self.raw))

    def test_old_protocol_cannot_unlock_drive(self):
        for version in (1, 2, 3):
            with self.assertRaises(ValueError):
                self.status('idle', version=version, plan=None)
        self.assertIsNone(self.w.controller)

"""Exercise the real editor with Qt's offscreen platform and local temp files."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QFileDialog, QMessageBox

from console import Console
from mission import EXAMPLES

APP = QApplication.instance() or QApplication([])


class Editor(unittest.TestCase):
    def setUp(self):
        self.w = Console('unused.invalid')
        self.w.timer.stop()
        self.w.show()
        APP.processEvents()
        self.tab('Missions')
        self.e = self.w.editor

    def tab(self, tab):
        p = self.w.zones[tab][0].center()*self.w.scale + self.w.offset
        QTest.mouseClick(self.w, Qt.MouseButton.LeftButton, pos=p.toPoint())
        APP.processEvents()

    def tearDown(self):
        self.e.saved = self.e.document
        self.w.close()
        APP.processEvents()

    def test_new_speed_uses_selected_profile_and_edits_keep_user_value(self):
        from mission_ui import StepDialog
        self.w.set_profile(self.w.profile._replace(name='Test slow', speed_forward=.15))
        self.e.new()
        def accept():
            dlg = APP.activeModalWidget()
            dlg.kind.setCurrentIndex(2)
            dlg.submit()
        QTimer.singleShot(0, accept)
        self.e.actions['add'].click()
        self.assertEqual(self.e.document[0], 'S:0.15')
        dlg = StepDialog(self.e, 'S:0.05', self.w.profile)
        self.assertEqual(dlg.value.text(), '0.05')
        dlg.reject()

    def test_dual_view_and_file(self):
        e = self.e
        e.new()
        self.assertFalse(e.play.isEnabled())
        e.source.click()
        QTest.keyClicks(e.script, 'D:2 # leg')
        self.assertTrue(e.dirty)
        e.visual.click()
        e.actions['copy'].click()
        self.assertEqual(e.plan.metres, 4.)
        e.radio.setCurrentIndex(1)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'draft.txt'
            with patch('mission_ui.QFileDialog') as dialog:
                dialog.AcceptMode = QFileDialog.AcceptMode
                dialog.return_value.selectedFiles.return_value = [str(path)]
                self.assertTrue(e.save(True))
            self.assertFalse(e.dirty)
            self.assertIn('radio_loss=independent', path.read_text())
            e.new()
            self.assertEqual(e.player.policy, 'supervised')
            with patch.object(QFileDialog, 'getOpenFileName', return_value=(str(path), '')):
                e.open()
                self.assertEqual(e.player.policy, 'independent')
                self.assertEqual(e.steps.count(), 2)
                path.write_text('D:1')
                e.open()
                self.assertEqual(e.player.policy, 'supervised')
                self.assertFalse(e.dirty)

    def test_visual_commands(self):
        e = self.e
        e.new()

        def fill(op, value):
            def accept():
                dlg = APP.activeModalWidget()
                dlg.kind.setCurrentIndex(op)
                dlg.value.setText(value)
                dlg.submit()
            QTimer.singleShot(0, accept)

        fill(0, '-1.5')
        e.actions['add'].click()
        fill(1, '90')
        e.actions['add'].click()
        self.assertEqual(e.document[0], 'D:-1.5\nT:90')
        e.actions['up'].click()
        self.assertEqual(e.document[0], 'T:90\nD:-1.5')
        e.actions['down'].click()
        fill(1, '-90')
        e.actions['edit'].click()
        self.assertEqual(e.document[0], 'D:-1.5\nT:-90')
        e.actions['delete'].click()
        self.assertEqual(e.document[0], 'D:-1.5')
        e.script.undo()
        self.assertEqual(e.document[0], 'D:-1.5\nT:-90')

    def test_validation_disables_stale_route(self):
        e = self.e
        e.play.click()
        self.assertTrue(e.timer.isActive())
        e.source.click()
        e.script.setPlainText('D:1\nX:1')
        self.assertFalse(e.timer.isActive())
        self.assertFalse(e.plan.visits)
        self.assertFalse(e.play.isEnabled())
        self.assertFalse(e.save_button.isEnabled())
        with patch.object(QMessageBox, 'information'):
            e.check.click()
        self.assertEqual(e.script.textCursor().selectedText(), 'X:1')
        QTest.keyClicks(e.script, 'T:-30')
        self.assertTrue(e.play.isEnabled())
        self.assertEqual(e.steps.count(), 2)

    def test_playback_and_link(self):
        e = self.e
        e.load('W:0\nD:1\nR:1')
        e.play.click()
        self.assertEqual(e.play.text(), 'Continue')
        e.play.click()
        self.assertEqual(e.player.visit.row, 1)
        e.loss.click()
        self.assertFalse(e.timer.isActive())
        self.assertFalse(e.play.isEnabled())
        e.loss.click()
        self.assertFalse(e.player.playing)
        e.play.click()
        self.assertTrue(e.player.playing)
        e.reset.click()
        e.next.click()
        self.assertEqual(e.player.visit.row, 1)
        e.back.click()
        self.assertEqual(e.player.clock, 0.)
        e.seek.setValue(5000)
        self.assertAlmostEqual(e.player.clock, e.plan.seconds/2)
        e.steps.setCurrentRow(2)
        e.actions['delete'].click()
        self.assertEqual(e.document[0], 'W:0\nD:1')
        e.radio.setCurrentIndex(1)
        e.next.click()
        e.play.click()
        e.loss.click()
        self.assertTrue(e.timer.isActive())
        self.assertTrue(e.player.playing)

    def test_draft_survives_navigation_and_cancel(self):
        e = self.e
        e.radio.setCurrentIndex(1)
        e.play.click()
        self.tab('Drive')
        self.assertFalse(e.timer.isActive())
        self.tab('Missions')
        self.assertTrue(e.dirty)
        with patch.object(QMessageBox, 'question', return_value=QMessageBox.StandardButton.Cancel):
            e.new()
            self.assertFalse(self.w.close())
        self.assertEqual(e.player.policy, 'independent')
        self.assertTrue(self.w.isVisible())

    def test_examples_at_min_size(self):
        self.w.resize(960, 570)
        for name in EXAMPLES:
            self.e.example(name)
            for floor in [0, 1]:
                self.e.floor.setCurrentIndex(floor)
                APP.processEvents()
                self.assertFalse(self.w.grab().isNull())
                self.assertTrue(self.e.minimumSizeHint().boundedTo(self.e.size()) == self.e.minimumSizeHint())
                self.assertTrue(self.e.play.isEnabled())
                self.assertIsNone(self.w.live)
                self.assertIsNone(self.w.controller)

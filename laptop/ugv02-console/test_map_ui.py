"""Offscreen startup, preview and snapshot checks. No SSH or ROS."""
import base64
import json
import math
import os
import shlex
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import zlib

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt6.QtCore import QPoint, QPointF, QProcess, QTimer, Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QInputDialog, QMessageBox, QWidget

from map_ui import MapDialog, can_save
from mission_client import MissionLink

APP = QApplication.instance() or QApplication([])
LEFT = Qt.MouseButton.LeftButton


def grid():
    cells = bytes([0, 0, 100, 255, 100, 0, 0, 0])
    return [4, 2, .5, -.75, -.75, 0., base64.b64encode(zlib.compress(cells)).decode()]


class Maps(unittest.TestCase):
    def setUp(self):
        self.ui = QWidget()
        self.ui.host = 'unused.invalid'
        self.ui.controller = None
        self.ui.mission_link = NS(online=True, requested='')
        self.ui.live = Mock()
        self.ui.live.get.return_value = dict(can_save_map=True)
        for method in ('start', 'write', 'closeWriteChannel'):
            mocked = patch.object(QProcess, method)
            setattr(self, method, mocked.start())
            self.addCleanup(mocked.stop)
        self.dialog = MapDialog(self.ui)
        self.dialog.show()
        APP.processEvents()

    def tearDown(self):
        self.dialog.close()
        self.ui.close()
        APP.processEvents()

    def reply(self, request, **response):
        self.assertEqual(json.loads(self.write.call_args.args[0]), request)
        with patch.object(QProcess, 'readAllStandardOutput', return_value=json.dumps(response).encode()):
            self.dialog.proc.finished.emit(0, QProcess.ExitStatus.NormalExit)
        APP.processEvents()

    def idle(self):
        self.reply(dict(op='list'), active=False, names=['Test room', 'Hall'])

    def saved_map(self):
        self.idle()
        d = self.dialog
        d.modes.button(1).click()
        self.assertFalse(d.delete_button.isEnabled() or d.rename_button.isEnabled())
        self.reply(dict(op='preview', name='Test room'), grid=grid(), revision='abc')
        self.assertTrue(d.rename_button.isEnabled() and d.delete_button.isEnabled())
        return d

    def test_rename_refreshes_preview_and_requires_fresh_pose(self):
        d = self.saved_map()
        d.home.click()
        with patch.object(QInputDialog, 'getText', side_effect=[('Test room', False),
                          ('Hall', True), ('New room', True)]):
            d.rename_button.click()
            d.rename_button.click()
            self.assertEqual(self.start.call_count, 2)
            d.rename_button.click()
        self.assertIsNone(d.canvas.pose)
        self.assertFalse(d.submit.isEnabled() or d.delete_button.isEnabled())
        self.reply(dict(op='rename', name='Test room', new_name='New room', revision='abc'),
                   renamed='New room', names=['Hall', 'New room'])
        self.assertEqual(d.names.currentText(), 'New room')
        self.reply(dict(op='preview', name='New room'), grid=grid(), revision='def')
        self.assertFalse(d.submit.isEnabled())
        d.home.click()
        d.submit.click()
        self.assertEqual(d.selection, dict(mode='continue', name='New room', revision='def', pose=[0.,0.,0.]))

    def test_delete_needs_confirmation_and_clears_selection(self):
        d = self.saved_map()
        d.home.click()
        details = []
        def confirm(accept):
            prompt = APP.activeModalWidget()
            details.append((prompt.text(), prompt.defaultButton() == prompt.button(QMessageBox.StandardButton.Cancel)))
            if accept:
                next(b for b in prompt.buttons() if prompt.buttonRole(b) == QMessageBox.ButtonRole.DestructiveRole).click()
            else:
                QTest.keyClick(prompt, Qt.Key.Key_Return)
        QTimer.singleShot(0, lambda:confirm(False))
        d.delete_button.click()
        self.assertIn('Test room', details[0][0])
        self.assertTrue(details[0][1])
        self.assertEqual(self.start.call_count, 2)
        self.assertTrue(d.submit.isEnabled())
        QTimer.singleShot(0, lambda:confirm(True))
        d.delete_button.click()
        d.reject()
        self.assertTrue(d.isVisible())
        self.reply(dict(op='delete', name='Test room', revision='abc'), deleted='Test room', names=['Hall'])
        self.assertIsNone(d.canvas.pose)
        self.assertEqual(d.names.currentIndex(), -1)
        self.assertFalse(d.submit.isEnabled() or d.delete_button.isEnabled())
        self.assertEqual(self.start.call_count, 3)
        d.names.setCurrentIndex(0)
        self.reply(dict(op='preview', name='Hall'), grid=grid(), revision='xyz')
        self.assertTrue(d.delete_button.isEnabled())

    def test_unconfirmed_change_only_retries_the_list(self):
        d = self.saved_map()
        with patch.object(QInputDialog, 'getText', return_value=('New room', True)):
            d.rename_button.click()
        self.reply(dict(op='rename', name='Test room', new_name='New room', revision='abc'), error='Map changed')
        self.assertFalse(d.submit.isEnabled() or d.delete_button.isEnabled())
        self.assertTrue(d.cancel.isEnabled())
        d.retry.click()
        self.reply(dict(op='list'), active=False, names=[])
        self.assertFalse(d.rename_button.isEnabled() or d.delete_button.isEnabled())
        d.modes.button(0).click()
        self.assertTrue(d.submit.isEnabled())

    def test_reattach_leaves_running_map_alone(self):
        self.assertFalse(self.dialog.submit.isEnabled())
        self.reply(dict(op='list'), active=True, names=[])
        self.assertTrue(self.dialog.result())
        self.assertIsNone(self.dialog.selection)
        self.assertEqual(self.start.call_count, 1)

    def test_first_launch(self):
        d = self.dialog
        self.reply(dict(op='list'), active=False, names=[])
        d.modes.button(2).click()
        self.assertFalse(d.submit.isEnabled())
        d.modes.button(0).click()
        d.submit.click()
        self.assertEqual(d.selection, {'mode':'new'})
        self.assertTrue(d.result())
        self.assertEqual(self.start.call_count, 1)

    def test_drag_and_reject_blocked_unknown_and_short_drags(self):
        self.idle()
        d = self.dialog
        d.modes.button(1).click()
        self.reply(dict(op='preview', name='Test room'), grid=grid())
        canvas = d.canvas
        origin, scale = canvas.transform()
        for x, y in ((.5, -.5), (1., -.5), (-1., .5)):
            pos = (origin + QPointF(x*scale, -y*scale)).toPoint()
            QTest.mousePress(canvas, LEFT, pos=pos)
            QTest.mouseRelease(canvas, LEFT, pos=pos+QPoint(40,0))
            self.assertFalse(d.submit.isEnabled())
        point = (origin + QPointF(-.5*scale, .5*scale)).toPoint()
        QTest.mouseClick(canvas, LEFT, pos=point)
        self.assertFalse(d.submit.isEnabled())
        QTest.mousePress(canvas, LEFT, pos=point)
        QTest.mouseRelease(canvas, LEFT, pos=point+QPoint(0,-45))
        self.assertTrue(d.submit.isEnabled())
        self.assertIn('270.0°', d.message.text())
        d.submit.click()
        self.assertEqual(d.selection['mode'], 'continue')
        self.assertEqual(d.selection['name'], 'Test room')
        for value, expected in zip(d.selection['pose'], [-.5, -.5, math.pi/2]):
            self.assertAlmostEqual(value, expected, delta=.01)

    def test_no_stale_pose_after_switch_or_preview_error(self):
        self.idle()
        d = self.dialog
        d.modes.button(2).click()
        self.reply(dict(op='preview', name='Test room'), grid=grid())
        self.assertFalse(d.delete_button.isEnabled() or d.rename_button.isEnabled())
        self.assertFalse(d.submit.isEnabled())
        d.home.click()
        self.assertTrue(d.submit.isEnabled())
        d.names.setCurrentIndex(1)
        self.assertIsNone(d.canvas.pose)
        self.reply(dict(op='preview', name='Hall'), error='Map is incomplete')
        self.assertFalse(d.submit.isEnabled())
        self.assertTrue(d.retry.isVisible())
        d.names.setCurrentIndex(0)
        self.reply(dict(op='preview', name='Test room'), grid=grid())
        d.home.click()
        d.submit.click()
        self.assertEqual(d.selection, dict(mode='localize', name='Test room', pose=[0.,0.,0.]))

    def test_save_requires_permission_and_reports_errors(self):
        self.idle()
        self.dialog.cancel.click()
        self.assertFalse(self.dialog.result())
        d = self.dialog = MapDialog(self.ui, saving=True)
        self.assertFalse(d.submit.isEnabled())
        d.name.setText('Test room')
        self.ui.live.get.return_value = None
        d.submit.click()
        self.assertFalse(can_save(self.ui))
        self.assertIsNone(d.proc)
        self.ui.live.get.return_value = dict(can_save_map=True)
        self.ui.controller = NS(armed=True, pending=False)
        self.assertFalse(can_save(self.ui))
        self.ui.controller.armed = False
        d.submit.click()
        self.assertFalse(d.submit.isEnabled())
        self.reply(dict(op='save', name='Test room'), error='Choose a new name')
        self.assertTrue(d.submit.isEnabled())
        self.assertEqual(d.message.text(), 'Choose a new name')
        d.name.setText('Room 2')
        d.submit.click()
        self.reply(dict(op='save', name='Room 2'), saved='Room 2')
        self.assertTrue(d.result())
        self.ui.live.log.assert_called_once()
        self.ui.mission_link = None
        self.assertFalse(can_save(self.ui))

    def test_only_initial_launch_forwards_selection_to_installed_relay(self):
        self.idle()
        self.ui.slam_choice = dict(mode='continue', name='Room 2', pose=[.1,-.5,-.2])
        with patch('mission_client.QProcess') as process:
            link = MissionLink(self.ui, manual=True)
            link.open(start=True)
            command = shlex.split(process.return_value.start.call_args.args[1][-1])[-1]
            args = shlex.split(command)
            self.assertEqual(args[-4:-1], ['--start', '--manual', '--slam'])
            self.assertEqual(json.loads(args[-1]), self.ui.slam_choice)
            link.end(link.proc)
            link.open()
            command = shlex.split(process.return_value.start.call_args.args[1][-1])[-1]
            self.assertNotIn('--slam', command)
            self.assertNotIn('--start', command)

    def test_rejected_start_does_not_attach_to_another_operators_map(self):
        self.idle()
        self.ui.slam_choice = dict(mode='new')
        with patch('mission_client.QProcess') as process:
            link = MissionLink(self.ui, manual=True)
            link.open(start=True)
            link.accept(dict(error='A session already started. Reopen the console to join it.'))
            link.end(link.proc)
            link.tick(link.retry+1)
            self.assertEqual(process.call_count, 1)
            self.assertIn('already started', link.error)

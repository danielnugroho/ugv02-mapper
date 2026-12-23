"""Hardware tab regression tests. No network, serial port or personal library."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt6.QtCore import Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QFileDialog, QMessageBox
from console import Console
from hardware_profile import ORIGINAL, read
from hardware_ui import HardwarePanel
from mission_preview import Preview
from model import controls

APP = QApplication.instance() or QApplication([])


class HardwareTab(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        env = patch.dict(os.environ, XDG_CONFIG_HOME=folder.name)
        env.start()
        self.addCleanup(env.stop)
        w = self.w = Console()
        w.timer.stop()
        w.show()
        APP.processEvents()
        self.addCleanup(self.close)
        self.tab('Hardware')
        self.h = w.hardware

    def close(self):
        with patch.object(HardwarePanel, 'confirm', return_value=True):
            self.w.close()
            APP.processEvents()

    def tab(self, name):
        w = self.w
        point = w.zones[name][0].center()*w.scale+w.offset
        QTest.mouseClick(w, Qt.MouseButton.LeftButton, pos=point.toPoint())
        APP.processEvents()

    def test_select_save_and_restore(self):
        w, h = self.w, self.h
        self.assertTrue(w.hardware_open)
        self.assertTrue(h.inputs['speed_forward'].isReadOnly())
        self.assertFalse(h.save.isEnabled() or h.reset.isEnabled() or h.apply.isEnabled())
        h.copy.click()
        h.name.setText('Crawler')
        h.inputs['speed_forward'].setText('.18')
        h.inputs['speed_reverse'].setText('.16')
        self.tab('Missions')
        self.assertTrue(w.editing and not w.hardware_open)
        self.tab('Hardware')
        self.assertTrue(w.hardware_open and not w.editing)
        self.assertTrue(h.dirty)
        h.save.click()
        self.assertEqual(w.profile, ORIGINAL)
        self.assertTrue(h.apply.isEnabled())
        h.apply.click()
        p = ORIGINAL._replace(name='Crawler', speed_forward=.18, speed_reverse=.16)
        self.assertEqual(w.profile, p)
        self.assertEqual(w.editor.plan.profile, p)
        self.assertEqual(controls(w.rover.hardware)['S'][1], -.16)
        self.assertGreater(Preview('D:1', profile=p).seconds, Preview('D:1').seconds)
        h.reset.click()
        self.assertTrue(h.save.isEnabled())
        self.assertEqual(h.current, ORIGINAL._replace(name='Crawler'))
        h.revert.click()
        self.assertEqual(h.current, p)
        h.reset.click()
        h.save.click()
        self.assertFalse(h.dirty)
        self.assertEqual(w.library.selected(), p)
        self.assertEqual(w.profile, p)
        w2 = Console()
        self.assertEqual(w2.profile, p)
        w2.close()
        h.list.setCurrentRow(0)
        h.apply.click()
        self.assertEqual(w.library.selected(), ORIGINAL)
        self.assertEqual(w.profile, ORIGINAL)

    def test_reject_bad_edits_and_transfer(self):
        h = self.h
        h.new.click()
        h.name.setText('Scout')
        for value in ('nan', '.21', '', '-.1'):
            h.inputs['arc_angular'].setText(value)
            self.assertFalse(h.save.isEnabled() or h.apply.isEnabled() or h.export.isEnabled())
        h.inputs['arc_angular'].setText('.095')
        f = self.root/'scout.yaml'
        with patch.object(QFileDialog,'getSaveFileName',return_value=(str(f),'')):
            h.export.click()
        self.assertEqual(read(f), h.current)
        h.revert.click()
        with patch.object(QFileDialog,'getOpenFileName',return_value=(str(f),'')):
            h.load_file.click()
            self.assertTrue(h.dirty)
            self.assertEqual(h.current, read(f))
            h.save.click()
            h.load_file.click()
            self.assertFalse(h.save.isEnabled())
            h.name.setText('Scout 2')
            self.assertTrue(h.save.isEnabled())
        self.assertEqual(self.w.library.selected(), ORIGINAL)
        with patch.object(QMessageBox,'question',return_value=QMessageBox.StandardButton.Cancel):
            h.list.setCurrentRow(0)
            self.assertEqual(h.current.name,'Scout 2')

    def test_monitor_is_read_only(self):
        w = self.w
        with patch('live.Reader.open'), patch('video.Camera.open'), patch.object(HardwarePanel,'request'):
            w.connect_live()
            w.action('Hardware')
        h = w.hardware
        p = ORIGINAL._asdict()
        h.receive(dict(profiles=[p], selected=p, running=p), dict(op='list'))
        self.assertFalse(h.new.isEnabled() or h.copy.isEnabled() or h.load_file.isEnabled())
        self.assertTrue(h.export.isEnabled())
        self.assertFalse(h.writable())
        w.action('disconnect')
        self.assertIsNone(w.hardware)
        self.assertEqual(w.profile, ORIGINAL)

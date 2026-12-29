"""Pi-local recording must stay bounded even when storage fails."""
from array import array
from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

from ugv_bringup.clearance_log import ClearanceLog, local_grid
from ugv_bringup.frontiers import Preview


class ClearanceLogTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)/'clearance'
        self.view = Preview(geometry=(100, 100, .01, -1., -1., 0.), clearance=.30)
        self.data = array('b', [0])*10000
        self.data[5050] = -1
        self.data[5051] = 100

    def test_private_bounded_grid_preserves_ros_values_and_order(self):
        log = ClearanceLog(self.folder)
        log.record(dict(event='waiting', pose=(-.5, -.5, 0.)), self.view, self.data)
        log.record(dict(event='timeout', pose=None), self.view, self.data)
        log.close()
        self.assertEqual(log.dropped, 0)
        self.assertFalse(log.worker.is_alive())
        self.assertEqual(self.folder.stat().st_mode & 0o077, 0)
        path = self.folder/'events.jsonl'
        first, second = map(json.loads, path.read_text().splitlines())
        grid = first['grid']
        self.assertEqual(grid['geometry'], list(self.view.geometry))
        self.assertEqual(grid['offset'], [10, 10])
        self.assertEqual((len(grid['rows']), len(grid['rows'][0])), (81, 81))
        self.assertEqual(grid['rows'][40][40:42], [-1, 100])
        self.assertNotIn('grid', second)
        edge = local_grid(self.view, (-1., -1., 0.), self.data)
        self.assertEqual(edge['offset'], [0, 0])
        self.assertEqual(len(edge['rows']), 41)

    def test_bad_storage_and_failed_writes_never_print_the_record(self):
        self.folder.touch()
        log = ClearanceLog(self.folder)
        log.record(dict(event='waiting'))
        log.close()
        self.assertEqual(log.dropped, 1)
        with patch('logging.handlers.RotatingFileHandler.shouldRollover', side_effect=OSError), \
                redirect_stderr(StringIO()) as errors:
            log = ClearanceLog(self.folder.parent)
            log.record(dict(event='waiting', pose=(1., 2., 3.)))
            log.close()
        self.assertEqual(log.dropped, 1)
        self.assertEqual(errors.getvalue(), '')

    def test_full_queue_drops_instead_of_blocking_motion(self):
        writing, release = Event(), Event()

        def slow_grid(*args):
            writing.set()
            release.wait(2.)

        with patch('ugv_bringup.clearance_log.local_grid', side_effect=slow_grid):
            log = ClearanceLog(self.folder)
            try:
                log.record(dict(pose=(0., 0., 0.)), self.view, self.data)
                self.assertTrue(writing.wait(1.))
                for i in range(5):
                    log.record(dict(index=i))
                self.assertEqual(log.dropped, 1)
            finally:
                release.set()
                log.close()
        self.assertEqual(len((self.folder/'events.jsonl').read_text().splitlines()), 5)

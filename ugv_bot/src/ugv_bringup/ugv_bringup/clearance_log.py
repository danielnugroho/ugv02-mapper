"""Bounded, Pi-local clearance diagnostics. No file or grid work in the drive timer."""
import json
import logging
from logging.handlers import RotatingFileHandler
from math import ceil, floor
from pathlib import Path
from queue import Full, Queue
from threading import Thread

from .frontiers import MAX_REPOSITION


FOLDER = Path.home() / '.ros/log/ugv02-clearance'


class _PrivateLog(RotatingFileHandler):
    def handleError(self, record):
        # Never let logging print the pose or grid to stderr on a failed write.
        raise OSError('Clearance log write failed')


def local_grid(view, pose, data):
    """Copy only the nearby occupancy cells, in ROS row order including unknowns."""
    w, h, res, *_ = view.geometry
    u, v = map(floor, view.grid_point(pose))
    radius = min(40, ceil((MAX_REPOSITION + view.clearance) / res) + 2)
    x, y = max(0, u-radius), max(0, v-radius)
    right, bottom = min(w, u+radius+1), min(h, v+radius+1)
    if x >= right or y >= bottom:
        return None
    return dict(geometry=view.geometry, offset=[x, y],
                rows=[list(data[j*w+x:j*w+right]) for j in range(y, bottom)])


class ClearanceLog:
    """The observer replaces received grids and never mutates a submitted one."""
    def __init__(self, folder=FOLDER):
        self.folder = folder
        self.queue = Queue(maxsize=4)
        self.dropped = 0
        self.worker = Thread(target=self._write, daemon=True, name='clearance-log')
        self.worker.start()

    def record(self, event, view=None, data=None):
        try:
            self.queue.put_nowait((event, view, data))
        except Full:
            self.dropped += 1

    def _write(self):
        handler = None
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    return
                try:
                    if handler is None:
                        self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
                        handler = _PrivateLog(self.folder/'events.jsonl', maxBytes=2**21,
                                              backupCount=2, encoding='utf-8')
                    event, view, data = item
                    if view and view.geometry and data is not None and event['pose']:
                        event['grid'] = local_grid(view, event['pose'], data)
                    line = json.dumps(event, separators=(',', ':'), allow_nan=False)
                    handler.emit(logging.LogRecord('clearance', logging.INFO, '', 0, line, (), None))
                except (OSError, ValueError, TypeError, IndexError):
                    self.dropped += 1
                finally:
                    # Release even a large source grid while waiting for the next event.
                    item = event = view = data = None
        finally:
            if handler is not None:
                handler.close()

    def close(self):
        try:
            self.queue.put(None, timeout=.5)
        except Full:
            return
        self.worker.join(timeout=1.)

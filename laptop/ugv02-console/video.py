"""Opt-in MediaMTX camera with one replaceable frame between receiver and GUI."""
from collections import deque
from contextlib import closing
import os
import re
import shutil
import threading
import time

from PyQt6.QtCore import QObject, QTimer, pyqtSignal
from PyQt6.QtGui import QImage

from gui_config import GUI
from video_sources import (HEIGHT, WIDTH, SenderClock, ffmpeg_args, ffmpeg_frames,
                           gst_frames, gst_pipeline, gstreamer)

WARN_AGE = GUI.video_warning_ms / 1000
STALE_AGE = GUI.video_stale_ms / 1000


class Receiver(threading.Thread):
    """Each connection owns its slot. Old workers cannot update a reopened camera."""
    def __init__(self, frames, *args):
        super().__init__(name='camera-reader', daemon=True)
        self.frames, self.args = frames, args
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self.skipped = 0
        self.error = ''

    def run(self):
        times = deque(maxlen=120)
        timed = False
        try:
            with closing(self.frames(self.stop, *self.args)) as stream:
                for data, stamp in stream:
                    if self.stop.is_set():
                        return
                    # Some decoded frames lack metadata even after RTCP sync.
                    # Keep ageing the last verified image. Missing timestamps
                    # must neither refresh it nor invalidate it prematurely.
                    if timed and stamp is None:
                        self.skipped += 1
                        continue
                    now = time.monotonic()
                    times.append(now)
                    while times[0] <= now - 1:
                        times.popleft()
                    # Convert the sender time once. After that, age advances
                    # monotonically even if the laptop clock is adjusted.
                    delay = time.time() - stamp if stamp is not None else 0.
                    fault = ''
                    if stamp is not None:
                        timed = True
                        if delay < -GUI.video_clock_lead_ms / 1000:
                            fault = 'Check clocks'
                    with self.lock:
                        if self.latest is not None:
                            self.skipped += 1
                        self.latest = (data, now, now-max(0., delay), timed, fault,
                                       tuple(times), self.skipped)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
        else:
            self.error = 'The camera stream ended.'

    def take(self):
        with self.lock:
            result, self.latest = self.latest, None
        return result


class Camera(QObject):
    changed = pyqtSignal()

    def __init__(self, host, parent=None):
        super().__init__(parent)
        self.host = host
        self.reader = None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.check)
        self.backend = self.transport = ''
        self.fallback = False
        self._reset()

    def _reset(self):
        self.clock = SenderClock()
        self.state = 'sample'
        self.frame = QImage()
        self.detail = self.fault = ''
        self.last = self.source_time = 0.
        self.times = ()
        self.timed = False
        self.skipped = 0
        self._next_warning = WARN_AGE

    def open(self):
        self.close()
        self.backend = self.transport = ''
        mode = os.getenv('UGV_VIDEO_TRANSPORT', 'auto').lower()
        backend = os.getenv('UGV_VIDEO_BACKEND', 'auto').lower()
        if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9.\-]{0,252}', self.host):
            return self.fail('Use a hostname or IPv4 address in UGV_HOST.')
        if mode not in ('auto', 'udp', 'tcp'):
            return self.fail('Set UGV_VIDEO_TRANSPORT to auto, udp or tcp.')
        if backend not in ('auto', 'gst', 'ffmpeg'):
            return self.fail('Set UGV_VIDEO_BACKEND to auto, gst or ffmpeg.')
        self.gst = gstreamer() if backend != 'ffmpeg' else None
        if backend == 'gst' and not self.gst:
            return self.fail('GStreamer 1.22+ with RTSP and libav is required.')
        self.backend = 'GStreamer' if self.gst else 'FFmpeg'
        self.fallback = mode == 'auto'
        self._connect('udp' if mode == 'udp' else 'tcp')

    def _connect(self, transport):
        self.transport = transport
        url = f'rtsp://{self.host}:8554/cam'
        if self.gst:
            self._start(Receiver(gst_frames, self.gst, gst_pipeline(url, transport), self.clock))
        else:
            exe = shutil.which('ffmpeg')
            if not exe:
                return self.fail('Install FFmpeg or GStreamer for live viewing.')
            self._start(Receiver(ffmpeg_frames, [exe, *ffmpeg_args(url, transport)]))

    def _start(self, reader):
        self.reader = reader
        self.state, self.last = 'connecting', time.monotonic()
        reader.start()
        self.timer.start(16)
        self.changed.emit()

    @property
    def age(self):
        return time.monotonic() - (self.source_time if self.timed else self.last)

    @property
    def fps(self):
        cutoff = time.monotonic() - 1
        return sum(t > cutoff for t in self.times)

    @property
    def issue(self):
        if self.state != 'live':
            return 'Waiting for camera'
        return self.fault or ('Stale video' if self.age >= STALE_AGE else '')

    @property
    def status(self):
        if self.state != 'live':
            return {'sample':'Sample', 'connecting':'Linking', 'failed':'Offline'}[self.state]
        if issue := self.issue:
            return issue
        age = self.age
        source = 'Sender' if self.timed else 'Local'
        return f'{"Delayed · " if age >= WARN_AGE else ""}{source} {age*1000:.0f} ms'

    def check(self):
        if not self.reader:
            return
        latest = self.reader.take()
        if latest is not None:
            (data, self.last, self.source_time, self.timed,
             self.fault, self.times, self.skipped) = latest
            self.frame = QImage(data, WIDTH, HEIGHT, WIDTH*3, QImage.Format.Format_RGB888).copy()
            self.state = 'live'
        connecting = self.state == 'connecting'
        gap = time.monotonic() - self.last
        limit_ms = GUI.video_connect_ms if connecting else GUI.video_failure_ms
        if latest is None and (self.reader.error or gap > limit_ms / 1000):
            if connecting and self.fallback and self.transport == 'tcp':
                self.close()
                self._connect('udp')
            else:
                self.fail(self.reader.error or 'No recent frames. Check the rover and MediaMTX.')
        elif latest is not None or (not connecting and self.age >= self._next_warning):
            # A frozen stream supplies no frame event to repaint the warning.
            age = self.age
            self._next_warning = next((t for t in (WARN_AGE, STALE_AGE) if t > age), float('inf'))
            self.changed.emit()

    def fail(self, detail):
        self.close()
        self.state, self.detail = 'failed', detail
        self.changed.emit()

    def close(self):
        self.timer.stop()
        if self.reader:
            self.reader.stop.set()
            self.reader.join(.2)
            self.reader = None
        self._reset()
        self.changed.emit()

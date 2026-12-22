"""Opt-in, view-only MediaMTX client. No network access in sample mode."""
import re
import shutil
import time
from PyQt6.QtCore import QObject, QProcess, pyqtSignal
from PyQt6.QtGui import QImage

WIDTH, HEIGHT = 320, 240
FRAME_BYTES = WIDTH * HEIGHT * 3


def ffmpeg_args(host):
    """Decode the rover's 15 fps H.264 stream without queuing future frames."""
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9.\-]{0,252}', host):
        raise ValueError('Use a hostname or IPv4 address in UGV_HOST.')
    # FFmpeg scopes thread counts to the next file. Limit both the input
    # decoder and the rawvideo output. Auto frame threading added ~19 frames
    # of delay on the operator laptop. Keep the first keyframe during probing.
    size = f'{WIDTH}:{HEIGHT}'
    return [
        '-nostdin', '-hide_banner', '-loglevel', 'error',
        '-rtsp_transport', 'tcp', '-threads:v', '1', '-flags:v', '+low_delay',
        '-analyzeduration', '100000', '-probesize', '32768',
        '-i', f'rtsp://{host}:8554/cam',
        '-map', '0:v:0', '-an',
        '-vf', f'scale={size}:force_original_aspect_ratio=decrease,pad={size}:(ow-iw)/2:(oh-ih)/2',
        '-pix_fmt', 'rgb24', '-threads:v', '1', '-fps_mode', 'passthrough',
        '-flush_packets', '1', '-f', 'rawvideo', 'pipe:1',
    ]


class Camera(QObject):
    changed = pyqtSignal()

    def __init__(self, host, parent=None):
        super().__init__(parent)
        self.host = host
        self.proc = None
        self.state = 'sample'
        self.frame = QImage()
        self.detail = ''
        self.buffer = bytearray()
        self.last = 0.

    def open(self):
        self.close()
        try:
            args = ffmpeg_args(self.host)
        except ValueError as exc:
            self.fail(str(exc))
            return
        exe = shutil.which('ffmpeg')
        if not exe:
            self.fail('FFmpeg is required for live viewing.')
            return
        self._run(exe, args)

    def _run(self, exe, args):
        p = self.proc = QProcess(self)
        self.state, self.last = 'connecting', time.monotonic()
        p.readyReadStandardOutput.connect(lambda: self._read(p))
        p.readyReadStandardError.connect(lambda: self._error(p))
        p.finished.connect(lambda *_: self._ended(p))
        p.errorOccurred.connect(lambda *_: self._ended(p))
        p.start(exe, args)
        self.changed.emit()

    def _error(self, p):
        if p is self.proc:
            self.detail = bytes(p.readAllStandardError()).decode(errors='replace').strip()[-500:]

    def _read(self, p):
        if p is not self.proc:
            return
        self.feed(bytes(p.readAllStandardOutput()))

    def feed(self, chunk):
        self.buffer.extend(chunk)
        n = len(self.buffer) // FRAME_BYTES
        if n:
            # Use the newest complete frame. Keep the trailing partial one.
            data = bytes(self.buffer[(n-1)*FRAME_BYTES:n*FRAME_BYTES])
            del self.buffer[:n*FRAME_BYTES]
            self.frame = QImage(data, WIDTH, HEIGHT, WIDTH*3, QImage.Format.Format_RGB888).copy()
            self.last = time.monotonic()
            self.state = 'live'
            self.changed.emit()

    def check(self):
        if self.state in ('connecting', 'live'):
            if time.monotonic() - self.last > (9 if self.state == 'connecting' else 2):
                self.fail('No recent frames. Check the rover and MediaMTX.')

    def _ended(self, p):
        if p is self.proc:
            self.fail(self.detail or 'The camera stream ended.')

    def fail(self, detail):
        self.close()
        self.state, self.detail = 'failed', detail
        self.changed.emit()

    def close(self):
        p, self.proc = self.proc, None
        if p is not None:
            if p.state() != QProcess.ProcessState.NotRunning:
                p.kill()
                p.waitForFinished(600)
            p.deleteLater()
        self.state, self.frame, self.detail = 'sample', QImage(), ''
        self.buffer.clear()
        self.changed.emit()

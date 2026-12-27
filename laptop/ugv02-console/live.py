"""Sensor readers. Each source expires independently."""
import base64
import json
import math
import os
from pathlib import Path
import re
import shlex
import time
import zlib
from collections import deque
from dataclasses import dataclass
from PyQt6.QtCore import QObject, QPointF, QProcess
from PyQt6.QtGui import QImage, QColor, QPolygonF

from model import elapsed
from rover_config import DASHBOARD
from slam_log import SlamLog, Timing, metrics


def source(filename):
    path = Path(__file__).with_name(filename)
    return path.read_text() if path.is_file() else __loader__.get_data(str(path)).decode()


def ssh_options(host):
    user = os.getenv('UGV_USER') or os.getenv('USER')
    repo = os.getenv('UGV_REPO') or 'ugv02-mapper'
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.-]{0,252}', host):
        raise ValueError('Invalid UGV_HOST')
    if not user or not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_.-]*', user):
        raise ValueError('Invalid UGV_USER')
    if not re.fullmatch(r'[a-zA-Z0-9_-][a-zA-Z0-9_.-]*', repo):
        raise ValueError('UGV_REPO should name the checkout in the rover home directory.')
    return ['-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o',
            'ConnectTimeout=5', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
            '-o', 'ForwardAgent=no', f'{user}@{host}']


def ssh_args(host, kind):
    options = ssh_options(host)
    repo = os.getenv('UGV_REPO') or 'ugv02-mapper'
    # Code is supplied as an argument. Stdin stays open for the lifetime signal.
    if kind == 'ros':
        command = shlex.join(['docker', 'exec', '-i', 'ugv_brain', 'bash', '-c',
                              'source /opt/ros/jazzy/setup.bash && exec python3 -u -c "$1"',
                              'ugv_console_observer', source('ros_reader.py')])
    else:
        # The transient host reader runs outside ROS and needs no YAML package.
        command = shlex.join(['python3', '-u', '-c', source('host_reader.py'), repo,
                              str(DASHBOARD['ina219_bus']), str(DASHBOARD['ina219_address'])])
    return options + [command]


class Reader(QObject):
    def __init__(self, feed, kind):
        super().__init__(feed)
        self.feed = feed
        self.kind = kind
        self.proc = None
        self.error = ''
        self.buffer = bytearray()
        self.retry = 0
        self.last = 0
        self.pulse = 0

    def open(self):
        try:
            args = ssh_args(self.feed.host, self.kind)
        except ValueError as exc:
            self.error = str(exc)
            self.retry = float('inf')
            return
        proc = self.proc = QProcess(self)
        self.last = time.monotonic()
        self.error = ''
        self.buffer.clear()
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.readyReadStandardError.connect(lambda: self.stderr(proc))
        proc.finished.connect(lambda *_: self.ended(proc))
        proc.errorOccurred.connect(lambda *_: self.ended(proc))
        proc.start('ssh', args)

    def read(self, proc):
        if proc is not self.proc:
            return
        self.buffer.extend(bytes(proc.readAllStandardOutput()))
        while b'\n' in self.buffer:
            line, _, self.buffer = self.buffer.partition(b'\n')
            if not line.startswith(b'{'):
                continue
            try:
                msg = json.loads(line)
                if not isinstance(msg, dict) or 'sent' not in msg:
                    continue
                self.last = time.monotonic()
                self.feed.accept(self.kind, msg)
                self.error = ''
            except (ValueError, TypeError, KeyError, OverflowError, zlib.error) as exc:
                self.error = 'Invalid data from '+self.kind
        if len(self.buffer) > 12000000:
            self.buffer.clear()
            self.error = 'Oversized update'

    def stderr(self, proc):
        if proc is self.proc:
            lines = bytes(proc.readAllStandardError()).decode(errors='replace').strip().splitlines()
            if lines:
                self.error = lines[-1][:230]

    def ended(self, proc):
        if proc is self.proc:
            self.error = self.error or proc.errorString() or 'Connection closed'
            self.feed.log(self.kind.upper(), self.error)
            self.proc = None
            self.retry = time.monotonic() + 8
            self.feed.expire(self.kind)
            proc.deleteLater()

    def tick(self, now):
        if self.proc is None:
            if now >= self.retry:
                self.open()
        elif now-self.last > 12:
            self.error = 'Stream timed out'
            self.proc.kill()
        elif now-self.pulse > 1.5:
            self.pulse = now
            self.proc.write(b'.\n')

    def close(self):
        proc, self.proc = self.proc, None
        if proc:
            proc.closeWriteChannel()
            if not proc.waitForFinished(400):
                proc.terminate()
                if not proc.waitForFinished(300):
                    proc.kill()
                    proc.waitForFinished(300)
            proc.deleteLater()


def decode_grid(data):
    w, h, res, x, y, yaw, packed = data
    if not (type(w) is int and type(h) is int and 0 < w <= 8192 and 0 < h <= 8192 and
            w*h <= 8000000 and 0 < res < 10 and all(math.isfinite(v) for v in (x, y, yaw))):
        raise ValueError('Unexpected grid dimensions')
    decoder = zlib.decompressobj()
    pixels = decoder.decompress(base64.b64decode(packed, validate=True), w*h+1)
    if not decoder.eof or len(pixels) != w*h:
        raise ValueError('Unexpected map length')
    img = QImage(pixels, w, h, w, QImage.Format.Format_Indexed8).copy()
    palette = [QColor('#40505a').rgba() if i < 35 else QColor('#8b9ba4').rgba()
               if i < 65 else QColor('#d9e3e6').rgba() for i in range(255)]
    img.setColorTable(palette + [0])
    return img, w*res, h*res, x, y, yaw


def point_pair(pair):
    return (isinstance(pair, (list, tuple)) and len(pair) == 2 and
            all(type(v) in (int, float) and math.isfinite(v) for v in pair))


@dataclass(eq=False)
class FrontierOverlay:
    stamp: int
    mode: str
    message: str
    edges: QPolygonF
    goals: list

    @classmethod
    def decode(cls, data):
        stamp, mode = data['stamp'], data['mode']
        edges, goals = data['edges'], data['goals']
        if (type(stamp) != int or stamp <= 0 or mode not in ('manual','survey') or
                not isinstance(data['message'], str) or len(data['message']) > 64 or
                not isinstance(edges, list) or not isinstance(goals, list) or
                len(edges) > 4096 or len(goals) > 3 or not all(map(point_pair, edges+goals))):
            raise ValueError('Invalid frontier preview')
        return cls(stamp, mode, data['message'], QPolygonF([QPointF(*p) for p in edges]), goals)


class Feed(QObject):
    def __init__(self, host, parent=None):
        super().__init__(parent)
        self.host = host
        self.start = time.monotonic()
        self.events = deque(maxlen=100)
        self.values = {}
        self.history = deque(maxlen=48)
        self.track = deque(maxlen=1600)
        self.show_frontiers = True
        self.slam_log = SlamLog()
        self.timing = Timing(self.start)
        self.readers = {k:Reader(self,k) for k in ('ros', 'host')}
        self.last_state = {}
        self.verified = False
        self.log('Connect', f'Opening read-only feeds from {host}.')

    @property
    def seconds(self):
        return time.monotonic()-self.start

    def log(self, name, text):
        self.events.appendleft((elapsed(self.seconds), name, text))

    def expire(self, kind):
        self.values = {k:v for k,v in self.values.items() if (k == 'host') != (kind == 'host')}
        if kind == 'ros':
            self.track.clear()
            self.last_state.pop('queue', None)
        else:
            self.history.clear()

    def accept(self, kind, data):
        now = time.monotonic()
        # The laptop and the rover sync via chrony. Never make old queued packets look fresh.
        age = time.time()-float(data['sent'])
        if not math.isfinite(age) or age < -3 or age > (5 if kind == 'host' else 1.5):
            if not self.last_state.get('lag_'+kind):
                self.log('Timing', kind.upper()+' timestamps out of range. Check the link and clock sync.')
            self.last_state['lag_'+kind] = True
            self.expire(kind)
            return
        self.last_state['lag_'+kind] = False
        for k, val in data.items():
            if k == 'sent' or (kind == 'host') != (k == 'host'):
                continue
            if k == 'grid':
                val = decode_grid(val)
            elif k == 'frontiers':
                val = FrontierOverlay.decode(val)
            elif k == 'slam':
                val = metrics(val)
            elif k == 'host' and 'cpu' in val:
                self.history.append(val['cpu'])
            elif k == 'pose':
                if self.track and math.hypot(val[0]-self.track[-1][0], val[1]-self.track[-1][1]) > .9:
                    self.track.clear()
                if not self.track or math.hypot(val[0]-self.track[-1][0], val[1]-self.track[-1][1]) > .03:
                    self.track.append(val[:2])
            self.values[k] = now-max(0., age), val
        if kind == 'ros' and 'slam' in data:
            report = self.values['slam'][1]
            self.record(now, report)
            warning = report['queue_max']
            if warning and not self.last_state.get('queue'):
                self.log('SLAM', f'Backlog reported · {warning} scans waiting. Pause to let SLAM catch up.')
            self.last_state['queue'] = bool(warning)

    def record(self, now, report):
        self.slam_log.record(now-self.start, report, self.get('ekf') or self.get('wheel'),
                             self.get('host', {}), self.timing.summary(now))
        self.timing = Timing(now)

    def get(self, key, default=None):
        entry = self.values.get(key)
        limit = {'host':6, 'grid':10, 'grid_stamp':10, 'frontiers':10, 'graph':5, 'slam':2.5, 'cmd':.65, 'imu_ok':3,
                 'front_flags':.8, 'rear_flags':.8}.get(key, 1.5)
        if entry and time.monotonic()-entry[0] < limit:
            return entry[1]
        return default

    def age(self, key):
        if key not in self.values:
            return 'Waiting'
        age = time.monotonic()-self.values[key][0]
        return f'{age:.1f} s' if self.get(key) is not None else 'Stale'

    def overlay(self):
        state = self.get('drive_state', {})
        mode = state.get('frontiers')
        if (not self.get('grid') or mode not in ('manual', 'survey')
                or state.get('mode') != ('manual' if mode == 'manual' else 'mission')
                or (state.get('slam') or {}).get('mode') not in ('new','continue')):
            return '', None, None
        hints = self.get('frontiers')
        if not self.show_frontiers or not self.get('pose'):
            return mode, None, None
        goal = state.get('explore_goal') if mode == 'survey' else None
        if hints and (hints.stamp != self.get('grid_stamp') or hints.mode != mode):
            hints = None
        return mode, hints, goal if point_pair(goal) else None

    def tick(self, camera):
        now = time.monotonic()
        # Keep the local evidence even when the ROS observer stops reporting.
        if self.timing.ticks and now-self.timing.start >= 1.5:
            self.record(now, {})
        if self.slam_log.error:
            if not self.last_state.get('csv_failed'):
                self.log('SLAM', 'CSV unavailable · ' + self.slam_log.error)
                self.last_state['csv_failed'] = True
        elif self.slam_log.path and not self.last_state.get('csv_started'):
            self.log('SLAM', 'Recording ' + self.slam_log.path.name)
            self.last_state['csv_started'] = True
        for reader in self.readers.values():
            reader.tick(now)
        host = self.get('host')
        if host is not None:
            camera.clock.version = host.get('mediamtx', '')
        streams = {'Host': self.get('host') is not None, 'Chassis': self.get('telemetry') is not None,
                   'Camera': not camera.issue, 'Scan': self.get('scan') is not None,
                   'SLAM': self.get('grid') is not None and self.get('pose') is not None}
        if not self.verified and all(streams.values()) and self.get('ekf') and self.get('host',{}).get('brain') and self.get('sonar_left') and self.get('sonar_right'):
            self.verified = True
            print('UGV02 live monitor receiving camera, map, pose, odometry, scan, sonar, chassis, UPS and host health.', flush=True)
        for k, state in streams.items():
            if state != self.last_state.get(k, False):
                reason = camera.issue if k == 'Camera' else 'Updates stopped.'
                self.log(k, 'Receiving updates.' if state else reason)
            self.last_state[k] = state

    def close(self):
        if self.timing.ticks or self.timing.writes:
            self.record(time.monotonic(), {})
        for reader in self.readers.values():
            reader.close()
        self.slam_log.close()
        self.deleteLater()

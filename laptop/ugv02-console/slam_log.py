"""Local numeric SLAM and console diagnostics. Never wait for disk in the drive loop."""
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import queue
import threading


FIELDS = ('observer_s', 'window_s', 'scan_hz', 'scan_ms', 'pose_hz', 'pose_ms',
          'pose_peak_ms', 'pose_gap_s', 'poses', 'map_interval_s', 'map_projections',
          'tf_fallbacks', 'tf_misses', 'queue_warnings', 'queue_max', 'queue_peak')
HOST = ('cpu', 'temp', 'clock', 'rail', 'flags')
HEADER = ('elapsed_s', *FIELDS, 'linear_m_s', 'angular_rad_s',
          'cpu_pct', 'temp_c', 'clock_mhz', 'rail_v', 'flags', 'dropped_rows',
          'gui_window_s', 'gui_paints', 'paint_mean_ms', 'paint_max_ms',
          'control_ticks', 'control_gap_max_ms', 'drive_writes', 'write_gap_max_ms',
          'pi_command_age_max_ms')


class Timing:
    """One window of GUI-thread counters. No per-frame history or clock sync."""
    def __init__(self, start):
        self.start = start
        self.paints = self.ticks = self.writes = 0
        self.paint_sum = self.paint_max = self.control_gap = self.write_gap = 0.
        self.pi_age = None

    def paint(self, duration):
        self.paints += 1
        self.paint_sum += duration
        self.paint_max = max(self.paint_max, duration)

    def control(self, gap):
        self.ticks += 1
        self.control_gap = max(self.control_gap, gap)

    def write(self, gap):
        self.writes += 1
        self.write_gap = max(self.write_gap, gap)

    def command_age(self, ms):
        if type(ms) is int and 0 <= ms <= 2**31 - 1:
            self.pi_age = max(self.pi_age or 0, ms)

    def summary(self, now):
        return (round(now - self.start, 3), self.paints,
                round(1000*self.paint_sum/self.paints, 2) if self.paints else None,
                round(1000*self.paint_max, 2) if self.paints else None,
                self.ticks, round(1000*self.control_gap, 2) if self.ticks else None,
                self.writes, round(1000*self.write_gap, 2) if self.write_gap else None,
                self.pi_age)


def metrics(data):
    """Only accept non-negative numeric observer fields, never payloads or text."""
    if not isinstance(data, dict):
        raise ValueError('Invalid SLAM report')
    out = {k: data.get(k) for k in FIELDS}
    if any(v is not None and (type(v) not in (int, float) or not math.isfinite(v) or v < 0)
           for v in out.values()):
        raise ValueError('Invalid SLAM metric')
    return out


class SlamLog:
    def __init__(self):
        self.enabled = os.getenv('UGV_SLAM_LOG') != '0'
        self.path = self.worker = None
        self.error = ''
        self.dropped = 0
        self.pending = queue.Queue(maxsize=32)
        self.done = threading.Event()

    def record(self, seconds, stats, odom, host, timing):
        if not self.enabled or self.error or self.done.is_set():
            return
        if self.worker is None:
            self.worker = threading.Thread(target=self._write, daemon=True, name='slam-csv')
            try:
                self.worker.start()
            except RuntimeError as exc:
                self.error, self.worker = str(exc), None
                return
        motion = odom[3:5] if odom and len(odom) >= 5 else (None, None)
        row = (round(seconds, 3), *(stats.get(k) for k in FIELDS), *motion,
               *(host.get(k) for k in HOST), self.dropped, *timing)
        try:
            self.pending.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        try:
            state = Path(os.getenv('XDG_STATE_HOME') or Path.home()/'.local/state')
            folder = state/'ugv02'/'slam'
            folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            path = folder/datetime.now().strftime('slam-%Y%m%d-%H%M%S-%f.csv')
            with path.open('x', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(HEADER)
                self.path = path
                while not self.done.is_set() or not self.pending.empty():
                    try:
                        row = self.pending.get(timeout=.1)
                    except queue.Empty:
                        continue
                    writer.writerow(v if type(v) in (int, float) else None for v in row)
                    stream.flush()
        except (OSError, RuntimeError, csv.Error) as exc:
            self.error = str(exc)

    def close(self):
        self.done.set()
        if self.worker:
            self.worker.join(.3)

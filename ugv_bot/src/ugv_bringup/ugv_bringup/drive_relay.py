"""Installed relay for the console SSH connection. Accept data only."""

import fcntl
import socket
import subprocess
import time
from pathlib import Path

from ugv_bringup.manual_input import ROOT


def active_launch():
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().decode(errors='replace').split(chr(0))
        except OSError:
            continue
        if any(a.endswith('/ros2') and args[i+1:i+2] == ['launch'] for i, a in enumerate(args)):
            return True
        if any(a.endswith(('/serial_bridge', '/manual_bridge.py')) for a in args):
            return True
    return False


def connect(start, path, mode):
    if mode not in ('manual', 'mission'):
        raise ValueError('Unknown launch mode')
    ROOT.mkdir(mode=0o700, exist_ok=True)
    if ROOT.is_symlink() or ROOT.stat().st_uid != 0 or ROOT.stat().st_mode & 0o077:
        raise RuntimeError('Unsafe drive socket directory')
    with (ROOT / 'start.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        sock.settimeout(.3)
        try:
            sock.connect(str(path))
            return sock
        except (FileNotFoundError, ConnectionRefusedError):
            pass
        if active_launch():
            raise RuntimeError('No shared console socket. Check the launch and installed rover version.')
        if not start:
            raise RuntimeError('Console session ended. Reopen with gui drive or gui missions --live.')
        if not all(Path(p).exists() for p in ('/dev/rplidar', '/dev/ttyAMA0', '/dev/gpiochip4')):
            raise RuntimeError('LiDAR, UART or GPIO device is missing.')
        ws = Path('/root/ros2_ws')
        label = 'drive' if mode == 'manual' else 'mission'
        log = ws / time.strftime(f'console-{label}-launch-%Y%m%d-%H%M%S.log')
        with log.open('x') as record:
            process = subprocess.Popen(
                ['ros2', 'launch', 'ugv_bringup', 'ugv_slam_launch.py', f'drive_mode:={mode}'],
                cwd=ws, stdin=subprocess.DEVNULL, stdout=record,
                stderr=subprocess.STDOUT, start_new_session=True)
        for _ in range(150):
            if process.poll() is not None:
                break
            try:
                sock.connect(str(path))
                return sock
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(.1)
        raise RuntimeError('Drive controller unavailable. Check ' + log.name)

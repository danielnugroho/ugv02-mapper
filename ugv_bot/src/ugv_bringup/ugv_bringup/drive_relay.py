"""Installed relay for the console SSH connection. Accept data only."""

import fcntl
import json
import os
import select
import socket
import subprocess
import time
from pathlib import Path

from ugv_bringup.manual_input import PROTOCOL, ROOT, SOCKET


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


def connect(start):
    ROOT.mkdir(mode=0o700, exist_ok=True)
    if ROOT.is_symlink() or ROOT.stat().st_uid != 0 or ROOT.stat().st_mode & 0o077:
        raise RuntimeError('Unsafe drive socket directory')
    with (ROOT / 'start.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        sock.settimeout(.3)
        try:
            sock.connect(str(SOCKET))
            return sock
        except (FileNotFoundError, ConnectionRefusedError):
            pass
        if active_launch():
            raise RuntimeError('No manual socket. Check the running launch before switching modes.')
        if not start:
            raise RuntimeError('Manual session ended. Reopen with --drive.')
        if not all(Path(p).exists() for p in ('/dev/rplidar', '/dev/ttyAMA0', '/dev/gpiochip4')):
            raise RuntimeError('LiDAR, UART or GPIO device is missing.')
        ws = Path('/root/ros2_ws')
        log = ws / time.strftime('console-drive-launch-%Y%m%d-%H%M%S.log')
        with log.open('x') as record:
            process = subprocess.Popen(
                ['ros2', 'launch', 'ugv_bringup', 'ugv_slam_launch.py', 'drive_mode:=manual'],
                cwd=ws, stdin=subprocess.DEVNULL, stdout=record,
                stderr=subprocess.STDOUT, start_new_session=True)
        for _ in range(150):
            if process.poll() is not None:
                break
            try:
                sock.connect(str(SOCKET))
                return sock
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(.1)
        raise RuntimeError('Drive controller unavailable. Check ' + log.name)


def main():
    buf = b''
    while b'\n' not in buf:
        part = os.read(0, 4096)
        if not part or len(buf) + len(part) > 4096:
            return
        buf += part
    raw, buf = buf.split(b'\n', 1)
    init = json.loads(raw)
    if (not isinstance(init, dict) or set(init) != {'protocol','owner','resume','start'}
            or init['protocol'] != PROTOCOL or not isinstance(init['owner'], str)
            or len(init['owner']) != 32 or type(init['resume']) is not bool
            or type(init['start']) is not bool):
        raise ValueError('Invalid drive handshake. Check console and rover versions.')
    sock = connect(init['start'])
    sock.send(json.dumps(['HELLO', init['owner'], init['resume']]).encode())
    last = time.monotonic()
    try:
        while time.monotonic()-last < 4:
            ready,_,_ = select.select([0,sock], [], [], .10)
            if 0 in ready:
                part = os.read(0,4096)
                if not part:
                    break
                last = time.monotonic()
                buf += part
            if len(buf)>4096:
                break
            while b'\n' in buf:
                line, buf = buf.split(b'\n',1)
                if line != b'.':
                    if len(line)>200:
                        return
                    sock.send(line)
            if sock in ready:
                row = sock.recv(1024)
                if not row:
                    break
                print(row.decode(),flush=True)
    finally:
        sock.close()


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(json.dumps({'error':str(exc)}), flush=True)

"""Transient helper run by SSH inside ugv_brain for explicit --drive sessions.

Only a private Unix socket connects this transport to the guarded bridge.
No listener is exposed over TCP. An existing stock launch is never replaced.
"""
import fcntl
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import tempfile
import time

WS = Path('/root/ros2_ws')


def launch_source(text, folder):
    """Make a checked copy of the installed launch description. Leave the original intact."""
    pattern = "package='ugv_bringup',\n            executable='serial_bridge',"
    if text.count(pattern) != 1 or text.count("name='ugv_serial_bridge'") != 1:
        raise ValueError('Unsupported serial bridge launch entry')
    text = text.replace(pattern, "executable='/usr/bin/python3',\n            arguments=["+
                        repr(str(folder/'manual_bridge.py'))+"],")
    for executable, prefix in [('laser_safety','laser'), ('virtual_bumper','sonar')]:
        match = f"executable='{executable}',"
        if text.count(match) != 1:
            raise ValueError('Unsupported safety node layout')
        remaps = [('safety/'+d+'_clear', '/console/'+prefix+'/'+d) for d in ('front','rear')]
        text = text.replace(match, match+'\n            remappings='+repr(remaps)+',')
    compile(text, 'ugv_console.launch.py', 'exec')
    return text


def launch(files, start):
    from ament_index_python.packages import get_package_share_directory
    os.umask(0o077)
    root = Path('/tmp/ugv02-manual-console')
    root.mkdir(mode=0o700,exist_ok=True)
    if root.is_symlink() or root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
        raise RuntimeError('Unsafe manual session directory')
    with (root/'start.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        pointer = root/'session'
        current = pointer.read_text().strip() if pointer.exists() else ''
        if current and (Path(current).parent!=root or Path(current).is_symlink()):
            raise RuntimeError('Invalid session folder')
        processes = [p.joinpath('cmdline') for p in Path('/proc').glob('[0-9]*') if p.name != str(os.getpid())]
        running = []
        for path in processes:
            try:
                args = path.read_bytes().decode(errors='replace').split(chr(0))
            except OSError:
                continue
            if any(a.endswith('/ros2') and args[i+1:i+2]==['launch'] for i,a in enumerate(args)):
                running.append(args)
            elif any(a.endswith('/serial_bridge') or a.endswith('/manual_bridge.py') for a in args):
                running.append(args)
        if running:
            if current and all(any(a in (current+'/ugv_console.launch.py',current+'/manual_bridge.py')
                                   for a in args) for args in running):
                for file, text in files.items():
                    if (Path(current)/file).read_text() != text:
                        raise RuntimeError('Manual bridge version differs. Restart the session.')
                return Path(current)
            raise RuntimeError('Another ROS launch is active. Stop it before starting manual mode.')
        if not start:
            raise RuntimeError('Manual session ended. Reopen with --drive.')
        if not all(Path(p).exists() for p in ('/dev/rplidar','/dev/ttyAMA0','/dev/gpiochip4')):
            raise RuntimeError('LiDAR, UART or GPIO device is missing.')
        here = Path(tempfile.mkdtemp(prefix='run-', dir=root))
        src = Path(get_package_share_directory('ugv_bringup'))/'launch'/'ugv_slam_launch.py'
        lf = here/'ugv_console.launch.py'
        lf.write_text(launch_source(src.read_text(),here))
        for file, text in files.items():
            compile(text, file, 'exec')
            (here/file).write_text(text)
        pointer.write_text(str(here))
        log = WS/time.strftime('console-drive-launch-%Y%m%d-%H%M%S.log')
        with log.open('x') as record:
            process = subprocess.Popen(['ros2','launch',str(lf)], cwd=WS, stdin=subprocess.DEVNULL,
                        stdout=record, stderr=subprocess.STDOUT, start_new_session=True)
        for _ in range(120):
            if process.poll() is not None:
                raise RuntimeError('Launch exited. Check '+log.name)
            if (here/'drive.sock').exists():
                return here
            time.sleep(.1)
        raise RuntimeError('Bridge unavailable. Check '+log.name)


def main():
    buf = b''
    while b'\n' not in buf:
        part = os.read(0,65536)
        if not part or len(buf)>100000:
            return
        buf += part
    raw, buf = buf.split(b'\n',1)
    init = json.loads(raw)
    files = {name:init[name] for name in ('manual_bridge.py','drive_policy.py')}
    folder = launch(files, init.get('start') is True)
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sock.settimeout(.3)
    sock.connect(str(folder/'drive.sock'))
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

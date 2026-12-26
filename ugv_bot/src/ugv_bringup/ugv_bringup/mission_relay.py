"""Attach stdin/stdout to the shared console launch. SSH loss never owns its lifetime."""
import json
import os
import select
import sys
import time

from .drive_relay import connect
from .mission_transport import MAX_PACKET, SOCKET


def relay(sock):
    buf = b''
    last = time.monotonic()
    while time.monotonic()-last < 4:
        ready, _, _ = select.select([0, sock], [], [], .2)
        if sock in ready:
            packet = sock.recv(MAX_PACKET+1)
            if not packet or len(packet) > MAX_PACKET:
                return
            sys.stdout.buffer.write(packet+b'\n')
            sys.stdout.buffer.flush()
        if 0 in ready:
            part = os.read(0, MAX_PACKET)
            if not part:
                return
            last = time.monotonic()
            buf += part
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                if len(line) > MAX_PACKET:
                    return
                sock.send(line)
            if len(buf) > MAX_PACKET:
                return


if __name__ == '__main__':
    try:
        args = sys.argv[1:]
        selection = None
        if len(args) >= 2 and args[-2] == '--slam':
            if '--start' not in args[:-2] or len(args[-1]) > 512:
                raise ValueError('Map selection requires a new launch.')
            selection = json.loads(args[-1])
            if not isinstance(selection, dict):
                raise ValueError('Invalid map selection.')
            args = args[:-2]
        if any(arg not in ('--start', '--manual') for arg in args):
            raise ValueError('Invalid console relay options')
        mode = 'manual' if '--manual' in args else 'mission'
        with connect('--start' in args, SOCKET, mode, selection) as connection:
            relay(connection)
    except Exception as exc:
        print(json.dumps({'error': str(exc)}), flush=True)

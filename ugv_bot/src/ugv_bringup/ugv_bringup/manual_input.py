"""Nonblocking local operator input for the installed serial bridge."""

import json
import socket
import time
from pathlib import Path

ROOT = Path('/run/ugv02')
SOCKET = ROOT / 'drive.sock'
PROTOCOL = 1


class ManualInput:
    def __init__(self, gate):
        self.gate = gate
        self.peer = None
        self.identified = False
        ROOT.mkdir(mode=0o700, exist_ok=True)
        if ROOT.is_symlink() or ROOT.stat().st_uid != 0 or ROOT.stat().st_mode & 0o077:
            raise RuntimeError('Unsafe drive socket directory')
        # The bridge already holds the exclusive UART lock. Remove a stale
        # socket left by a previous unclean shutdown inside this container.
        SOCKET.unlink(missing_ok=True)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.server.setblocking(False)
        self.server.bind(str(SOCKET))
        self.server.listen(1)

    def drop(self, why):
        self.gate.pause(why)
        self.identified = False
        if self.peer:
            self.peer.close()
        self.peer = None

    def poll(self):
        try:
            client, _ = self.server.accept()
        except BlockingIOError:
            client = None
        if client:
            client.setblocking(False)
            if self.peer:
                try:
                    client.send(b'{"error":"Controller already connected"}')
                except OSError:
                    pass
                client.close()
            else:
                self.peer = client
                self.hello_deadline = time.monotonic() + 2.
        if not self.peer:
            return
        if not self.identified and time.monotonic() > self.hello_deadline:
            self.drop('Missing controller identity')
            return
        # Never replay an unbounded backlog of key events.
        for _ in range(10):
            try:
                packet = self.peer.recv(256)
            except BlockingIOError:
                return
            if not packet:
                self.drop('Link closed')
                return
            msg = json.loads(packet)
            if not self.identified:
                if (not isinstance(msg, list) or len(msg)!=3 or msg[0]!='HELLO' or
                        not isinstance(msg[1], str) or len(msg[1])!=32 or type(msg[2]) is not bool):
                    self.drop('Invalid controller identity')
                    return
                self.gate.attach(msg[1], msg[2])
                self.identified = True
            else:
                self.gate.receive(msg, time.monotonic())
        self.drop('Command backlog')

    def update(self):
        try:
            self.poll()
            if self.peer and self.identified:
                status = self.gate.status(time.monotonic())
                self.peer.send(json.dumps(status).encode())
        except (OSError, ValueError, TypeError, OverflowError):
            self.drop('Control connection lost')

    def close(self):
        self.drop('Bridge shutdown')
        self.server.close()
        SOCKET.unlink(missing_ok=True)

"""One local SSH relay at a time. No shell commands, filenames or motor setpoints."""
from collections import deque
from math import ceil
import fcntl
import json
import socket
import time

from .manual_input import ManualInput, ROOT
from .mission_supervisor import RADIO_TIMEOUT
from .utils.constants import HARDWARE, CONTROL_RATE_HZ

SOCKET = ROOT / 'mission.sock'
MAX_PACKET = 65536
VERSION = 4


class MissionSocket:
    def __init__(self, supervisor, path=SOCKET):
        self.supervisor, self.path = supervisor, path
        self.manual = ManualInput(supervisor.io.gate)
        self.peer = self.sent_plan = None
        self.last = self.sent = 0.
        # At higher control rates keep tickets for the full radio deadline.
        self.tickets = deque(maxlen=max(16, ceil(CONTROL_RATE_HZ * RADIO_TIMEOUT) + 1))
        self.error = ''
        root = path.parent
        root.mkdir(mode=0o700, exist_ok=True)
        if root.is_symlink() or root.stat().st_uid != 0 or root.stat().st_mode & 0o077:
            raise RuntimeError('Unsafe mission socket directory')
        self.lock = (root / 'mission.lock').open('a')
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        path.unlink(missing_ok=True)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.server.setblocking(False)
        self.server.bind(str(path))
        self.server.listen(1)

    def close(self):
        self.drop(time.monotonic())
        self.server.close()
        self.path.unlink(missing_ok=True)
        self.lock.close()

    def drop(self, now):
        if self.peer:
            self.peer.close()
            self.peer = None
            self.manual.drop()
            self.supervisor.lost(now)
        self.tickets.clear()
        self.sent_plan = None
        self.sent = 0.
        self.error = ''

    def receive(self, msg, now):
        s = self.supervisor
        if not isinstance(msg, dict) or msg.get('version') != VERSION:
            raise ValueError('Console protocol mismatch. Update laptop and rover together.')
        if self.manual.owner is None:
            if msg.get('action') != 'hello':
                raise ValueError('Expected console identity')
            self.manual.attach(msg.get('owner'), msg.get('resume'))
            return
        ticket = msg.get('ticket')
        # Ignore delayed link echoes from the old mode or plan. They carry
        # no authority and must not hide the result of a newer request.
        if msg.get('action') == 'heartbeat':
            if (type(ticket) is int and ticket in self.tickets and msg.get('revision') == s.revision
                    and 0 <= now-ticket/1e6 < RADIO_TIMEOUT):
                s.check_link(now)
                s.heartbeat(ticket/1e6)
            return
        if type(ticket) is not int or ticket not in self.tickets:
            raise ValueError('Expired operator request')
        action = msg.get('action')
        if msg.get('revision') != s.revision:
            raise ValueError('Plan changed. Review the current mission.')
        if action == 'drive':
            if s.mode != 'manual' or s.switching or msg.get('epoch') != s.epoch:
                raise ValueError('Manual input unavailable')
            self.manual.gate.receive([ticket, msg.get('intent')], now)
            # Both timestamps are Pi monotonic. Include late requests even when
            # the gate declined them. Never use this measurement to renew motion.
            age = round((now - ticket/1e6) * 1000)
            self.manual.command_age_ms = max(self.manual.command_age_ms or 0, age)
            self.error = ''
            return
        # Pause and abort can only reduce authority for this particular run.
        if action in ('pause', 'abort'):
            s.request(action, now)
            self.error = ''
            return
        if not 0 <= now-ticket/1e6 < RADIO_TIMEOUT:
            raise ValueError('Expired operator request')
        s.check_link(now)
        s.heartbeat(ticket/1e6)
        # A takeover can brake across step boundaries in the same run.
        # Pre-handover tickets are discarded on completion.
        if action != 'manual' and msg.get('epoch') != s.epoch:
            raise ValueError('State changed. Review the current step.')
        if action == 'stage':
            s.stage(msg.get('plan'))
        elif action == 'explore':
            if set(msg) != {'action','version','revision','epoch','ticket','radio'}:
                raise ValueError('Explore requires a radio policy and accepts no plan or destination')
            s.request(action, now, radio=msg['radio'])
        elif 'radio' in msg:
            raise ValueError('Cannot change the radio policy during a run')
        else:
            s.request(action, now)
        self.error = ''

    def poll(self, now):
        try:
            client, _ = self.server.accept()
        except BlockingIOError:
            client = None
        if client:
            client.setblocking(False)
            if self.peer:
                with client:
                    try:
                        client.send(b'{"error":"Another operator console is connected"}')
                    except OSError:
                        pass
            else:
                self.peer = client
                self.last = now
        if not self.peer:
            return
        try:
            for _ in range(8):
                try:
                    raw = self.peer.recv(MAX_PACKET+1)
                except BlockingIOError:
                    break
                if not raw or len(raw) > MAX_PACKET:
                    return self.drop(now)
                self.last = now
                try:
                    self.receive(json.loads(raw), now)
                except (ValueError, TypeError, RecursionError, OverflowError) as exc:
                    self.error = str(exc)[:120]
                    if self.manual.owner is None:
                        self.peer.send(json.dumps(dict(error=self.error)).encode())
                        return self.drop(now)
            else:
                return self.drop(now)
            if now-self.last >= max(3., RADIO_TIMEOUT):
                self.drop(now)
        except OSError:
            self.drop(now)

    def report(self, now):
        s = self.supervisor
        manual = s.mode == 'manual'
        if self.manual.gate.manual != manual:
            self.tickets.clear()
            self.manual.select(manual)
            self.sent = 0.
        if not self.peer or self.manual.owner is None:
            return
        if not manual and not s.switching and now-self.sent < min(.09, RADIO_TIMEOUT / 3):
            return
        status = s.status(now)
        if manual and not s.switching:
            status['drive'] = self.manual.gate.status(now)
            if self.manual.command_age_ms is not None:
                status['drive']['command_age_ms'] = self.manual.command_age_ms
        ticket = int(now*1e6)
        status.update(version=VERSION, ticket=ticket, error=self.error, radio_timeout_s=RADIO_TIMEOUT)
        if self.sent_plan is None:
            status['hardware'] = HARDWARE._asdict()
        if self.sent_plan != s.revision:
            status['plan'] = s.plan
        try:
            self.peer.send(json.dumps(status, allow_nan=False, separators=(',', ':')).encode())
        except BlockingIOError:
            return
        except OSError:
            return self.drop(now)
        self.tickets.append(ticket)
        self.manual.command_age_ms = None
        self.sent = now
        self.sent_plan = s.revision

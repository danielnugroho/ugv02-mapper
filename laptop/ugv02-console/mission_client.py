"""Outstanding controls are never replayed. The rover owns the uploaded plan."""
import json
import shlex
import time

from PyQt6.QtCore import QObject, QProcess
from live import ssh_options
from mission import FAILURES, POLICIES, parse

ACTIVE = ('running', 'waiting', 'paused', 'stopping')
VERSION = 1


class MissionLink(QObject):
    def __init__(self, window):
        super().__init__(window)
        self.ui = window
        self.proc = self.plan = None
        self.status = {}
        self.error = ''
        self.buf = bytearray()
        self.last = self.retry = self.opened = 0.
        self.closed = False

    @property
    def active(self):
        return self.status.get('state') in ACTIVE

    @property
    def online(self):
        return bool(self.proc and self.last and time.monotonic()-self.last < 1.)

    def open(self, start=False):
        if self.proc or self.closed:
            return
        self.buf.clear()
        self.last = self.retry = 0.
        self.opened = time.monotonic()
        try:
            args = ssh_options(self.ui.host)
        except ValueError as exc:
            self.error = str(exc)
            return
        command = ('source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash '
                   '&& exec python3 -u -m ugv_bringup.mission_relay')
        if start:
            command += ' --start'
        args.append(shlex.join(['docker','exec','-i','ugv_brain','bash','-c',command]))
        proc = self.proc = QProcess(self)
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.readyReadStandardError.connect(lambda: self.stderr(proc))
        proc.finished.connect(lambda *_: self.end(proc))
        proc.errorOccurred.connect(lambda *_: self.end(proc))
        proc.start('ssh', args)

    def end(self, proc):
        if self.proc is proc:
            self.proc = None
            self.retry = time.monotonic()+1.5
            self.error = self.error or 'Mission link closed'
            proc.deleteLater()

    def stderr(self, proc):
        lines = bytes(proc.readAllStandardError()).decode(errors='replace').strip().splitlines()
        if lines and self.proc is proc:
            self.error = lines[-1][:135]

    def tick(self, now):
        if self.closed:
            return
        if self.proc and now-(self.last or self.opened) > (3. if self.last else 23.):
            self.proc.kill()
        if not self.proc and self.retry and now > self.retry:
            self.open()  # only reattach, never start a new launch or resume a run

    def close(self):
        self.closed = True
        if self.proc:
            proc = self.proc
            proc.closeWriteChannel()
            if not proc.waitForFinished(300):
                proc.kill()
                proc.waitForFinished(300)

    def read(self, proc):
        if proc is not self.proc:
            return
        self.buf.extend(bytes(proc.readAllStandardOutput()))
        while b'\n' in self.buf:
            line, _, self.buf = self.buf.partition(b'\n')
            if not line.startswith(b'{'):
                continue
            try:
                self.accept(json.loads(line))
            except (ValueError, KeyError, TypeError, RecursionError, AttributeError):
                self.error = 'Invalid mission status. Check console and rover versions.'
                self.last = 0.
                proc.kill()
                return
        if len(self.buf) > 65536:
            proc.kill()

    def accept(self, packet):
        if packet.get('error') and 'version' not in packet:
            self.error = str(packet['error'])
            return
        if (packet['version'] != VERSION or type(packet['ticket']) is not int or
                type(packet['epoch']) is not int or not isinstance(packet['revision'], str)
                or packet['state'] not in (*ACTIVE,'idle','ready','aborted','completed')):
            raise ValueError('Invalid mission status')
        if self.last and packet['ticket'] <= self.status['ticket']:
            return
        plan = self.plan
        if not self.last or packet['revision'] != self.status['revision']:
            plan = packet['plan']
            if plan is not None:
                if (plan['radio'] not in POLICIES or plan['failure'] not in FAILURES
                        or not isinstance(plan['steps'], list)):
                    raise ValueError('Unrecognised mission')
                text = '\n'.join(op+':'+','.join(map(str,args)) for op,*args in plan['steps'])
                steps, errors = parse(text)
                if errors or [[step.op,*step.args] for step in steps] != plan['steps']:
                    raise ValueError('Invalid mission steps')
        if ((packet['state']=='idle') != (plan is None)
                or (plan and (type(packet['step']) is not int or not 1 <= packet['step'] <= len(plan['steps'])))
                or type(packet['lap']) is not int or type(packet['reason']) is not str
                or type(packet['last_failure']) is not str or type(packet['inhibit']) is not str
                or (packet.get('remaining') is not None and type(packet['remaining']) not in (int, float))):
            raise ValueError('Invalid mission progress')
        self.plan = plan
        if (not self.last or packet['epoch'] != self.status['epoch']
                or packet['last_failure'] != self.status.get('last_failure')):
            self.ui.live.log('Mission', f"{packet['state']} · step {packet['step']}  "
                             + (packet['reason'] or packet['last_failure']))
        self.status, self.error = packet, str(packet['error'])
        self.last = time.monotonic()
        self.send('heartbeat')

    def send(self, action, plan=None):
        if not self.online:
            return False
        s = self.status
        msg = dict(version=VERSION, ticket=s['ticket'], revision=s['revision'],
                   epoch=s['epoch'], action=action)
        if plan is not None:
            msg['plan'] = plan
        raw = (json.dumps(msg, allow_nan=False, separators=(',', ':'))+'\n').encode()
        if len(raw) > 65536 or self.proc.bytesToWrite() > 65536:
            self.error = 'Mission channel congested'
            return False
        return self.proc.write(raw) == len(raw)

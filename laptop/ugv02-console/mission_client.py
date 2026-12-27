"""Outstanding controls are never replayed. The rover owns the uploaded plan."""
import json
import shlex
import time
import uuid

from PyQt6.QtCore import QObject, QProcess
from drive_client import DriveLink
from hardware_profile import validate
from live import ssh_options
from rover_config import PROTECTION, positive
from mission import FAILURES, POLICIES, parse

ACTIVE = ('running', 'waiting', 'paused', 'stopping')
VERSION = 4


class MissionLink(QObject):
    def __init__(self, window, manual=False):
        super().__init__(window)
        self.ui = window
        self.initial_manual = manual
        self.owner = uuid.uuid4().hex
        self.drive = DriveLink(window, self)
        self.requested = ''
        self.pending_explore = None
        self._reconnect_view = None
        self.proc = self.plan = None
        self.status = {}
        self.error = ''
        self.buf = bytearray()
        self.last = self.retry = self.opened = 0.
        self.closed = False
        self.last_echo = 0.
        self.radio_timeout = PROTECTION.radio_timeout_s

    @property
    def active(self):
        return self.status.get('state') in ACTIVE

    @property
    def independent(self):
        # The link can drop after consent but before the first running status.
        run = self.status.get('survey') or self.plan
        radio = self.pending_explore or (run and run['radio'])
        return radio == 'independent'

    @property
    def online(self):
        return bool(self.proc and self.last and time.monotonic()-self.last < self.radio_timeout)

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
            if self.initial_manual:
                command += ' --manual'
            if self.ui.slam_choice is not None:
                command += ' --slam ' + shlex.quote(json.dumps(self.ui.slam_choice, allow_nan=False))
        args.append(shlex.join(['docker','exec','-i','ugv_brain','bash','-c',command]))
        proc = self.proc = QProcess(self)
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.readyReadStandardError.connect(lambda: self.stderr(proc))
        proc.finished.connect(lambda *_: self.end(proc))
        proc.errorOccurred.connect(lambda *_: self.end(proc))
        proc.start('ssh', args)
        hello = dict(version=VERSION, action='hello', owner=self.owner, resume=self.drive.armed)
        proc.write((json.dumps(hello)+'\n').encode())

    def end(self, proc):
        if self.proc is proc:
            self.proc = None
            self.drive.lost()
            # Keep only a view preference. Never resend a handover on reconnect.
            if self.requested and not self.closed:
                self._reconnect_view = (self.status['revision'], self.requested)
            self.requested = ''
            self.retry = time.monotonic()+1.5
            self.error = self.error or 'Control link closed'
            proc.deleteLater()

    def stderr(self, proc):
        lines = bytes(proc.readAllStandardError()).decode(errors='replace').strip().splitlines()
        if lines and self.proc is proc:
            self.error = lines[-1][:135]

    def tick(self, now):
        if self.closed:
            return
        if self.proc and now-(self.last or self.opened) > (max(3., self.radio_timeout) if self.last else 23.):
            self.proc.kill()
        if not self.proc and self.retry and now > self.retry:
            self.open()  # only reattach, never start a new launch or resume a run

    def close(self):
        if self.ui.controller:
            self.drive.stop('Control disconnected')
            self.ui.controller = None
        self.closed = True
        if self.proc:
            proc = self.proc
            proc.closeWriteChannel()
            if not proc.waitForFinished(300):
                proc.kill()
                proc.waitForFinished(300)

    def read(self, proc):
        if self.closed or proc is not self.proc:
            return
        self.buf.extend(bytes(proc.readAllStandardOutput()))
        while b'\n' in self.buf:
            line, _, self.buf = self.buf.partition(b'\n')
            if not line.startswith(b'{'):
                continue
            try:
                self.accept(json.loads(line))
            except (ValueError, KeyError, TypeError, RecursionError, AttributeError, OverflowError):
                self.error = 'Check versions. Both laptop and Pi need the shared controller.'
                self.last = 0.
                proc.kill()
                return
        if len(self.buf) > 65536:
            proc.kill()

    def accept(self, packet):
        if packet.get('error') and 'version' not in packet:
            self.error = str(packet['error'])
            if self.ui.slam_choice is not None and not self.status:
                # A rejected startup must not silently retry into a different map.
                self.closed = True
            return
        if (packet['version'] != VERSION or type(packet['ticket']) is not int or
                type(packet['epoch']) is not int or not isinstance(packet['revision'], str)
                or packet['state'] not in (*ACTIVE,'idle','ready','aborted','completed')):
            raise ValueError('Invalid mission status')
        if self.last and packet['ticket'] <= self.status['ticket']:
            return
        self.radio_timeout = positive('radio_timeout_s', packet.get('radio_timeout_s', PROTECTION.radio_timeout_s))
        mode, switching = packet['mode'], packet['switching']
        if mode not in ('manual', 'mission') or switching not in ('', 'manual', 'mission'):
            raise ValueError('Invalid drive mode')
        manual = mode == 'manual' and not switching
        if manual:
            d = packet['drive']
            if (d['ticket'] != packet['ticket'] or any(type(d[k]) is not bool
                    for k in ('armed','paused','ready')) or packet['state'] in ('running','waiting','stopping')):
                raise ValueError('Invalid manual status')
        if packet.get('relative') is not None and type(packet['relative']) not in (int,float):
            raise ValueError('Invalid remaining motion')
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
        survey = packet.get('survey')
        if survey is not None and (plan is not None or not isinstance(survey, dict)
                or survey.get('radio') not in POLICIES
                or type(survey['legs']) is not int or survey['legs'] < 0 or not isinstance(survey['detail'], str)
                or survey.get('coverage') not in (None, 'complete', 'incomplete')
                or packet['state'] in ('ready', 'waiting')):
            raise ValueError('Invalid exploration status')
        if ((packet['state']=='idle') != (plan is None and survey is None)
                or (plan and (type(packet['step']) is not int or not 1 <= packet['step'] <= len(plan['steps'])))
                or type(packet['lap']) is not int or type(packet['reason']) is not str
                or type(packet['last_failure']) is not str or type(packet['inhibit']) is not str
                or (packet.get('remaining') is not None and type(packet['remaining']) not in (int, float))):
            raise ValueError('Invalid mission progress')
        if 'hardware' in packet:
            self.ui.set_profile(validate(packet['hardware']))
        elif not self.last:
            self.ui.set_profile(None)
        show_survey = (survey and packet['state'] == 'running' and
                       (packet['revision'] != self.status.get('revision') or self.status.get('state') == 'paused'))
        if (not self.last or packet['error'] or packet['revision'] != self.status['revision']
                or packet['epoch'] != self.status['epoch']):
            self.pending_explore = None
        self.plan = plan
        if (not self.last or packet['epoch'] != self.status['epoch']
                or packet['last_failure'] != self.status.get('last_failure')):
            if survey:
                self.ui.live.log('Explore', f"{survey['radio'].title()} · {packet['state']} · "
                                 f"viewpoints reached {survey['legs']}  "
                                 + (packet['reason'] or survey['detail']))
            else:
                self.ui.live.log('Mission', f"{packet['state']} · step {packet['step']}  "
                                 + (packet['reason'] or packet['last_failure']))
        self.status, self.error = packet, str(packet['error'])
        self.last = time.monotonic()
        if manual:
            self.ui.controller = self.drive
            self.drive.accept(d)
        elif self.ui.controller:
            self.drive.deselect()
            self.ui.controller = None
        # A reattached bridge can report a handover still in progress or
        # already complete. Discard the hint on a different plan or outcome.
        if self._reconnect_view and self._reconnect_view != (packet['revision'], switching or mode):
            self._reconnect_view = None
        if not switching:
            if self.requested == mode or self._reconnect_view is not None:
                self._reconnect_view = None
                self.requested = ''
                self.ui.live_action('Monitor' if manual else 'Missions')
                if manual:
                    self.ui.setFocus()
            elif self.error:
                self.requested = ''
            elif show_survey:
                self.ui.live_action('Monitor')
        # Manual intent already keeps the relay alive. Avoid doubling the
        # upstream packet rate during a drive, especially on a weak link.
        if not manual or self.last-max(self.drive.sent, self.last_echo) > self.radio_timeout / 2:
            self.send('heartbeat')
            self.last_echo = self.last

    def send(self, action, plan=None, intent=None, *, radio=None):
        if not self.online:
            return False
        s = self.status
        msg = dict(version=VERSION, ticket=s['ticket'], revision=s['revision'],
                   epoch=s['epoch'], action=action)
        if action == 'explore':
            if radio not in POLICIES:
                return False
            msg['radio'] = radio
        if plan is not None:
            msg['plan'] = plan
        if intent is not None:
            msg['intent'] = intent
        raw = (json.dumps(msg, allow_nan=False, separators=(',', ':'))+'\n').encode()
        if len(raw) > 65536 or self.proc.bytesToWrite() > 65536:
            self.error = 'Mission channel congested'
            return False
        if self.proc.write(raw) != len(raw):
            return False
        if action in ('manual', 'mission'):
            self.requested = action
        elif action == 'explore':
            self.pending_explore = radio
        elif action == 'resume' and s.get('survey'):
            self.pending_explore = s['survey']['radio']
        return True

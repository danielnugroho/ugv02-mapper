"""Manual console. Keep operator consent separate from permission to move."""
import json
import shlex
import time
import uuid
from PyQt6.QtCore import QObject, QProcess

from drive_policy import LEASE
from live import ssh_args, source
from model import PROFILES  # Only the six key names travel to the rover.


class DriveLink(QObject):
    def __init__(self, window):
        super().__init__(window)
        self.ui = window
        self.owner = uuid.uuid4().hex
        self.proc = None
        self.state = {}
        self.key = self.problem = self.hold_reason = ''
        self.armed = self.neutral_sent = False
        self.pending = self.last = self.sent = 0.
        self.retry = self.opened = 0.
        self.linked = self.closed = False
        self.buf = bytearray()
        self.reported_ready = False

    def open(self, start=False):
        self.problem = ''
        self.last = self.sent = self.pending = 0.
        self.retry = 0.
        self.opened = time.monotonic()
        self.state = {}
        self.buf.clear()
        try:
            args = ssh_args(self.ui.host, 'ros')
        except ValueError as exc:
            self.problem = str(exc)
            return
        args[-1] = shlex.join(['docker', 'exec','-i','ugv_brain','bash','-c',
                'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && exec python3 -u -c "$1"',
                'ugv_drive_relay',source('drive_relay.py')])
        proc = self.proc = QProcess(self)
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.readyReadStandardError.connect(lambda: self.stderr(proc))
        proc.finished.connect(lambda *_: self.ended(proc))
        proc.errorOccurred.connect(lambda *_: self.ended(proc))
        proc.start('ssh',args)
        init = {name:source(name) for name in ('manual_bridge.py','drive_policy.py')}
        init.update(start=start, owner=self.owner, resume=self.armed)
        proc.write((json.dumps(init)+'\n').encode())

    def stderr(self,proc):
        if proc is self.proc:
            lines = bytes(proc.readAllStandardError()).decode(errors='replace').strip().splitlines()
            if lines:
                self.problem = lines[-1][:150]

    def ended(self,proc):
        if proc is self.proc:
            self.proc = None
            self.state = {}
            self.last = self.pending = 0.
            self.neutral_sent = False
            self.problem = self.problem or 'Drive link closed'
            self.hold('Drive link lost', brake=False)
            if self.linked and not self.closed:
                self.retry = time.monotonic() + 1.5
            proc.deleteLater()

    def read(self,proc):
        if proc is not self.proc:
            return
        self.buf.extend(bytes(proc.readAllStandardOutput()))
        while b'\n' in self.buf:
            line,_,self.buf=self.buf.partition(b'\n')
            if not line.startswith(b'{'):
                continue
            try:
                state = json.loads(line)
                if 'error' in state:
                    self.problem = str(state['error'])
                    self.ui.live.log('Control',self.problem)
                    self.hold('Control unavailable', brake=False)
                    return
                if (type(state['ticket']) is not int or type(state['armed']) is not bool
                        or type(state['paused']) is not bool or type(state['ready']) is not bool):
                    raise ValueError
            except (KeyError,TypeError,ValueError):
                self.hold('Invalid drive status')
                continue
            self.accept(state)
        if len(self.buf)>4096:
            self.buf.clear()
            self.hold('Invalid drive data')
        self.ui.update()

    def accept(self, state):
        now = time.monotonic()
        if self.last and state['ticket'] <= self.state['ticket']:
            return
        if self.armed and self.last and now-self.last >= LEASE:
            self.hold('Drive link delayed')
        self.last = now
        self.linked = True
        self.state = state
        if not state['armed']:
            if self.armed:
                # An obstacle can be detected during a transport outage. Never
                # synthesize an ARM request on reconnection.
                self.stop(state.get('why') or 'New drive session', notify=False)
            return
        if not self.armed:
            if self.pending and not self.focus_issue():
                self.pending = 0.
                self.armed = True
                self.problem = ''
                self.log('Drive armed by operator')
            else:
                self.send('STOP')
                return
        if state['paused']:
            self.hold(state.get('why') or 'Motion paused', brake=False)
        elif self.hold_reason and self.neutral_sent:
            # Only the bridge's acknowledgement of NEUTRAL can reopen input.
            self.hold_reason = ''
            self.neutral_sent = False
            self.log('Ready for a new direction')
        if self.focus_issue():
            self.stop(self.focus_issue())

    def focus_issue(self):
        a = self.ui
        if a.live_view != 'Monitor':
            return 'Left Monitor'
        if not a.isActiveWindow() or a.isMinimized() or not a.isVisible():
            return 'Window lost focus'
        return ''

    def unavailable(self):
        # Display-only ROS traffic and normal frame jitter do not gate the
        # controls. The bridge independently verifies local safety sensors.
        a = self.ui
        if not self.proc or not self.last or time.monotonic()-self.last >= LEASE:
            return 'Waiting for drive link'
        if not self.state.get('ready'):
            return self.state.get('inhibit') or 'Waiting for rover'
        if a.camera.state != 'live':
            return 'Waiting for camera'
        if not a.live:
            return 'No live feed'
        flags = a.live.get('host',{}).get('flags')
        if flags is None:
            return 'Waiting for Pi health'
        if flags & 15:
            return 'Pi power or thermal warning'
        return ''

    def inhibit(self):
        return self.focus_issue() or self.unavailable() or self.hold_reason

    def send(self, intent):
        if not self.proc:
            return False
        data = (json.dumps([self.state.get('ticket',-1),intent])+'\n').encode()
        if self.proc.bytesToWrite() > 512 and intent not in ('STOP', 'BRAKE'):
            return False
        self.sent = time.monotonic()
        return self.proc.write(data)==len(data)

    def log(self, reason):
        if self.ui.live:
            self.ui.live.log('Control',reason)
        print('UGV02 control · '+reason, flush=True)

    def arm(self):
        if self.armed or self.pending or self.inhibit():
            return
        self.key = self.problem = ''
        self.pending = time.monotonic()
        if not self.send('ARM'):
            self.pending = 0.
            self.problem = 'Drive link unavailable'

    def clear_input(self):
        self.key = self.ui.input = ''
        if self.ui.pressed == 'stick':
            self.ui.pressed = ''
        self.ui.update()

    def stop(self, reason='Stopped', notify=True):
        active = self.armed or self.pending
        self.armed = self.neutral_sent = False
        self.pending = 0.
        self.hold_reason = ''
        self.problem = reason
        self.clear_input()
        if notify and self.proc and self.last:
            self.send('STOP')
        if active:
            self.log('Disarmed · '+reason)

    def hold(self, reason, brake=True):
        if not self.armed:
            return
        self.clear_input()
        if not self.hold_reason:
            self.hold_reason = reason
            self.neutral_sent = False
            self.log('Motion paused · '+reason)
            if brake and self.proc and self.last:
                self.send('BRAKE')

    def move(self, key):
        if self.armed and key in PROFILES and key != self.key:
            if self.focus_issue():
                self.stop(self.focus_issue())
                return
            why = self.inhibit()
            if why or self.ui.full or not self.send(key):
                self.hold(why or 'Control unavailable')
                return
            self.key = key

    def release(self):
        if self.key:
            self.key = ''
            if self.armed and not self.send('IDLE'):
                self.hold('Link unavailable')

    def tick(self, now):
        if self.closed:
            return
        if (self.armed or self.pending) and self.focus_issue():
            self.stop(self.focus_issue())
        if not self.proc:
            if self.retry and now >= self.retry:
                self.open(start=False)
            return
        if (self.last and now-self.last > 4.) or (not self.last and now-self.opened > 22.):
            self.hold('Drive link lost')
            self.proc.kill()
            return
        if self.pending and now-self.pending > 1.:
            self.pending = 0.
            self.problem = 'Arm unconfirmed'
            self.send('STOP')
        if self.armed:
            why = self.unavailable()
            if why:
                self.hold(why)
            elif self.hold_reason:
                if self.state.get('paused'):
                    if self.send('NEUTRAL'):
                        self.neutral_sent = True
                elif now-self.sent > .15:
                    self.send('BRAKE')
            elif self.key and self.ui.input=='mouse' and self.ui.pressed!='stick':
                self.release()
            elif not self.send(self.key or 'IDLE'):
                self.hold('Link congested')
        elif not self.reported_ready and not self.inhibit():
            self.reported_ready = True
            self.ui.live.log('Control','Manual link ready. Drive is locked.')
            print('UGV02 manual link ready. Drive is locked until the operator arms it.',flush=True)
        if now-self.sent > 1.:
            self.proc.write(b'.\n')
            self.sent = now

    def close(self):
        self.closed = True
        self.stop('Control disconnected')
        p, self.proc = self.proc, None
        if p:
            p.closeWriteChannel()
            if not p.waitForFinished(350):
                p.terminate()
                if not p.waitForFinished(200):
                    p.kill()
                    p.waitForFinished(250)
            p.deleteLater()
        self.deleteLater()

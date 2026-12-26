"""Manual console. Keep operator consent separate from permission to move."""
import time
from PyQt6.QtCore import QObject

from rover_config import PROTECTION, positive
from model import PROFILES  # Only the six key names travel to the rover.


class DriveLink(QObject):
    def __init__(self, window, link):
        super().__init__(link)
        self.link = link
        self.ui = window
        self.link_timeout = PROTECTION.command_timeout_s  # Fallback for older bridges.
        self.state = {}
        self.key = self.problem = self.hold_reason = ''
        self.armed = self.neutral_sent = False
        self.pending = self.last = self.sent = 0.
        self.last_write = None
        self.reported_ready = False

    def lost(self):
        self.hold('Drive link lost', brake=False)
        self.state = {}
        self.last = self.pending = 0.
        self.neutral_sent = False

    def deselect(self):
        self.stop('Changing control', notify=False)
        self.problem = ''
        self.state = {}
        self.last = 0.
        self.reported_ready = False

    def accept(self, state):
        now = time.monotonic()
        if self.last and state['ticket'] <= self.state['ticket']:
            return
        if self.armed and self.last and now-self.last >= self.link_timeout:
            self.hold('Drive link delayed')
        self.last = now
        self.state = state
        self.ui.live.timing.command_age(state.get('command_age_ms'))
        self.link_timeout = positive('lease', state.get('lease', PROTECTION.command_timeout_s))
        if not state['armed']:
            if self.armed:
                # An obstacle can be detected during a transport outage. Never
                # synthesize an ARM request on reconnection.
                self.stop(state.get('why') or 'New drive session', notify=False)
            return
        if not self.armed:
            if self.pending and not self.focus_issue() and not self.ui.camera.issue:
                self.pending = 0.
                self.armed = True
                self.problem = ''
                self.transition('Drive armed by operator')
            else:
                self.pending = 0.
                self.send('STOP')
                return
        if state['paused']:
            self.hold(state.get('why') or 'Motion paused', brake=False)
        elif self.hold_reason and self.neutral_sent:
            # Only the bridge's acknowledgement of NEUTRAL can reopen input.
            self.hold_reason = ''
            self.neutral_sent = False
            self.transition('Ready for a new direction')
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
        if self.link.requested:
            return 'Changing control'
        if not self.link.online or not self.last or time.monotonic()-self.last >= self.link_timeout:
            return 'Waiting for drive link'
        if not self.state.get('ready'):
            return self.state.get('inhibit') or 'Waiting for rover'
        if issue := a.camera.issue:
            return issue
        if not a.live:
            return 'No live feed'
        return ''

    def inhibit(self):
        return self.focus_issue() or self.unavailable() or self.hold_reason

    def send(self, intent):
        if not self.link.online:
            return False
        if self.link.proc.bytesToWrite() > 512 and intent not in ('STOP', 'BRAKE'):
            return False
        self.sent = time.monotonic()
        if not self.link.send('drive', intent=intent):
            return False
        if self.armed:
            self.ui.live.timing.write(self.sent-self.last_write if self.last_write is not None else 0.)
            self.last_write = self.sent
        return True

    def transition(self, reason):
        if self.ui.live:
            self.ui.live.log('Control',reason)
        # Repeated paused status packets can arrive at the full control rate.
        self.ui.update()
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

    def stop(self, reason='Stopped', notify=True):
        active = self.armed or self.pending
        self.armed = self.neutral_sent = False
        self.last_write = None
        self.pending = 0.
        self.hold_reason = ''
        self.problem = reason
        self.clear_input()
        if notify and self.last:
            self.send('STOP')
        if active:
            self.transition('Disarmed · '+reason)

    def hold(self, reason, brake=True):
        if not self.armed:
            return
        self.clear_input()
        if not self.hold_reason:
            self.hold_reason = reason
            self.neutral_sent = False
            self.transition('Motion paused · '+reason)
            if brake and self.last:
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
        if (self.armed or self.pending) and self.focus_issue():
            self.stop(self.focus_issue())
        if not self.link.proc:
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

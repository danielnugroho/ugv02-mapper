"""Rover-side motion checks. Arming and permission to move are separate.

Every input echoes a timestamp issued by this bridge. Only this monotonic
clock can renew movement. A hold never renews or replays an old direction.
"""
import math

LEASE = .500  # seconds from the last accepted rover-issued timestamp
SENSORS = .45
ZERO = (0., 0.)


def teleop_profiles(c):
    """Use the same constants and signs as WASDTeleop.run, including -SPEED_FORWARD."""
    return {
        'W': (c.SPEED_FORWARD, 0.), 'S': (-c.SPEED_FORWARD, 0.),
        'A': (c.ARC_LINEAR, c.ARC_ANGULAR), 'D': (c.ARC_LINEAR, -c.ARC_ANGULAR),
        'Q': (0., c.SPEED_PIVOT), 'E': (0., -c.SPEED_PIVOT),
    }


class Gate:
    def __init__(self, constants):
        self.profiles = teleop_profiles(constants)
        self.owner = None
        self.armed = self.paused = False
        self.key = self.reason = ''
        self.ticket = self.last = self.cutoff = -1
        self.until = 0.
        self.inputs = {}
        self.conflict_until = 0.
        self.front_ok = self.rear_ok = False
        self.front_blocked = self.rear_blocked = False
        self.ramp_direction = ''

    def attach(self, owner, resume):
        # Only the same still-armed GUI can recover a dropped socket. Never
        # transfer the previous operator's consent to a new window.
        if owner != self.owner:
            self.lock('')
        elif self.armed and not resume:
            self.lock('Stopped')
        elif self.armed:
            self.pause('Link restored')
        self.owner = owner
        self.cutoff = self.ticket

    def track_ramp(self, linear, angular):
        # Also protect the old direction during a reversal or normal ramp-down.
        if linear < 0:
            self.ramp_direction = 'S'
        elif angular and abs(angular) >= linear:
            self.ramp_direction = 'Q'
        else:
            self.ramp_direction = 'W' if linear else ''

    def sample(self, name, val, now):
        if val is None or not math.isfinite(val):
            self.inputs.pop(name, None)
        else:
            self.inputs[name] = (now, val)
        # Do not miss a brief obstruction followed by a clear in the same spin.
        if self.armed and (self.key or self.ramp_direction):
            self.check(now)

    def get(self, name, now):
        record = self.inputs.get(name)
        if record and 0 <= now-record[0] <= SENSORS:
            return record[1]
        return None

    def refresh(self, now):
        # Unknown clearance inhibits motion. Only a positive observation of
        # an obstruction in a requested direction withdraws the operator's arm.
        lf, lr, sf, f, r, left, right = (
            self.get(k, now) for k in ('laser_front','laser_rear','sonar_front',
                                      'front','rear','left_sonar','right_sonar'))
        self.front_blocked = (lf is False or sf is False or 0 < (f or 0) < .35 or
                              0 < (left or 0) <= .30 or 0 < (right or 0) <= .30)
        self.rear_blocked = lr is False or 0 < (r or 0) < .35
        self.front_ok = bool(lf and sf and (f or 0) >= .35 and
                             (left or 0) > .30 and (right or 0) > .30)
        self.rear_ok = bool(lr and (r or 0) >= .35)

    def fault(self, now):
        if now < self.conflict_until:
            return 'Other velocity source'
        for key in ('chassis','laser_front','laser_rear','sonar_front','front','rear','left_sonar','right_sonar'):
            val = self.get(key, now)
            if val is None or (key in ('front','rear','left_sonar','right_sonar') and val <= 0):
                return 'Waiting for '+key.replace('_',' ')
        if self.get('chassis', now) < 9.75:
            return 'Chassis battery low'
        return ''

    def blocked(self, key):
        if key in ('W','A','D','Q','E') and self.front_blocked:
            return 'Front blocked'
        if key in ('S','Q','E') and self.rear_blocked:
            return 'Rear blocked'
        return ''

    def lock(self, reason='Stopped'):
        self.key = ''
        self.armed = self.paused = False
        self.reason = reason
        self.cutoff = self.ticket
        self.until = 0.

    def pause(self, reason):
        if self.armed and not self.paused:
            self.key = ''
            self.paused = True
            self.reason = reason
            self.cutoff = self.ticket
            self.until = 0.

    def check(self, now):
        self.refresh(now)
        if self.armed:
            obstacle = self.blocked(self.key) or self.blocked(self.ramp_direction)
            if obstacle:
                self.lock(obstacle)
            elif not self.paused:
                fault = self.fault(now)
                if fault:
                    self.pause(fault)
                elif now >= self.until:
                    self.pause('Command timed out')
        return self.profiles.get(self.key, ZERO) if self.armed and not self.paused else ZERO

    def inhibit(self, now):
        why = self.fault(now)
        if (not self.armed or self.paused) and self.get('moving', now) is not False:
            why = why or 'Waiting for standstill'
        return why

    def status(self, now):
        self.check(now)
        self.ticket = int(now*1e6)
        fault = self.inhibit(now)
        return dict(ticket=self.ticket, armed=self.armed, paused=self.paused, key=self.key,
                    ready=not bool(fault), why=self.reason or fault, inhibit=fault,
                    front=self.front_ok, rear=self.rear_ok, forward=self.profiles['W'][0])

    def receive(self, message, now):
        self.check(now)
        if (not isinstance(message, (list, tuple)) or len(message) != 2 or
                type(message[0]) is not int or type(message[1]) is not str):
            self.pause('Invalid command')
            return
        ticket, intent = message
        # These two requests can only reduce authority, even on a delayed link.
        if intent == 'STOP':
            if self.armed:
                self.lock()
            self.cutoff = self.ticket
            return
        if intent == 'BRAKE':
            self.pause('Motion stopped')
            return
        if (ticket <= self.cutoff or ticket > self.ticket or ticket < self.last or
                not 0 <= now-ticket/1e6 < LEASE):
            # Never use stale input, renew the lease, or mask a previous stop.
            if intent == 'IDLE' and self.key:
                self.pause('Delayed release')
            return
        self.last = ticket
        if intent == 'ARM':
            if self.armed or self.inhibit(now):
                return
            self.armed = True
            self.key = self.reason = ''
        elif not self.armed:
            return
        elif self.paused:
            # A held key, a delayed movement or an ordinary idle heartbeat
            # cannot clear a hold. The GUI must first acknowledge neutral.
            if intent != 'NEUTRAL' or self.inhibit(now):
                return
            self.paused = False
            self.key = self.reason = ''
            self.cutoff = self.ticket
        elif intent == 'NEUTRAL':
            return  # duplicate acknowledgement
        elif intent == 'IDLE':
            self.key = ''
        elif intent in self.profiles:
            obstacle = self.blocked(intent)
            if obstacle:
                self.lock(obstacle)
                return
            self.key = intent
        else:
            self.pause('Invalid command')
            return
        self.until = ticket/1e6 + LEASE

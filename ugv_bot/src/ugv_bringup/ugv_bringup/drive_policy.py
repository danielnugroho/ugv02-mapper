"""Rover-side motion checks. Arming and permission to move are separate.

The console echoes a rover-issued ticket. ROS inputs carry DDS source times.
Both paths use monotonic expiry on the Pi and clear the target on a fault.
"""
import math

from ugv_bringup.stop_distances import STOPS
from ugv_bringup.rover_config import BRIDGE, PROTECTION

LEASE = PROTECTION.command_timeout_s
SENSORS = PROTECTION.sensor_timeout_s
PI_HEALTH = PROTECTION.pi_health_timeout_s
ZERO = (0., 0.)
DEFAULT_WHEEL_BASE = BRIDGE['wheel_base']
NAV2_SERVERS = {'drive/nav2': 'controller_server', 'drive/behavior': 'behavior_server'}


def teleop_profiles(c):
    """Use the same calibrated setpoints as the terminal driver."""
    return {
        'W': (c.SPEED_FORWARD, 0.), 'S': (-getattr(c, 'SPEED_REVERSE', c.SPEED_FORWARD), 0.),
        'A': (c.ARC_LINEAR, c.ARC_ANGULAR), 'D': (c.ARC_LINEAR, -c.ARC_ANGULAR),
        'Q': (0., c.SPEED_PIVOT), 'E': (0., -c.SPEED_PIVOT),
    }


class Gate:
    def __init__(self, constants, mode, *, wheel_base=DEFAULT_WHEEL_BASE,
                 nav2_steering_gain=BRIDGE['nav2_steering_gain'],
                 stops=STOPS):
        if mode not in ('manual', 'ros'):
            raise ValueError('Unknown drive mode')
        # Per-side speed offset per rad/s. Reject invalid geometry or a
        # calibration more aggressive than the old direct mixer input.
        self.nav2_turn_scale = wheel_base * .5 * nav2_steering_gain
        if not (wheel_base > 0 and nav2_steering_gain > 0 and 0 < self.nav2_turn_scale <= 1):
            raise ValueError('Invalid wheel_base or nav2_steering_gain for Nav2 steering')
        self.stops = stops
        self.manual = mode == 'manual'
        self.velocity = ZERO
        self.last_stamp = {}
        self.motion_until = {}
        self.reset_stamp = 0
        self.stopped_at = 0.
        self.nav2_handover = False
        self.profiles = teleop_profiles(constants)
        self.owner = None
        self.armed = self.paused = False
        self.key = self.reason = ''
        self.ticket = self.last = self.cutoff = -1
        self.until = 0.
        self.inputs = {}
        self.conflict_until = 0.
        self.stall_fault = ''
        self.front_ok = self.rear_ok = False
        self.front_blocked = self.rear_blocked = False
        self.ramp_direction = ''

    def attach(self, owner, resume):
        # Only the same still-armed GUI can recover a dropped socket. Never
        # transfer the previous operator's consent to a new window.
        if not self.manual:
            raise RuntimeError('Manual socket disabled')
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
        if self.owner in NAV2_SERVERS and not self.key and self.ramp_direction and not (linear or angular):
            # The peer may first publish after ramp-down. Require wheel
            # feedback taken after the zero motor write in either order.
            self.inputs.pop('moving', None)
        if angular and abs(angular) >= abs(linear):
            self.ramp_direction = 'Q'
        elif linear < 0:
            self.ramp_direction = 'S'
        else:
            self.ramp_direction = 'W' if linear else ''

    def sample(self, name, val, now, age=0.):
        if val is None or not math.isfinite(val) or age < 0:
            self.inputs.pop(name, None)
        else:
            self.inputs[name] = (now - age, val)
        # Do not miss a brief obstruction followed by a clear in the same spin.
        if self.armed:
            self.check(now)

    def get(self, name, now):
        record = self.inputs.get(name)
        limit = PI_HEALTH if name == 'power' else SENSORS
        if record and 0 <= now-record[0] <= limit:
            return record[1]
        return None

    def refresh(self, now):
        # Unknown clearance inhibits motion. Only a positive observation of
        # an obstruction in a requested direction withdraws the operator's arm.
        lf, lr, sf, f, r, left, right = (
            self.get(k, now) for k in ('laser_front','laser_rear','sonar_front',
                                      'front','rear','left_sonar','right_sonar'))
        stops = self.stops
        self.front_blocked = (lf is False or sf is False or
                              ((f or 0) > 0 and stops.front_blocked(f)) or
                              any((d or 0) > 0 and stops.sonar_blocked(d) for d in (left, right)))
        self.rear_blocked = lr is False or ((r or 0) > 0 and stops.rear_blocked(r))
        self.front_ok = bool(lf and sf and not self.front_blocked and
                             min(f or 0, left or 0, right or 0) > 0)
        self.rear_ok = bool(lr and not self.rear_blocked and (r or 0) > 0)

    def fault(self, now):
        if self.stall_fault:
            return self.stall_fault
        if now < self.conflict_until:
            return 'Other velocity source'
        for key in ('chassis','laser_front','laser_rear','sonar_front','front','rear','left_sonar','right_sonar'):
            val = self.get(key, now)
            if val is None or (key in ('front','rear','left_sonar','right_sonar') and val <= 0):
                return 'Waiting for '+key.replace('_',' ')
        if self.get('chassis', now) < PROTECTION.chassis_cutoff_v:
            return 'Chassis battery low'
        power = self.get('power', now)
        if power is None:
            return 'Waiting for Pi health'
        # get_throttled bits 0–2 are dashboard warnings. Only the explicit
        # active temperature limit (bit 3) is a firmware reason to pause.
        if int(power) & 0x8:
            return 'Pi thermal limit'
        return ''

    def blocked(self, key):
        if key in ('W','A','D','Q','E') and self.front_blocked:
            return 'Front blocked'
        if key in ('S','Q','E') and self.rear_blocked:
            return 'Rear blocked'
        return ''

    def straight_room(self, now):
        """Remaining travel before a directional stop, using fresh ranges."""
        self.refresh(now)
        front = rear = 0.
        if self.front_ok:
            front = min(self.get('front', now) - self.stops.lidar_front,
                        self.get('left_sonar', now) - self.stops.sonar,
                        self.get('right_sonar', now) - self.stops.sonar)
        if self.rear_ok:
            rear = self.get('rear', now) - self.stops.lidar_rear
        return front, rear

    def lock(self, reason='Stopped'):
        if self.manual and self.armed:
            self.inputs.pop('moving', None)
        self.key = ''
        self.velocity = ZERO
        self.armed = self.paused = False
        self.nav2_handover = False
        self.reason = reason
        self.cutoff = self.ticket
        self.until = 0.

    def pause(self, reason, now=None):
        if self.armed and not self.paused:
            self.nav2_handover = False
            self.key = ''
            self.velocity = ZERO
            self.inputs.pop('moving', None)
            if not self.manual:
                self.stopped_at = now
            self.paused = True
            self.reason = reason
            self.cutoff = self.ticket
            self.until = 0.

    def check(self, now):
        self.refresh(now)
        if self.armed:
            obstacle = self.blocked(self.key) or self.blocked(self.ramp_direction)
            if obstacle:
                if self.manual:
                    self.lock(obstacle)
                else:
                    self.pause(obstacle, now)
            elif not self.paused:
                fault = self.fault(now)
                if fault:
                    self.pause(fault, now)
                elif not self.manual and not self.key and not self.ramp_direction and self.get('moving', now) is False:
                    # A completed normal stop releases ownership, even if no more
                    # messages arrive. A command gap mid-ramp still brakes.
                    if self.owner in NAV2_SERVERS:
                        self.stopped_at = now
                    if self.nav2_handover:
                        self.motion_until.clear()
                    self.owner = None
                    self.lock('')
                elif now >= self.until:
                    self.pause('Command timed out', now)
        if not self.armed or self.paused:
            return ZERO
        return self.profiles.get(self.key, ZERO) if self.manual else self.velocity

    def inhibit(self, now):
        why = self.fault(now)
        if ((not self.armed or self.paused) and
                (self.ramp_direction or self.get('moving', now) is not False)):
            why = why or 'Waiting for standstill'
        return why

    def status(self, now):
        self.check(now)
        self.ticket = int(now*1e6)
        fault = self.inhibit(now)
        return dict(lease=LEASE, ticket=self.ticket, armed=self.armed, paused=self.paused, key=self.key,
                    ready=not bool(fault), why=self.reason or fault, inhibit=fault,
                    front=self.front_ok, rear=self.rear_ok, forward=self.profiles['W'][0])

    def receive(self, message, now):
        if not self.manual:
            return
        self.check(now)
        if (not isinstance(message, (list, tuple)) or len(message) != 2 or
                type(message[0]) is not int or type(message[1]) is not str):
            self.pause('Invalid command', now)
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
            self.pause('Invalid command', now)
            return
        self.until = ticket/1e6 + LEASE

    def conflict(self, now):
        self.conflict_until = now + LEASE
        self.pause('Other velocity source', now)

    def ros_command(self, source, linear, angular, stamp, now, age, writers=1, *, managed_nav2=False):
        """One velocity owner through ramp-down. Faults require stopped neutral.

        stamp is the DDS publication timestamp in ns. Age is computed once on
        arrival. Expiration uses the Pi monotonic clock, including transport age.
        Only MissionRuntime can vouch for a server in an accepted Nav2 goal.
        """
        self.check(now)
        if self.manual:
            self.conflict_until = now + 1.
            self.pause('Other velocity source', now)
            return
        if writers != 1:
            self.conflict(now)
            return
        # Convert once, before direction checks and the shared wheel ramp.
        # Preserve manual, D/T, terminal and recovery inputs as calibrated.
        if source == 'drive/nav2':
            angular *= self.nav2_turn_scale
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self.pause('Invalid command', now)
            return
        if source == 'drive/mission' and not angular:
            # A separately launched terminal executor may have a different profile.
            linear = max(self.profiles['S'][0], min(linear, self.profiles['W'][0]))
        if stamp <= 0 or not 0 <= age < LEASE:
            self.pause('Expired ROS command', now)
            return
        if stamp <= max(self.reset_stamp, self.last_stamp.get(source, 0)):
            return
        self.last_stamp[source] = stamp
        neutral = linear == 0. and angular == 0.
        # Only the supervisor can clear a managed stop. Discard commands
        # published before standstill even if delivered afterwards.
        if managed_nav2 and (self.paused or now - age <= self.stopped_at):
            return
        if neutral:
            self.motion_until.pop(source, None)
        else:
            self.motion_until[source] = now - age + LEASE
        if self.paused:
            # No automatic restart after a lost publisher, obstacle or fault.
            # Require a zero sent after the stop, and fresh wheel standstill.
            if (neutral and now - age > self.stopped_at and not self.inhibit(now)
                    and not any(t > now for t in self.motion_until.values())):
                self.reset_stamp = stamp
                self.lock('')
                self.owner = None
            return
        if self.armed and (self.owner != source or self.nav2_handover):
            # The owner must explicitly command zero first. Two live motion
            # requests still conflict, even if both are from Nav2.
            pair = managed_nav2 and self.owner in NAV2_SERVERS and source in NAV2_SERVERS
            if not pair or self.key or all(self.motion_until.get(topic, 0.) > now for topic in NAV2_SERVERS):
                self.conflict(now)
                return
            # Discard requests while braking, including a failed backup's
            # zero. Never queue a velocity or restart the previous owner.
            self.nav2_handover = True
            if self.ramp_direction:
                # Fresh traffic can sustain only the zero target. Once the
                # ramp ends, missing standstill feedback must time out.
                self.until = max(self.until, now - age + LEASE)
            return
        if not self.armed:
            if neutral:
                return
            coasting = (managed_nav2 and source in NAV2_SERVERS
                        and self.get('moving', now) is True)
            fault = self.fault(now) if coasting else self.inhibit(now)
            self.owner = source
            self.armed = True
            if fault:
                # Do not let a command held through startup start the tracks
                # as soon as the last missing sensor comes online.
                self.pause(fault, now)
                return
            if coasting:
                # The previous owner can release on the first zero sample
                # and a wheel can still coast on the next. Hold only zero
                # until a fresh stop, with the same deadline as a handover.
                # check() will discard all requests published before then.
                self.nav2_handover = True
                self.velocity = ZERO
                self.until = now - age + LEASE
                return
            self.reason = ''
        self.key = ('' if neutral else 'Q' if abs(angular) >= abs(linear)
                    else 'W' if linear > 0 else 'S')
        self.velocity = (linear, angular)
        self.until = now - age + LEASE
        self.check(now)

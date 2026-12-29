"""Final track commands and signed encoder progress. All times are monotonic."""
from collections import deque
from math import copysign

ZERO = (0., 0.)


def approach(current, target, step):
    return current + max(-step, min(step, target - current))


class TrackDrive:
    """One mixer shared by manual, mission and ROS commands."""

    def __init__(self, profile, limits):
        self.profile = profile
        self.limits = limits
        self.last_tick = self.zero_at = self.still_since = None
        self.direction = 0
        self.linear = self.angular = 0.
        self.output = ZERO

    def brake(self, now):
        """A safety stop bypasses both ramps. Retain the last travel direction."""
        if self.output != ZERO:
            self.zero_at = now
            self.still_since = None
        self.linear = self.angular = 0.
        self.output = ZERO
        self.last_tick = now

    def _target(self, linear, angular, dt, correction):
        p, limits = self.profile, self.limits
        cap = limits.max_motor_command
        if not linear and not angular:
            # Release cannot turn residual steering into a pivot.
            self.linear = self.angular = 0.
            return ZERO
        self.angular = approach(self.angular, angular, p.accel_limit_angular * dt)
        if not linear:
            self.linear = 0.
            if self.angular * angular <= 0:
                return ZERO
            self.angular = copysign(min(abs(self.angular), limits.max_pivot_input, cap / 2), angular)
            speed = 2 * abs(self.angular)
            return (0., speed) if angular > 0 else (speed, 0.)

        self.linear = approach(self.linear, max(-cap, min(cap, linear)), p.accel_limit_linear * dt)
        # For a rolling arc, inner/outer = (|v|-|offset|)/(|v|+|offset|).
        ratio = limits.min_track_ratio
        bound = abs(self.linear) * (1 - ratio) / (1 + ratio)
        self.angular = max(-bound, min(bound, self.angular))
        offset = self.angular + (correction(self.linear, self.angular) if correction else 0.)
        offset = max(-bound, min(bound, offset))
        left, right = self.linear - offset, self.linear + offset
        scale = cap / max(cap, abs(left), abs(right))
        return left * scale, right * scale

    def step(self, now, linear, angular, moving, correction=None):
        """moving is a fresh (sample_time, moving_bool) pair or None."""
        limits = self.limits
        dt = 1 / limits.control_rate_hz
        if self.last_tick is not None:
            dt = max(0., min(dt, now - self.last_tick))
        self.last_tick = now
        if self.output == ZERO and self.zero_at is not None:
            if moving is None or moving[1] or moving[0] <= self.zero_at:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = moving[0]
            elif moving[0] - self.still_since >= limits.reversal_dwell_s:
                self.direction = 0
                self.zero_at = self.still_since = None

        # A pivot uses forward drive. Decelerate both sides together and
        # demand fresh stopped feedback before energising in the other direction.
        requested = linear or abs(angular)
        if self.direction * requested < 0:
            linear = angular = 0.
        target = self._target(linear, angular, dt, correction)
        # Use one interpolation fraction so neither track exceeds its own
        # slew limit and a rolling pair keeps its ratio bound during braking.
        fraction = 1.
        for prev, goal in zip(self.output, target):
            if prev != goal:
                rate = limits.track_accel if abs(goal) > abs(prev) else limits.track_decel
                fraction = min(fraction, dt * rate / abs(goal - prev))
        result = tuple(a + (b - a) * fraction for a, b in zip(self.output, target))
        if max(map(abs, result)) < .0005:  # UART precision is 0.001 m/s
            if self.output != ZERO:
                self.brake(now)
            return ZERO
        self.output = result
        self.direction = copysign(1, sum(result))
        self.zero_at = self.still_since = None
        return tuple(round(v, 3) for v in result)


class TrackProgress:
    """Integrate a track's written setpoints between valid encoder readings."""

    def __init__(self, limits):
        self.limits = limits
        self.samples = deque()
        self.speed = self.expected = 0.
        self.last = self.start = None

    def _advance(self, now):
        if self.last is not None:
            self.expected += self.speed * (now - self.last)
        self.last = now

    def command(self, now, speed):
        self._advance(now)
        if abs(speed) < self.limits.stall_min_speed or speed * self.speed <= 0:
            self.samples.clear()
            self.start = None
            self.expected = 0.
        if self.start is None and abs(speed) >= self.limits.stall_min_speed:
            self.start = now
        self.speed = speed

    def stalled(self, now, distance):
        self._advance(now)
        if self.start is None or now - self.start < self.limits.stall_grace_s:
            return False
        self.samples.append((now, distance, self.expected))
        cutoff = now - self.limits.stall_window_s
        while len(self.samples) > 1 and self.samples[1][0] <= cutoff:
            self.samples.popleft()
        stamp, initial, baseline = self.samples[0]
        if stamp > cutoff:
            return False
        expected = self.expected - baseline
        actual = (distance - initial) * copysign(1, expected)
        return actual < abs(expected) * self.limits.stall_min_progress

"""Offline shadow replay of observer JSONL. No ROS, UART, or rover connection."""
import argparse
import gzip
import json
from pathlib import Path

from ugv_bringup.hardware_profile import ORIGINAL, read
from ugv_bringup.rover_config import PROTECTION
from ugv_bringup.track_protection import TrackDrive, TrackProgress, ZERO


def replay(path, profile, limits=PROTECTION):
    drive = TrackDrive(profile, limits)
    monitors = [TrackProgress(limits) for _ in range(2)]
    # Parallel negative control: freeze one encoder at each qualifying start.
    frozen = [TrackProgress(limits) for _ in range(2)]
    detected = [False, False]
    delays = [[], []]
    # Shadow mode reports consecutive violations as one episode and continues
    # testing subsequent data. The live bridge latches the first violation.
    active = [False, False]
    events = []
    samples = moving_frames = rolling = watched = 0
    peak = 0.
    command, until = ZERO, 0.
    last = None
    output = ZERO
    with gzip.open(path, 'rt') as stream:
        for line in stream:
            now, kind, value = json.loads(line)
            if kind in ('nav2', 'behavior'):
                linear, angular = value
                if kind == 'nav2':
                    angular *= profile.wheel_base * .5 * profile.nav2_steering_gain
                command, until = (linear, angular), now + limits.command_timeout_s
            elif kind == 'w' and value[0] == 1001:
                _, left, right, volts, odl, odr = value
                samples += 1
                if (last is not None and now - last > limits.sensor_timeout_s
                        or volts / 100 < limits.chassis_cutoff_v or now >= until):
                    drive.brake(now)
                    command = ZERO
                    for monitor in monitors + frozen:
                        monitor.command(now, 0.)
                last = now
                for i, counter in enumerate((odl, odr)):
                    stalled = monitors[i].stalled(now, counter * profile.dist_scale)
                    if stalled and not active[i]:
                        events.append((round(now, 3), 'LR'[i], output[i]))
                    active[i] = stalled
                    fault = frozen[i].stalled(now, 0.)
                    if fault and not detected[i]:
                        delays[i].append(now - frozen[i].start)
                        detected[i] = True
                    if frozen[i].start is None:
                        detected[i] = False
                moving = max(abs(left), abs(right)) >= limits.standstill_speed
                previous = output
                output = drive.step(now, *command, (now, moving))
                assert output[0] * output[1] >= 0, (now, output)
                for monitor, speed, old in zip(monitors, output, previous):
                    peak = max(peak, abs(speed))
                    assert abs(speed) <= limits.max_motor_command + .0005
                    assert abs(speed) - abs(old) <= limits.track_accel / limits.control_rate_hz + .001
                    monitor.command(now, speed)
                for monitor, speed in zip(frozen, output):
                    monitor.command(now, speed)
                if output != ZERO:
                    moving_frames += 1
                    if command[0] and command[1]:
                        assert min(map(abs, output)) + .001 >= limits.min_track_ratio * max(map(abs, output))
                        rolling += 1
                    watched += int(max(map(abs, output)) >= limits.stall_min_speed)
    if not watched:
        raise ValueError(f'No monitorable commands in {path}')
    print(f'{path.parent.name}  samples={samples} moving={moving_frames} '
          f'rolling_turns={rolling} above_threshold={watched} peak={peak:.3f} '
          f'last_pair={output} stall_episodes={len(events)}')
    for side, times in zip('LR', delays):
        if not times:
            raise ValueError(f'No sustained commands for {side} freeze check in {path}')
        print(f'  {side} frozen at threshold: {len(times)} detections, '
              f'{min(times):.3f}–{max(times):.3f} s')
    for event in events:
        print('  time, side, previous command', event)
    return len(events)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    parser.add_argument('--profile', type=Path, help='Optional exported hardware profile')
    args = parser.parse_args()
    profile = read(args.profile) if args.profile else ORIGINAL
    print('Assumed profile', profile.name)
    print('One tick per wheel packet, using Nav2 and behavior requests only.')
    print('Historical encoders cannot predict the response to changed commands.')
    raise SystemExit(int(sum(replay(path, profile) for path in args.logs) > 0))

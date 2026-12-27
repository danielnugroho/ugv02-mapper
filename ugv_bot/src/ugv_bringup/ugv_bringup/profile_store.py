"""Pi-side hardware library and launch snapshot. No ROS service or motor API."""
import fcntl
import json
import os
from pathlib import Path
import sys

from .hardware_profile import Library, ORIGINAL, MAX_FILE, decode, encode, validate

# The existing Docker bind mount keeps these files across rebuilds and recreation.
FOLDER = Path('/root/ros2_ws/src/.ugv02-profiles')
RUNNING = Path('/run/ugv02/hardware.yaml')
SNAPSHOT = 'UGV02_LAUNCH_HARDWARE'


def running(path=RUNNING):
    """A crashed bridge leaves no active lock. Never use a stale profile."""
    try:
        f = path.open('rb')
    except FileNotFoundError:
        return None
    with f:
        try:
            fcntl.flock(f, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return validate(decode(f.read(MAX_FILE+1)))
        return None


def process_profile():
    # One immutable launch snapshot for every drive component. A separately
    # started onboard terminal executor can join the current profile too.
    if SNAPSHOT in os.environ:
        return validate(decode(os.environ[SNAPSHOT]))
    return running() or ORIGINAL


def publish_running(p, path=RUNNING):
    """Hold the descriptor for the bridge lifetime, outside its 20 Hz loop."""
    path.parent.mkdir(mode=0o700, exist_ok=True, parents=True)
    f = path.open('a+')
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        f.truncate(0)
        f.write(encode(p))
        f.flush()
        return f
    except Exception:
        f.close()
        raise


def launch_settings(p):
    from .frontiers import SETTINGS

    bridge = {k: getattr(p, k) for k in ('dist_scale', 'wheel_base', 'nav2_steering_gain')}
    nav = {k: str(getattr(p, k)) for k in (
        'desired_linear_vel', 'min_approach_linear_velocity', 'approach_velocity_scaling_dist',
        'lookahead_time', 'min_lookahead_dist', 'max_lookahead_dist', 'xy_goal_tolerance',
        'robot_radius')}
    # RewrittenYaml applies full paths after the profile's shared leaf values.
    reverse = 'controller_server.ros__parameters.ExploreReverse.'
    speed = SETTINGS.reverse_limit(p)
    nav[reverse+'desired_linear_vel'] = str(speed)
    nav[reverse+'min_approach_linear_velocity'] = str(min(speed, p.min_approach_linear_velocity))
    return bridge, nav, {SNAPSHOT: encode(p)}


def main():
    # Single bounded request over SSH stdin. The caller supplies neither a
    # path nor a command. Selecting a profile only writes next-launch data.
    try:
        data = decode(sys.stdin.buffer.read(MAX_FILE+1))
        result = Library(FOLDER).request(data)
        p = running()
        result['running'] = p._asdict() if p else None
    except (ValueError, OSError) as exc:
        result = {'error': str(exc)[:180]}
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()

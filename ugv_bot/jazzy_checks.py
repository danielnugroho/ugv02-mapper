"""Run the rover's Jazzy integration checks on the workstation using rootless Podman."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parent
IMAGE = 'localhost/ugv02-jazzy-tests:1'
# Only the dependency image needs network access. Its build context is empty.
DEPENDENCIES = """FROM docker.io/osrf/ros:jazzy-desktop-full
RUN apt-get -o Acquire::Retries=2 -o APT::Update::Error-Mode=any update && \\
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=2 install -y --no-install-recommends \\
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox python3-serial && apt-get clean
"""
RUN = ['podman', 'run', '--rm', '--network=none', '--pull=never', '--ipc=private',
       '--pid=private', '--cap-drop=all', '--security-opt=no-new-privileges',
       '--shm-size=256m', '--timeout=125', '--entrypoint=/bin/bash']
SETUP = """
test "$(ls /sys/class/net)" = lo
test -z "$(find /dev -name 'ttyAMA*' -o -name 'ttyUSB*' -o -name 'ttyACM*' -o -name 'i2c-*' -o -name 'gpiochip*')"
source /opt/ros/jazzy/setup.bash
test "$ROS_DISTRO" = jazzy
export UGV_ISOLATED_TEST=1 ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"""
CHECK = SETUP + """
cp -r /snapshot /root/ros2_ws
cd /root/ros2_ws
source install/setup.bash
cd src/ugv_bringup
python3 -PB -c 'import ugv_bringup.track_protection as t; print(t.__file__); assert "/install/" in t.__file__'
exec python3 -PBu "$@"
"""

CASES = """
test/map_ros_smoke.py
test/map_ros_smoke.py --antenna
test/mission_ros_smoke.py
test/mission_nav2_smoke.py --handover
test/mission_nav2_smoke.py --recovery
test/mission_nav2_smoke.py --blocked-backup
test/mission_nav2_smoke.py
test/mission_nav2_smoke.py --explore
test/mission_nav2_smoke.py --explore-incomplete
test/mission_nav2_smoke.py --explore-turn
test/mission_nav2_smoke.py --explore-return
test/mission_nav2_smoke.py --explore-replan
test/mission_nav2_smoke.py --explore-corridor
test/mission_nav2_smoke.py --explore-clear-front
test/mission_nav2_smoke.py --explore-clear-rear --explore-independent
test/mission_nav2_smoke.py --explore-clear-alternate
test/mission_nav2_smoke.py --explore-clear-rear --explore-independent --explore-rear
test/mission_nav2_smoke.py --explore-recovery
test/mission_nav2_smoke.py --explore-front
test/mission_nav2_smoke.py --explore-rear
test/mission_nav2_smoke.py --explore-link
test/mission_nav2_smoke.py --explore-independent
test/mission_nav2_smoke.py --explore-independent --explore-incomplete
test/mission_nav2_smoke.py --explore-independent --explore-front
test/mission_nav2_smoke.py --explore-independent --explore-rear
test/mission_nav2_smoke.py --explore-independent --explore-recovery
test/mission_nav2_smoke.py --explore-takeover
test/mission_nav2_smoke.py --explore-stall
test/mission_nav2_smoke.py --explore-independent --explore-stall
test/mission_nav2_smoke.py --explore-stall-left
test/mission_nav2_smoke.py --explore-independent --explore-stall-left
test/mission_nav2_smoke.py --explore-stall-both
test/mission_nav2_smoke.py --explore-independent --explore-stall-both
test/mission_nav2_smoke.py --explore-clear-front --explore-shift
test/mission_nav2_smoke.py --explore-clear-front --explore-recheck --explore-independent
test/mission_nav2_smoke.py --explore-no-exit
test/mission_nav2_smoke.py --explore-clear-front --explore-lost-exit
test/mission_nav2_smoke.py --explore-no-exit --explore-stale-map
test/mission_nav2_smoke.py --explore-trail
test/mission_nav2_smoke.py --explore-trail --explore-rear --explore-independent
test/mission_nav2_smoke.py --explore-trail --explore-wall
test/mission_nav2_smoke.py --explore-trail --explore-block-trail
test/mission_nav2_smoke.py --explore-trail --explore-link
test/mission_nav2_smoke.py --explore-trail --explore-block-home
test/mission_nav2_smoke.py --explore-trail --explore-map-drift
test/mission_nav2_smoke.py --explore-depart
test/mission_nav2_smoke.py --explore-depart --explore-block-departure
test/mission_nav2_smoke.py --explore-clear-alternate --inside-margin
test/mission_nav2_smoke.py --blocked-backup --inside-margin
test/mission_nav2_smoke.py --explore-below-minimum
""".strip().splitlines()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare', action='store_true', help='Build the dependency image and exit')
    parser.add_argument('--jobs', type=int, default=1, help='Maximum simultaneous containers')
    parser.add_argument('cases', nargs='*', type=int, help='Case numbers starting at 1, defaults to all')
    args = parser.parse_args()
    cases = args.cases or list(range(1, len(CASES) + 1))
    if args.jobs < 1 or any(i < 1 or i > len(CASES) for i in cases) or len(set(cases)) != len(cases):
        parser.error(f'Use positive --jobs and unique case numbers from 1 to {len(CASES)}')
    info = subprocess.run(['podman', 'info', '--format', '{{.Host.Security.Rootless}}'],
                          stdout=subprocess.PIPE, text=True)
    if info.returncode or info.stdout.strip() != 'true':
        parser.error('Run rootless Podman from the workstation login with a writable user runtime directory.')
    with tempfile.TemporaryDirectory(prefix='ugv-jazzy-') as tmp:
        if args.prepare:
            subprocess.run(['podman', 'build', '--pull=missing', '-f', '-', '-t', IMAGE, '.'],
                           cwd=tmp, input=DEPENDENCIES, text=True, check=True)
            return
        if subprocess.run(['podman', 'image', 'exists', IMAGE]).returncode:
            parser.error('Run this script with --prepare first to download Jazzy test dependencies.')
        # Freeze the working tree once, including uncommitted modules. Never
        # mount the real workspace, user's home, host network or rover devices.
        shutil.copytree(ROOT/'src/ugv_bringup', Path(tmp)/'src/ugv_bringup',
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'), symlinks=True)
        subprocess.run([*RUN, '-v', f'{tmp}:/root/ros2_ws:rw', IMAGE, '-ec', SETUP +
                        'cd /root/ros2_ws && colcon build --packages-select ugv_bringup'], check=True)
        logs = ROOT/'log'
        logs.mkdir(exist_ok=True)
        report = Path(tempfile.mkdtemp(dir=logs, prefix='jazzy-'))
        print(f'Test logs in {report}', flush=True)

        def run(index):
            case = CASES[index-1]
            start = time.monotonic()
            with (report/f'{index:02}.log').open('w') as output:
                result = subprocess.run([*RUN, '-v', f'{tmp}:/snapshot:ro', IMAGE, '-ec',
                                         CHECK, 'bash', *case.split()], stdout=output, stderr=subprocess.STDOUT)
            status = 'PASS' if result.returncode == 0 else f'FAIL ({result.returncode})'
            line = f'{index:02}  {status}  {time.monotonic()-start:.1f}s  {case}'
            print(line, flush=True)
            return line, result.returncode

        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            results = list(pool.map(run, cases))
        passed = sum(rc == 0 for _, rc in results)
        summary = f'{passed}/{len(results)} passed'
        (report/'summary.txt').write_text('\n'.join([line for line, _ in results] + [summary, '']))
        print(summary)
        return int(passed != len(results))


if __name__ == '__main__':
    raise SystemExit(main())

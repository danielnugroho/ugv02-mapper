"""Exercise the launcher offline. PATH contains only test doubles and basic shell tools."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


LAUNCHER = Path(__file__).resolve().with_name('ugvsession')


class Launcher(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        for name in ('bash', 'readlink', 'dirname', 'awk', 'head', 'cut', 'grep', 'sed', 'seq'):
            (self.root / name).symlink_to(shutil.which(name))
        self.calls = self.root / 'calls'
        stub = self.root / 'stub'
        stub.write_text(r'''#!/bin/bash
name=${0##*/}
echo "$name $*" >> "$TRACE"
case "$name $*" in
    ping*) exit "$PING_RC" ;;
    "ssh "*'docker inspect'*) echo "$CONTAINER_STATE" ;;
    "ssh "*vcgencmd*) echo throttled=0x0 ;;
    "ssh "*'pgrep -af'*)
        if [[ ! -e stopped ]]; then echo "12 /opt/ros/jazzy/bin/ros2 launch ugv_bringup ugv_slam_launch.py"; fi ;;
    "ssh "*'pkill -INT'*) : > stopped ;;
    "ssh "*'pgrep -f '*) exit 1 ;;
    "ssh "*rover_health.sh) echo 'health snapshot' ;;
esac
''')
        stub.chmod(0o755)
        for name in ('ping', 'ssh', 'python3', 'distrobox'):
            (self.root / name).symlink_to(stub)

    def invoke(self, *args, rc=0, state='running', ping=0):
        self.calls.write_text('')
        env = dict(PATH=str(self.root), TRACE=str(self.calls), USER='test', UGV_HOST='test.invalid',
                   CONTAINER_STATE=state, PING_RC=str(ping))
        result = subprocess.run([LAUNCHER, *args], env=env, cwd=self.root, timeout=6,
                                capture_output=True, text=True, stdin=subprocess.DEVNULL)
        self.assertEqual(result.returncode, rc, result.stdout + result.stderr)
        return self.calls.read_text().splitlines(), result.stdout

    def test_sim_and_live_skip_preflight(self):
        for args, flags in [(('sim',), ''), (('gui',), ''), (('gui', 'sim'), ''),
                            (('gui', 'missions'), ' --missions'), (('live',), ' --live'),
                            (('gui', 'live'), ' --live')]:
            calls, _ = self.invoke(*args, state='exited', ping=1)
            self.assertEqual(len(calls), 1)
            self.assertTrue(calls[0].endswith('/console.py' + flags))

    def test_drive_preflight_and_compatibility(self):
        for args in [('drive',), ('gui', 'drive'), ('gui', 'missions', '--live')]:
            failed, _ = self.invoke(*args, ping=1, rc=1)
            self.assertEqual(len(failed), 1)
            self.assertTrue(failed[0].startswith('ping '))
            for state in ('running', 'exited'):
                calls, _ = self.invoke(*args, state=state)
                self.assertTrue(any('docker inspect' in cmd for cmd in calls))
                self.assertEqual(any('docker compose up' in cmd for cmd in calls), state == 'exited')
                flags = '--missions --live' if args[-1] == '--live' else '--drive'
                self.assertTrue(calls[-1].endswith('/console.py ' + flags))
        calls, _ = self.invoke('check')
        self.assertFalse(any(cmd.startswith('python3 ') for cmd in calls))

    def test_status_is_read_only(self):
        calls, out = self.invoke('status', state='exited')
        self.assertIn('health snapshot', out)
        self.assertTrue(all(cmd.startswith('ssh ') and cmd.endswith('rover_health.sh') for cmd in calls))

    def test_stop_only_targets_the_launch(self):
        calls, out = self.invoke('stop')
        self.assertIn('Stopped.', out)
        self.assertEqual(sum('pkill -INT' in cmd for cmd in calls), 1)
        self.assertFalse(any('compose' in cmd or 'poweroff' in cmd for cmd in calls))
        calls, out = self.invoke('stop')
        self.assertIn('No rover launch running', out)
        self.assertFalse(any('pkill' in cmd for cmd in calls))

    def test_help_and_invalid_combinations_have_no_side_effects(self):
        calls, help_text = self.invoke('--help')
        self.assertFalse(calls)
        daily = help_text.split('Compatibility commands')[0]
        for mode in ('sim', 'drive', 'live', 'status', 'stop'):
            self.assertIn('ugvsession ' + mode, daily)
            calls, _ = self.invoke(mode, 'extra', rc=2)
            self.assertFalse(calls)
        for args in [('gui', 'drive', 'live'), ('gui', 'missions', 'live'), ('unknown',)]:
            calls, _ = self.invoke(*args, rc=2)
            self.assertFalse(calls)


if __name__ == '__main__':
    unittest.main()

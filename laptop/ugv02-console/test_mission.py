"""Plan compatibility and playback tests without Qt or a connected rover."""
import json
import math
from pathlib import Path
import unittest

from mission import EXAMPLES, MAX_BYTES, pack, unpack, parse
import mission_preview as sim
from mission_preview import Player, Preview

BRINGUP = Path(__file__).resolve().parents[2] / 'ugv_bot/src/ugv_bringup'


class Documents(unittest.TestCase):
    def test_legacy_and_round_trip(self):
        original = '# test\nD:-2 # back\nT:+90\ns: .2\nG:0.3 1.4 -90\nW:0\nP:3\nR:1'
        text, policy = unpack(original)
        self.assertEqual(policy, 'supervised')
        saved = pack(text, 'independent')
        self.assertIn('# back\nD:-2\n', saved)
        text, policy = unpack(saved)
        self.assertEqual(policy, 'independent')
        self.assertEqual(pack(text, policy), saved)
        self.assertEqual([s.op for s in parse(text)[0]], list('DTSGWPR'))
        self.assertFalse(parse(text)[1])

    def test_ambiguous_settings(self):
        for text in ('# UGV02 radio_loss=unknown\nD:2', '# UGV02 radio_loss=independent\n'*2,
                     'x'*(MAX_BYTES+1), 'D:1\0'):
            with self.assertRaises(ValueError):
                unpack(text)
        with self.assertRaises(ValueError):
            pack('# UGV02 radio_loss=independent\nD:2', 'supervised')
        with self.assertRaises(ValueError):
            pack('D:2', 'unknown')

    def test_invalid_scripts_never_preview_or_save_partially(self):
        for bad in ['X:2', 'D', 'D:nan', 'S:0', 'S:1.1', 'S:1e-320', 'G:1,2,3,4', 'G:1,,3',
                    'G:inf,0', 'G:1', 'W:-1', 'P:-1', 'T:-181', 'R:1.2', 'R:1e-500', 'R:-1',
                    'R:1\nD:2', 'R:0\nR:0', 'R:50000', 'D:1\n'*513]:
            with self.subTest(bad=bad[:10]):
                text = '# plan\nD:1\n' + bad
                plan = Preview(text)
                self.assertTrue(plan.errors)
                self.assertFalse(plan.visits)
                with self.assertRaises(ValueError):
                    pack(text, 'supervised')
        self.assertEqual(Preview('D:1\n\n# note\nS:-1').errors[0][0], 4)
        self.assertTrue(Preview('R:0').errors)

    @unittest.skipUnless(BRINGUP.exists(), 'needs a repository checkout')
    def test_examples_match_ros_files(self):
        def read(text):
            p = Preview(unpack(text)[0])
            self.assertFalse(p.errors)
            return [(s.op, s.args) for s in p.steps]
        files = (BRINGUP / 'missions').glob('*.txt')
        self.assertCountEqual([read(f.read_text()) for f in files], [read(s) for s in EXAMPLES.values()])

    @unittest.skipUnless(BRINGUP.exists(), 'needs a repository checkout')
    def test_preview_calibration(self):
        source = (BRINGUP / 'ugv_bringup/ugv02_original.yaml').read_text()
        values = {key.upper(): value for key, value in json.loads(source).items()}
        for name in ('ARC_LINEAR', 'ARC_ANGULAR', 'DRIVE_SLOW_ZONE', 'DRIVE_SLOW_SPEED',
                     'TURN_SLOW_ZONE_DEG', 'TURN_SLOW_LINEAR', 'TURN_SLOW_ANGULAR',
                     'ACCEL_LIMIT_LINEAR', 'ACCEL_LIMIT_ANGULAR', 'SETTLE_TIME', 'COMMAND_TIMEOUT'):
            self.assertEqual(getattr(sim, name), values[name], name)
        self.assertEqual(sim.DEFAULT, values['SPEED_FORWARD'])


class Geometry(unittest.TestCase):
    def test_speed_ceiling_and_directional_preview(self):
        p = sim.ORIGINAL._replace(speed_forward=.15, speed_reverse=.12)
        plan = Preview('D:-1\nS:.30\nD:1\nD:-1\nS:.05\nD:1', profile=p)
        self.assertEqual([line for line, _ in plan.warnings], [3, 4])
        self.assertEqual(plan.visits[0].parts, Preview('S:.12\nD:-1', profile=p).visits[1].parts)
        self.assertAlmostEqual(plan.visits[0].parts[0].seconds, plan.visits[3].parts[0].seconds)
        tail = plan.visits[-1].parts[-1]
        self.assertAlmostEqual(abs(tail.distance) / tail.seconds, .05)

    def test_forward_arc_and_reverse(self):
        p = Preview('D:-1\nT:90\nD:1')
        r = sim.TURN_SLOW_LINEAR / sim.TURN_SLOW_ANGULAR
        x, y, yaw = p.visits[-1].pose
        self.assertAlmostEqual(x, -1+r)
        self.assertAlmostEqual(y, -r-1)
        self.assertAlmostEqual(yaw, -math.pi/2)
        self.assertAlmostEqual(p.metres, 2+math.pi/2*r)
        self.assertGreater(Preview('T:-120').visits[-1].pose[1], 0)
        self.assertLess(Preview('D:-1').visits[0].at(.2)[0], 0)

    def test_schematic_goals(self):
        p = Preview('G:3,4,90\nG:0 0\nD:1')
        self.assertTrue(p.goals)
        self.assertAlmostEqual(p.metres, 11.)
        self.assertAlmostEqual(p.visits[-1].pose[1], -1)
        self.assertTrue(p.warnings)

    def test_speed_reset_and_repeats(self):
        p = Preview('D:1\nS:.15\nD:1\nR:2')
        self.assertEqual(p.laps, 3)
        self.assertEqual(p.metres, 6.)
        t = [v.end-v.start for v in p.visits]
        self.assertLess(t[0], t[2])
        self.assertAlmostEqual(t[0], t[3])
        self.assertAlmostEqual(t[0], t[6])
        p = Preview('T:-90\nR:0')
        self.assertEqual(len(p.visits), 1)
        self.assertTrue(p.forever)

    def test_sample_obstacles_and_timeout(self):
        self.assertFalse(Preview('D:8').conflicts)
        self.assertTrue(Preview('D:8', True).conflicts)
        self.assertTrue(any('timeout' in s for _, s in Preview('T:180').warnings))


class Playback(unittest.TestCase):
    def test_supervised_needs_deliberate_resume(self):
        p = Player(Preview('D:1'), 'supervised')
        p.play()
        p.advance(.5)
        p.set_loss(True)
        p.play()
        p.advance(1)
        self.assertFalse(p.playing)
        p.set_loss(False)
        p.advance(5)
        self.assertEqual(p.clock, .5)
        p.play()
        p.advance(10)
        self.assertTrue(p.finished)

    def test_independent_keeps_playing(self):
        p = Player(Preview('P:10'), 'independent')
        p.play()
        p.set_loss(True)
        p.advance(4)
        self.assertTrue(p.playing)
        self.assertEqual(p.clock, 4.)

    def test_wait_does_not_get_skipped_at_high_speed(self):
        p = Player(Preview('D:1\nW:0\nP:1\nR:1'), 'supervised')
        p.play()
        for lap in (1, 2):
            p.advance(1000)
            self.assertTrue(p.awaiting)
            self.assertFalse(p.playing)
            self.assertEqual(p.visit.lap, lap)
            p.advance(0, release_wait=True)
        p.advance(100)
        self.assertTrue(p.finished)

    def test_timed_wait(self):
        p = Player(Preview('W:4\nP:2'), 'supervised')
        p.play()
        p.advance(1)
        self.assertTrue(p.awaiting)
        p.advance(4)
        self.assertEqual(p.visit.row, 1)
        p.seek(0)
        p.play()
        p.advance(0, release_wait=True)
        self.assertEqual(p.visit.row, 1)

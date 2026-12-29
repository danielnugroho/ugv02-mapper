"""Track motion, reversal, feedback and settings with no driver or ROS runtime."""
from dataclasses import replace
import unittest

from ugv_bringup.hardware_profile import ORIGINAL
from ugv_bringup.rover_config import PROTECTION
from ugv_bringup.track_protection import TrackDrive, TrackProgress, ZERO


class TrackMotionTest(unittest.TestCase):
    def test_rolling_turns_and_speed_cap_in_both_directions(self):
        for sign in (-1, 1):
            for turn in (-1, 1):
                for ratio in (.25, .5):
                    limits = replace(PROTECTION, min_track_ratio=ratio, max_motor_command=.20)
                    drive = TrackDrive(ORIGINAL, limits)
                    for tick in range(40):
                        left, right = drive.step(tick / 20, sign * .3, turn * .4, None)
                        self.assertGreater(left * right, 0)
                        self.assertGreaterEqual(min(abs(left), abs(right)) + .001,
                                                ratio * max(abs(left), abs(right)))
                    self.assertEqual(max(abs(left), abs(right)), .20)
                    self.assertEqual(min(abs(left), abs(right)), .20 * ratio)
                    self.assertGreater((right - left) * turn, 0)

    def test_heading_correction_is_bounded_before_output(self):
        drive = TrackDrive(ORIGINAL, PROTECTION)
        for tick in range(30):
            wheels = drive.step(tick / 20, .1, 0., None, lambda *_: 10.)
        self.assertEqual(wheels, (.04, .16))

    def test_delayed_ticks_cannot_catch_up_and_quick_ticks_use_elapsed_time(self):
        drive = TrackDrive(ORIGINAL, replace(PROTECTION, track_accel=.2, track_decel=.4))
        self.assertEqual(drive.step(1., .3, 0., None), (.01, .01))
        self.assertEqual(drive.step(1.01, .3, 0., None), (.012, .012))
        self.assertEqual(drive.step(2., .3, 0., None), (.022, .022))
        self.assertEqual(drive.step(2.05, 0., 0., None), (.002, .002))
        self.assertEqual(drive.step(2.10, 0., 0., None), ZERO)

    def test_reverse_must_wait_for_new_stopped_samples_even_after_braking(self):
        for brake in (True, False):
            drive = TrackDrive(ORIGINAL, PROTECTION)
            drive.step(1., -.2, 0., None)
            if brake:
                drive.brake(1.04)
            # A request to pivot would also reverse the previously driven side.
            for t, sample in [(1.05, (1., False)), (1.10, None), (1.15, (1.14, False)),
                              (1.25, (1.14, False)), (1.30, (1.29, True)), (1.35, (1.34, False)),
                              (1.40, (1.39, False))]:
                self.assertEqual(drive.step(t, 0., .25, sample), ZERO)
            self.assertEqual(drive.step(1.46, 0., .25, (1.45, False)), (0., .015))

    def test_emergency_stop_from_cruise_has_no_residual_output(self):
        drive = TrackDrive(ORIGINAL, PROTECTION)
        for i in range(30):
            drive.step(i / 20, .25, -.2, None)
        drive.brake(1.5)
        self.assertEqual(drive.step(1.5, 0., 0., None), ZERO)
        self.assertEqual(drive.step(1.55, .3, 0., None), (.015, .015))

    def test_invalid_settings(self):
        for key, value in (('min_track_ratio', 1.), ('min_track_ratio', 0.),
                           ('max_motor_command', .51), ('track_accel', float('nan')),
                           ('track_decel', .1), ('reversal_dwell_s', -1.),
                           ('stall_window_s', .05), ('stall_grace_s', False),
                           ('stall_min_speed', .26), ('stall_min_speed', .01),
                           ('stall_min_progress', 1.)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                replace(PROTECTION, **{key: value})


class ProgressTest(unittest.TestCase):
    def test_integrates_command_changes_even_without_feedback_between_writes(self):
        for sign in (-1, 1):
            for travel, stalled in ((.04, False), (.02, True), (-.04, True)):
                m = TrackProgress(replace(PROTECTION, stall_min_progress=.5, stall_window_s=.4))
                m.command(0., sign * .1)
                self.assertFalse(m.stalled(.2, 0.))
                m.command(.4, sign * .2)
                # Expected 0.1 * 0.2 + 0.2 * 0.21 = 0.062 m.
                self.assertEqual(m.stalled(.61, sign * travel), stalled)

    def test_stationary_inner_track_and_below_threshold_are_excluded(self):
        for speed in (0., -.099, .099):
            m = TrackProgress(PROTECTION)
            for tick in range(50):
                m.command(tick / 20, speed)
                self.assertFalse(m.stalled(tick / 20, 0.))

    def test_grace_and_window_restart_on_stop_or_reversal(self):
        for speed in (0., -.2):
            m = TrackProgress(PROTECTION)
            m.command(0., .2)
            self.assertFalse(m.stalled(.2, 0.))
            m.command(.5, speed)
            m.command(.6, -.2)
            self.assertFalse(m.stalled(.61, 0.))
            self.assertFalse(m.stalled(.76, 0.))
            self.assertFalse(m.stalled(1.1, 0.))
            self.assertTrue(m.stalled(1.12, 0.))

    def test_stall_after_normal_travel_uses_a_sliding_window(self):
        m = TrackProgress(PROTECTION)
        m.command(0., .2)
        for tick in range(31):
            self.assertFalse(m.stalled(tick / 20, tick * .01))
        for tick in range(31, 37):
            self.assertFalse(m.stalled(tick / 20, .30))
        self.assertTrue(m.stalled(1.86, .30))

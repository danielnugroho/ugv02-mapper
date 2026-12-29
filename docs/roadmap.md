# UGV02 roadmap

[Documentation index](README.md) · [Task C](#task-c--chassis-odometry) · [Map saving](#automatic-map-saving) · [Validation](#explore-validation) · [Hardware](#hardware-and-deployment-backlog)

Keep open project tasks here. Move completed work and measured results
to the [development history](development_history.md). Start with the
[29 December field results](development_history.md#2026-12-29--chassis-power-and-navigation-field-results)
for the tested build and rollback. Complete coverage and physical radio
loss remain to be tested.

## Task C — Chassis odometry

**Open, separate from Explore.** Chassis interruptions have coincided with
implausible wheel velocities and large pose jumps. One capture includes
non-telemetry packets without wheel counters. The cause needs confirmation.

The [bridge](../ugv_bot/src/ugv_bringup/ugv_bringup/serial_bridge.py)
now ignores other packet types and rejects missing or non-finite wheel
fields before computing deltas. A valid-looking counter can still jump
after a reset. Test discontinuities, wrap, elapsed time, ordinary reverse
and restart. Verify that bad deltas cannot reach the EKF, missing feedback
cannot qualify as stopped wheels and the drive stays inhibited until valid
feedback and operator recovery. Test offline before any controlled field test.

## Automatic map saving

**Open, separate from Task C.** Today the operator uses
[Session → Save map](operator_console.md#save-and-finish). Define which
outcomes should trigger a save, how to name snapshots, what to do after an
incomplete run or a failed return and how to report a failed write after
disconnection. Keep the existing standstill, ownership and integrity checks.

## Explore validation

- Test [backtracking](drive_controller.md#backtracking) under local supervision.
  Check the measured curve, stopping position, drift and rear range.
  Confirm the next route avoids the failed approach and compare manual
  takeovers per ten outbound attempts. Report declined returns separately
  from protective stops and operator interruptions.
- Replay approaches that ended inside the 23 cm recovery limit. Check
  whether a viable retreat could be identified earlier without relaxing
  [collision or range checks](drive_controller.md#navigation-clearances).
  Compare against the restored build. Keep the map crops private.
- Verify both radio policies in another layout with the original settings.
  Capture the actual console policy, stop reasons and coverage message.
  Validate physical link loss and reconnection only with a local operator
  able to stop the rover. Isolated tests already exercise disconnects.
- Recheck runs that reveal new candidates after selecting home. Record
  the eligible viewpoints and final coverage status. Verify a case with
  no qualifying frontier, and test retries near a previously failed goal
  in another layout.
- Separate battery interruptions from navigation outcomes. Retain one-sided
  pivots, the no-Spin behaviour tree and the existing directional stops.

## Hardware and deployment backlog

- Investigate chassis power under load and [Pi under-voltage](hardware_guide.md#3-power-architecture)
  separately. Correlate rail measurements with track commands, encoder
  progress and Pi warnings. Check serial queue depth and feedback timing
  against the Manual disarms before changing stall thresholds. The
  original batteries remain in use.
- Align the legacy standalone sonar and IMU utilities with
  [current wiring](wiring_reference.md) and the 100 kHz bus. Until then,
  use the running ROS nodes for these checks.
- Verify [workstation setup](laptop_setup.md) on a second machine and test
  the GNOME Terminal path. A one-command deployment remains an idea.
  [Current updates](operations.md#7-updating-the-rover-software) require a
  fast-forward and rebuild for onboard code changes.
- Record the ESP32 firmware version, preserve the matching recovery image
  and provenance, and test the restore procedure. Review [slow shutdown
  and LiDAR core dumps](system_documentation.md#103-shutdown-and-storage).
- Evaluate SLAM precise motion checking with matched surveys. The launch
  defaults to `slam_precise_motion_check:=false`. Keep saved GUI snapshots
  backed up separately from container-local terminal exports.
- Longer-term options include RTK GNSS, a second EKF and the
  [next hardware design](hardware_guide.md#7-recommendations-for-a-more-mature-v2-build).

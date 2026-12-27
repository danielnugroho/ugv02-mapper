# UGV02 Calibration Test Tools — Quick Reference

[Documentation index](README.md) · [Distance test](#straight_test--distance-calibration) · [Closure test](#square_test--traverse-closure-test)

For a different chassis, save the measured wheel separation and encoder scale
in a [hardware profile](hardware_profiles.md). The standalone EKF launch
reads the selected profile at startup. Verify it matches the test chassis
before use. In [rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml),
`straight_test` and `square_test` set the countdown and tolerances.
`square_test` also sets the settling intervals. Both tools use the
controller rate, 20 Hz by default.

## Overview

Two ROS 2 nodes for calibrating and validating the rover's odometry system. Both use closed-loop feedback from the EKF (or raw odometry) to drive precise distances and headings, then report the results for comparison with physical measurements.

Run one tool at a time inside `ugv_brain` with keyboard teleop closed,
the full path clear and no other drive source. Each example below starts a
physical test. For the default filtered odometry, start this launch in
a separate shell first. With `use_ekf:=false` the tool reads `/odom`
directly. The bridge and live safety nodes must still be running.

```bash
ros2 launch ugv_bringup ugv_ekf_launch.py
```

---

## straight_test — Distance Calibration

Drives the rover in a straight line for a specified distance. Compare the reported distance against a tape measure to calibrate `dist_scale`.

### Basic Usage

```bash
# Drive forward 1 meter (default)
ros2 run ugv_bringup straight_test

# Drive forward 2 meters
ros2 run ugv_bringup straight_test --ros-args -p target_distance:=2.0

# Drive backward 1 meter
ros2 run ugv_bringup straight_test --ros-args -p target_distance:=-1.0

# Slower speed
ros2 run ugv_bringup straight_test --ros-args -p drive_speed:=0.25

# Use raw odometry (no EKF)
ros2 run ugv_bringup straight_test --ros-args -p use_ekf:=false
```

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `target_distance` | 1.0 | Distance in meters (negative = backward) |
| `drive_speed` | 0.3 | Default follows the profile speed for the requested direction (m/s) |
| `use_ekf` | true | Use EKF filtered or raw wheel odometry |

### Calibration Procedure

1. Mark starting position with tape
2. Run the test
3. Mark ending position with tape
4. Measure actual distance with tape measure
5. Apply correction:

```
new_dist_scale = current_dist_scale × (actual_distance / reported_distance)
```

---

## square_test — Traverse Closure Test

Drives the rover in a square pattern (4 straight segments + 4 arc turns) and measures how accurately it returns to the starting position. Uses forward arcs matching the running profile. Monitor both packs during tests.

### Basic Usage

```bash
# Default: 1m square, left turns, EKF odometry
ros2 run ugv_bringup square_test

# Right turns (compare with left to detect motor asymmetry)
ros2 run ugv_bringup square_test --ros-args -p turn_direction:=right

# Bigger square
ros2 run ugv_bringup square_test --ros-args -p side_length:=2.0

# Adjust the nominal radius used to calculate straight segments
ros2 run ugv_bringup square_test --ros-args -p turn_radius:=0.35

# Raw odometry (no EKF)
ros2 run ugv_bringup square_test --ros-args -p use_ekf:=false

# Combine multiple parameters
ros2 run ugv_bringup square_test --ros-args -p turn_direction:=right -p side_length:=1.5
```

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `side_length` | 1.0 | Square side length (meters) |
| `drive_linear` | 0.3 | Straight driving speed (m/s) |
| `arc_linear` | 0.15 | Forward speed during arc turn (m/s) — `ARC_LINEAR` in `utils/constants.py` |
| `arc_angular` | 0.10 | Wheel speed offset during arc (m/s) |
| `turn_direction` | left | `left` (CCW) or `right` (CW) |
| `turn_radius` | 0.4 | Arc turning radius (meters) |
| `use_ekf` | true | Use EKF filtered or raw wheel odometry |

### Geometry and interpretation

`square_test` computes each straight segment as `side_length - turn_radius`.
Defaults give 0.60 m. The side must exceed the nominal radius. Changing
this geometric allowance does not set a physical steering radius. Actual
turns depend on the arc inputs, wheel response and traction. A mission
file with four `D:1.0` commands travels 1 m on each straight instead.

Measure the settled offset and angle against floor marks after each loop.
The tool also reports an odometry-based closure ratio, 1:N. A higher N
means less estimated displacement for that path. Compare repeated runs in
both directions at the same speed and load. Heading or closure errors may
involve slip, wheel geometry, the surface or sensor fusion. Do not infer
a motor fault or change wheel separation from one closure result.

Repeat the distance check in both directions. Apply a measured change
to a copy of the hardware profile, select it for next launch, restart
and verify **Running** before comparing results. Discard trials affected
by a [chassis interruption](operations.md#chassis-interruption).

## Source and Rebuilding

Both tools live in `ugv_bot/src/ugv_bringup/ugv_bringup/` (`straight_test.py`,
`square_test.py`) and are registered as console scripts in `setup.py`.
Onboard defaults come from the running hardware profile via
`utils/constants.py`. Original values are shown above. A profile change
requires a fresh launch. A modified script also requires a build.

For script changes follow the [Pi update and rebuild procedure](operations.md#7-updating-the-rover-software).
After validating distance and heading, compare the [example mission closures](mission_executor_reference.md#calibration-sequence).

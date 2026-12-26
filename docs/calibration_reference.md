# UGV02 Calibration Test Tools — Quick Reference

For a different chassis, save the measured wheel separation and encoder scale
in a [hardware profile](hardware_profiles.md). The standalone EKF launch
reads the selected profile at startup. Verify it matches the test chassis
before use. In [rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml),
`straight_test` and `square_test` set the countdown and tolerances.
`square_test` also sets the settling intervals. Both tools use the
controller rate, 20 Hz by default.

## Overview

Two ROS 2 nodes for calibrating and validating the rover's odometry system. Both use closed-loop feedback from the EKF (or raw odometry) to drive precise distances and headings, then report the results for comparison with physical measurements.

Both tools require the EKF launch to be running first:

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

Drives the rover in a square pattern (4 straight segments + 4 arc turns) and measures how accurately it returns to the starting position. Uses arc turns matching the WASD teleop settings to avoid motor brownout.

### Basic Usage

```bash
# Default: 1m square, left turns, EKF odometry
ros2 run ugv_bringup square_test

# Right turns (compare with left to detect motor asymmetry)
ros2 run ugv_bringup square_test --ros-args -p turn_direction:=right

# Bigger square
ros2 run ugv_bringup square_test --ros-args -p side_length:=2.0

# Adjust turning radius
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

### Geometry Note

The path is a rounded square. Each side = straight segment + arc. The straight segment length is automatically calculated as `side_length - turn_radius`. With defaults (1.0m side, 0.4m radius), each straight run is 0.60m. The `side_length` must be greater than `turn_radius`.

### Interpreting Results

| Closure Error | Rating | Action |
|---------------|--------|--------|
| < 5 cm | Excellent | Calibration is solid |
| 5–15 cm | Acceptable | Tune `wheel_base`, `dist_scale`, EKF covariances |
| > 15 cm | Poor | Check `dist_scale`, `wheel_base`, IMU interference, wheel slip |

**Closure ratio** is reported as 1:N (surveying convention). Higher N is better.

**Heading drift** after 360° total turning indicates `wheel_base` calibration error. Correction:

```
new_wheel_base = current_wheel_base × (360 + heading_error_degrees) / 360
```

**Left vs right asymmetry**: if left turns give much better closure than right turns (or vice versa), the motors have unequal strength — a hardware characteristic.

---

## Source and Rebuilding

Both tools live in `ugv_bot/src/ugv_bringup/ugv_bringup/` (`straight_test.py`,
`square_test.py`) and are registered as console scripts in `setup.py`.
Default speeds come from `utils/constants.py`.

After modifying the scripts, rebuild inside the container:

```bash
cd /root/ros2_ws
colcon build --packages-select ugv_bringup
source install/setup.bash
```

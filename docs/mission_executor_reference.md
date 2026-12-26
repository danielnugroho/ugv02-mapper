# UGV02 Mission Executor - Reference Guide

> Updated on 2026-12-26 for directional speed limits and approach behaviour.
> Run missions from the **goals & missions** window of `ugvsession` (a shell
> inside `ugv_brain`), see [operations.md](operations.md).

## Edit and test offline

Run `ugvsession sim` and select **Missions** to open the
[mission editor](operator_console.md#plan-and-test-a-mission). It checks the script, previews arc turns and
shows `G` targets as schematic straight legs. The editor saves the radio-loss
and failure preferences in `# UGV02 radio_loss=...` and `# UGV02 on_failure=...`.
The [managed GUI mission session](operator_console.md#run-a-managed-mission)
uses both. Open it with `ugvsession drive`, then **Missions** and **Mission control**.
The terminal command below keeps its legacy behaviour. It ignores
these comments and may skip a failed Nav2 goal. Do not run both executors.

## How to Run

### Prerequisites

The normal way is the full stack, which provides everything the executor needs
(serial bridge, IMU, EKF, safety nodes, and Nav2 for `G:` goals):

```bash
# Inside ugv_brain (or let `ugvsession` start it)
ros2 launch ugv_bringup ugv_slam_launch.py
```

For relative-motion calibration without SLAM/Nav2 (`D:`/`T:` only), the EKF
launch is enough:

```bash
ros2 launch ugv_bringup ugv_ekf_launch.py
```

### Running a Mission

```bash
# Terminal 5: Run the mission executor
docker exec -it ugv_brain bash
source /root/ros2_ws/install/setup.bash

ros2 run ugv_bringup mission_executor \
  --ros-args -p mission_file:=/root/ros2_ws/src/ugv_bringup/missions/cal_square_1m_ccw.txt
```

### Emergency Stop

- **SPACEBAR** — immediate stop (keep terminal focused!)
- **ESC** — immediate stop
- **Q** — immediate stop
- **Ctrl-C** — immediate stop (fallback)

**ALWAYS keep the mission terminal focused and your thumb near spacebar.**

## Mission File Location

Mission files live in the package so they are visible inside the container
(`ugv_bot/src` is volume-mounted). Files currently in the repository:

```
ugv_bot/src/ugv_bringup/missions/
├── cal_square_1m_ccw.txt     # 1 m square, left turns
├── cal_triangle_1.5m.txt     # 1.5 m triangle closure
├── nav2_test.txt             # Nav2 G: waypoint test
└── out_and_back_2m.txt       # 2 m out-and-back
```

Earlier revisions of this guide listed more calibration files (straight,
pentagon, speed comparison, patrol, ...). They are not in the repository;
recreate them from the calibration sequence below if needed.

The path from inside the container will be:
```
/root/ros2_ws/src/ugv_bringup/missions/<filename>.txt
```

## Command Reference

| Command | Format | Description |
|---------|--------|-------------|
| **D** | `D:<meters>` | Drive forward (+) or backward (-) |
| **T** | `T:<degrees>` | Turn right (+) or left (-). Uses arc turns, not pivot. |
| **P** | `P:<seconds>` | Pause for N seconds (rover stationary) |
| **S** | `S:<m/s>` | Set a ceiling for subsequent straight drives (0.000001 ≤ S ≤ 1.0 m/s). |
| **W** | `W:<seconds>` | Wait for ENTER keypress. W:0 = wait forever. |
| **G** | `G:<x>, <y>[, <yaw>]` | Navigate to map coordinates via Nav2 (`/navigate_to_pose`). Optional yaw in degrees, bearing convention (+ = clockwise). Needs `ugv_slam_launch.py`. |
| **R** | `R:<count>` | Repeat mission. R:3 = 3 more times (4 total). R:0 = infinite. **Must be last line.** |

Comments start with `#` and may follow a command on the same line.
Blank lines are ignored. An invalid `S:` value stops the file loading
so the next drive cannot silently use a faster speed.

Each `D` step takes the lower of the requested speed and the active
profile's forward or reverse speed. For example, a reverse limit of
0.12 m/s still applies after `S:0.20`. During approach, the slow speed
is an additional ceiling. With `S:0.05`, the rover never requests
0.10 m/s on approach. An `S` step has no effect on `T` or `G`.

### Sign Conventions (Bearing Convention)

```
D:+1.0   → Forward 1 meter
D:-1.0   → Backward 1 meter
T:+90    → Turn 90° RIGHT (clockwise)
T:-90    → Turn 90° LEFT  (counter-clockwise)
```

The script internally converts to ROS convention (positive angular = CCW) when publishing to `/drive/mission`. The [rover controller](drive_controller.md) checks direct mission steps and Nav2 velocity requests before each motor write. Run missions in ROS mode with terminal teleop closed. A protective stop can leave the mission active. Abort it and check the stop reason before resuming.

## Calibration Sequence (Recommended Order)

Run these in order. Each test isolates a specific subsystem. Don't skip ahead.

### Step 1: Distance Calibration

```bash
# Run 3 times, measure each with tape measure, average the results
mission_file:=.../cal_straight_3m.txt
```

If the tape says 2.85m but the EKF reports 3.0m:
```
new_dist_scale = current_dist_scale × (2.85 / EKF_reported_distance)
```

Update `dist_scale` in `serial_bridge.py`, restart, re-test.

### Step 2: Speed-Dependent Slip Check

```bash
mission_file:=.../cal_speed_comparison.txt
```

Measure each 2m leg with tape. If all three speeds give the same actual distance, you're fine. If slow is accurate but fast overshoots, you have wheel slip at speed.

### Step 3: Turn Calibration

```bash
mission_file:=.../cal_turn_only_4x90.txt
```

Put tape on floor pointing forward before starting. After 4 × 90° turns, check alignment. Heading error > 5° means turn tolerances need tuning.

### Step 4: Simple Closure

```bash
mission_file:=.../cal_out_and_back_2m.txt
```

Mark start position. After mission, measure displacement from mark. This combines drive + turn accuracy.

### Step 5: Square Closure (Both Directions)

```bash
mission_file:=.../cal_square_1m_cw.txt
mission_file:=.../cal_square_1m_ccw.txt
```

Compare CW vs CCW closure. Large asymmetry = motor imbalance.

### Step 6: Non-Right-Angle Closure

```bash
mission_file:=.../cal_triangle_1.5m.txt
mission_file:=.../cal_pentagon_1m.txt
```

If squares close well but triangles/pentagons don't, your turn controller has a systematic bias that only cancels at 90°.

### Step 7: Drift Accumulation

```bash
mission_file:=.../cal_square_1m_5loops.txt
```

Compare closure after 5 loops vs 1 loop. Linear growth = normal dead-reckoning drift. Exponential growth = heading drift (check IMU).

## Interpreting Closure Results

| Closure Error | Rating | Action |
|---------------|--------|--------|
| < 5 cm | Excellent | System is well-calibrated |
| 5–10 cm | Good | Acceptable for indoor navigation |
| 10–20 cm | Fair | Tune dist_scale and wheel_base |
| > 20 cm | Poor | Check hardware: encoders, IMU, wheel slip |

**Heading closure** after a full 360° of turning:

| Heading Error | Meaning |
|---------------|---------|
| < 3° | Excellent |
| 3–10° | IMU helping but wheel_base may be off |
| > 10° | IMU drift or wheel_base miscalibration |

## Default Motion Parameters

These are the [UGV02 Original profile](hardware_profiles.md) values.
The terminal and managed executors share the same straight-drive rules.
The optional terminal `drive_speed` parameter sets the initial ceiling
for each pass. A later `S` replaces it within the profile limits.

| Parameter | Value | Description |
|-----------|-------|-------------|
| Forward / reverse | 0.30 / 0.30 m/s | Independent straight drive limits |
| Arc forward | 0.15 m/s | Linear speed during turns (`ARC_LINEAR`) |
| Arc wheel offset | 0.10 m/s | Steering input during turns |
| Drive tolerance | 3 cm | Stop within this distance of target |
| Turn tolerance | 1.5° | Stop within this angle of target (`TURN_TOLERANCE_DEG`) |
| Drive slow zone | 15 cm | Limit requested speed to at most 0.10 m/s |
| Turn slow zone | 90° | Begin the slow arc this far from the target angle |

## Writing Your Own Missions

```txt
# My custom mission
# Lines starting with # are comments

S:0.20          # Slow down for precision
D:1.5           # Drive 1.5m forward
T:-90           # Turn 90° left
D:2.0           # Drive 2.0m forward
P:2.0           # Pause 2 seconds
W:0             # Wait for ENTER (no timeout)
D:1.0           # Drive 1.0m forward
T:45            # Turn 45° right
D:-0.5          # Reverse 0.5m
R:2             # Repeat 2 more times (3 total)
```

`R:` must be the **last command** in the file. Each pass resets the speed
ceiling and applies the script's `S` steps again.

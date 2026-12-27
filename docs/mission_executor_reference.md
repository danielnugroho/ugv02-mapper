# Mission files and terminal execution

[Documentation index](README.md) · [Terminal execution](#how-to-run) · [Syntax](#command-reference) · [Examples](#mission-file-location)

The [command reference](#command-reference) applies to both the GUI and
the terminal executor. [Explore](operator_console.md#frontier-exploration)
uses the Pi's Nav2 action directly and requires no mission file.

## Edit and test offline

Use the [mission editor](operator_console.md#plan-and-test-a-mission)
to validate a script and simulate its route. The GUI saves policies in
`# UGV02 radio_loss=...` and `# UGV02 on_failure=...` comments. Only a
[managed mission](operator_console.md#run-a-managed-mission) applies them.
The terminal executor ignores these comments and may skip a failed Nav2
goal. Never run both executors together.

## How to Run

### Prerequisites

Choose one launch. The terminal driver's ROS mode requires exclusive
velocity ownership. Quit keyboard teleop and finish any running navigation.
Save the map before switching from a console launch.

- `ugvsession --no-teleop` provides the ROS-mode SLAM and Nav2 stack for
  all command types. Check localisation and map coordinates before a `G`.
- For relative motion alone, `ros2 launch ugv_bringup ugv_ekf_launch.py`
  in the container provides EKF and safety without SLAM or Nav2.

### Running a mission

Review the script and clear the entire path including turns. In another
sourced shell inside `ugv_brain`, run the selected file.

```bash
ros2 run ugv_bringup mission_executor --ros-args -p mission_file:=/root/ros2_ws/src/ugv_bringup/missions/cal_square_1m_ccw.txt
```

### Stop the terminal executor

With the terminal focused, use **Space**, **Esc**, **Q** or **Ctrl+C** to
abort. Verify standstill and cancellation of any active goal. Keep a local
means of cutting motor power available. A lost SSH session can prevent
remote input. In the separate keyboard teleop program Q is a pivot.

## Mission File Location

Mission files live in the package so they are visible inside the container
(`ugv_bot/src` is volume-mounted). Files currently in the repository:

```
ugv_bot/src/ugv_bringup/missions/
├── cal_square_1m_ccw.txt     # 1 m square, left turns
├── cal_triangle_1.5m.txt     # 1.5 m triangle closure
├── nav2_test.txt             # Five map goals and G:0,0, reaching y = 4 m
└── out_and_back_2m.txt       # 2 m out-and-back
```

The container sees these files under `/root/ros2_ws/src/ugv_bringup/missions/`.
The examples move real hardware. In particular, check all six absolute
targets in `nav2_test.txt` against the current map.

## Command Reference

| Command | Format | Description |
|---------|--------|-------------|
| **D** | `D:<meters>` | Drive forward (+) or backward (-) |
| **T** | `T:<degrees>` | Use a forward arc to turn right (+) or left (−). Split turns over 180°. |
| **P** | `P:<seconds>` | Pause for N seconds (rover stationary) |
| **S** | `S:<m/s>` | Set a ceiling for subsequent straight drives (0.000001 ≤ S ≤ 1.0 m/s). |
| **W** | `W:<seconds>` | Wait for Enter in the terminal or operator continuation in the GUI. Zero waits indefinitely. |
| **G** | `G:<x>, <y>[, <yaw>]` | Navigate to map coordinates via Nav2 (`/navigate_to_pose`). Optional bearing in degrees, clockwise from +X. Omit it to request the current heading. Needs `ugv_slam_launch.py`. |
| **R** | `R:<count>` | Repeat the mission. `R:3` adds three passes, four in total. `R:0` repeats indefinitely. Use once as the **last command**. |

Comments start with `#` and may follow a command on the same line.
Blank lines are ignored. An invalid `S:` value stops the file loading
so the next drive cannot silently use a faster speed.

Each pass starts with the [running drive limits](hardware_profiles.md#what-the-profile-controls).
A terminal `drive_speed` parameter can set an initial ceiling for the pass.
Each `S` replaces the ceiling until the next `S` or the end of the pass.
For `D` the lowest applicable limit wins, including the slow approach.
With a reverse limit of 0.12 m/s, `S:0.20` still allows at most 0.12 m/s
in reverse. With `S:0.05` the approach cannot request a higher speed.
`S` has no effect on `T` or `G`.

### Sign Conventions (Bearing Convention)

```
D:+1.0   → Forward 1 meter
D:-1.0   → Backward 1 meter
T:+90    → Turn 90° RIGHT (clockwise)
T:-90    → Turn 90° LEFT  (counter-clockwise)
```

The script internally converts to ROS convention (positive angular = CCW) when publishing to `/drive/mission`. The [rover controller](drive_controller.md) checks direct mission steps and Nav2 velocity requests before each motor write. Run missions in ROS mode with terminal teleop closed. A protective stop can leave the mission active. Abort it and check the stop reason before resuming.

## Calibration sequence

Use [straight_test and square_test](calibration_reference.md) first. Compare
actual travel with tape marks and the odometry report. Save calibration in
a [custom hardware profile](hardware_profiles.md) and select it for the
next launch. After restarting, verify the running profile before retesting.

Use `out_and_back_2m.txt` for two straight runs with left U-turns,
`cal_square_1m_ccw.txt` for four left quarter turns, or
`cal_triangle_1.5m.txt` for three left turns of 120°. The rover travels
during each turn. Record displacement and heading error against the start
marks, as well as the reported closure. Surface slip, calibration and sensor
drift can all contribute. A closure result alone cannot identify the cause.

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

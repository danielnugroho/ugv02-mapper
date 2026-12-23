# Rover drive and safety controller

The Pi makes the final decision on every motor write. All supplied launches use
the installed [serial bridge](../ugv_bot/src/ugv_bringup/ugv_bringup/serial_bridge.py)
and [drive policy](../ugv_bot/src/ugv_bringup/ugv_bringup/drive_policy.py).
The console can be closed during a standard ROS session. The manual
session always requires fresh input from the connected console.

## Choose one mode

| Mode | How to start | Accepted input |
|---|---|---|
| Manual | `ugvsession gui drive` includes pre-flight | One console over SSH. Starts locked. ROS drive traffic pauses motion. |
| ROS | `ugvsession` for keyboard driving or `ugvsession --no-teleop` for missions and Nav2 | One active ROS velocity source. No manual console socket. |
| Mission | `ugvsession gui missions --live` | One uploaded mission and its accepted Nav2 goal, supervised onboard. |
| Monitor | `ugvsession gui live` | Read-only viewer of an existing launch. |

The installed SSH relay can start `ros2 launch ugv_bringup ugv_slam_launch.py drive_mode:=manual`
when idle. It runs inside `ugv_brain`. It accepts a session identity and
operator requests. No drive code or launch description is transferred from
the laptop. The telemetry readers remain separate. A reconnect can only
attach to an existing manual session. The stock launch defaults to
`drive_mode:=ros`.

Park, confirm standstill and [save your map](operator_console.md#save-and-finish)
before `ugvsession stop` and a mode change. Upgrade the Pi and laptop
together using the [update procedure](operations.md#7-updating-the-rover-software).
Rebuild a packaged console too. Old manual bundles and the new controller
are incompatible.

## What the Pi checks

- **Ownership.** Terminal teleop and calibration use `/cmd_vel`. Direct
  mission steps use `/drive/mission`. Nav2 controller and behaviour
  outputs use `/drive/nav2` and `/drive/behavior`. An active source owns
  the wheels through normal ramp-down. Competing velocity sources inhibit
  movement. Each input expects one publisher except `/drive/behavior`.
  The three configured Nav2 plugins share a single `behavior_server`.
  The controller checks that all three publishers belong to that one
  server. Close any idle keyboard publisher before starting autonomy.
- **Command age.** The deadline is 500 ms. Manual commands echo a Pi
  monotonic timestamp. ROS commands use the DDS publication time to deduct
  transport delay, then expire on the Pi's monotonic clock. Keep terminal
  and rover clocks synchronised. Invalid timestamps and clocks more than
  100 ms ahead are rejected. The terminal's separate 0.6 s keyboard repeat
  timeout is unchanged.
- **Clearance.** The bridge reads independent LiDAR and ultrasonic flags
  plus the front, rear and both sonar distances. Front clearance requires
  both sensors to agree. Rear clearance comes from LiDAR alone. The bridge
  checks the requested direction and the direction still moving during
  braking or reversal. Pivots need both directions. The existing 0.35 m
  LiDAR and 0.30 m sonar thresholds apply. Right-side returns remain visible.
- **Freshness and power.** Missing or invalid required readings, readings
  older than 450 ms, or chassis voltage below 9.75 V inhibit motion. A
  separate local thread reads the Pi firmware through `/dev/vcio` four
  times per second. Pi low voltage, frequency capping and throttling are
  dashboard warnings only. Even together (`0x50005`), they do not pause
  or disarm either drive mode. There is no software cutoff on the USB-C
  input. The active temperature limit (bit 3), a failed Pi health read or
  a result older than two seconds still inhibits motion. Historical flags
  alone have no effect on driving.
- **Motor output.** The bridge checks permission at 20 Hz. Normal release
  uses the calibrated ramps. A protective stop clears the target and ramps
  immediately on the next motor write. The serial bridge retains the
  existing wheel mixing, heading settings and one-sided pivots.

These are software checks. A stalled Pi, broken UART or motor controller
fault can prevent a stop. Physical stopping distance and the stock ESP32's
behaviour on communication loss require separate verification. Keep a
physical motor power cutoff available. No independent emergency stop was
added.

## Recover from a stop

For manual driving use the [operator guide](operator_console.md#recover-from-a-pause).
Focus, tab changes, keys and video availability are operator interface checks.
They do not control a ROS mission.

For ROS, inspect **Sensors → Rover drive controller** or run
`ros2 topic echo /safety/drive_state --once` in the container. Check the
source, reason and wheel motion. Clear the cause, cancel any active goal or
abort the mission, and stop any competing publishers. A protective stop
requires fresh stationary wheel feedback and a fresh zero command after
the fault clears. A continued stream of nonzero commands cannot clear the
stop. A terminal operator can release all direction keys and wait for the
keyboard node to send zero before requesting a new direction. If the source
has died, verify standstill and no active goals before restarting an idle
teleop or the launch.

This controller stops motion. It does not cancel a running ROS action.
Verify the old mission or goal has ended before allowing new movement.

## Managed execution

The dedicated `drive_mode:=mission` launch adds a
[supervisor](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_supervisor.py)
to the serial bridge timer. It uses the same drive gate, velocity ramps,
motor mixer and constants. One installed SSH relay connects to the local
mission socket. The console sends a numeric plan and echoes rover-issued
timestamps. Requests carry the plan revision and state sequence. The Pi
checks the plan, operator input, deadlines, EKF, standstill, drive faults
and Nav2 availability locally.

Relative steps use the same speed selection as the terminal executor.
The [ROS adapter](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_runtime.py)
admits Nav2 controller and recovery commands only while the managed goal
is accepted. Other motion sources inhibit the run. Pause and abort revoke
the motor target before asynchronous cancellation, including a goal still
awaiting acceptance. New movement waits for a terminal result and standstill.
A lost result can leave the run inhibited until the launch is restarted.
See [operator controls and policies](operator_console.md#run-a-managed-mission).

The ROS network is trusted. Publisher names and action status checks are
operational interlocks. They do not authenticate publishers. Keep unrelated goal clients,
secondary controllers and teleop off the mission graph.

## Offline checks

Run these from the repository root. The Python policy suite needs no ROS.
The GUI tests need PyQt6 and use an in-memory serial recorder. FFmpeg with
libx264 enables the video checks.

```bash
(cd ugv_bot/src/ugv_bringup && python3 -B -m unittest discover -s test -p 'test_drive*.py' -v)
(cd laptop/ugv02-console && QT_QPA_PLATFORM=offscreen python3 -B -m unittest -v)
```

For a stationary installation check, start a locked manual session, verify
one `/ugv_serial_bridge` node, one publisher for each combined clearance
flag, live ranges and zero wheel speeds. Follow the
[first drive procedure](operator_console.md#first-manual-drive) before
testing motion.

### Managed mission tests

From `ugv_bot/src/ugv_bringup` run
`python3 -B -m unittest test.test_drive_policy test.test_mission_supervisor`.
The workstation console tests include the live strip with a mock connection.

The two additional Jazzy checks run **only inside a disposable container
with networking disabled and no rover devices**. Place this package under
`/root/ros2_ws/src/ugv_bringup` in that container, build it and source its
install setup. From the package source directory run these commands.

```bash
export UGV_ISOLATED_TEST=1 ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -B test/mission_ros_smoke.py
python3 -B test/mission_nav2_smoke.py
```

The first uses a test action server and the real SSH relay over pipes.
The second runs the configured Nav2 servers on a synthetic map with a
static obstacle, nominal movement and synthetic sensor input. Both record
serial output in memory. They do not measure physical braking, tyre slip
or the rover’s actual turning radius.

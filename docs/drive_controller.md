# Rover drive and safety controller

The Pi makes the final decision on every motor write. All supplied launches use
the installed [serial bridge](../ugv_bot/src/ugv_bringup/ugv_bringup/serial_bridge.py)
and [drive policy](../ugv_bot/src/ugv_bringup/ugv_bringup/drive_policy.py).
The console can be closed during a standard ROS session. The manual
session always requires fresh input from the connected console.

## Choose a starting mode

| Mode | How to start | Accepted input |
|---|---|---|
| Manual | `ugvsession drive` includes pre-flight | One console over SSH. Starts locked. ROS drive traffic pauses motion. |
| ROS | `ugvsession` for keyboard driving or `ugvsession --no-teleop` for missions and Nav2 | One active ROS velocity source. No manual console socket. |
| Mission | `ugvsession drive`, then **Missions** and **Mission control** | One uploaded mission and its accepted Nav2 goal, supervised onboard. |
| Monitor | `ugvsession live` | Read-only viewer of an existing launch. |

The [installed SSH relay](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_relay.py)
starts the SLAM launch inside `ugv_brain` when idle. Both `drive_mode:=manual`
and `drive_mode:=mission` enable the same controller. They choose the initial
input. The console reconnects to the existing mode. One socket accepts one
operator identity and requests for both modes. Telemetry and video travel
separately. The stock launch defaults to `drive_mode:=ros`.

[Switching control](operator_console.md#switch-control-without-losing-the-map)
requires no launch change. Park and [save your map](operator_console.md#save-and-finish)
before stopping a launch to use terminal ROS or upgrade an older build.
Protocol version 2 requires [updating both ends](operations.md#7-updating-the-rover-software).
Rebuild any packaged console too.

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

## Steering on a Nav2 goal

For a `G` step or a terminal Nav2 goal, the path controller publishes
forward speed in m/s and yaw rate in rad/s on `/drive/nav2`. The Pi converts
the yaw rate once, before direction checks, acceleration limiting and
one-sided pivot protection. Its per-side speed offset in m/s is
`yaw_rate * wheel_base / 2 * nav2_steering_gain`. The mixer subtracts the
offset on the left and adds it on the right.

The [UGV02 Original profile](hardware_profiles.md)
sets the wheel separation to 0.175 m. Gain 1.0 represents ideal geometry.
The initial gain of 2.0 for this chassis partially compensates for reduced
turning on the floor. A request of 0.10 rad/s gives a 0.0175 m/s offset
per side before ramping and rounding. This factor applies only to the path
controller. It leaves manual driving, `D`, `T`, terminal `/cmd_vel` and
Nav2 recovery commands unchanged.

For calibration, compare the plan, `/drive/nav2` and the gyro on
`/imu/data` during a supervised, clear, mapped leg. Watch for repeated
steering reversals and check corner tracking before increasing the gain.
Use the steering gain for adjustments and keep the odometry calibration
independent. Duplicate the profile in **Hardware**, save it and choose
**Set for next launch**. Save the map and restart the shared launch.
The selected profile overrides the matching YAML settings at launch.
The startup log prints the active gain and conversion. Invalid or
non-positive factors and offsets greater than the original direct input
prevent the bridge from opening the motor port.

## Recover from a stop

For manual driving use the [operator guide](operator_console.md#recover-from-a-pause).
Focus, tab changes, keys and [video freshness](operator_console.md#camera-and-map)
are console checks. At 1,000 ms of frame age, or on a timing fault, the GUI
blocks manual arming and requests a brake if armed. The reading uses sender
time when available and local decode time otherwise. Recovery requires the
existing standstill and neutral exchange followed by fresh operator input.
The video check is separate from the Pi command lease and does not control
a ROS mission.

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

In standard ROS mode, stopping the motors leaves cancellation to the action client.
Verify the old mission or goal has ended before allowing new movement.

## Managed execution

Both live console entry points enable the
[supervisor](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_supervisor.py)
on the serial bridge timer. It uses the same drive gate, velocity ramps,
motor mixer and constants. One installed SSH relay connects to the local
console socket. The console sends a direction or a numeric plan and echoes rover-issued
timestamps. Requests carry the plan revision and state sequence. The Pi
checks the plan, operator input, deadlines, EKF, standstill, drive faults
and Nav2 availability locally.

A handover immediately revokes drive input, clears the ramp and cancels
navigation. The supervisor waits for a terminal result, any observed active
Nav2 motion actions to finish, the settle interval and a new stationary
wheel reading. It discards old input tickets before admitting the new mode.
A disconnect during an accepted handover leaves the rover stopped. A new
manual owner must arm explicitly. Mission motion requires an explicit
operator decision. The supervisor freezes relative progress and takes a
new odometry origin after manual driving. Restarting resets the pass, step
and speed without resetting SLAM.

Relative steps use the same speed selection as the terminal executor.
The [ROS adapter](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_runtime.py)
admits Nav2 controller and recovery commands only while the managed goal
is accepted. Other motion sources inhibit the run. Pause and abort revoke
the motor target before asynchronous cancellation, including a goal still
awaiting acceptance. New movement waits for a terminal result and standstill.
A lost result can leave the run inhibited until the launch is restarted.
See [operator controls and policies](operator_console.md#run-a-managed-mission).

### Supervised front stops

The optional [recovery policy](operator_console.md#automatic-obstacle-recovery)
applies only to an accepted `G` goal owned by `drive/nav2`. The rover rejects
an opt-in on independent plans or plans without a goal. Motion approvals
must echo the preference, including when rejoining from another console.
The usual policy and upload format remain the default.

The [recovery sequence](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_recovery.py)
runs on the 20 Hz bridge timer. It brakes and revokes controller input
before cancelling. It requires a cancelled navigation result, no outstanding
motion action and fresh stationary wheel data within 4 s. A timeout holds the
mission and never grants permission to drive through an unresolved action.
After at least 2 s stationary it can replan directly if clear.

For a retreat, the ordinary drive gate and a fresh, timestamped `laser` scan
must both permit reverse. The rear zone distance alone can report maximum
range when a sector lacks returns. The extra check requires a valid return
in each 10° slice of the rear ±30° sector and checks the minimum over ±45°.
The initial minimum is 0.65 m. During reverse the minimum is 0.40 m plus
the remaining retreat.

For a persistent front stop, a fresh LiDAR hit within the 35 cm front
threshold still confirms the obstruction. A sonar can trigger its 30 cm
stop earlier. In that case the bridge compares the latest front scan with
each blocked sonar after the stationary wait. It projects scan points into
the sonar's horizontal frame using the measured 15 cm fore-aft separation,
7.5 cm lateral offset and 0.26 rad outward angle. The [URDF joint origins](../ugv_bot/src/ugv_bringup/urdf/ugv02.urdf)
are 17 cm apart along X. The correction applies only to range comparisons.
The TF used by SLAM and the drive stop thresholds are unchanged.

Each blocked side needs three adjacent LiDAR samples in the front sector
within ±15° of its sonar axis and 5 cm of its measured range. These are
matching tolerances. The two sensors scan at different heights and the
test cannot establish that they see the same surface. A missing match
holds the mission and reports the front, left and right readings.

The bridge sends straight reverse through its existing mission input, at
the lower of the profile reverse speed and 0.08 m/s. EKF travel of 0.23 m
triggers a brake. A 0.25 m travel limit, time limit, lack of progress,
unexpected drift, missing feedback, loss of supervision or any other drive
fault halts the attempt. Standstill and clearance must be confirmed again
after at least 1.2 s before resubmitting the goal. Actual stopping distance
and surface grip need checking on the physical chassis.

See [the Nav2 configuration](system_documentation.md#71-brownout-safe-behaviour-tree)
for the dedicated tree and live obstacle layer. The 500 ms motor lease,
1 s supervision deadline and one-sided pivot protection remain unchanged.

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
`python3 -B -m unittest discover -s test -p 'test_[dmh]*.py'`
for the drive, mission and hardware profile tests.
The workstation console tests include the live strip with a mock connection.

The additional Jazzy checks run **only inside a disposable container
with networking disabled and no rover devices**. Place this package under
`/root/ros2_ws/src/ugv_bringup` in that container, build it and source its
install setup. From the package source directory run these commands.

```bash
export UGV_ISOLATED_TEST=1 ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -B test/mission_ros_smoke.py
python3 -B test/mission_nav2_smoke.py --handover
python3 -B test/mission_nav2_smoke.py
python3 -B test/mission_nav2_smoke.py --recovery
python3 -B test/mission_nav2_smoke.py --sonar-recovery
python3 -B test/mission_nav2_smoke.py --sonar-only
python3 -B test/mission_nav2_smoke.py --rear-blocked
```

The first uses a test action server and the real SSH relay over pipes.
The Nav2 checks exercise a takeover and replan on a straight leg and a
separate obstacle detour on a synthetic map with nominal movement.
`--recovery` introduces a post absent from the static grid, checks the
cancelled goal and reverse limits, then requires a new path around it
and completion of the original mission. `--sonar-recovery` presents a post
that trips the right sonar while the laser sees it beyond 35 cm. The same
sonar echo with no matching scan in `--sonar-only` must leave the rover
stationary. `--rear-blocked` introduces another
obstacle behind the rover during the retreat and requires a stationary
pause on the original goal. All record
serial output in memory. They do not measure physical braking, tyre slip
or the rover’s actual turning radius.

A separate stress test started the synthetic obstacle run near x = 0.15 m,
y = −0.001 m and yaw = 0.01 rad. The simulated rover circled and exceeded
the test time limit on both M3 and M3.5. The nominal motor model cannot
predict physical turning behaviour. Check the planned route and the actual
motion after repositioning. Take manual control again if progress is poor.

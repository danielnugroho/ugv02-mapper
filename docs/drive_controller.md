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
| Mission | `ugvsession drive`, then **Mission control** | One uploaded mission or a supervised exploration run. The Pi owns navigation. |
| Monitor | `ugvsession live` | Read-only viewer of an existing launch. |

The [installed SSH relay](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_relay.py)
starts the SLAM launch inside `ugv_brain` when idle. Both `drive_mode:=manual`
and `drive_mode:=mission` enable the same controller. They choose the initial
input. The console reconnects to the existing mode. One socket accepts one
operator identity and requests for both modes. Telemetry and video travel
separately. The stock launch defaults to `drive_mode:=ros`.

The [map choice](operator_console.md#choose-a-map) applies only when starting
a launch. The relay sends it to SLAM through the child environment.
Reconnecting sends no map selection. The bridge reports `slam` and
`can_save_map` on `/safety/drive_state`. Saving requires a mapping mode,
fresh stationary wheel feedback, a disarmed drive, no control handover
and no active motion or navigation request. A separate ROS client
handles snapshots outside the motor timer.

[Switching control](operator_console.md#switch-control-without-losing-the-map)
requires no launch change. Park and [save your map](operator_console.md#save-and-finish)
before stopping a launch to use terminal ROS or upgrade an older build.
Protocol version 2 requires [updating both ends](operations.md#7-updating-the-rover-software).
Rebuild any packaged console too.

## Configuration and protection

Choose the file by what you want to change.

| Where | Settings | How to apply |
|---|---|---|
| [Hardware profile](hardware_profiles.md) | Forward and reverse speeds, arcs, pivot input, acceleration, mission approach and tolerances, odometry and Nav2 tuning | Select the profile and start a fresh launch. Existing profiles still work. |
| [rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml) | Onboard limits, battery, sensors, UART, IMU and terminal key timeout | Save the map, stop the session, [update and rebuild the Pi package](operations.md#7-updating-the-rover-software) and relaunch. |
| [gui_params.yaml](../laptop/ugv02-console/gui_params.yaml) | Laptop video and pose age warnings, video stop, joystick dead zone, side and battery warnings, simulated map margins | Restart the console. Rebuild the zipapp if using a packaged copy. |

The values below are the shipped defaults. In the rover file, look under
`ugv_serial_bridge.ros__parameters.protection`. Times ending in `_s` are
seconds. These settings apply across hardware profiles.

| Parameter | Default | Purpose |
|---|---|---|
| `control_rate_hz`, `standstill_speed` | 20 Hz, 0.01 m/s | Motor and managed mission tick, wheel speed threshold for standstill |
| `command_timeout_s`, `sensor_timeout_s` | 0.50, 0.45 | Drive command expiry and sensor freshness |
| `pi_health_rate_hz`, `pi_health_timeout_s` | 4 Hz, 2 s | Poll rate and expiry for Pi health |
| `radio_timeout_s`, `nav2_goal_timeout_s` | 1, 120 | Supervised mission link and individual Nav2 goal deadlines |
| `chassis_cutoff_v` | 9.75 V | Chassis undervoltage inhibit |
| `battery_empty_v`, `battery_full_v` | 9.0, 12.6 V | Endpoints of the displayed battery estimate |
| `max_pivot_input`, `max_motor_command` | 0.40, 1.0 | Pivot input cap and absolute per-wheel command limit |

**One-sided pivoting remains mandatory.** The existing mixer holds the
inside wheels stationary during a normal pivot to limit current draw.
The pivot input cap can be reduced from 0.40. There is no option to
enable full counter-rotation. In an offline replay of the original ramps,
some transitions produced brief opposing wheel commands at magnitudes
0.005 to 0.010, within the mixer's existing deadband. The replay cannot
establish whether the wheels move at those values.

The Pi reports `protection` and `stop_distances` on `/safety/drive_state`.
Check **Hardware → Protection** with the drive locked after a change.
Shared protection values are read-only during a run. A missing or expired
Pi report shows dashes. The simulator reads the local files.

The same rover file includes `bno085_imu` bus and retry settings,
`sllidar_node` serial settings, `wasd_teleop` key expiry, and
`mission_executor` server wait and stop publication times. Calibration
tools have their own sections. The terminal dashboard uses `ugv_dashboard`
for warnings and the UPS bus and address. The laptop supplies its local
copy of those two I²C settings to the read-only host monitor. Keep the
workstation and Pi checkouts in sync if the UPS wiring changes.

## What the Pi checks

- **Ownership.** Terminal teleop and calibration use `/cmd_vel`. Direct
  mission steps use `/drive/mission`. Nav2 controller and behaviour
  outputs use `/drive/nav2` and `/drive/behavior`. An active source owns
  the wheels through normal ramp-down. Competing velocity sources inhibit
  movement. Each input expects one publisher except `/drive/behavior`.
  The three configured Nav2 plugins share a single `behavior_server`.
  The controller checks that all three publishers belong to that one
  server. A [managed Nav2 goal](#nav2-recovery-handover) can transfer
  control at standstill. Close any idle keyboard publisher before
  starting autonomy.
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
  braking or reversal. Pivots need both directions. Side returns remain
  visible. See [stop distances](#stop-distances) for the limits.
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

## Stop distances

Edit [rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml)
in the workstation checkout. Use decimal metres under each node's
`ros__parameters`. These settings apply to manual driving, missions and
Nav2. A chassis profile cannot override them.

| Sensor | Node | Parameter | Default | Blocks when |
|---|---|---|---|---|
| Either front ultrasonic | `virtual_bumper` | `stop_distance` | `0.15` | At or below 15 cm |
| Front LiDAR | `laser_safety` | `front_stop_distance` | `0.30` | Below 30 cm |
| Rear LiDAR | `laser_safety` | `rear_stop_distance` | `0.15` | Below 15 cm |

Measure from each sensor. The scanner centre is [15 cm behind the line
joining the sonars](hardware_guide.md#2-physical-layout). The stop checks
use raw ranges. A wall 30 cm directly ahead of the scanner is 15 cm ahead
of the sonar line. The angled sonar beams can report slightly longer
ranges. Allow for travel while stopping and verify clearance on the rover.

The LiDAR node defaults to three close points (`min_blocked_points`) for
its blocked flag. The bridge also checks the nearest valid return, so one close point can still stop
motion. Sonar must be positive and each LiDAR limit must exceed the
scan filter (`min_valid_range`, default 0.05 m). Missing, non-finite or
invalid limits prevent startup. The `laser_safety` section also sets the
raw forward angle, sector width and antenna mask. The `virtual_bumper`
section sets BCM pins, sample queue, range, saturation and stuck readings.

**SLAM has its own scan filter.** The [filter node](../ugv_bot/src/ugv_bringup/ugv_bringup/slam_scan_filter.py)
publishes `/scan_slam` for mapping and localisation. Its
`slam_scan_filter.ros__parameters.min_range` setting in
[rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml)
defaults to 0.12 m from the scanner centre in every direction. It masks
closer hits as missing observations (`NaN`) and keeps hits exactly at the
threshold. A scan with no usable returns is dropped. The filter preserves
the frame, timestamp and beam indices. Laser safety, the Nav2 local costmap
and the console continue to receive the original `/scan`.

Save the map, stop the session and [update and rebuild the Pi package](operations.md#7-updating-the-rover-software).
Start a fresh launch. Stop parameters are read-only while running. The
separate front and rear keys replace the single LiDAR `stop_distance`
launch argument in the older launch files.

With the drive locked, check **Hardware → Protection** or run
`ros2 topic echo /safety/drive_state --once` inside the container. The
`stop_distances` field reports the limits actually used by the bridge.
Check the ranges and combined flags on **Sensors** with a stationary
target on either side of each threshold before testing motion.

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

For repeated manual timeouts, compare the [laptop and Pi timing columns](operator_console.md#manual-control-timing).
The console transport measures elapsed Pi monotonic time from ticket issue
to processing a manual request. It includes the maximum since the previous
successful status send as the optional `drive.command_age_ms` field.
The measurement runs after the gate handles each request and has no
effect on acceptance, expiry or recovery. Older peers can omit or ignore it.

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
console socket. The console sends a direction, numeric plan or explicit exploration request and echoes rover-issued
timestamps. Requests carry the plan revision and state sequence. The Pi
checks the plan, operator input, deadlines, EKF, standstill, drive faults
and Nav2 availability locally.

Switching between manual and mission control immediately revokes drive
input, clears the ramp and cancels navigation. The supervisor waits for
a terminal result and for any observed Nav2 motion actions to finish.
It also requires the settle interval and a new stationary wheel reading.
It discards old input tickets before admitting the new mode.
A disconnect during an accepted handover leaves the rover stopped. A new
manual owner must arm explicitly. Mission motion requires an explicit
operator decision. The supervisor freezes relative progress and takes a
new odometry origin after manual driving. Restarting resets the pass, step
and speed without resetting SLAM.

Relative steps use the same [directional speed limits](hardware_profiles.md#what-the-profile-controls)
as the terminal executor. The bridge also caps straight `/drive/mission`
requests against the running profile.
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

### Supervised frontier exploration

[Explore](operator_console.md#supervised-exploration) is a separate run
in the shared supervisor. It is available in **New map** and **Continue mapping**.
The request contains no plan, coordinates, speed or policy. Starting requires
mission control, fresh operator confirmation, stationary wheels, healthy
drive inputs, a map pose and available Nav2 servers. The Pi rejects an
active mission. An accepted run replaces any staged plan. The existing
supervised link deadline applies throughout, including between legs.
Losing the connection or missing a heartbeat deadline cancels motion.
Only the operator can resume a paused run.

1. A [Pi worker](../ugv_bot/src/ugv_bringup/ugv_bringup/frontier_observer.py)
   analyses the latest stamped `/map` off the drive timer. The
   [detector](../ugv_bot/src/ugv_bringup/ugv_bringup/frontiers.py) groups
   boundaries on connected free floor and ranks up to three viewpoints.
   The square clearance check excludes obstacles, uncertain cells, unknown
   space and map edges. Only the worker and bridge use the connectivity grid.
   `/ugv/frontiers` carries display hints. `/safety/drive_state` reports the
   mode and active leg endpoint.
2. The [exploration controller](../ugv_bot/src/ugv_bringup/ugv_bringup/exploration.py)
   waits for a fresh map after starting, resuming or stopping between
   legs. It verifies that wide, mapped floor still connects the rover
   to its original start. While stationary it requests `ComputePathToPose`
   plans for up to three viewpoints. Planning grants no drive authority.
   The Pi checks the plans against the latest map, pose and viewpoints.
3. The Pi checks each plan for forward and reverse travel. It verifies
   that the plan has finite coordinates and matches the start and requested
   viewpoint. Starting at the rover, it checks each segment at intervals
   of half a map cell or less. It keeps consecutive Nav2 points until the
   next segment would lose clearance or exceed `max_leg`. It never skips
   over a gap. A blockage farther along the plan can therefore leave a
   usable first leg. The endpoint must be at least 60 cm from the start
   by default. The Pi uses the larger of `frontier_min_distance` and twice
   the profile's XY goal tolerance. If the endpoint is within
   `frontier_min_distance` of an earlier completed endpoint, the Pi
   looks back along the clear section for the longest leg that ends
   outside that distance and still meets the minimum. If none qualifies,
   it keeps the original endpoint as a fallback. Each sampled segment
   must stay within the turn limit of both the starting direction and
   the previous segment. A right angle is allowed at 90°.
4. The Pi prefers a new forward leg, then a new reverse leg, then a
   familiar forward leg and finally a familiar reverse leg. For a new leg,
   both the viewpoint and endpoint must be at least `frontier_min_distance`
   from every completed endpoint. Within a group the smallest initial
   turn wins, with viewpoint rank breaking ties. The Pi measures the
   bearing to the first path point at least the profile's minimum
   lookahead distance away (25 cm by default).
   A reverse leg follows the path towards the
   viewpoint with the chassis facing against the direction of travel.
   Both directions require clear front and rear sensors and the same
   mapped clearance. A protective stop or failed drive pauses exploration.
5. The Pi sends one leg to the Nav2 `FollowPath` action. The normal
   `FollowPath` controller remains forward-only. The separate
   `ExploreReverse` controller enables reverse tracking and collision
   checks. The bridge drops early commands and rejects motion in the wrong
   direction, pure rotation, excessive reverse speed and behaviour-server
   motion. During a reverse leg it holds steering straight below 0.05 m/s
   so the ramp cannot trigger a forward pivot. The one-sided pivot
   protection remains in effect. Ordinary `G` steps retain `NavigateToPose`
   and the recovery handover below.
6. The Pi rechecks the entire active leg and route back as maps arrive.
   If either loses clearance while driving, the rover brakes and pauses
   for the operator. It only shortens paths while planning at standstill.
   Stale position or map, excessive heading change, stalled motion,
   front or rear sensor stops and controller failures also pause the run.
   Only a [tracking error](#adaptive-path-tracking) on an otherwise
   valid leg can trigger automatic replanning. The exit check measures
   grid connectivity. It cannot establish physical turning room, detect
   every hazard or guarantee a future route home.
7. When Nav2 reports success, the Pi brakes and checks arrival on a fresh
   map before counting the leg or choosing another destination. It
   discards any unused portion of the original plan.

The defaults live in `ugv_serial_bridge.ros__parameters.exploration` in
[rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml).
Rebuild and restart the Pi package after changes. The existing motor,
one-sided pivot, battery, sonar and LiDAR limits still apply.

| Setting | Default | Effect |
|---|---:|---|
| `frontier_min_length`, `frontier_min_distance` | 0.50 m, 0.60 m | Minimum boundary size and viewpoint separation in both modes. Explore also uses the distance as a minimum for leg endpoints. |
| `frontier_clearance`, `travel_clearance` | 0.30 m each | Known free floor on each side of the rover centre for manual hints and exploration respectively |
| `body_margin` | 0.05 m | Extra room beyond body radius and permitted departure from the planned path |
| `max_leg`, `max_turn_deg` | 1.50 m, 90° | Maximum leg length and turn in either direction. The angle must be positive and at most 90°. The same limit applies to measured heading change from the start of the leg. |
| `reverse_speed` | 0.15 m/s | Maximum linear speed on a reverse exploration leg. The profile's reverse speed and Nav2 cruise speed can lower this cap. |
| `path_deviation` | 0.07 m | Base tracking tolerance. Also limits planner endpoint mismatch and movement while planning. |
| `max_path_deviation` | 0.20 m | Upper limit for tracking on open floor. Set equal to `path_deviation` for a fixed limit. Keep below `travel_clearance`. |
| `max_replans` | 3 | Maximum automatic planning attempts after going off course. Accepts integers from 0 to 3. Set to 0 to pause immediately. |
| `map_timeout_s`, `progress_timeout_s` | 8 s, 6 s | Stop on an old grid or failure to approach the endpoint by a grid cell |
| `leg_timeout_s` | 20 s | Deadline for planning and a separate deadline for driving one leg |
| `min_gain_m2`, `no_gain_limit` | 0.10 m², 3 legs | Pause after consecutive legs with little growth in known map area |
| `max_legs` | 20 | End the run even if more frontiers remain |

The Pi uses the larger of `travel_clearance` and the sum of the active
body radius, `path_deviation` and `body_margin`. The original profile
requires 18 + 7 + 5 = 30 cm. At 5 cm resolution this checks six cells
each way from the centre cell, a 13 × 13 square. The same check applies
along the path and the route back. A larger chassis may therefore leave
fewer possible approaches. Completion also occurs when no qualifying
boundaries remain. If boundaries exist but no approach passes, the Pi
pauses unless it has another off-course attempt available.

#### Arrival in the SLAM map

The destination is the last point of the checked leg in `map`, including
when the Pi shortened the path. The
[Jazzy controller](https://api.nav2.org/nav2-jazzy/html/controller__server_8cpp_source.html#l00814)
transforms that pose into the local costmap frame (`odom`) for its goal
check. Explore uses [TF time zero](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/Tf2/Learning-About-Tf2-And-Time-Cpp.rst#L52)
on the final pose so Nav2 follows SLAM corrections to `map → odom`
throughout the leg. Ordinary mission goals keep their existing timestamps.

After Nav2 finishes, wheel feedback must confirm standstill for the
profile's settling interval (0.25 s by default). The Pi waits for a grid
and a `map → base_link` pose from after that interval. It checks the pose
against the same endpoint, with the existing allowance of the profile's
XY goal tolerance plus one map cell (25 cm + 5 cm by default). It also
checks heading, tracking, clearance along the leg and the way out.
Fresh EKF odometry remains mandatory for driving. Only the settled SLAM
position can confirm arrival. A short finish pauses the run without
counting the leg or marking the endpoint as visited.

#### Adaptive path tracking

On forward and reverse legs, Explore measures the shortest distance from
the rover centre to the line segments between Nav2 path points. When the
error exceeds 7 cm, the Pi checks for extra mapped room around **both**
the rover and the nearest point on the path. Each complete ring of cells
that passes the existing clearance and connectivity checks at both locations
adds one cell width to the tolerance, up to `max_path_deviation`.

| Extra clear rings at both locations on a 5 cm grid | Allowed tracking error |
|---|---:|
| None | 7 cm |
| One | 12 cm |
| Two | 17 cm |
| Three or more | 20 cm |

An obstacle, uncertain cell, unknown space or map edge breaks a ring.
The allowance shrinks again as the rover approaches a narrow area. The
30 cm minimum still applies to the rover, planned route and way back.
The higher limit applies only while tracking a leg. Planner checks,
sensor stops and one-sided pivot protection stay in effect.

If the rover exceeds the current tolerance with all other checks passing,
the Pi brakes and cancels the leg. It waits for Nav2 to finish, the wheels
to stop and the settling interval to pass. It then discards the path and
requires a map captured after that stop. **Replan 1/3** means the same
supervised run can move again after all the usual checks. Each attempt
can compare up to three paths. Finding no usable approach or going off
course again consumes that attempt. When the last attempt fails, the Pi
pauses. Completing a leg or confirming **Resume exploration** resets the count.

The Pi counts only completed legs and records only their endpoints. Automatic
replanning preserves the coverage history and the original exit check.
Pause, abort, manual takeover, loss of supervision and protective stops
override replanning, including while Nav2 is cancelling.

During an off-course cancellation the bridge can receive a delayed
`/drive/nav2` command. With drive locked and cancellation still pending,
it discards a fresh command published between acceptance of that leg and
the brake only if the single expected controller, direction and speed
checks pass. This never renews a command or arms the wheels. Another
writer, a competing action, wrong-direction motion or motion published
after braking still triggers the conflict protection. Replanning still
waits for terminal Nav2 status and standstill.

### Nav2 recovery handover

During a running, accepted `G` goal, Nav2 can switch from path following
(`/drive/nav2`) to backup (`/drive/behavior`) and back. The same goal stays
active. The bridge checks both server identities and publisher counts.

1. The current owner must send zero. It retains control while the motor
   output ramps down. The bridge still checks clearance in the direction
   of travel while braking and checks the new direction before moving.
2. The bridge discards early requests from the other server, including a
   zero from a backup that Nav2 could not perform. Fresh requests can keep
   the **zero target** alive during ramp-down. At 0.30 m/s and 0.50 m/s²
   the ramp alone can take 600 ms. The 500 ms command deadline still applies.
3. Once the output reaches zero, the bridge waits for fresh wheel feedback
   confirming standstill. Only a new command published after that stop can
   move the rover. A missing stop confirmation times out even if requests
   keep arriving.

Simultaneous motion requests or a motion command from an unexpected
publisher still trigger **Other velocity source**. An obstacle stop, pause,
cancellation or manual takeover interrupts the handover. Only the two
verified Nav2 servers in the same managed goal can transfer control this
way. Terminal ROS sessions, manual driving and direct mission steps
retain exclusive control.

## Offline checks

Run these from the repository root. The Python policy suite uses PyYAML and runs without ROS.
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
for the drive, map storage, mission and hardware profile tests.
The workstation console tests include the live strip with a mock connection.

The additional Jazzy checks run **only inside a disposable container
with networking disabled and no rover devices**. Place this package under
`/root/ros2_ws/src/ugv_bringup` in that container, build it and source its
install setup. From the package source directory run these commands.

```bash
export UGV_ISOLATED_TEST=1 ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -B test/map_ros_smoke.py
python3 -B test/map_ros_smoke.py --antenna
python3 -B test/mission_ros_smoke.py
python3 -B test/mission_nav2_smoke.py --handover
python3 -B test/mission_nav2_smoke.py --recovery
python3 -B test/mission_nav2_smoke.py --blocked-backup
python3 -B test/mission_nav2_smoke.py
python3 -B test/mission_nav2_smoke.py --explore
python3 -B test/mission_nav2_smoke.py --explore-partial
python3 -B test/mission_nav2_smoke.py --explore-turn
python3 -B test/mission_nav2_smoke.py --explore-replan
python3 -B test/mission_nav2_smoke.py --explore-replan-limit
python3 -B test/mission_nav2_smoke.py --explore-reverse
python3 -B test/mission_nav2_smoke.py --explore-correction
python3 -B test/mission_nav2_smoke.py --explore-reverse --explore-replan
python3 -B test/mission_nav2_smoke.py --explore-reverse --explore-rear
python3 -B test/mission_nav2_smoke.py --explore-reverse --explore-link
python3 -B test/mission_nav2_smoke.py --explore-front
python3 -B test/mission_nav2_smoke.py --explore-rear
python3 -B test/mission_nav2_smoke.py --explore-link
python3 -B test/mission_nav2_smoke.py --explore-exit
python3 -B test/mission_nav2_smoke.py --explore-takeover
```

The map test requires SLAM Toolbox. It simulates a room with the URDF
laser mount, saves a graph, reloads it in both modes and checks the pose,
map and transform after motion. It also checks for fresh exploration
grids at standstill in both mapping modes. The `--antenna` variant injects
7–10.7 cm returns. It checks that the first blind patch is treated as
unobserved and that observing the same floor during travel leaves a clear
route. Use a fresh disposable workspace for
each run. The mission test uses a test action server and the real SSH relay over pipes.
It also injects delayed velocities during Explore cancellation and checks
that competing and post-brake commands still raise a conflict.
The Nav2 checks exercise a manual takeover, automatic recovery and a
separate obstacle detour. `--recovery` adds a temporary obstacle to the local
scan and checks for a stop on both sides of the reverse manoeuvre, followed
by progress to the original goal without operator input. `--blocked-backup`
adds a rear wall and checks that Nav2 can replan without reversing when
the front clears. Drive checks record serial output in memory. They do not
measure physical braking, tyre slip or the rover’s actual turning radius.

The exploration scenarios check two successive legs, front and rear sensor stops,
loss of supervision, a newly blocked exit and manual takeover with explicit
resume. The forward scenarios check that no reverse motion occurs.
`--explore-partial` places an uncertain cell beside the approach. It checks
that the controller receives only the clear part of the Nav2 plan and the
rover stops short. The test reveals the remaining floor after standstill
and checks that Explore finishes using the new map. Add `--explore-front`,
`--explore-rear` or `--explore-link` to test a stop during the shortened leg.
`--explore-turn` starts at an angle on open floor and checks that the rover
can exceed the base tracking tolerance, stay within the open-floor limit
and complete both legs.
`--explore-replan` injects a 25 cm sideways shift on open floor. It
checks for a stop, a fresh map, a new plan and completion without an
operator resume. Add `--explore-reverse` to simulate a slip while reversing.
Combine the forward test with `--explore-front`, `--explore-rear`,
`--explore-link` or `--explore-takeover` to interrupt the new drive.
`--explore-replan-limit` repeats the shift and checks for a pause after
three replans with no completed legs.
`--explore-reverse` places the only frontier behind the rover at a slight
angle. It checks the signed wheel commands, speed cap, standstill and fresh
map. Combine it with `--explore-rear` or `--explore-link` to check a stop
during reverse travel. `--explore-correction` shifts `map → odom` by 12 cm
during reverse travel while wheel odometry stays continuous. It checks
the settled position against the original map endpoint. All exploration
scenarios exclude behaviour-server motion.

A separate stress test started the synthetic obstacle run near x = 0.15 m,
y = −0.001 m and yaw = 0.01 rad. The simulated rover circled and exceeded
the test time limit on both M3 and M3.5. The nominal motor model cannot
predict physical turning behaviour. Check the planned route and the actual
motion after repositioning. Take manual control again if progress is poor.

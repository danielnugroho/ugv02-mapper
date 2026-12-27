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
   The worker checks radial clearance around each cell. Obstacles, uncertain
   cells, unknown floor and map edges all count against clearance. Only the
   worker and bridge use the connectivity grid. `/ugv/frontiers` carries
   display hints. `/safety/drive_state` reports the mode and active endpoint.
2. At rest, the [supervisor](../ugv_bot/src/ugv_bringup/ugv_bringup/exploration.py)
   waits for a fresh grid and SLAM pose. It requires a continuous route
   through clear cells to the original start. It requests up to three
   `ComputePathToPose` plans. Planning grants no drive authority.
3. The Pi checks both ends of each plan and walks the cells crossed by
   each segment. It keeps the clear beginning of the path up to `max_leg`.
   A checked path can start in any direction. Explore first favours paths
   that avoid an almost complete U-turn, then new ground and smaller
   initial turns. If every usable path starts at least 160° behind the
   current heading, the Pi looks for an intermediate waypoint on either
   side. It tries 120° then 150° at the minimum forward leg distance
   (60 cm by default). The waypoint must bring the rover closer to the
   selected endpoint, with both straight segments on clear connected
   floor. This gives the controller a lateral steering target. If neither
   side qualifies, the original checked endpoint remains available.
   The rover stops and surveys again after an intermediate arrival. It can
   shorten a leg to avoid an earlier stop or revisit familiar floor as
   needed. If the plan cuts too close to an inside corner to leave a useful
   first leg, Explore can choose a point directly ahead and level with
   the viewpoint. Both perpendicular segments must be clear and long
   enough. The rover drives only to the corner and surveys again.
4. Explore sends the chosen endpoint to
   [NavigateToPose](https://api.nav2.org/actions/jazzy/navigatetopose.html)
   through the same code as a `G` step. The [shared behaviour tree](../ugv_bot/src/ugv_bringup/config/ugv02_nav_to_pose.xml)
   recomputes the route at 1 Hz, follows it with Regulated Pure Pursuit
   and retries planner or controller failures after clearing the relevant
   costmap. Nav2 can change heading and steer around obstacles. The initial
   approach is a way to select the goal. Its shape no longer limits steering.
5. On each motor tick the bridge checks the current SLAM position, the
   mapped way out and the target. It checks the floor immediately ahead
   during forward travel, including ramp-down. Nav2 handles its own route
   updates. Loss of clearance ahead or at the goal, or a detour beyond
   the leg range plus the planner allowance, brakes the rover for a
   fresh survey. A lost exit, low clearance at the rover, stale data,
   sensor stop, lost supervision or failed action pauses the run.
6. Each completed goal and each straight backup ends at rest. The bridge
   waits for Nav2 and its child actions to finish, wheel standstill, the
   settling interval, a new grid and a new SLAM pose before choosing again.

The defaults live in `ugv_serial_bridge.ros__parameters.exploration` in
[rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml).
Rebuild and restart the Pi package after changes. Motor, one-sided pivot,
battery, sonar and LiDAR protections apply throughout.

| Setting | Default | Effect |
|---|---:|---|
| `frontier_min_length`, `frontier_min_distance` | 0.50 m, 0.60 m | Minimum boundary size and viewpoint separation. A forward goal must be at least the larger of 0.60 m and twice the profile's XY tolerance away. |
| `frontier_clearance`, `travel_clearance` | 0.30 m each | Free floor around the centre for manual hints and supervised travel respectively |
| `body_margin` | 0.05 m | Extra room beyond body radius and position allowance |
| `max_leg` | 1.50 m | Maximum length of the checked path used to select a goal |
| `backup_distance`, `reverse_speed` | 0.30 m, 0.15 m/s | Length of the checked rear strip including braking, limited to 0.50 m. The active reverse and Nav2 cruise speeds can lower the speed cap. |
| `braking_margin` | 0.07 m | Reserve this distance at the end of a backup and add it to the forward lookahead. Must be positive and smaller than `backup_distance`. |
| `max_backups` | 5 | Maximum checked backups between confirmed forward arrivals or explicit resumes. Accepts 1–5. |
| `recovery_progress`, `recovery_turn_deg` | 0.10 m, 5° | Minimum position or heading change on the settled SLAM pose for a repeat |
| `turnaround_deg` | 160° | Initial path angle at which Explore looks for an offset waypoint |
| `path_deviation` | 0.07 m | Planner endpoint and stationary position allowance, base forward lookahead and backup alignment limit |
| `max_replans` | 3 | Ordinary replans after clearance loss, a changed approach or excessive range. Use 0 to pause immediately. Checked backups and Nav2's internal route updates are counted separately. |
| `map_timeout_s`, `leg_timeout_s` | 8 s, 20 s | Maximum map age and wait for a new map, then a separate limit on planning or a straight backup |
| `max_legs` | 20 | Finish after this many confirmed forward arrivals |
| `min_gain_m2`, `no_gain_limit` | 0.10 m², 3 | Pause after three consecutive arrivals with too little new mapped area |

The Pi uses the larger of `travel_clearance` and the sum of body radius,
`path_deviation` and `body_margin`. The original profile requires
18 + 7 + 5 = 30 cm. A larger chassis can require more room. Frontier
selection, route checks and stopping points use whole grid cells with
the radius rounded up. Connectivity cannot guarantee turning room or
an exit if the physical environment changes.

The forward check looks along the actual heading for `path_deviation`
plus `braking_margin` (14 cm by default). The same distance applies when
rechecking the obstruction at rest. The extra length gives the rover
room to stop without widening the 30 cm margin on either side.

For the forward check and the straight backup,
the Pi first checks those same cells. If a cell corner fails, it measures
the minimum distance from the full line traced by the rover centre to
the edges and corners of occupied, uncertain and unknown cells. The
same 30 cm minimum applies along the line and at both ends. The strip
must stay inside the map.

If a corner of the starting cell fails, the Pi checks the actual SLAM
position and a continuous line to a fully clear neighbouring cell centre
within `path_deviation` (7 cm). Only the clear cell seeds the search. The
original position stays fixed as the exit reference, even on Resume.
The same test applies on each new grid and to manual preview.

Nav2 can place its first path point just across a grid boundary even
when the rover's own cell is clear. In that case the Pi checks the exact
line to the snapped point. If either starting cell is clipped, the Pi
joins the actual pose directly to the first reachable path point. This
link must have full clearance. That point and all skipped starting points
must be within 7 cm of the rover. The rest of the route still uses the
ordinary whole-cell checks. A later blocked segment always ends the
usable part of the plan.

During forward travel a clipped corner still needs an exact link within
7 cm to a connected clear centre or the last fully clear position.
During reverse the Pi checks the line back to the approved backup start.
Disconnected floor, unknown space or a loss of actual clearance still
stops the rover.

Forward motion uses Nav2's progress checker (30 cm in 10 s) and the same
`protection.nav2_goal_timeout_s` as `G` (120 s). A normal route update
does not consume a fresh survey. A confirmed arrival or operator resume
resets the fresh survey count.

#### Arrival in the SLAM map

After Nav2 reports success, wheel feedback must confirm standstill through
the profile's settling interval (0.25 s by default). The Pi waits for a
subsequent grid and `map → base_link` pose. It compares that pose to the
actual map endpoint sent to Nav2, including a shortened goal. The limit
is the profile's XY goal tolerance plus one cell (25 cm + 5 cm by default).
Fresh EKF odometry remains mandatory for driving. Only the settled SLAM
position confirms arrival. A short finish pauses without counting the
leg or marking the endpoint as visited.

#### Straight backup during exploration

Explore can request a straight backup in three situations.

- Nav2 requests reverse during recovery. The bridge withholds the tree's
  ordinary 50 cm backup command. It requires [recovery feedback](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bt_navigator/src/navigators/navigate_to_pose.cpp)
  from the accepted navigator, an active backup action and a fresh, straight reverse
  request from the verified behaviour server. It brakes, cancels that goal
  and waits for standstill and a new map before authorising any reverse.
- At rest, Explore has a frontier viewpoint but no usable forward approach
  after comparing plans. If the map has no qualifying edges the run ends.
  If it has edges but no accessible viewpoint the rover pauses.
- The first **Mapped clearance ahead lost** stop uses a normal replan.
  Once a backup has occurred and another is available, **Rechecking
  after backup** allows the first stop of the next pair to trigger a
  fresh forward check even if all three ordinary replans were used.
  After a second consecutive stop, Explore waits for cancellation,
  standstill, settling and a fresh map and pose. If still blocked, the Pi
  checks for a backup. If the floor cleared, a normal replan slot is
  required. Other replan causes break the sequence and use the ordinary
  limit. Setting `max_replans` below two disables this trigger. Sensor
  stops always pause the run.

For each request the Pi projects a straight segment behind the current SLAM
pose. The entire strip must be mapped free with the same radial clearance
and connection to the start. With the defaults the bridge checks 30 cm
behind the rover and sends a 23 cm
[BackUp](https://api.nav2.org/actions/jazzy/backup.html) action. Only
straight negative velocity from the verified behaviour server can drive
it. Both tracks receive equal commands throughout both ramps. Nav2 retains
its local collision check. The bridge rechecks the original strip and the
remaining distance along the measured heading, including the braking
reserve. Drift beyond the allowance, a blocked strip or a protective stop
pauses motion. The bridge brakes on Nav2 success or 23 cm of SLAM
displacement, whichever comes first. The last 7 cm allow for travel as
the chassis stops. Actual travel depends on the floor and chassis.
Verify it at standstill before relying on a new calibration. Manual
control and ordinary `G` recovery use their existing settings.

The rover stops and reassesses. A backup earns no arrival, coverage or
replan credit. Up to five backups are available per confirmed forward
arrival or explicit resume. Each repeat requires a forward drive attempt.
The settled SLAM pose must differ by at least 10 cm **or** 5° from the
start of that attempt and from each earlier backup start. This prevents
repeated shuttling between the same positions. Every backup requires a
fresh strip check. A sixth request or lack of progress pauses the run.
Explore never follows a frontier path in reverse.
During cancellation the bridge discards a fresh command in the expected
direction sent by the verified server before braking. It never queues
a velocity for the next goal. The shared Nav2 navigator allows 250 ms
for a [cancelled action to report its result](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp).
The bridge brakes before making the cancellation request. This wait
does not extend the motor command deadline.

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
python3 -B test/mission_nav2_smoke.py --explore-turnaround
python3 -B test/mission_nav2_smoke.py --explore-start
python3 -B test/mission_nav2_smoke.py --explore-snapped
python3 -B test/mission_nav2_smoke.py --explore-replan
python3 -B test/mission_nav2_smoke.py --explore-corridor
python3 -B test/mission_nav2_smoke.py --explore-bend
python3 -B test/mission_nav2_smoke.py --explore-recovery
python3 -B test/mission_nav2_smoke.py --explore-clearance
python3 -B test/mission_nav2_smoke.py --explore-blocked-strip
python3 -B test/mission_nav2_smoke.py --explore-reverse
python3 -B test/mission_nav2_smoke.py --explore-correction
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

Explore tests cover two goals, front and rear sensor stops, loss of
supervision, a blocked exit and manual takeover with explicit resume.
`--explore-partial` checks a shortened goal. `--explore-turn` starts 152°
away from the first path on open floor and checks that Nav2 turns using
forward wheel commands. `--explore-turnaround` starts 177° away and checks
an offset waypoint followed by forward arrival. `--explore-start` tests
departure and the exit check with 30.6 cm of actual clearance and a
clipped starting cell. `--explore-snapped` starts the rover in a clear
cell with Nav2's first point across the boundary in a clipped cell.
`--explore-corridor` uses a diagonal 90 cm passage.
`--explore-bend` checks two forward goals through a right-angle bend in a
90 cm passage.
`--explore-replan` injects 25 cm of lateral slip and checks that Nav2
updates the path under the same goal. `--explore-correction` shifts
`map → odom` by 12 cm and checks the settled target error.

`--explore-clearance` checks two consecutive stops for low mapped clearance
ahead, one straight backup past a grid corner and a forward arrival.
`--explore-recovery` forces Nav2 recovery and checks for a fresh map
before and after straight reverse. `--explore-blocked-strip` changes the
map while stopped to veto the backup. In `--explore-reverse` an uncertain
cell leaves too little clear path for a forward goal. The test verifies
equal wheel speeds, the speed cap, the shorter commanded distance,
standstill and zero arrival credit. The simulated chassis stops instantly.
Add `--explore-rear` or `--explore-link` to interrupt the backup.

A separate stress test started the synthetic obstacle run near x = 0.15 m,
y = −0.001 m and yaw = 0.01 rad. The simulated rover circled and exceeded
the test time limit on both M3 and M3.5. The nominal motor model cannot
predict physical turning behaviour. Check the planned route and the actual
motion after repositioning. Take manual control again if progress is poor.

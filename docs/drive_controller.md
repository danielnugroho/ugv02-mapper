# Rover drive and safety controller

[Documentation index](README.md) · [Protection](#configuration-and-protection) · [Explore decisions](#frontier-exploration) · [Tests](#offline-checks)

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
| Mission | `ugvsession drive`, then **Mission control** | One uploaded mission or exploration run. The Pi owns navigation. |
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
Protocol version 4 carries the Explore radio policy on start and in every
survey status. [Update both ends](operations.md#7-updating-the-rover-software)
so an older console cannot label an Independent run as Supervised.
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
| `max_pivot_input`, `max_motor_command` | 0.40, 0.25 m/s | Pivot input cap and final speed limit on **each** track |
| `min_track_ratio` | 0.25 | Minimum inner/outer speed ratio for rolling turn targets |
| `track_accel`, `track_decel` | 0.30, 0.65 m/s² | Maximum track acceleration and normal braking |
| `reversal_dwell_s` | 0.10 | Required span of stopped readings after zero before reversing |
| `stall_min_speed` | 0.10 m/s | Minimum absolute written speed to monitor a track |
| `stall_grace_s`, `stall_window_s` | 0.15, 0.35 | Startup allowance after crossing the threshold and subsequent rolling observation window |
| `stall_min_progress` | 0.10 | Minimum signed fraction of expected travel |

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

### Track protection

[TrackDrive](../ugv_bot/src/ugv_bringup/ugv_bringup/track_protection.py)
uses the profile ramps, then limits steering for forward and reverse
arcs. With the defaults, an outer track target of 0.20 m/s requires at
least 0.05 m/s on the inner side. This widens tight turns. Check corner
clearance and path following on a supervised run before relying on Nav2.
Explicit rotation still uses a one-sided pivot with both directions clear.
The outer track requests twice the pivot input, subject to the final
track limit. No command drives the tracks in opposite directions.

The bridge scales both targets together to preserve curvature and limits
the change of each track after mixing. The slower transition governs the
pair. A pivot can take several ticks to enter or leave. Reversal first
brakes both tracks to zero, then waits for fresh standstill feedback.
Normal release uses `track_decel`. A protective stop bypasses both ramps.

For each track the bridge integrates the **written**, rounded speed over
time and compares it with signed travel from valid type-1001 encoder
counters. A below-threshold command or direction change resets that side.
From the first qualifying command, a new stall needs at least the grace
period plus one window (0.50 s by default), plus sampling delay. A stall
during sustained travel uses the rolling window. A track below the
threshold is unmonitored, including some slow inner tracks. The check
cannot detect spinning tracks with no chassis motion or guarantee a stop
before an electrical shutdown. Missing feedback uses the chassis timeout.

**Suspected left/right track stall** commands zero on both sides. Check
physical standstill and clear the cause before resuming. Manual drive
requires rearming. Managed missions and Explore cancel navigation and
pause for operator action even with a skip policy. Standalone ROS latches
the fault until the bridge restarts because a publisher can send zero and
retry automatically. Cancel all goals and stop publishers first. For
interrupted feedback follow the [chassis checks](operations.md#chassis-interruption).

## What the Pi checks

- **Ownership.** Terminal teleop and calibration use `/cmd_vel`. Direct
  mission steps use `/drive/mission`. Nav2 controller and behaviour
  outputs use `/drive/nav2` and `/drive/behavior`. An active source owns
  the wheels through normal ramp-down. Competing velocity sources inhibit
  movement. Each input expects one publisher except `/drive/behavior`.
  The four configured Nav2 plugins share a single `behavior_server`.
  The controller checks that all four publishers belong to that one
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
  uses the [track braking limit](#track-protection). A protective stop
  clears the target and ramps immediately on the next motor write.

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

<a id="supervised-frontier-exploration"></a>

### Frontier exploration

[Explore](operator_console.md#frontier-exploration) chooses one destination
at a time in **New map** or **Continue mapping**. A single operator
confirmation covers successive goals, recovery and return to **map origin
`G 0 0`**. The operator may start away from the origin. Starting requires
mission control, a fresh heartbeat, stationary wheels, healthy drive inputs,
a map pose and Nav2. The only Explore parameter is the radio loss policy.
Starting replaces a staged plan and cannot interrupt an active run.

The console starts each selection at **Supervised**. The Pi stores the
confirmed policy for the run, including manual takeover, resume and return
retries. Supervised pauses on relay loss or heartbeat expiry. **Independent**
allows the same onboard loop to continue through either event, including
between goals and during the return. Neither mode changes the motor command
deadline or sensor checks. Starting and resuming always require a fresh link.

1. At rest, the [Pi worker](../ugv_bot/src/ugv_bringup/ugv_bringup/frontier_observer.py)
   analyses a new stamped occupancy grid. The [detector](../ugv_bot/src/ugv_bringup/ugv_bringup/frontiers.py)
   groups boundaries between connected known floor and unknown space.
   It selects viewpoints on the mapped side and ranks them by boundary size,
   distance over connected floor and heading. The Pi considers all ranked
   viewpoints. It publishes at most three suggestions on `/ugv/frontiers`
   and the active destination on `/safety/drive_state`.
2. The [survey](../ugv_bot/src/ugv_bringup/ugv_bringup/exploration.py) skips
   reached and temporarily failed viewpoints. The [supervisor](../ugv_bot/src/ugv_bringup/ugv_bringup/mission_supervisor.py)
   selects `G x y` goals with no explicit bearing. From clear floor before the
   first [backtrack](#backtracking), these use `NavigateToPose`, the profile's goal
   checker, the individual goal timeout (120 s by default) and the
   [Nav2 behaviour tree](../ugv_bot/src/ugv_bringup/config/ugv02_nav_to_pose.xml).
   Nav2 owns the journey, including turns, replanning and
   [recovery](#nav2-recovery-handover). It can request repeated 0.50 m
   backups at 0.15 m/s. The drive gate retains sensor stops, one-sided
   pivots, velocity ownership and command deadlines. Spin recovery stays off.
3. Nav2 success counts one viewpoint. Aborted, rejected or timed-out
   viewpoint goals are set aside. Before choosing again the supervisor
   brakes, waits for terminal navigation and child actions, confirms
   continuous wheel standstill through the settling interval, then requires
   a newer map and pose. It can reconsider failed viewpoints after a
   successful visit adds mapped area. There is no fixed count of goals.
4. With no qualifying frontier, coverage is **complete**. If a boundary
   remains but no eligible viewpoint remains, coverage is **incomplete**.
   In either case the supervisor sends the same `G 0 0`. The run finishes
   after successful return and standstill. The final status preserves the
   coverage outcome. Returning home earns no viewpoint credit. A new
   candidate appearing in transit does not cancel the return. With no
   initial candidate this can be the first goal. Nav2 may accept it at
   rest inside the profile's goal tolerance (0.25 m on UGV02 Original).
5. In either mode a protective stop, invalid map or pose during
   selection, unexpected cancellation or unavailable navigation pauses the
   run. The operator must resume explicitly. A paused return retries only
   `G 0 0`. A failed return stays paused for retry, manual takeover or abort.

**Two distances from the centre of `base_link`.** With UGV02 Original, the
physical radius is 18 cm. Both Nav2 costmaps and Explore use a **23 cm
minimum**. Explore still selects viewpoints, straight recovery destinations
and remembered clear positions on connected floor with **30 cm** clearance.
Nav2 retains footprint padding, 50 cm cost inflation and collision checks.
The local obstacle layer keeps close scan returns even inside the expanded
footprint. A fresh clear ray can remove them. An overlapping obstacle can
prevent both forward and reverse motion. The separate directional
[sensor stops](#stop-distances) continue to apply.

**Tight departure.** If a mapped obstacle prevents a full-clearance start
but the rover still meets the minimum, Explore can look for a connection
to a clear viewpoint through floor meeting the minimum. It requests a
path at rest and checks every segment before allowing motion. Until the
path rejoins clear floor it cannot move closer to an already close cell.
The Pi skips rejected routes. With no qualifying viewpoint or route,
the normal recovery sequence remains available. A start below the
minimum cannot use this shortcut.

**Low clearance at startup or between goals.** If there is no checked
departure from a tight start, the Pi checks straight paths
forward and back from the **current** map pose in grid steps up to 0.50 m.
The worker's earlier estimates are recorded for comparison. A small change
in pose can invalidate an estimate while leaving a slightly longer exit
open. The survey chooses the shortest usable move, preferring forward for
a tie. It stops the search and pauses if a check takes the search past
a quarter of a control period (12.5 ms at 20 Hz). The destination must
meet the full clearance requirement. At departure, a cell already inside
the selection margin can use up to the tracking allowance. The path must
keep at least the shared minimum and cannot approach that
cell any more closely. The live ranges must also leave room for the move
beyond their respective stop distances. Equality leaves insufficient room.

If no move qualifies and a direction is still untried, Explore stays
disarmed and checks once more. The same wait applies if the current pose
already has full clearance but the worker reported a tight start. The
new grid must have a later source timestamp, and both grid and pose must
be fresh since the wait began. A repeated grid cannot extend the
`map_timeout_s` deadline. A clear survey resumes normal selection.
Another blocked survey can qualify for backtracking. Timeout or loss of
standstill pauses the run.
There is no second wait until normal selection or explicit resume.

The Pi sends a single Nav2 `DriveOnHeading` or `BackUp` action at the
profile's slow drive speed, capped by its speed for that direction.
Nav2 checks the local costmap. The Pi rechecks the remaining straight
path against the map and keeps the drive protections active. A lost path,
stale map, missing pose or projected endpoint more than `path_deviation`
from the chosen destination cancels the action and pauses the run. After a
successful move, a rejected goal or a predicted collision it waits for
standstill and a fresh survey. Each direction gets at most one attempt
before a normal selection or explicit resume. A clearance move earns no
viewpoint credit. A protective stop always requires operator recovery.

### Backtracking

When low clearance persists and there is no eligible straight move, Explore
checks the [recent track](../ugv_bot/src/ugv_bringup/ugv_bringup/backtrack.py).
The Pi keeps up to 96 measured map poses with corresponding EKF odometry in
memory at roughly 3 cm intervals. A qualifying position had to be on clear,
connected floor in the current grid when recorded. Gaps, jumps, inconsistent
motion or loss of the grid break continuity. The map displacement must also
agree with cumulative odometry to within 7 cm during selection and reverse
travel, even if each individual change is small. Reversing along an approach
shortens the saved track. Manual driving cannot add to it. Resume starts
with an empty track.

1. From standstill the Pi searches backward for the **most recent clear
   position with room to change direction**. UGV02 Original needs at least
   40 cm displacement from the tight spot. This allows the selection radius
   and two 5 cm allowances for stopping and departure. It checks the recorded
   segments in order against the latest grid with the same swept clearance
   rules as straight moves. The endpoint and another 5 cm behind it must be
   clear. Live rear range beyond the stop threshold must exceed the remaining
   arc length plus 5 cm. A failed check stops the search. The rover cannot
   invent an approach when first started in a tight spot.
2. The Pi sends the measured poses in reverse order to Nav2
   [FollowPath](https://api.nav2.org/actions/jazzy/followpath.html).
   The separate `Retrace` controller uses a 16 cm lookahead, a 3 cm goal
   tolerance and local collision detection. Speed is limited to the lowest
   of 0.10 m/s, the slow speed and the reverse limit. Only reverse motion
   and zero commands from the accepted controller are allowed. The Pi
   checks the remaining path, rear room, position and heading throughout.
   More than 7 cm off the track, a heading error over 0.55 rad, a pose
   jump, stale inputs, timeout or lost clearance cancels the action and
   pauses Explore. The allowances do not guarantee a physical stopping
   distance or an exact match to the recorded curve.
3. After controller success the Pi brakes and verifies the stopped
   position on a newer grid with a fresh pose. It must be on connected
   clear floor within `path_deviation` of the chosen point. Only then may
   Explore select another route. A recovery never counts as a viewpoint.

For the rest of this Explore run, including after resume, the Pi excludes
the previous goal and the failed part of the approach. With the original
profile it leaves the first 35 cm around the clear position available for
turning, then blocks a 12 cm radius around each remaining sample including
the stuck position. The survey checks straight moves and subsequent
backtracks against these exclusions. A new Explore run clears them.

For **every subsequent viewpoint and the return to origin**, the Pi asks
Nav2 to [compute a path](https://api.nav2.org/actions/jazzy/computepathtopose.html)
at rest, checks every segment and sends only an approved path to the
`Checked` forward controller. Tight departures also use this controller.
It uses a 22 cm lookahead and caps cruise speed at 0.20 m/s or the
profile's lower limit. An intersecting route rules out that goal
even if its endpoint is elsewhere. A planner abort allows one more survey
at rest because the global costmap can lag a newly revealed area. During
travel the Pi also checks the current position and 5 cm ahead against
the exclusion and the minimum. This replaces the behaviour tree's automatic replanning
and backup retries for these legs. A forbidden route home pauses the
run. The operator can reposition and retry from another location.

**Clearance during a G goal.** The detector excludes map
edges, obstacles, uncertain cells and unknown floor when finding connected
viewpoints. A clipped start needs a clear link to an adjacent clear cell
centre. During Explore the Pi checks the measured position against the
latest analysed map at the control rate and again at standstill, including
on return. For ordinary `NavigateToPose` legs it also checks received
`/plan` segments. A failing check brakes and pauses the run. These plans
arrive asynchronously and can only veto motion. Map updates, the 5 cm
grid, pose error and braking travel can still put the rover below the
minimum or leave it without an exit. A manual preview still uses 30 cm.

The defaults live in `ugv_serial_bridge.ros__parameters.exploration` in
[rover_params.yaml](../ugv_bot/src/ugv_bringup/config/rover_params.yaml).

| Setting | Default | Use |
|---|---:|---|
| `frontier_min_length` | 0.50 m | Minimum boundary size |
| `frontier_min_distance` | 0.60 m | Minimum distance from the rover and separation from other, reached or failed viewpoints |
| `minimum_clearance` | 0.23 m | Shared minimum for Nav2 and Explore, raised if needed to cover the physical radius plus `body_margin` |
| `frontier_clearance`, `travel_clearance` | 0.30 m each | Manual suggestions and preferred automatic floor respectively. The latter must cover the effective minimum plus `path_deviation`. |
| `body_margin`, `path_deviation` | 0.05 m, 0.07 m | Additional room beyond the physical radius, and tracking allowance for clear stops. The latter also bounds the link from a clipped start. |
| `map_timeout_s` | 8 s | Maximum grid age and wait per fresh survey, including the one stationary recheck |
| `backtrack_max_m` | 1.20 m | Maximum recorded distance along the reverse path |
| `backtrack_max_age_s` | 90 s | Maximum age of any sample selected for backtracking |
| `min_gain_m2` | 0.10 m² | Minimum increase in known area across a successful visit before retrying failed viewpoints |

### Clearance diagnostics

The [Pi recorder](../ugv_bot/src/ugv_bringup/ugv_bringup/clearance_log.py)
writes one JSON line per clearance decision or transition in the
`ugv_brain` container. It creates the file on the first event. Copy the
current file from the workstation repository root after a run. The files
contain local map and pose data. Keep them private and outside version control.

```bash
mkdir -p log
ssh ugv02.local 'docker exec ugv_brain cat /root/.ros/log/ugv02-clearance/events.jsonl' > "log/clearance-$(date +%Y%m%d-%H%M%S).jsonl"
```

- Match `time_ns` to Pi telemetry. Compare `worker_pose` and `worker_moves`
  with the live `pose`, the grid stamp and age, input values and ages, stop
  distances and remaining directional room. Distances are in metres.
- Read `checks` in order. Each pair gives the signed distance (positive
  forward) and the result. `range`, `already_tried`, `destination`,
  `swept_path` and `budget` explain why a candidate could not be used.
  `waiting` marks a stationary recheck. Look for `selected`, `reassessed`,
  `exhausted`, `timeout` or an interruption, then any `cancel` and `stop`.
  A lost path records the projected endpoint and deviation when available.
- `backtrack` records the requested poses, length and previous goal.
  `backtrack_declined` records the failed check when a trail was available.
  Look for `backtrack_cancel` or `stop` followed by `backtrack_verified`
  or `backtrack_unconfirmed`. Compare `route_excluded`, `route_checked` and
  `route_cancel` with the selected goals. A checked path can still fail.
- Compare `minimum_clearance_m` with `clearance_m` and `tight_start`.
  `route_blocked` rejects a proposed path before dispatch. `plan_blocked`
  flags an ordinary Nav2 plan. `below_minimum` records a measured position
  below the minimum and whether it was checked at standstill.
- When a valid grid and pose are available, `grid` includes up to 81 × 81
  nearby cells in ROS row order with unknown cells marked −1. `geometry`
  gives width, height, resolution, origin x, y and yaw. `offset` gives
  the first column and row of the crop within that grid.

The writer runs off the control thread. Four events can queue. A full
queue or failed write increments the drop counter and produces a bridge
warning. Files rotate at 2 MiB with two backups (`.1` and `.2`).
Copy needed files before recreating the container.

### Nav2 recovery handover

During a running, accepted `G` goal, Nav2 can switch from path following
(`/drive/nav2`) to backup (`/drive/behavior`) and back. The same goal stays
active. The bridge checks both server identities and publisher counts.

1. The current owner must send zero. It retains control while the motor
   output ramps down. The bridge still checks clearance in the direction
   of travel while braking and checks the new direction before moving.
2. The bridge discards early requests from the other server, including a
   zero from a backup that Nav2 could not perform. Fresh requests can keep
   the **zero target** alive during ramp-down. At 0.25 m/s and 0.65 m/s²
   normal braking takes about eight 20 Hz ticks. Leave time for feedback
   when tuning. The 500 ms command deadline still applies.
3. Once the output reaches zero, the bridge waits for fresh wheel feedback
   confirming standstill. Only a new command published after that stop can
   move the rover. If a wheel reports motion again before the next
   command, the bridge holds zero and waits for a fresh stop with the
   same deadline. A missing stop confirmation times out even if requests
   keep arriving. A protective pause still requires explicit resume.

Simultaneous motion requests or a motion command from an unexpected
publisher still trigger **Other velocity source**. An obstacle stop, pause,
cancellation or manual takeover interrupts the handover. Only the two
verified Nav2 servers in the same managed goal can transfer control this
way. Terminal ROS sessions, manual driving and direct mission steps
retain exclusive control.

### Distinguish a handover from a pause

The bridge treats a fresh, valid chassis sample as stopped when both
absolute wheel speeds are below `standstill_speed` (0.01 m/s by default)
and requires zero ramp output. The survey transition also waits for
navigation to finish and the profile's settle interval (0.25 s on the
original). A new input is needed after a stop. A **Paused** strip preserves
the original cause first, followed by current conditions that prevent
resumption. **Waiting for standstill** can therefore be a second message.
Check the connection log and controller state before intervening.

A chassis reset can corrupt odometry even when a subsequent sample reports
zero. [Task C](roadmap.md#task-c--chassis-odometry) is open. Follow the
[chassis checks](operations.md#chassis-interruption) after any interruption.

## Offline checks

Run these from the repository root. The Python policy suite uses PyYAML and runs without ROS.
The GUI tests need PyQt6 and use an in-memory serial recorder. FFmpeg with
libx264 enables the video checks.

```bash
(cd ugv_bot/src/ugv_bringup && python3 -B -m unittest discover -s test -p 'test_[dmh]*.py' -v)
python3 -B -m unittest laptop/test_ugvsession.py
(cd laptop/ugv02-console && QT_QPA_PLATFORM=offscreen python3 -B -m unittest -v)
```

### Replay recorded track motion

From `ugv_bot/src/ugv_bringup`, pass one or more local observer captures.
Use `--profile path/to/export.yaml` for a known profile. The default is
UGV02 Original. Keep the captures outside Git.

```bash
PYTHONPATH=. python3 -B test/replay_tracks.py ../../../log/*/*/*.jsonl.gz
```

The [replay](../ugv_bot/src/ugv_bringup/test/replay_tracks.py) estimates
one motor tick per wheel packet from `nav2` and `behavior` requests.
It checks the speed, acceleration, direction and rolling targets and
reports low-progress episodes without stopping the replay. A separate
pass through the same monitors freezes each side's encoder at threshold.
The recordings lack the UART writes and manual commands. This cannot
reproduce actual command arbitration, electrical load, the response to
different commands or the cause of a chassis outage.

### Stationary checks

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

For ROS 2 Jazzy use the workstation's **rootless Podman** from the
repository root. Run the preparation step once to build the local
`localhost/ugv02-jazzy-tests:1` image with the Jazzy desktop, Nav2, SLAM
Toolbox and pyserial. Only this step downloads dependencies. It uses an
empty build context and leaves the workstation's `ugv-dev` box alone.

```bash
python3 -B ugv_bot/jazzy_checks.py --prepare
python3 -B ugv_bot/jazzy_checks.py
```

The [runner and numbered case list](../ugv_bot/jazzy_checks.py) copy
the current package, including uncommitted changes, to a temporary
workspace and build it once with colcon. Every test runs in its own
disposable container with a fresh copy of that build. The build and tests
use `--network=none`, private IPC, no rover devices and ROS domain 89
with local discovery. Keep the tests out of the rover and the normal
networked development box. Logs and a summary go in a new ignored
`ugv_bot/log/jazzy-*` directory.

By default the cases run sequentially. To repeat the six encoder checks
run `python3 -B ugv_bot/jazzy_checks.py 28 29 30 31 32 33`. Cases 28–29
freeze the right encoder, 30–31 the left and 32–33 both. Each pair runs
supervised Explore first and disconnected Independent Explore second.
On an idle workstation `--jobs 3` runs up to three cases concurrently. Repeat timing
failures individually and inspect the first error. Under contention Nav2
can time out waiting for a goal acknowledgement.

If Podman reports a read-only runtime directory or `newuidmap` fails,
check `podman info` and `podman unshare cat /proc/self/uid_map` from a
regular workstation login as the same user. A restricted runner may
lack a writable user runtime directory or be unable to initialise the
rootless namespace. Use the workstation context for Podman. The tests
do not need a privileged container, a system service or access to the Pi.

The map test requires SLAM Toolbox. It simulates a room with the URDF
laser mount, saves a graph, reloads it in both modes and checks the pose,
map and transform after motion. It also checks for fresh exploration
grids at standstill in both mapping modes. The `--antenna` variant injects
7–10.7 cm returns. It checks that the first blind patch is treated as
unobserved and that observing the same floor during travel leaves a clear
route. The mission test uses a test action server and the real SSH relay over pipes.
It rejects two frontier attempts in sequence, checks incomplete coverage
and forces a failed return followed by an explicit retry. It also disconnects
the relay during an Independent run, checks the result on reconnect and
verifies that an ordinary plan too close to unknown floor triggers
braking and cancellation.
The Nav2 checks wait for the navigator to reach its active lifecycle
state before starting a goal. They exercise manual takeover, automatic
recovery and a separate obstacle detour. `--recovery` adds a temporary obstacle to the local
scan and checks for a stop on both sides of the reverse manoeuvre, followed
by progress to the original goal without operator input. `--blocked-backup`
adds a rear wall and checks that Nav2 can replan without reversing when
the front clears. Drive checks record serial output in memory. They do not
measure physical braking, tyre slip or the rover’s actual turning radius.

The Explore simulations start away from map origin. They check full
viewpoint coordinates, a new frontier appearing while driving, Nav2
recovery within the same goal, manual takeover, front and rear sensor
stops, loss of supervision, a 152° start, a turn on the return trip, lateral slip and a diagonal
90 cm corridor. Both the two-viewpoint run and a run with an inaccessible
frontier end with `G 0 0` and a check of the coverage outcome.
The Independent variants close the control socket during a drive attempt and
reconnect only after completion or a protective stop.

The clearance variants exercise straight forward and reverse actions,
an alternative direction and a rear protective stop. Repeat the five
diagnostic cases with `python3 -B ugv_bot/jazzy_checks.py 34 35 36 37 38`.
They cover a 2 cm pose change, a usable exit on the next grid while
disconnected in Independent mode, a persistent wall, loss of the path
during motion and a repeated source timestamp. The nominal motor
model cannot predict turning or stopping distance on a real floor. Compare
with [the field results](development_history.md#2026-12-28--clearance-recovery-and-standstill).

Run `python3 -B ugv_bot/jazzy_checks.py 39 40 41 42 43 44 45` for the curved
approach. Case 39 verifies reverse steering, rejection of a different goal
across the failed path, a side frontier and return home. The remaining
cases cover a rear stop while disconnected in Independent mode, a wall
across the path, a newly obstructed destination, lost supervision, an
excluded path home and cumulative map drift during reverse travel.
The tests use the real planner and controller with
simulated motion, map and range inputs.

Run `python3 -B ugv_bot/jazzy_checks.py 46 47 48 49 50` to check a
26.25 cm departure, a new obstruction during departure, front and rear
returns within the enlarged footprint, and a 22 cm start with a visible
frontier. The tests also verify both launch-time costmap radii.

The encoder checks send fresh simulated type-1001 packets through the
bridge's serial reader. Each stalled track reports zero speed and a fixed
counter. A free track follows its command. Independent Explore disconnects
on a nonzero drive command, before detection, even if neither track moves.
Each run must identify a stalled track, command zero on both sides,
cancel navigation and pause without a backup or a second goal. With both
tracks stalled the bridge reports the first side that qualifies. It checks
the left side first if both qualify on the same packet. These tests cannot
measure chassis current or show whether a real power dip would precede
detection.

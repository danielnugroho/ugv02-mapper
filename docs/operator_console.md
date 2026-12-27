# UGV02 operator console

**Operator guide · 27 December 2026**

[Setup](laptop_setup.md#python-console-on-the-host) · [Printable driving reference](UGV02-driving-reference.pdf) · [Console source and tests](../laptop/ugv02-console/README.md)

Use **Monitor** to drive with the camera, map, proximity sensors and both battery readings in view. The quickest way to decide what to do after a stop is to read the shield beside **Disconnect**.

| Shield | What to do |
|---|---|
| **Drive armed** | Hold one direction key or drag the stick. Release to slow down. |
| **Armed · paused** | Release the control. Wait for **Drive armed**, then press or drag again. You do not need to click **Arm drive**. |
| **Drive locked** | Check the message under the stick and the space around the rover. Return to **Monitor**, click **Arm drive** and wait for **Drive armed**. |

In manual mode, **Space** or **Esc** stops and disarms. During a mission, either key requests a pause. The red **Stop motion** button requests a stop and keeps the drive armed. These are software controls. Keep the rover in sight and a physical means of cutting motor power within reach.

## Start a session

Use the laptop terminal. If `ugvsession` is unavailable, use `./laptop/ugvsession`
from the repository root. For live use, switch on the Pi, then the chassis.
Allow about a minute for the rover to join Wi-Fi.

| Workstation command | What it does |
|---|---|
| `ugvsession sim` | Practise offline and test plans in **Missions**. No rover required. |
| `ugvsession drive` | Run pre-flight and open one console for driving, mapping and missions. |
| `ugvsession live` | Watch an existing session with read-only video and telemetry. |
| `ugvsession status` | Read rover health and launch state without starting the container. |
| `ugvsession stop` | Stop the shared ROS launch for everyone. Save the map first. The Pi stays on. |

For daily use, run `ugvsession drive` and [save the map before stopping](#save-and-finish).
Pre-flight runs automatically and starts the container if needed. To
[practise a plan](#plan-and-test-a-mission), use **Missions** in `ugvsession sim`.
For [onboard execution](#run-a-managed-mission), use **Missions** and
**Mission control** in `ugvsession drive`.

The [workstation setup](laptop_setup.md#python-console-on-the-host) covers
Python, PyQt6, PyYAML, OpenSSH and the video receiver. See [compatibility commands](laptop_setup.md#compatibility-and-terminal-tools)
for older shortcuts and [single-file app instructions](../laptop/ugv02-console/README.md#build-the-single-file-app)
for a portable console.

The controller runs inside the installed rover package. Update both ends together. [Drive modes and safety checks](drive_controller.md) covers the onboard logic and ROS recovery.

### Choose a map

With the shared launch stopped, run `ugvsession drive`. **Start a map session**
offers three choices. The same choices appear with `ugvsession gui missions --live`.

| Mode | When to use it | What gets saved |
|---|---|---|
| **New map** | First survey. The starting position becomes (0, 0) and the front points along +X. | Use **Session → Save map** to keep the survey. |
| **Continue mapping** | Return to a survey to add rooms or improve coverage. | Save the extended map under a new name. The original stays available. |
| **Localisation only** | Drive or run Nav2 missions against a finished map. | SLAM tracks the rover against the saved graph. Saving is disabled. |

In either mapping mode, **Monitor** shows [frontiers and suggested viewpoints](#frontier-preview)
while you drive. For the Pi to choose and follow short paths, start
[supervised exploration](#supervised-exploration) from **Mission control**.

For either saved-map mode, select a name from the list, then set the starting pose.

1. Find the rover's **actual** location on the preview. Scroll to zoom,
   right-drag to pan and use **Fit** to restore the full map.
2. Press on clear floor at the centre of the rover, drag towards its front
   and release. The green arrow shows the heading. The readout uses metres
   and a clockwise bearing from +X, the same convention as mission goals.
   Right is 0°, down is 90°, left is 180° and up is 270°. Drag again to correct it.
   The centre must be in a known free cell. Check clearance for the whole chassis.
3. If the rover is at the original survey start, facing the original direction,
   **Use origin · 0°** sets both values. The blue cross marks that origin.
4. Choose **Start session**. Keep the rover parked until **Monitor** shows
   the expected map, position and heading. Check that live LiDAR points
   line up with the walls before arming or sending a goal. SLAM refines your
   estimate using scans. A wrong room or heading can still produce a poor match,
   especially in similar corridors. If it looks wrong, leave the drive locked,
   [end the shared launch](#save-and-finish) and restart with a corrected pose.

![Localisation only with the Workshop map, Rename and Delete controls and a green starting arrow](console-previews/map-start.png)

*Simulated workshop example. The rover centre is at (1.22, 1.40) m,
facing 315° clockwise from +X. The blue cross is the survey origin.*

**Session** shows the active mode and source map. Reopening the console joins
the current launch without asking for a new pose. Changing control, reconnecting
feeds and closing the window all preserve that launch. To switch maps or modes,
save any work, close the console, run `ugvsession stop` and reopen `ugvsession drive`.
The viewer (`ugvsession live`) remains read-only.

### Rename or delete a saved map

1. If a launch is running, [save any work and stop it](#save-and-finish).
   Closing the GUI alone leaves the launch running.
2. Open `ugvsession drive` and choose **Continue mapping** or
   **Localisation only**. Select the map and check its preview.
   You can manage maps without setting a pose or starting a session.
3. Choose **Rename…** and enter a new, unused [map name](#save-and-finish).
   The renamed map stays selected. Set a fresh pose if you want to start it.
   To remove a map, choose **Delete…**, check the name in the confirmation
   and choose **Delete**. **Deletion permanently removes the saved grid
   and SLAM graph from the Pi.** The picker clears the selection afterwards.
4. Choose **Cancel** to leave without starting the rover. Completed changes
   take effect immediately and remain in place.

If the connection drops during a change, choose **Refresh** and check the
list before trying again. The Pi rejects changes if a launch has started
or another snapshot has taken the selected name. If the buttons stay
disabled, check the preview message and [update the Pi package](operations.md#7-updating-the-rover-software).
Only complete GUI snapshots are eligible. Legacy terminal exports stay separate.

### First manual drive

1. Check the chassis and Pi supplies. For a first test after changes, secure the chassis with the tracks off the ground. Check the area in front of and behind the rover.
2. In a workstation terminal, run `ugvsession status` to check SSH access and the current launch. Unlock the SSH agent locally if necessary.
3. If a standard ROS launch is active, use `ugvsession live` to observe it. To switch to manual mode, park, save any map you need, coordinate with other operators and run `ugvsession stop` first. Stopping the launch clears unsaved SLAM state.
4. Run `ugvsession drive`. Pre-flight starts the container if needed. For a first survey, choose **New map → Start session**. Wait for live video, fresh safety readings and standstill. Focus **Monitor**, click **Arm drive** and wait for **Drive armed**. Arming alone requests zero motion.
5. Try a short **W** press. Check that the wheels ramp down on release. Test **Space** before driving on the ground.

Only one console can drive. Use `ugvsession live` for additional viewers. The [onboard controller](drive_controller.md) in manual mode rejects other ROS velocity commands, including Nav2 and missions. Quit other teleop publishers even if idle. Use [Mission control](#switch-control-without-losing-the-map) in the same window for GUI execution, or `ugvsession --no-teleop` for terminal missions.

## Choose a chassis

In **Hardware**, check the connected host and **Running** profile before driving.
**Duplicate** the protected **UGV02 Original** to tune a different chassis.
**Save profile** stores a copy. **Set for next launch** queues the saved settings
on that rover. Save the map, close the console, run `ugvsession stop` and then
`ugvsession drive`. Confirm the profile and locked state before arming.
See [Hardware profiles](hardware_profiles.md) for transfers and rollback.
`ugvsession sim` uses a local library. `ugvsession live` is read-only.

## Drive and stop

These are the **UGV02 Original** requests. The Pi mixes the steering input
as a speed offset on each side. Measured yaw rate is shown in rad/s.

| Keys | Stick | Motion | Requested linear speed | Steering input |
|---|---|---|---|---|
| W / S | Up / down | Forward / reverse | +0.30 / −0.30 m/s | 0 |
| A / D | Upper left / upper right | Forward arc left / right | +0.15 m/s | +0.10 / −0.10 m/s |
| Q / E | Left / right | One-sided pivot left / right | 0 | +0.25 / −0.25 m/s |

The bridge uses the active hardware profile. The original 20 Hz motor loop ramps at 0.50 m/s² and 0.30 m/s². It preserves the one-sided pivot to limit current draw. The numbers above are requests. Read **Measured linear** and **Measured turn** below the stick for odometry.

- **Release** immediately requests a zero target. The original ramp slows the wheels. Allow room for the rover to come to rest.
- **Stop motion** clears the current input and bypasses the normal ramp when the bridge receives the stop. Release the old control and give a fresh input once the pause clears.
- **Space or Esc** stops and locks, even with the map or camera expanded. Click the expand icon again to return to the normal view while staying armed.
- **Disconnect** ends this console's live connection and returns to the demo. Closing the window also releases control. Both leave the rover launch running.

### What disarms the drive

Switching to mission control ends manual driving. While staying in manual mode, four events require rearming.

1. Switching to another window, including chat, or minimising the console.
2. Opening **Missions**, **Sensors**, **Session** or **Hardware**, including through a detail view.
3. An obstacle blocking the requested direction or a direction still in motion during ramp-down.
4. Pressing **Space** or **Esc**.

There is no idle disarm timer. Expanding the map or camera releases the current input and keeps the drive armed. A new console window or restarted bridge always starts locked.

### Clearance checks

Forward and arcs require front clearance. Reverse requires rear clearance. Pivots require both. By default, LiDAR blocks below 30 cm in front and below 15 cm at the rear. Either front ultrasonic reading at or below 15 cm blocks forward motion. The bridge also checks the corresponding safety flags. Missing or expired safety data pauses movement until fresh readings return.

**Hardware → Protection** shows the Pi's [stop distances](drive_controller.md#stop-distances),
timeouts, motor limits and battery settings. A dash means the report is
missing or stale. The simulator uses the local rover file. Laptop video
limits come from [gui_params.yaml](../laptop/ugv02-console/gui_params.yaml)
in both modes. See [where to change each setting](drive_controller.md#configuration-and-protection).

On this rover, the Wi-Fi antenna commonly appears around **0.07 m on the right**. The side reading remains visible. It does not by itself block a drive direction. Check the actual surroundings before treating a close return as the antenna.

SLAM ignores hits **below 12 cm** from the scanner centre at all angles.
The live scan and obstacle stops still use the original readings. The
filter cannot remove old marks from saved scans. For the first test after
updating the Pi, save any work you want to keep and start **New map**.

## Recover from a pause

Read the message under the stick first. **Session → Connection log** records the reason under **Control**. Opening **Session** itself disarms the drive. To resume without rearming after a brief interruption, stay on **Monitor**.

| Message or symptom | Meaning and action |
|---|---|
| **Command timed out** | The rover received no valid renewal by its 500 ms deadline. Release the control, wait for **Drive armed** and give a fresh input. For repeated pauses, park and [check the timing log](#manual-control-timing). For bursts about every 23 seconds, also [check the Pi's Wi-Fi scans](operations.md#pi-wi-fi-and-command-timeouts). |
| **GUI delayed** | The laptop missed a whole command deadline between control checks. Release the input. Check for long dashboard redraws or other laptop load before resuming. |
| **Stale command** in an older log | Earlier builds could overwrite the cause of a stop with this message. The current bridge ignores expired movement requests and preserves the reason for the stop. |
| **Drive link delayed**, **Waiting for drive link** or **Drive link lost** | The GUI is waiting for control updates. It retries a dropped connection to the same bridge. If this persists, park and check SSH and `ugvsession status`. |
| **Waiting for camera** | Manual drive needs a working stream. The viewer retries a failed connection, or use **Retry camera**. |
| **Stale video** | The current frame is at least 1,000 ms old. Release the control. The console hides the picture and pauses manual drive. Wait for fresh video and **Drive armed**, then give a new input. |
| **Check clocks** | The sender timestamp is over 50 ms in the future. Manual motion pauses. Check `chronyc tracking` on the Pi and laptop. |
| **Waiting for standstill** or a named sensor | Let the wheels stop. If the message persists, inspect **Sensors** and check that the named feed is updating. |
| **Front blocked** or **Rear blocked** | The drive is locked. Check the obstruction and clearance readings. Rear blockage prevents reverse and both pivots. Rearm only when you have a clear direction. |
| **Other velocity source** | In manual mode, quit terminal teleop and cancel any mission or Nav2 goal. Even an idle velocity publisher can cause a conflict. For a managed mission, see [Nav2 recovery](#nav2-recovery). |
| **Low voltage** or **Throttled** in Rover health | Pi supply and clock warnings are advisory. They do not pause motion or require rearming. Check the Pi supply if they recur. |
| **Chassis battery low**, **Pi thermal limit** or **Waiting for Pi health** | Motion is paused. Park and check the chassis battery, Pi temperature or health feed as indicated. |
| **No shared console socket** or missing `ugv_bringup.mission_relay` | Check `ugvsession status`. Save the map before stopping a different launch. [Update the Pi and rebuild](operations.md#7-updating-the-rover-software), then run `ugvsession drive`. |
| **Could not confirm the map request** | Check SSH and the installed Pi package, then use **Refresh** at startup. If a save lost its acknowledgement, keep the session open and save again under a new name. |
| **A session already started** | A launch began while you were choosing a map. Reopen the console and check **Session** for the active map. |

The GUI normally renews control every 50 ms, including while idle. The **500 ms** clock starts when the rover issued the timestamp echoed by the last accepted command. It includes communication and processing in both directions. A delayed packet cannot extend its own deadline. The next motor tick at or after expiry commands zero. The **450 ms** check on local sensor readings is independent. A lost link can take time to detect, and physical stopping distance depends on the rover.

After a pause, the same focused console can recover once the fault clears and the bridge confirms standstill and neutral input. It never replays the previous direction. Switching windows during the outage still disarms. The terminal program `wasd_teleop` has its own 0.6 s keyboard timeout and different stop keys.

### Manual control timing

If driving pauses repeatedly, park and disarm before opening **Session**.
Find the file named in **Connection log** under `~/.local/state/ugv02/slam/`
or `$XDG_STATE_HOME/ugv02/slam/`. Compare the pause time with `elapsed_s`
in that [session CSV](#slam-performance). Check the neighbouring rows too,
as a late status can arrive in the next sample.

| Column | What to look for |
|---|---|
| `paint_mean_ms`, `paint_max_ms` | Average and slowest console repaint. Long paints consume time on the same thread that processes controls. |
| `control_gap_max_ms` | Longest interval between GUI control checks while armed. Normally close to 50 ms. |
| `write_gap_max_ms` | Longest gap between manual messages queued successfully to SSH while armed. This measures the laptop side only. |
| `pi_command_age_max_ms` | Oldest returned command timestamp seen by the Pi, in milliseconds. This includes the outbound status, time on the laptop and the reply trip. It can include a request the rover rejected. |

If paint time and both gaps rise together, check laptop load. If the
laptop gaps stay near 50 ms while Pi ages rise, check the connection,
SSH buffering and Pi load. A 300 ms old timestamp leaves only 200 ms
for the next renewal. The peaks in one row may come from different
commands, so avoid adding the columns together.

Blank timing cells mean no measurement was available. The Pi age column
requires an [updated and rebuilt rover package](operations.md#7-updating-the-rover-software)
and a fresh launch. The existing `UGV_SLAM_LOG=0` option disables this
recording too.

## Camera and map

The IMX296 supplies **320 × 240 at 10 fps**. The H.264 encoder targets
670 kbps with one keyframe per second. The console reads
`rtsp://ugv02.local:8554/cam`. A background reader continually replaces the
pending picture. After a slow redraw the GUI takes the newest complete
frame. The footer shows UDP or TCP, decoded frames received in the past
second and the number of skipped frames. **Skipped** counts frames replaced
before Qt collected them and frames without timestamps after timing began.
It resets on reconnect and excludes network loss and decoder drops.

| Camera indicator | How to read it |
|---|---|
| Green **Sender** | Estimated time from the MediaMTX timestamp to the console. Keep the Pi and laptop clocks synchronised. Encoding before that timestamp and physical display delay can be missing. |
| Blue **Local** | Time since this laptop received the decoded frame. This appears before the first RTCP timing report, when sender time is unavailable, or with FFmpeg. A small number here cannot rule out queued network video. |
| Amber **Delayed** | Frame age is 250 to under 1,000 ms. Check the actual scene and connection. |
| Red **Stale video** | At 1,000 ms the image is hidden and manual drive pauses. This uses the indicated time source. Two seconds without a usable frame triggers stream failure. |

After the first sender report, a frame with missing timing is skipped.
The last verified picture continues to age, so a sustained gap still
triggers the 1,000 ms video pause. The independent command deadline stays
at 500 ms. With MediaMTX v1.9.3, use **live** or **drive**
with working host telemetry. The console needs the server version from
the Pi to correct a timestamp encoding error. The simulator's camera-only
preview has no SSH telemetry and cannot identify that version.

These camera checks apply to **manual console control**. They do not stop
a running mission or terminal teleop. The Pi's independent command and
sensor deadlines still apply. A stationary image can also be re-encoded
with new timestamps. Keep the rover in sight.

Use the map to follow SLAM pose and laser returns. The GUI displays the map while the launch runs. Save it separately before stopping or changing launches.

### Check camera delay while parked

1. Leave drive locked. With an existing launch, open `ugvsession live`.
   Point the camera at a running stopwatch. Compare the actual stopwatch
   with the one on screen at startup, after a minute and while the map
   redraws. A photo of both readings together makes the gap easy to read.
2. Check **Session** for receiver and transport. With GStreamer, allow
   time for **Local** to change to **Sender**. Compare with the browser
   [WebRTC feed](http://ugv02.local:8889/cam) from the same camera.
3. If only the GUI lags, compare the commands below one at a time. If both
   feeds lag, check Wi-Fi, CPU and throttling in **Session**. If video stays
   stale, park and use **Reconnect feeds**. Entering **Session** disarms
   manual control.

```bash
UGV_VIDEO_TRANSPORT=udp ugvsession live
UGV_VIDEO_TRANSPORT=tcp ugvsession live
```

The default `auto` starts on TCP and tries UDP if TCP fails before the first
frame or takes over nine seconds. TCP gave steadier video on the rover's
Wi-Fi. A lost UDP packet can interrupt decoding until the next keyframe.
An explicit transport stays selected.
The same variables work with `ugvsession drive`. See [receiver setup](laptop_setup.md#python-console-on-the-host)
and [Pi camera settings](operations.md#camera-server-settings).

### Frontier preview

Run `ugvsession drive`, choose **New map** or **Continue mapping** and
stay in manual control. On **Monitor**, the **Frontiers** layer starts on.
Click **Frontiers** to hide it or **Frontiers off** to bring it back.
The same control works on the expanded map. As with other map controls,
clicking releases the current driving input.

![Simulated map with three amber frontiers and numbered viewpoints on the mapped side](console-previews/frontiers.png)

- **Amber dots** trace where known free floor meets unknown space.
- **Purple numbers** mark up to three suggested observation positions on
  known floor. The filled **1** is the first choice. Its map X and Y appear
  above the map in metres. Larger frontiers, shorter approaches and less
  change in heading tend to rank higher.
- **No frontiers** means no large enough boundary was detected on connected
  floor. **No suggestion** means a boundary exists but no suitable viewpoint
  passed the filters. **Low clearance** means there is an occupied or
  uncertain cell near the rover. **Unmapped nearby** means part of the
  required floor is still unknown, sometimes in the antenna's shadow.

Try looking through an open doorway. As you drive manually and LiDAR
reveals the next room, watch the amber edge move or disappear on the next
grid update, normally about every three seconds. The preview clears if the
map, pose or control status expires. It stays hidden in **Localisation only**
and during ordinary waypoint missions.

In manual control, the Pi uses the occupancy grid to suggest places to look.
The markers cannot steer the rover. A suggested position can still require
a difficult turn or be blocked by a new obstacle. Check the camera and live
scan before driving. [Preview settings](../laptop/ugv02-console/README.md#frontier-preview)
now live on the Pi. Update the console and Pi package together.

### Supervised exploration

**Explore** lets the rover choose successive viewpoints while you watch.
**One confirmation authorises multiple short drives and straight backups.**
The rover can replan while moving and start another drive after a stop.
Use **Pause** to keep it stopped.
Keep the rover and the area behind it in sight, with the power cutoff
within reach. Use level, open floor with people and pets clear.
Physically block stairs, drop-offs and areas to keep out.
The map can miss obstacles and a doorway can close. **The rover cannot
guarantee an exit or drive itself home.**

1. [Update and rebuild the Pi package](operations.md#7-updating-the-rover-software)
   and use the matching console. In `ugvsession drive`, choose **New map**
   or **Continue mapping**. Check that the live scan lines up with the map.
   In clear space, make a short manual pass so the scanner sees the floor
   from more than one position. Stop and wait for the next grid update.
   With the original chassis profile the Pi checks for **30 cm of mapped
   free space from the rover centre** on each side of the route.
   A grid corner can be too close even when the rover has room. The Pi
   checks the actual SLAM position and a short connection to clear floor
   within 7 cm. This also covers a first Nav2 point just across a grid
   boundary. The full 30 cm and a route back to the start are required.
   Park facing an open approach. The Pi remembers this position as the
   start of the exploration run, even if it is away from the map origin.
2. Choose **Mission control** and wait for standstill. Finish or abort any
   active mission first. Select **Explore** and confirm. This replaces any
   uploaded plan and keeps the laptop editor draft. No upload is needed.
   Exploration always requires supervision, regardless of the draft's
   radio and failure policies.
3. **Monitor** opens when the Pi starts the run. Purple numbers are
   candidates. The **green target** and **Active leg** coordinates show
   the chosen endpoint. During a backup this marks the far end of the
   checked strip, including room to brake. The Pi compares up to three paths
   while stopped. It prefers new destinations and gentler starts.
   **Navigating to frontier** uses the same Nav2 navigation as a `G` goal.
   The rover can change its route or steer around a corner while moving.
   The initial plan covers up to 1.50 m. The rover stops for a fresh map
   after each goal or backup. Expect a few seconds between drives.
   The strip counts confirmed forward arrivals. Hiding **Frontiers** or
   changing tabs keeps exploration running.
4. Use **Pause**, **Space** or **Esc** to pause. **Take manual control**
   also cancels navigation and waits for standstill. To reposition,
   wait for **Drive locked**, check the area and arm manually. Back in
   **Mission control**, confirm **Resume exploration** to plan afresh
   from here. The original start remains the reference for the exit check.
   **Abort** ends the run and leaves SLAM running.
5. On completion, verify standstill and inspect the map. Use
   [Session → Save map](#save-and-finish) to keep the result. The rover
   does not save automatically.

![Simulated exploration with the green target on the approach to viewpoint 2](console-previews/exploration.png)

*In this simulated example, the Pi selected a short drive towards 2.
The green target marks the end of the leg. The rover will stop there
and inspect the next map before choosing again.*

**Why is the green target short of the numbered viewpoint?** Explore can
use the clear beginning of a longer forward approach. For example, if
the first metre has enough room the Pi can send the end of that metre
as a goal, then check a fresh map before proceeding. It can also shorten
a drive to avoid finishing within 60 cm of an earlier stop. It can revisit
familiar floor when needed.

**Can Explore choose a goal behind the rover?** Yes. It prefers an
approach that avoids a near U-turn, then new ground and gentler turns.
If every approach starts at 160° or more, **Turning towards frontier**
means the Pi found a clear intermediate goal off to one side. Nav2
steers towards it, then the rover stops and surveys again. If there
is no suitable offset, Nav2 can still try the original checked route.
Allow room for the forward arc. One-sided pivot protection stays on.
The goal's direction alone does not trigger a backup.

**How does Explore handle a narrow corridor?** With the original chassis
the Pi checks 30 cm from the rover centre in every direction, including
in diagonal corridors. It checks for mapped floor back to the start.
A centred rover in a straight 90 cm corridor has about 45 cm to each
wall. Door frames, unknown cells, turning room and SLAM error still
matter. Nav2 can change the route and heading during the drive. If the
plan cuts a corner too closely, Explore can stop beside the turn first,
check a fresh map and then approach the frontier.

**When can the rover reverse?** Watch for **Backing up straight**.
Explore can back up for Nav2 recovery, when no checked approach
works, or after two consecutive **Mapped clearance ahead lost** stops.
After the second stop it waits for standstill and a fresh map. If the
floor ahead has cleared, it can use an available ordinary replan.

By default the Pi checks 30 cm straight behind the rover before and
during reverse. It commands 23 cm at up to 0.15 m/s, leaving 7 cm for
braking. In forward motion it checks 14 cm ahead. The original rover
still needs 30 cm of mapped free space on every side along each line.
Actual stopping distance can vary. The Pi waits for wheel standstill
and a fresh map before choosing again.
A backup never counts as an arrival. A front or rear sensor stop always
pauses Explore. Keep the area behind the rover clear.

**What does Backing up straight 2/5 mean?** The rover is making its second
of up to five backups before the next confirmed forward arrival. It must
try driving forward between backups. The new stopped position must differ
by at least 10 cm or 5° from both the start of that forward attempt and
each previous backup start. The Pi measures this on the settled SLAM map.
The confirmation shows the Pi's configured limit. **Resume exploration**
also resets the allowance after a pause.

**When does a leg count?** Once Nav2 reports success the rover brakes.
During **Checking arrival on a fresh map** the Pi uses the settled SLAM
position to check the green target. With the original profile and a 5 cm
grid, the rover centre must be within 30 cm of that target and still pass
the clearance and exit checks. This arrival limit is separate from
obstacle clearance. Explore can start the next leg automatically.

**What does Replan 1/3 mean?** Nav2 can adjust its route without stopping.
If the target or floor immediately ahead loses mapped clearance, or a
detour takes the rover too far from the start of the leg, Explore brakes
and requests a fresh survey. It can do this up to three times before
pausing. **Rechecking after backup** means the rover can make another
forward check during a recovery even with all three replans spent.
It still needs two consecutive mapped stops and measurable progress
before a repeat backup for that reason. A backup does not replenish
ordinary replans. A confirmed arrival or **Resume exploration** resets
both counts.
A **Paused** run always needs your decision.

| What the strip reports | What to do |
|---|---|
| **Unmapped nearby** | Inspect the area. If clear, use manual control to observe the missing patch from another position. If the original start is still unmapped, abort the paused run and start **Explore** again on known floor. SLAM keeps running. |
| **No accessible frontier viewpoint** | Inspect the boundary and map. Try observing it from a different position under manual control. |
| **No clear mapped space for a straight backup** | The strip lacks mapped clearance or the endpoint lacks a clear way out. Inspect the rear area before repositioning. |
| **No forward approach after backup** | The new position still offers no usable forward approach. Check the area and consider manual control. |
| **No progress after backup** | Explore did not gain enough distance or heading, or returned to an earlier blockage. Check the turning room before resuming. |
| **Exploration backup limit reached** | The rover used its available backups. Inspect the area and consider repositioning manually. |
| **Low clearance** | Check for obstacles or uncertain cells near the rover. Both directions require the same clearance. |
| **Straight backup no longer clear or on course** | Inspect the rear area and check map alignment. The rover stopped during the backup. |
| **Exploration leg ended short of its target** | The settled SLAM position is still outside the arrival limit. The leg did not count. Check scan alignment and the route before resuming. |
| **Other velocity source** | Check that only the managed Nav2 controller is driving. Stop competing commands and verify standstill before resuming. |
| **Replan limit reached** | Check map alignment, wheel slip and turning room. If necessary, face the rover towards a clearer approach before resuming. |
| **Clear route back to start lost** | Stop and inspect the route behind the rover. Check for an obstruction or map shift. Clear the exit before considering another run. |
| **Supervision lost**, stale map or a protective stop | Verify physical standstill. Restore the link, check pose and sensors, then decide whether to resume. Reconnecting alone never resumes exploration. |
| Little new coverage, no progress or a Nav2 failure | Inspect the area and map. The rover pauses for a decision. It does not back away from a sensor stop or retry a failed Nav2 action automatically. |
| **Completed** | The Pi found no qualifying reachable boundaries or reached its 20-leg limit. Unmapped areas can remain. |

See the [onboard path checks and limits](drive_controller.md#supervised-frontier-exploration).

### SLAM performance

On **Monitor**, the pale walls are the occupancy grid. The green points
are the latest projected LiDAR scan. The grid refreshes about every three
seconds. **Pose** in the map header measures how long a scan took to reach
the observer as a corrected position. It turns amber at 500 ms.
**Queue alert** shows the largest backlog reported in the latest sample.
These indicators are advisory and do not issue drive commands.

If the green points separate from the walls, release the control and let
the rover settle. Check whether the points realign. Open **Session →
SLAM performance** once parked. Opening **Session** disarms manual drive.

| Reading | How to interpret it |
|---|---|
| LiDAR / pose rate | Scans and corrections received per second on the Pi. The LiDAR normally runs near 10 Hz. SLAM filters scans by motion, so few or no corrections while stationary are expected. |
| LiDAR delay | Time from the latest scan timestamp to the Pi observer. Includes scan acquisition and driver delay. |
| Pose delay / peak | Latest and slowest correction in this sample, measured from the original scan timestamp. A rising delay with steady LiDAR timing suggests SLAM is falling behind. A dash means no timed correction arrived in this window. |
| Since last pose | Time since a correction arrived. This can grow while parked, even with no backlog. |
| Map interval | Measured time between grid arrivals. Allow two or three updates after connecting, since the first grid can be a saved copy from the publisher. |
| Poses observed | Number of corrections the observer received since connecting. The graph may contain additional poses from before the connection. |
| TF fallbacks / mapped | Number of times the console used the latest transform because the one at scan time was unavailable, out of successful map projections. Frequent fallbacks while turning can displace the points. |
| Queue warnings / peak | Number of SLAM Toolbox warnings observed and largest reported depth in scans. The synchronous mapper warns above ten waiting scans. A dash for peak means no warning was observed. |

**CSV recording** saves a numeric summary roughly once per second on
the laptop under `~/.local/state/ugv02/slam/` or
`$XDG_STATE_HOME/ugv02/slam/`. The connection log names the file.
For a long drive compare similar moving sections at 5, 15, 30 and 45
minutes. Look at peak pose delay, new queue warnings and changes in TF
fallbacks alongside speed, CPU load, temperature and power flags. The
[previous drive](development_history.md#2026-12-25--long-drive-slam-backlog)
first showed queue warnings around minute 27.

Reader counters reset when the ROS observer reconnects. **CSV gaps** or
**CSV error** indicate a problem with the local recording. Live monitoring
continues. No images, scan points or position coordinates are saved in
this file. Set `UGV_SLAM_LOG=0 ugvsession drive` or
`UGV_SLAM_LOG=0 ugvsession live` to disable recording.

## Plan and test a mission

Run `ugvsession sim` and select **Missions**. The editor starts with a
copy of the square example. It works with the rover switched off. You can
also open **Missions** after parking in `ugvsession drive`.
Leaving **Monitor** for **Missions** disarms manual
drive. Returning to **Monitor** keeps it locked. Your draft stays open
across tab changes and playback pauses. The read-only viewer stays unchanged.

![Offline mission editor with a metric route and ordered steps](console-previews/missions.png)

### Create or edit a plan

1. Select **New**, choose from **Examples**, or **Open** a local UTF-8 `.txt`
   file. You can open the [four original missions](../ugv_bot/src/ugv_bringup/missions).
2. In **Visual**, use **+ Add**, double-click a step to edit it, or use
   **Duplicate**, the arrows and **Delete**. Selecting a step moves the
   preview to its start and shows its estimated endpoint.
3. **Script** edits the same plan. **Validate** selects the first error
   and lists warnings. Correct errors before saving or simulating.
4. Choose **Radio loss** and **Failure** and **Save as…** to create a local file.
   **Save** updates the file you opened. The first save of an example asks
   for a destination. The text format supports whole-line `#` comments.
   The editor moves trailing comments onto separate lines when saving so
   the existing executor can read the command.

Try this in **Script** to test a turn, an operator wait and a reverse leg.

```text
D:1
T:-30
W:0
D:-0.5
P:2
```

| Step | Meaning in the preview |
|---|---|
| `D:1`, `D:-0.5` | Drive forward 1 m or reverse 0.5 m. |
| `T:-30`, `T:90` | Forward arc to the left or right in degrees. Split turns over 180°. |
| `S:0.2` | Limit subsequent straight drives to 0.20 m/s until the next `S` or the end of this pass. |
| `P:2` | Pause for two seconds. |
| `W:0`, `W:5` | Wait for **Continue** indefinitely or for up to five seconds. |
| `G:1,2,90` | Absolute map X and Y in metres, optional bearing in degrees. Positive turns right. Omit the bearing to keep the current heading. |
| `R:2`, `R:0` | Two extra passes or repeat forever. Place once at the end. The preview shows one pass for an infinite loop. |

Each pass starts at the active profile's forward and reverse speeds.
The editor fills a new **S** step with the profile's forward speed.
Existing scripts keep their saved values. The preview warns when the
profile caps a leg. For example, `S:0.20` followed by `D:-1` uses at most
0.12 m/s with a 0.12 m/s reverse setting. A slow request such as `S:0.05`
stays at or below that speed on approach. Turns and Nav2 goals are unaffected.

### Simulate and test radio loss

Click **Simulate** to play. Change the playback speed, pause, drag the time
slider, step through the plan with **‹** and **›**, or **Reset** to the
start. Scroll to zoom, drag to pan and choose **Fit** to recenter. The
route starts at (0, 0) facing +X. The bright segment marks the current step.

| On radio loss | What **Lose link** does in the simulator |
|---|---|
| **Supervised** (default for new and legacy files) | Pauses playback. Choose **Restore link**, then explicitly resume. |
| **Independent** | Playback continues through the simulated outage. Programmed waits still apply. |

The file records the choice as `# UGV02 radio_loss=supervised` or
`# UGV02 radio_loss=independent`. It also saves `# UGV02 on_failure=pause`,
`abort` or `skip`. The [managed mission session](#run-a-managed-mission)
uses both settings. The legacy terminal executor ignores these comments.
**Lose link** affects only offline playback.

### Understand the estimates

- Distance includes the forward travel of each arc. The square example has
  four 1 m straight legs plus four arcs. Estimated time uses nominal speed,
  initial acceleration, slow zones and settling. An indefinite wait adds
  unknown operator time. Timed waits use the full timeout.
- Dashed Nav2 legs are straight-line estimates. **Open grid** has no
  obstacles. **Sample workshop** checks points along the route against
  the simulator’s floor, walls and fixtures. A red segment marks a possible
  conflict in that example. The editor has no live SLAM, traction, sensor,
  battery or braking feedback. Passing validation cannot establish real
  clearance or travel time.
- The editor accepts up to 512 source steps and 2,048 expanded steps.
  It warns about unusually slow or fast overrides and straight or turn
  estimates exceeding the current 60 s command timeout.

## Switch control without losing the map

Open `ugvsession drive` once. A new session starts in locked manual mode.
Rejoining keeps the mode and plan already on the rover.
Read the bottom strip before driving. Select **Missions** between **Monitor**
and **Sensors** to open the editor or follow the active mission. The tabs
change the view. The blue button changes who can move the rover.

The console opens **Monitor** when the rover confirms manual control
and **Missions** when it confirms mission control. If the control link
drops mid-switch, the same window waits for confirmation after reconnecting.
It follows the switch once for the same plan. If the rover still reports
the original mode with no switch underway, or the plan changed, the tab
stays put. Check the bottom strip before requesting another switch.
Reconnecting never repeats the handover, arms the drive or resumes a mission.

1. Choose **Take manual control** on any tab, even during an independent
   mission. The rover brakes and cancels any pending or active navigation.
   Wait for **Manual** and **Drive locked**. A lost link cannot confirm
   that the request arrived. An independent run can continue until it does.
2. Check the area, then **Arm drive** in **Monitor**. Drive to the desired
   pose and release the input. Leave SLAM running. Lifting the rover can
   move it without the wheel encoders measuring that movement.
3. Select **Mission control**. The rover stops manual drive and checks
   stationary wheel feedback. The mission stays paused. Verify the live
   position and heading in **Monitor** before approving any movement.
   Watch the first turn after a replan. If the rover circles or stops
   making progress, take manual control again.
4. Choose the appropriate recovery below. **Restart mission** starts pass
   one at step one from the current pose. **Skip step** advances from here.
   **Abort** ends the run so you can edit and upload another plan. All
   three keep the SLAM session running.

| Interrupted step | How to continue |
|---|---|
| Exploration | **Resume exploration** checks a new map and chooses a new path. The previous leg is discarded. |
| `G` | **Retry goal** asks Nav2 for a new path to the same map coordinates. Use a known clear route. The current planner excludes unknown space. |
| `D` or `T` | **Finish remaining** uses the displayed distance or angle from the new pose. Manual travel does not count. **Repeat step** runs the full original distance or angle. |
| `P` or `W` | **Resume** continues the remaining time. An indefinite `W:0` still needs **Continue**. |
| `S` or completed step | The selected speed carries forward. **Advance** continues past an already finished step. |

For a stationary practice run, upload `W:0` followed by `P:1`. Start,
take manual control, leave drive locked, return to mission control, then
select **Resume** and **Continue**. Only the standard terminal launch,
an upgrade or ending the session requires stopping the shared launch.
Save your map before doing so.

## Run a managed mission

**Requires the matching M3.5 build on the Pi and workstation.** Use the
[update procedure](operations.md#7-updating-the-rover-software) after the
code is available on both machines. The terminal executor and read-only
viewer remain separate.

1. Park, check the area and keep a physical power cutoff accessible. For
   commissioning, secure the chassis with tracks clear of the ground. Use
   `ugvsession status` to check the current launch. Before replacing a
   terminal launch or upgrading an older build, save any required map.
   **Stopping a launch clears unsaved SLAM state.**
2. Run `ugvsession drive` or use your open console. Select **Missions**
   beside **Monitor**. If the strip says **Manual**, choose **Mission control**.
   Rejoining never starts or resumes a plan.
   An independent mission may already be running when you rejoin.
3. Open a validated plan in **Missions**. Choose **Radio loss** and
   **Failure** and save the file if you want to keep these choices. For a
   stationary check, use only `W:0` followed by `P:1`. Inspect **Monitor**
   for camera, map, clearance and power. Use **Session** for events.
4. Click **Upload**. The Pi validates and holds one copy in memory.
   Uploading sends no motion. Changes to steps or policies require another
   upload. Wait for standstill and fresh telemetry. A plan containing `G`
   also needs Nav2 and a current map-to-base transform.
5. Check the plan and position, then choose **Start mission** and confirm.
   The live strip stays visible across tabs. **Missions** follows the
   accepted steps. Its diagram is schematic. **Monitor** shows live SLAM
   and video. **Continue** releases a `W` step. A positive `W` timeout
   advances automatically even if a confirmation dialog is open.
6. **Pause**, **Space** or **Esc** in the console requests an onboard
   pause. Changing tabs or window focus does not pause an autonomous plan.
   Use [the recovery controls](#switch-control-without-losing-the-map) to reposition or retry.
   **Skip step** advances from the actual current pose. **Abort** ends the
   run. The rover inhibits motion while awaiting a terminal Nav2 result
   and fresh stationary wheel feedback. If cancellation remains unconfirmed,
   verify physical standstill and investigate before restarting.
7. Wait for **Completed** or **Aborted** and verify standstill before
   disconnecting or [ending the launch](#save-and-finish). A disconnected
   screen cannot confirm motion or deliver a stop. Closing it leaves the
   launch running. Reopen the same command to reconnect.

![Managed mission progress with simulated Nav2 feedback](console-previews/mission-run.png)

*Example with simulated telemetry. The dashed legs show the plan, while
the live strip reports the active goal and remaining distance.*

### Choose both policies per plan

| Setting | Behaviour on the rover |
|---|---|
| Radio loss · **Supervised** (default) | Pause on relay disconnect or 1 second without a fresh round trip. Reconnect and explicitly resume. |
| Radio loss · **Independent** | Continue without the console, subject to the same sensor, drive and step checks. An indefinite operator wait still needs input. |
| Failure · **Pause** (default) | Hold a failed step for intervention. Inspect the reason and pose before deciding how to continue. |
| Failure · **Abort** | Stop and end the mission on a step failure. |
| Failure · **Skip** | After stopping, continue from the current position. The next relative step can begin somewhere unexpected. |

Step failures include rejected, aborted or unexpectedly cancelled goals,
the 120 s Nav2 timeout and the 60 s relative motion timeout. **Protective
stops always pause**, including obstacles, missing safety data, lost EKF
feedback or conflicting drive sources. Unconfirmed cancellation inhibits
new motion. The supervision deadline is separate from the unchanged 500 ms
motor command deadline. A delayed video frame alone does not determine
radio contact.

`G:x,y[,bearing]` uses absolute coordinates in the **current SLAM map**.
The offline origin and previous sessions may differ. Inspect the current
map before starting. A bearing requests an orientation. The existing
Nav2 goal checker allows 0.25 m position error and 6.28 radians of yaw
error. It can accept a different heading. Check the actual pose before
any following relative movement, for example by inserting `W:0` between
a goal and a relative step. To reuse coordinates from a previous survey,
[load that map and check the starting pose](#choose-a-map) first.

### Nav2 recovery

During a `G` step, Nav2 may stop, back up and replan to the same goal.
Expect a brief stop before reversing and another before driving forward.
If the step still shows **Running**, the [controller handover](drive_controller.md#nav2-recovery-handover)
needs no operator input. Nav2 can also replan if it cannot safely back up.

If **Other velocity source** pauses the mission, inspect the drive state
and check for another teleop publisher, duplicate Nav2 servers or a second
goal. Confirm the rover is stationary and the conflict has cleared before
choosing **Retry goal**. A **Front blocked** or **Rear blocked** stop still
requires intervention.

## Save and finish

1. Park and verify standstill. For manual driving, release the control and press **Space**. For a mission, use **Abort** or wait for **Completed**. Closing the window can leave an independent mission running.
2. In either mapping mode, wait for [SLAM to catch up](#slam-performance).
   Open **Session → Save map** while the launch is running. Use a new name
   such as `Ground floor 1`. Use up to 48 English letters, digits, spaces,
   hyphens or underscores, starting with a letter or digit. Keep the rover
   parked until **Saved map and pose graph** appears in the connection log.
   If saving fails, check the message and retry before stopping. A paused
   mission also allows a snapshot once the wheels and Nav2 have stopped.
3. Close the GUI. To leave the current map running, stop here. To end the shared launch, confirm other users are finished, run `ugvsession stop` on the workstation and verify with `ugvsession status`. The Pi remains powered on. For a full power-down, follow the [shutdown procedure](operations.md#9-shut-down).

Each [named snapshot](operations.md#4-mapping-slam) stays on that Pi across
container recreation. The GUI lists its own snapshots. Legacy `savemap` and
`savegraph` exports remain separate. A map contains no mission plan or
progress. Changes after the last successful save are lost when SLAM stops.

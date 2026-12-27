# UGV02 operator console

**Updated 27 December 2026** · [Operator guide](../../docs/operator_console.md) · [Driving reference (PDF)](../../docs/UGV02-driving-reference.pdf) · [Pause recovery](../../docs/operator_console.md#recover-from-a-pause) · [Save and finish](../../docs/operator_console.md#save-and-finish)

Use **Monitor** for the live camera, SLAM map, two dashboards and control stick. The simulator opens on **Drive** with a sample image and simulated sensors. It runs without ROS or a connected rover.

## Run from a checkout

Use Python 3.10+ on the workstation. From the repository root, open the
source folder. If PyQt6 and PyYAML are already installed, run `python3 console.py`
there. Otherwise create an environment outside the checkout.

```bash
cd laptop/ugv02-console
python3 -m venv --system-site-packages ~/.venvs/ugv02-console
source ~/.venvs/ugv02-console/bin/activate
python3 -m pip install -r requirements.txt
python3 console.py
```

![Offline drive screen with a sample camera image, map and control stick](../../docs/console-previews/drive.png)

See the simulated [Missions](../../docs/console-previews/missions.png) and
[Session](../../docs/console-previews/session.png) screens. Live operation
also needs the [workstation SSH and video setup](../../docs/laptop_setup.md#python-console-on-the-host).
Run the commands below from `laptop/ugv02-console`. Use `../ugvsession`
if you have no `ugvsession` alias. You can still use the standard launcher on its own.

## Daily commands

```bash
ugvsession sim      # offline simulator and mission editor
ugvsession drive    # automatic pre-flight, manual driving and missions
ugvsession live     # read-only viewer of an existing session
ugvsession status   # read-only health and launch state
ugvsession stop     # stop the ROS launch for everyone after saving the map
```

See [compatibility and terminal tools](../../docs/laptop_setup.md#compatibility-and-terminal-tools)
for the previous commands. The launcher tests run offline from the repository
root with `python3 -B -m unittest laptop/test_ugvsession.py`.

## Map sessions

On a fresh `ugvsession drive` launch, [choose a map](../../docs/operator_console.md#choose-a-map).
**New map** starts a survey. **Continue mapping** extends a saved survey.
**Localisation only** uses a fixed reference. For either saved-map mode,
drag from the rover centre towards its front to set the initial pose, or
use **Use origin · 0°** at the original survey start. Verify scan alignment
on **Monitor** before driving. **Session → Save map** stores a new named
copy on the connected Pi while parked and disarmed in a mapping mode.
Reconnecting keeps the current session. Update the Pi package and console
together for this workflow.

With the launch stopped, choose either saved-map mode to
[rename or delete a map](../../docs/operator_console.md#rename-or-delete-a-saved-map)
beside the preview. The actions work on the entire snapshot on the connected
Pi. **Cancel** exits the picker without launching ROS. To test this workflow
offline, run `QT_QPA_PLATFORM=offscreen python3 -B -m unittest test_map_ui`
from this directory.

### Frontier preview

Update the console and [rebuild the Pi package](../../docs/operations.md#7-updating-the-rover-software)
together. The Pi now computes the [manual mapping overlay](../../docs/operator_console.md#frontier-preview).
The read-only ROS observer relays `/ugv/frontiers` over the existing connection.
The panel matches hints to the displayed grid stamp and session mode and draws
at most 4,096 edge points. A read-only viewer can see the same hints. Hiding
the layer is local to the window.

The [onboard detector](../../ugv_bot/src/ugv_bringup/ugv_bringup/frontiers.py)
ranks viewpoints by boundary size, distance over known floor and heading.
Manual suggestions are advisory. In **New map** and **Continue mapping**,
choose **Mission control → Explore** to start
[supervised exploration](../../docs/operator_console.md#supervised-exploration).
The Pi checks for 30 cm of mapped clearance around the original rover's
centre and a way out. A clipped starting cell at either the SLAM pose or
Nav2's first point requires a checked link to clear floor within 7 cm.
**Turning towards frontier** signals an
offset waypoint for a near U-turn. Nav2 can
replan as it drives to each viewpoint, as for a `G` goal. **Backing up
straight** means a short recovery. By default the Pi checks the full
30 cm strip and requests 23 cm at up to 0.15 m/s. The 7 cm braking
allowance also extends the forward check to 14 cm.
After two consecutive stops for lost mapped clearance ahead, the Pi can
also request this backup if the next map still shows the approach blocked.
**Backing up straight 2/5** is the second of up to five backups between
confirmed forward arrivals or explicit resumes. The confirmation shows
the limit set on the Pi. A recovery can continue after three ordinary
replans. A repeat requires a forward attempt and at least 10 cm of
movement or 5° of heading change on the settled SLAM map. Watch behind
the rover throughout the run. After a backup the rover stops and chooses
again. **Checking arrival on a fresh map** means the Pi
is verifying the settled SLAM position before counting a forward leg.
The raw scan overlay can still show close echoes filtered out of SLAM
below 12 cm.

The laptop supplies explicit start and resume requests and the existing
supervision heartbeat. A confirmation covers successive goals, automatic
replanning and recovery. Use **Pause** to keep the rover stopped.

See [onboard settings and tests](../../docs/drive_controller.md#supervised-frontier-exploration)
for tuning in [rover_params.yaml](../../ugv_bot/src/ugv_bringup/config/rover_params.yaml).
Run `QT_QPA_PLATFORM=offscreen python3 -B -m unittest test_frontiers test_mission_control`
from this directory to check the GUI without the rover.

## Mission editor

Open **Hardware** to [manage chassis profiles](../../docs/hardware_profiles.md).
Simulation uses a local library. Drive mode uses the connected Pi and
queues changes for the next launch. Live monitoring is read-only.
Keep the source checkout together. The console links to the rover's
profile, configuration, robot description and stop-distance files. The
zipapp bundles them. Simulated range rays start at the URDF joint origins,
with the sonar line 15 cm ahead of the LiDAR centre. The laptop's copy of
`ugv_dashboard` in `rover_params.yaml` supplies the UPS bus and address
for the read-only host monitor.
Edit [gui_params.yaml](gui_params.yaml) for laptop video warning and
stop ages (250 and 1,000 ms by default), timing indicators, joystick
dead zone, battery and side warnings, and simulator clearances.
Restart the console or rebuild the zipapp after editing.

**Hardware → Protection** shows the [active limits](../../docs/drive_controller.md#configuration-and-protection).
The simulator reads the local rover file. The live console shows the
Pi's stop distances, command and sensor deadlines, battery settings and
motor limits alongside the laptop video ages. A dash means a report
is missing or stale. Combined clearance flags still work with an older Pi.

Open **Missions** in `ugvsession sim` to [edit and preview a route](../../docs/operator_console.md#plan-and-test-a-mission).
Visual and Script views edit one local text file. The file stores radio-loss and
failure behaviour. Supervised radio and pause on failure are the defaults.
Straight drives follow the profile's forward and reverse speeds. Each
`S` step limits later straight drives in the pass. The preview warns
when a leg reaches a profile ceiling below the requested speed.

In `ugvsession drive`, select **Missions** to see the editor or follow the
uploaded plan. Choose **Mission control** for [live execution](../../docs/operator_console.md#run-a-managed-mission).
The bottom strip controls the uploaded plan. Preview controls affect only
the local diagram. The legacy terminal executor ignores the policy comments.

## Switch control in the live console

A new `ugvsession drive` session starts locked. Rejoining keeps the current
mode and plan. Use
**Take manual control** to stop, cancel navigation and open Monitor with
drive locked. Arm deliberately and reposition. **Mission control** stops
manual driving and opens Missions on confirmation. If the control link
drops during either switch, the console remembers which view to open
for the same plan revision. It waits for the rover to confirm the mode
without sending another request. You can retry, finish a relative move, skip, restart
or abort without losing the map. See the [handover guide](../../docs/operator_console.md#switch-control-without-losing-the-map).
Upgrade the Pi and workstation to M3.5 together.

## Changes on 23 December

| Area | Current behaviour |
|---|---|
| Drive | Restored the rover's tuned straight, arc and one-sided pivot commands. The stock bridge manages the ramp through normal input changes and release. |
| Stop and disarm | **Stop motion** stops while armed. **Space** or **Esc** stops and locks. Leaving the window, opening **Missions**, **Sensors**, **Session** or **Hardware**, or encountering a directional obstruction also disarms. No idle disarm timer. |
| Link interruptions | **Command timed out** means a 500 ms renewal deadline expired. Release the input, stay on **Monitor**, wait for **Drive armed** and give a new input. Old packets cannot hide the reason for a stop. |
| Camera | The original low-delay test used 320 × 240 at 15 fps. The measured median improvement was 1.266 s over the earlier GUI decoder. See [camera delay](#camera-delay) for the test conditions. |

## Manual driving on the real rover

`python3 console.py` opens the offline demo, `--live` opens a read-only monitor, and `--drive` opens the shared console.

Run `ugvsession drive` from any directory. It runs the pre-flight check, starts the container if needed and starts a new session locked. From this folder you can also use `../ugvsession drive`.

The app attaches to an existing shared console session or starts the installed SLAM launch in manual mode if idle. It refuses to replace a regular launch. If the regular stack is already running, coordinate with other operators before stopping it with `ugvsession stop`. Save any required map before stopping a launch. Once the stack is idle, run `ugvsession drive`. One console can drive at a time. Additional viewers can use `ugvsession live`.

1. Follow the [first drive procedure](../../docs/operator_console.md#first-manual-drive). Secure the chassis with the tracks off the ground. Keep a physical means of cutting motor power within reach. Check both the camera and the actual space around the rover.
2. Focus **Monitor** and wait for the **Arm drive** button. Click it deliberately, then wait for **Drive armed**. Arming alone requests zero velocity.
3. Hold one key or drag the stick. **Release sets a zero target and the wheels ramp down.** Allow room to slow down. Start with a short W press and check the ramp-down. Check Space before driving on the ground. Treat the camera as delayed and keep the rover in sight.
4. **Space** or **Esc** stops and disarms. The red **Stop motion** button stops while keeping the controls armed.
5. **Disconnect** or closing the window releases the link and leaves the shared ROS launch running. When done, use `ugvsession stop`. Running `ugvsession` without arguments opens the standard terminal tools.

### When the controls disarm

Within a manual session, **Drive locked** means you need to click **Arm drive** again. Switching to mission control disarms manual drive. The following events also disarm it.

- Switching away from the console window, including minimising it.
- Opening **Missions**, **Sensors**, **Session** or **Hardware**, including through a detail view.
- An obstacle blocking the requested direction or the direction the wheels are still moving during ramp-down.
- Pressing **Space** or **Esc**.

There is no idle disarm timer. Expanding the camera or map releases the current direction and keeps the controls armed. Use the expand button again to return. Esc always disarms.

**Armed · paused** means the wheels have been commanded to stop and the controls remain armed. Brief video jitter and late dashboard updates do not cancel a valid drive command. A failed camera stream, video age of 1,000 ms or more, a video timing fault, an interruption to the drive link, expired control messages, missing safety readings on the rover, low chassis battery, an active Pi thermal limit or competing velocity traffic can pause motion. The message below the stick gives the current reason. The **Session** connection log records pauses and disarms.

Pi low-voltage, frequency cap and throttling warnings appear in **Rover health**. They do not pause motion or require rearming.

The GUI attempts to reconnect to the same running bridge after a dropped connection. Once the problem clears, the GUI and bridge confirm neutral and standstill. Release the old control and press a direction or drag the stick again. There is no automatic replay of movement. Switching windows during an outage still disarms. A new window or a restarted bridge always starts locked.

### Original teleop settings

Manual mode reads the rover's installed `ugv_bringup.utils.constants` at launch. The laptop sends a direction key. The bridge converts it to the same Twist as `wasd_teleop.py`. The laptop and rover used identical copies of those files when checked on 23 December 2026.

| Input | Requested linear x | Requested angular z |
| --- | --- | --- |
| W / S | +0.30 / −0.30 m/s | 0 |
| A / D | +0.15 m/s | +0.10 / −0.10 m/s |
| Q / E | 0 | +0.25 / −0.25 m/s |

By default, the serial bridge handles transitions at 20 Hz with linear and steering ramps of 0.50 and 0.30 m/s². Steering input is a per-wheel speed offset. The bridge retains the one-sided pivot. The values above are requests. Measured odometry appears below the stick.

The terminal waits up to 0.6 s for another character because it cannot see a key release. The GUI sees the release directly. It maintains a held direction independently of keyboard repeat and requests zero on release. **Space**, **Esc**, **Stop motion**, a lock or a lost link bypass normal deceleration and clear the ramp on the next motor tick once the stop is detected. The rover continues checking clearance as the wheels ramp down.

### Onboard drive controller

The [controller](../../docs/drive_controller.md) lives in the Pi's installed
`ugv_bringup` package. Update and rebuild the Pi before starting manual
mode with this console. The SSH connection starts the installed relay,
which accepts data only. The console sends key and stick requests. The
bridge checks power, command age, sensor freshness, directional clearance
and competing inputs in both modes. The GUI handles focus, key release,
operator stops and video availability. All stops depend on functioning
hardware. Keep an independent means of cutting motor power within reach.

## Open the read-only monitor

With a rover launch running, use `ugvsession live` from any directory. You can also run the viewer directly from the console folder.

```bash
python3 console.py --live
```

Omit `--live` for the offline simulator. Its **Live monitor** button switches to the rover. **Disconnect** closes the camera and telemetry readers and returns to simulation.

**The monitor is read-only.** It has no ROS command publisher or goal action client. Use the shared console for real movement. Closing this window leaves ROS and the camera server running. When everyone is finished with the rover, `ugvsession stop` stops the shared launch. It leaves the Pi powered on.

### What the tabs show

- **Monitor** displays the RTSP camera, SLAM occupancy grid, laser hits projected with TF, measured odometry, map yaw, proximity, two batteries and host health. The heading dial uses ROS yaw, with zero along positive X. It is separate from magnetic heading. The map's offset is the difference between displayed XY coordinates in the map and odometry frames. It does not measure ground-truth position error.
- **Sensors** shows detailed distances, chassis counters, IMU readings and feed ages. No recent velocity request is shown as a dash. The Pi publishes combined clearance flags and the controller status. The observed ROS request is separate from the manual console input. Side warnings use `side_warning_distance` in `gui_params.yaml` (0.35 m by default) for display only.
- **Session** shows connection state, Pi diagnostics, [SLAM performance](../../docs/operator_console.md#slam-performance), detected ROS nodes and reconnect events. Detection of a node does not establish its lifecycle state. Time in the header is elapsed viewer time. In read-only mode, **Reconnect feeds** restarts the readers and camera. In manual mode it also reconnects to the existing bridge, with driving locked. It cannot start or upgrade a stopped bridge.

### Live data path

The laptop needs Python 3.10+, PyQt6, PyYAML, OpenSSH and GStreamer 1.22+ or FFmpeg with H.264 support. The default target is `ugv02.local`, using the same `UGV_USER`, `UGV_HOST` and `UGV_REPO` settings as the existing launcher. SSH uses your known host and unlocked agent, in batch mode. No keys are bundled. If SSH is refused, run `ugvsession status` in your normal terminal to unlock the agent, then press **Reconnect feeds**. On a new boot the sensor launch must already be running. The read-only viewer never starts or stops ROS, Docker or the rover.

1. `ros_reader.py` runs temporarily in the existing `ugv_brain` container via SSH. It subscribes to ROS 2 Jazzy telemetry, wheel and filtered odometry, IMU, proximity, clearance, scan, map and command topics. The local-to-rover subscriber avoids intermittent laptop DDS discovery. It sends snapshots at up to 5 Hz, plus the compressed occupancy grid on new messages. Scan projection uses the actual static laser transform and the available map or odometry transforms. The console avoids overlaying scans in the wrong frame.
2. `host_reader.py` runs under the Pi login. It samples the existing `utilities/rover_health.sh`, Linux counters and the UPS monitor every two seconds. The INA219 calibration register read zero during the December test. The reader leaves it untouched and derives signed current from the shunt voltage using the 0.01 Ω shunt and computes signed watts. Negative is the observed shunt polarity. Charging direction has not been independently verified. Battery percentages are approximate linear estimates from 9.0 to 12.6 V.
3. `video.py` receives `rtsp://ugv02.local:8554/cam` at 320 × 240 and 10 fps with a 670 kbps H.264 target. The console tries TCP first with a UDP startup fallback. Only the newest complete frame waits for Qt. No video is recorded. See [camera indicators and the parked test](../../docs/operator_console.md#camera-and-map).
4. `live.py` owns two SSH processes, independent expiry and retries. No reader files are installed on the Pi. A lifetime signal keeps the readers alive while the viewer is present. They exit on EOF or after a missing heartbeat. Sensor values expire independently, typically after 1.5 seconds, host data after 6 seconds, and maps after 10 seconds. The monitor also rejects obviously delayed transport packets. Keep chrony synchronised on both machines. Arrival times cannot prove a physical sensor is functioning.

The simulator remains available independently of the rover. It does not feed sample values into live panels. The camera-only option in the simulator allows a read-only RTSP check and disables simulated motion. The live monitor is the place to view all feeds together.

## Validation

### Dashboard and manual timing

The existing Qt timer checks manual input first at the configured control
rate (20 Hz by default). A missed tick can defer the next routine dashboard
refresh so queued input and SSH events can run. Control state changes
request an immediate update. Key release, focus loss and the 500 ms Pi
deadline still work independently of the display refresh. A frozen GUI
has no background sender to keep a held direction alive.

On **Monitor**, each video frame requests just the visible camera rectangle.
Qt combines overlapping requests. The console retains one image and its
click targets for each cached instrument. The map updates for changes to
its data, view or controls. Measured speeds update independently of the
stick artwork. Expired readings, changed permissions and resizing invalidate
the affected panels. The video receiver and the 1,000 ms video stop are
unchanged.

The [timing log](../../docs/operator_console.md#manual-control-timing)
adds numeric columns to the session CSV. `gui_window_s` measures the local
interval, which can differ from the Pi observer's `window_s`. `gui_paints`
counts partial and full console paints. `control_ticks` and `drive_writes`
count armed control checks and successful manual writes. Gap measurements
span row boundaries while armed. The Pi sends an optional peak ticket age
in manual status, using its own monotonic clock for both ends of the interval.
No keystrokes or images are recorded.

### SLAM timing

`ros_reader.py` counts callbacks before combining scans for the viewer.
It measures `/scan` and SLAM Toolbox `/pose` timestamp delays on the Pi's
ROS clock. The latter includes acquisition, TF waits, queueing, matching
and delivery to the observer. Neither includes SSH or GUI rendering.
Zero and future stamps give blank delays. Rates and map intervals use
monotonic arrival times. The panel expires after 2.5 seconds without
a summary. The separate **Sensors** ages describe telemetry freshness.

`slam_log.py` writes one numeric row per received summary on the existing
worker with a 32-row queue. During armed control it also records local
timing if a window reaches 1.5 seconds without a summary and on closing
a partial drive window. These rows have blank SLAM fields.
The [operator guide](../../docs/operator_console.md#slam-performance)
covers file locations and the opt-out. Each viewer has its own file.

- `elapsed_s` is viewer time. `observer_s` and cumulative counts restart on
  an automatic ROS reader reconnect. `window_s` is the actual sample length.
- `pose_peak_ms` and `queue_max` are sample maxima. `queue_peak` is the
  highest depth seen since connecting. Warnings come from `/rosout` for
  `slam_toolbox`. Best-effort subscriptions can miss messages.
- `map_projections` counts successful map transform lookups for scan
  overlays. `tf_fallbacks` counts those requiring latest TF. `tf_misses`
  counts failed map lookups even after trying latest TF.
- Motion is filtered odometry or wheel odometry when unavailable. Host
  columns use the latest Pi readings. `flags` is the decimal throttle
  bitmask. `dropped_rows` counts samples lost when the disk queue filled.

Run `QT_QPA_PLATFORM=offscreen python3 -B -m unittest test_slam` for the
offline observer, CSV, expiry and panel checks.

### Camera delay

The background receiver in `video.py` drains the decoder independently of
Qt. Each connection has its own one-frame slot. GUI refreshes consume that
slot without queuing per-frame events. The counter tracks replacements in
this slot and missing timestamps after synchronisation. The decoder can drop other frames before that point.

- `UGV_VIDEO_TRANSPORT=auto|udp|tcp` selects the RTSP media transport.
  Auto starts with TCP and tries UDP on startup failure. GStreamer uses an
  80 ms jitter window. Only UDP drops compressed packets on overflow.
  TCP preserves H.264 dependencies through late bursts. Both paths keep
  just the latest decoded picture. FFmpeg's UDP reordering is limited to 80 ms and
  32 packets. Neither setting bounds total latency.
- `UGV_VIDEO_BACKEND=auto|gst|ffmpeg` selects the receiver. Auto prefers
  GStreamer with a one-buffer dropping sink and one H.264 decoder thread.
  [GStreamer reference timestamps](https://gstreamer.freedesktop.org/documentation/rtpmanager/rtpjitterbuffer.html#rtpjitterbuffer:property:add-reference-timestamp-meta)
  use the RTP mapping in [MediaMTX sender reports](https://mediamtx.org/docs/features/absolute-timestamps).
  Sender age assumes synchronised clocks and may exclude camera and encoder
  latency. Local age starts at decode and cannot detect upstream backlog.
  The receiver switches to sender time when available and then discards
  frames missing timing metadata. A timestamp more than 50 ms ahead blocks
  manual motion.
- The host reader checks the mounted MediaMTX version through the existing
  SSH connection. Only v1.9.3 gets a correction for
  [gortsplib v4.11.1](https://github.com/bluenviron/gortsplib/blob/v4.11.1/pkg/rtcpsender/rtcpsender.go).
  Its RTCP reports use nanoseconds in the low word instead of the
  [NTP binary fraction](https://www.rfc-editor.org/rfc/rfc3550.html#section-4).
  For each matching report the receiver adds `fraction / 1e9 - fraction / 2**32`
  seconds to GStreamer's frame time. There is no fixed latency subtraction.
  Other or unknown versions retain standard timing.
- The console warns at 250 ms, hides the image and inhibits manual motion
  at 1,000 ms, and fails the stream after two seconds without usable frames.
  The sender and local checks use monotonic elapsed time after receipt.

The original `ugvsession` launcher opens WebRTC in a browser. The integrated viewer uses MediaMTX's RTSP output. The first GUI version used FFmpeg's default threading. [FFmpeg documents the extra delay from frame threading](https://ffmpeg.org/ffmpeg-codecs.html#Codec-Options). The FFmpeg fallback uses one decoder thread and one raw video output thread, requests low-delay decoding, limits startup probing, passes through the frame timing and flushes each frame to the background reader.

On 23 December 2026, a live comparison on the operator laptop matched identical frames in memory using monotonic timestamps. For 155 matching frames, the updated FFmpeg settings delivered the same frame a median **1.266 seconds earlier** than the first GUI decoder. The offscreen Qt monitor sustained 15 fps. Its median time from receiving a full RGB frame to completing the paint was 11 ms. These tests measure the improvement on the laptop. They exclude the physical display and cannot determine total camera-to-screen delay. No video was retained.

### Controls and feeds

On 23 December 2026, the offline suite checked both the rover policy and the console. With fresh sensor data, the simulated bridge accepted a command at age 499 ms and paused at 500 ms. A separate local relay test verified link loss, reconnection, standstill and the need for a new input. Live checks verified the camera, map, scan, pose, wheels, sonar, battery and Pi readings. The operator reported smoother driving after the timeout change. Physical stopping distance was not measured.

Run [both suites](../../docs/drive_controller.md#offline-checks) for controller changes. From `laptop/ugv02-console`, run the GUI tests without a display or a rover.

```bash
QT_QPA_PLATFORM=offscreen python3 -B -m unittest -v
```

The offline comparison uses the original teleop and serial bridge with an in-memory serial recorder. It compares targets, ramp states and outgoing motor data for all 36 pairs of drive inputs and their releases, plus rapid transitions. It uses this checkout by default. Set `UGV02_REPO_PATH` to compare against another checkout. These tests skip if the bridge source is missing. The video tests use local synthetic frames. The H.264 test uses FFmpeg with libx264 to check that a burst of just seven frames can start playback while the input pipe remains open.

## Build the single-file app

The source runs directly. To take a copy to another workstation, run these
commands from the root of a clean checkout. Python's `zipapp` includes
everything under the console folder, so keep local settings and virtual
environments outside that folder.

```bash
mkdir -p build
python3 -m zipapp laptop/ugv02-console -m console:main -c -o build/ugvconsole.pyz
python3 build/ugvconsole.pyz
```

The last command opens the simulator. The archive accepts `--missions` for the offline editor and `--live` for viewing. For direct control with the archive, run the compatibility pre-flight `ugvsession check` before `python3 build/ugvconsole.pyz --drive`. The destination workstation still needs the Python and host
dependencies above. Rebuild the archive after source updates. Close the
app while parked before replacing any copy in use.

## Try the offline simulation

1. On **Drive**, hold W for a second, then hold A. Watch the blue trail, yaw, proximity and commanded speeds change. The yellow-green arrow shows the pose. The sample image is a still. Expand the map or camera with the corner icon. Drag the map to pan, scroll to zoom and use the crosshair to fit the plan.
2. Release the key or stick to centre it. Press **Space** to stop and lock simulated motion. Click **Resume controls** to unlock. Unlike the terminal teleop, Space has an explicit function here. Leaving the window cancels active motion. Press Esc to close a panel or cancel a preview.
3. In **Session**, switch on **Front sonar obstruction**, then return to Drive. Forward commands show **Direction blocked**. Reverse remains available if the rear is clear. Open the chevron beside **Proximity** to inspect the simulated encoder counts, heading and individual flags. Try under-voltage and the pre-flight check. Use **Reset demo** to restore the starting data.
4. For the quick goal demo, open **Drive → Set goal** and select **nav2_test.txt**, then **Preview route**. The six targets come from [the checked-in mission](../../ugv_bot/src/ugv_bringup/missions/nav2_test.txt). Alternatively, click an open spot to stage one goal. Review it before previewing. Manual input is locked while the route runs. The preview uses straight segments. A wall can interrupt it because the demo has no Nav2 planner.
5. Select **Core + LiDAR** in **Session** to try the simpler launch. Drive shows a scan and wheel odometry. The map and goal features return with **SLAM + Nav2**.

### Manual commands

The stick chooses the same six profiles as [`wasd_teleop.py`](../../ugv_bot/src/ugv_bringup/ugv_bringup/wasd_teleop.py). The numbers below are **UGV02 Original** requests from [`constants.py`](../../ugv_bot/src/ugv_bringup/ugv_bringup/utils/constants.py).

| Keys | Direction on stick | Linear x | Steering offset |
| --- | --- | --- | --- |
| W / S | Up / down | +0.30 / −0.30 m/s | 0 |
| A / D | Upper left / upper right | +0.15 m/s | +0.10 / −0.10 m/s |
| Q / E | Left / right | 0 | +0.25 / −0.25 m/s |

Q and E request a one-sided pivot. The [serial bridge](../../ugv_bot/src/ugv_bringup/ugv_bringup/serial_bridge.py) performs the real wheel mixing. The sample model only approximates the resulting path. A half-metre move in the mock-up does not predict a hardware test.

## Standard launcher and GUI

The [standard launcher](../../laptop/ugvsession) remains available separately.

| Standard window | Integrated console |
|---|---|
| Launch and log | `--drive` starts or attaches to the shared console launch. **Session** lists the active nodes and connection events. Use `ugvsession stop` to end the launch. |
| ROS dashboard and Pi health | **Monitor** summarises proximity, power and health. **Sensors** and **Session** show details. Park before opening either tab. |
| WASD teleop | Hold a direction on **Monitor** in manual mode. Other velocity publishers inhibit this mode. |
| RViz | The GUI overlays laser hits and pose on the map. Use RViz for costmaps and detailed diagnostics. |
| Goals and missions | Use **Mission control** for onboard execution. **Take manual control** pauses the plan. Use **Session → Save map** to keep the map and pose graph together. |
| Camera | The GUI embeds RTSP over UDP or TCP. The standard browser uses WebRTC. |

## Files and checks

- [Operator guide](../../docs/operator_console.md) covers the daily operating procedure and troubleshooting.
- `console.py` handles startup, keys, pointer and window events. `ui.py`, `live_ui.py`, `instruments.py` and `paint.py` draw the interface.
- `drive_client.py` sends manual requests through `mission_client.py` to the installed [relay](../../ugv_bot/src/ugv_bringup/ugv_bringup/mission_relay.py). The rover's [drive policy](../../ugv_bot/src/ugv_bringup/ugv_bringup/drive_policy.py) applies to both manual and ROS motion.
- `live.py`, `ros_reader.py` and `host_reader.py` provide live data. `video.py` manages frame delivery and age. `video_sources.py` handles GStreamer and FFmpeg.
- `mission_client.py` and `mission_dock.py` handle the supervisor connection and live controls.
- `map_ui.py` handles map selection, starting pose and saving through the installed [map store](../../ugv_bot/src/ugv_bringup/ugv_bringup/map_store.py).
- `mission.py` reads and validates the text format. `mission_preview.py` models nominal motion, waits and playback. `mission_ui.py` and `mission_map.py` implement the editor and route canvas. The offline tests compare the bundled examples and preview constants with the checkout.
- `model.py` simulates the demo. `workshop.png` is an AI-generated sample still. [CAMERA.md](CAMERA.md) records its origin.
- Run the [offline checks](#controls-and-feeds) before changing the drive path. Park, save the map and stop the old launch before updating the rover controller and the console together.

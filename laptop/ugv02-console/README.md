# UGV02 console development

[Documentation index](../../docs/README.md) · [Simulator](#try-the-offline-simulation) · [Diagnostics](#timing-and-validation) · [Single-file build](#build-the-single-file-app)

Use [workstation setup](../../docs/laptop_setup.md#python-console-on-the-host)
to install Python and video dependencies. For driving, [daily commands](../../docs/operator_console.md#start-a-session),
[Explore](../../docs/operator_console.md#frontier-exploration) and
[missions](../../docs/operator_console.md#run-a-managed-mission), use the operator guide.

## Run from a checkout

From `laptop/ugv02-console`, run `python3 console.py` for the simulator
or add `--missions` for the editor. The live viewer (`--live`) is read-only
and requires a running rover launch. Use `../ugvsession drive` for the
shared console with pre-flight. The launcher uses `UGV_HOST`, `UGV_USER`
and `UGV_REPO`. SSH needs a known host and an unlocked agent.
Keep the console and [installed Pi package](../../docs/operations.md#7-updating-the-rover-software)
on matching protocol 4 builds.

## Try the offline simulation

1. On **Drive**, hold W for a second, then hold A. Watch the blue trail, yaw, proximity and commanded speeds change. The yellow-green arrow shows the pose. The sample image is a still. Expand the map or camera with the corner icon. Drag the map to pan, scroll to zoom and use the crosshair to fit the plan.
2. Release the key or stick to centre it. Press **Space** to stop and lock simulated motion. Click **Resume controls** to unlock. Unlike the terminal teleop, Space has an explicit function here. Leaving the window cancels active motion. Press Esc to close a panel or cancel a preview.
3. In **Session**, switch on **Front sonar obstruction**, then return to Drive. Forward commands show **Direction blocked**. Reverse remains available if the rear is clear. Open the chevron beside **Proximity** to inspect the simulated encoder counts, heading and individual flags. Try under-voltage and the pre-flight check. Use **Reset demo** to restore the starting data.
4. For the quick goal demo, open **Drive → Set goal** and select **nav2_test.txt**, then **Preview route**. The six targets come from [the checked-in mission](../../ugv_bot/src/ugv_bringup/missions/nav2_test.txt). Alternatively, click an open spot to stage one goal. Review it before previewing. Manual input is locked while the route runs. The preview uses straight segments. A wall can interrupt it because the demo has no Nav2 planner.
5. Select **Core + LiDAR** in **Session** to try the simpler launch. Drive shows a scan and wheel odometry. The map and goal features return with **SLAM + Nav2**.

The simulator approximates the [six manual inputs](../../docs/operator_console.md#drive-and-stop).
Its path cannot predict stopping distance or clearance on a real chassis.
See the [mission preview limits](../../docs/operator_console.md#understand-the-estimates).

### Camera sample

The simulator displays [workshop.png](workshop.png), a sample still
generated with ImageGen. Qt scales it for display. The [portable build](#build-the-single-file-app)
includes the same image. Camera-only mode can check RTSP while disabling
simulated motion. Use the [parked camera test](../../docs/operator_console.md#check-camera-delay-while-parked)
to evaluate live timing.

## Shared files and configuration

Keep the checkout together. The console links to the rover profile, robot
description, protection settings and stop-distance code. The archive bundles
these files. Simulated rays use [URDF sensor origins](../../docs/hardware_guide.md#2-physical-layout).
The host reader uses the local `ugv_dashboard` entry in `rover_params.yaml`
for the UPS bus and address. Simulation uses a [local profile library](../../docs/hardware_profiles.md#storage-and-launch-behaviour).

[gui_params.yaml](gui_params.yaml) controls laptop video thresholds,
timing indicators, stick dead zone, battery and side warnings, and demo
clearances. Restart the app or rebuild the archive after changes. See
[configuration and protection](../../docs/drive_controller.md#configuration-and-protection)
for the division between Pi and laptop settings.

### Frontier preview

Update the console and [rebuild the Pi package](../../docs/operations.md#7-updating-the-rover-software)
together. The Pi now computes the [manual mapping overlay](../../docs/operator_console.md#frontier-preview).
The read-only ROS observer relays `/ugv/frontiers` over the existing connection.
The panel matches hints to the displayed grid stamp and session mode and draws
at most 4,096 edge points. A read-only viewer can see the same hints. Hiding
the layer is local to the window.

See the [Pi selection rules](../../docs/drive_controller.md#frontier-exploration)
and the [frontier display legend](../../docs/operator_console.md#frontier-preview).

## Live data path

1. `ros_reader.py` runs temporarily in the existing `ugv_brain` container via SSH. It subscribes to ROS 2 Jazzy telemetry, wheel and filtered odometry, IMU, proximity, clearance, scan, map and command topics. The local-to-rover subscriber avoids intermittent laptop DDS discovery. It sends snapshots at up to 5 Hz, plus the compressed occupancy grid on new messages. Scan projection uses the actual static laser transform and the available map or odometry transforms. The console avoids overlaying scans in the wrong frame.
2. `host_reader.py` runs under the Pi login. It samples the existing `utilities/rover_health.sh`, Linux counters and the UPS monitor every two seconds. The INA219 calibration register read zero during the December test. The reader leaves it untouched and derives signed current from the shunt voltage using the 0.01 Ω shunt and computes signed watts. Negative is the observed shunt polarity. Charging direction has not been independently verified. Battery percentages are approximate linear estimates from 9.0 to 12.6 V.
3. `video.py` receives the [MediaMTX stream](../../docs/operations.md#camera-server-settings). Only the latest decoded frame waits for Qt. No video is recorded. See [camera delay](#camera-delay).
4. `live.py` owns two SSH processes, independent expiry and retries. No reader files are installed on the Pi. A lifetime signal keeps the readers alive while the viewer is present. They exit on EOF or after a missing heartbeat. Sensor values expire independently, typically after 1.5 seconds, host data after 6 seconds, and maps after 10 seconds. The monitor also rejects obviously delayed transport packets. Keep chrony synchronised on both machines. Arrival times cannot prove a physical sensor is functioning.

Each live panel uses live data only. Missing feeds expire independently.

## Timing and validation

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

The [decoder comparison](../../docs/development_history.md#2026-12-23)
records the live timing results and measurement limits.

### Controls and feeds

Use the [offline checks](../../docs/drive_controller.md#offline-checks) for
the controller, launcher and console. To focus on map and mission changes
from this directory, run the following without a display or rover.

```bash
QT_QPA_PLATFORM=offscreen python3 -B -m unittest test_map_ui test_frontiers test_mission_control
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
[dependencies](../../docs/laptop_setup.md#python-console-on-the-host). Rebuild the archive after source updates. Close the
app while parked before replacing any copy in use.

## Files and checks

- `console.py` handles startup, keys, pointer and window events. `ui.py`, `live_ui.py`, `instruments.py` and `paint.py` draw the interface.
- `drive_client.py` sends manual requests through `mission_client.py` to the installed [relay](../../ugv_bot/src/ugv_bringup/ugv_bringup/mission_relay.py). The rover's [drive policy](../../ugv_bot/src/ugv_bringup/ugv_bringup/drive_policy.py) applies to both manual and ROS motion.
- `live.py`, `ros_reader.py` and `host_reader.py` provide live data. `video.py` manages frame delivery and age. `video_sources.py` handles GStreamer and FFmpeg.
- `mission_client.py` and `mission_dock.py` handle the supervisor connection and live controls.
- `map_ui.py` handles map selection, starting pose and saving through the installed [map store](../../ugv_bot/src/ugv_bringup/ugv_bringup/map_store.py).
- `mission.py` reads and validates the text format. `mission_preview.py` models nominal motion, waits and playback. `mission_ui.py` and `mission_map.py` implement the editor and route canvas. The offline tests compare the bundled examples and preview constants with the checkout.
- `model.py` simulates the demo with the [sample camera image](#camera-sample).
- Run the [offline checks](#controls-and-feeds) before changing the drive path. Park, save the map and stop the old launch before updating the rover controller and the console together.

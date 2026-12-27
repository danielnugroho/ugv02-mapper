# UGV02 Development History

What changed, when, and why — so decisions are not re-litigated and lessons
are not re-learned. Newest at the bottom of each phase. Add a dated line here
whenever you change behaviour, calibration, hardware or the workflow.

---

## Phase 1 — Platform and teleoperation (Jan 2026)

- Raspberry Pi 5 + Waveshare UGV02 chassis over UART (JSON, 115200).
  ROS 2 Jazzy in Docker (`ugv_brain`), host networking.
- chrony time sync; RViz on the operator laptop.
- 2026-01-24: separate UPS module (3S) for the Pi; dashboard shows both batteries.
- 2026-01-25: robust `wasd_teleop` — drains the key buffer and acts only on the
  last key (no lag from auto-repeat). Bluetooth, HDMI and (then) onboard WiFi
  disabled for power; power-consumption audit.
- 2026-01-26: directory simplified; odometry/TF published for RViz.
- 2026-01-31: RPLidar C1 for obstacle avoidance; LiDAR on the dashboard;
  Dockerfile bakes in drivers; `piwake` RTC wake alarms.

## Phase 2 — Sensor fusion and calibration (Feb 2026)

- 2026-02-04: I2C bus for INA219 (battery) and BNO085 (IMU). Odometry
  `dist_scale` 0.001 → 0.01 (factory value reported ~8 % of real distance);
  `wheel_base` 0.185 → 0.175. EKF (robot_localization) introduced.
- 2026-02-07: odometry recalibrated; `straight_test` and `square_test`;
  heading-hold (EKF yaw rate) for straight driving. Jerkiness in square tests.
- 2026-02-09: jerkiness root cause — **manual teleop was publishing at the same
  time as the autonomous driver**. Rule: one `/cmd_vel` source at a time.
  `mission_executor` added.
- Feb 2026 (wiring rev 2.0): ultrasonics rewired to GPIO26/19 and 6/13 and
  moved from 5 V to the 3.3 V bus, after a 5 V-powered sensor failed.
- 2026-02-14: SLAM working. Key lesson: **SLAM leads, odometry follows** —
  fuse only odometry *velocities* in the EKF, never x/y. Magnetometer removed
  from fusion (motor interference caused crabbing). Teleop + EKF + SLAM +
  missions all working.
- 2026-02-16: responsiveness — EKF/TF 30 → 20 Hz; LiDAR scans decimated ×2 for SLAM.
- 2026-02-18: codebase refactor (constants.py as single source of truth,
  rover_params.yaml for calibration). BNO085 glitches fixed by I2C 400 → 100 kHz
  and IMU node re-init logic. virtual_bumper max range 2 → 4 m.
- 2026-02-21a: real-time coordinates on the dashboard (SLAM + odom); velocity
  ramping in serial_bridge.
- 2026-02-21b: SD card backed up; Nav2 installed (Dockerfile). Auto missions
  browned out near the end of runs.

## Phase 3 — Autonomous navigation (late Feb 2026)

- 2026-02-22: brownouts traced to **pivot turns**; serial_bridge converts all
  pure rotations into one-sided pivots. mission_executor had grown bloated →
  reverted to simple Nav2 goal commands; plan to rewrite it.
- 2026-02-23: serial_bridge simplified; Nav2 tuning; waypoint missions work,
  almost no brownouts.
- 2026-02-24: wall inflation cost added; rover still cut corners / hugged walls.
- 2026-02-25: shorter RPP lookahead → less oscillation, no wall hugging. Still
  stuck in narrow corridors (recovery weak). Chassis limits acknowledged.
- 2026-02-28: tighter arc turns, better recovery (custom BT without Spin:
  BackUp wrapped in ForceSuccess, retries 4), less zig-zag; **3 h of tests
  without a brownout**. Ultrasonics angled more toward the front.
- 2026-03-18: v1.0.0 published to GitHub (`ugv02-mapper`) with System
  Documentation v2.0, node graph v5, wiring reference rev 2.0.

## Dormant (Mar – Nov 2026)

Rover unused for ~9 months. Its OS ended up on Debian 13 (trixie); the
operator laptop was replaced with a fresh Ubuntu 26.04 machine (ROS 2 Lyrical,
no previous ROS setup).

## Phase 4 — Revival and workstation independence (Nov 2026)

2026-11-29 (second session, desktop workstation):

- Desktop set up per `laptop_setup.md` and verified live (23 core topics,
  zero-velocity teleop to `/cmd_vel`, RViz).
- Camera "stream not found" after switching core → SLAM: the core launch had
  been ended by closing its window, which killed mediamtx but orphaned its
  `mtxrpicam` helper; the helper kept the IMX296, so the new mediamtx failed
  `Camera.acquire()` every 5 s. `ugvsession` now kills such leftovers in
  `check`/`stop`. The orphan stays as a zombie (container PID 1 is `tail`,
  which never reaps); harmless.
- Documented how to update a workstation's clone (`laptop_setup.md` §7) and
  GitHub login for pushing (`gh auth login` + `gh auth setup-git`).

2026-11-29 (one session, with Claude Code):

- Rover found healthy: ESP32 JSON OK (chassis 12.32 V), I2C 0x41/0x4A, LiDAR,
  camera, clock synced. Container `ugv_brain` had exited 8 months earlier.
- `/dev/rplidar` missing → udev rule reinstalled. **The unscoped
  `udevadm trigger` used for that removed `/dev/gpiochip4`**, and
  virtual_bumper crashed ("can not open gpiochip") once the container was
  recreated. Fixed with `udevadm trigger --action=add --subsystem-match=gpio`;
  all docs now use scoped triggers.
- Laptop: Distrobox `ugv-dev` (Jazzy) instead of native Lyrical (cross-distro
  ROS is unsupported); `.bashrc` sources the distro that exists; ufw opened for
  DDS from the LAN; RViz layout with odometry covariance drawing off (1e6
  variances drew a km-sized ellipsoid).
- Git: local folder made a working copy of GitHub (code was byte-identical,
  GitHub had newer docs). Rover now runs from a pull-only clone
  `~/ugv02-mapper`; container recreated from it (old Feb crash dumps, ~3.2 GB,
  discarded; shell history backed up to `~/ugv_brain_backup/`; old folder kept
  as `~/ugv_bot.pre-git`).
- Docs: README links fixed; calibration and mission-executor guides published
  and corrected against the code (arc speed 0.15, `G:` command, real mission
  files); `docker compose` v2 everywhere.
- From shell history, the historical operator setup was ~8 windows (SLAM launch,
  teleop, dashboard, Nav2-goal shell, RViz, camera, power/WiFi/htop monitors).
  Recreated as `laptop/ugvsession` + `laptop/ugv02_nav.rviz` +
  `utilities/rover_health.sh`.
- **Measured: Pi under-voltage under SLAM + Nav2** (5 V rail 4.68 V,
  `throttled=0x50005`, CPU capped 1000 MHz). Power upgrade is now the top
  hardware item.
- Found: internal WiFi re-enabled (wlan0) alongside the USB dongle (wlan1);
  dongle reports as TL-WN722N v2/v3. `utilities/test_sensors.py` still uses
  the Jan-2026 pins.
- Corrected teleop keys in the docs: Q/E are pivots (not quit), release = stop,
  Ctrl+C quits.
- Knowledge base written: `CLAUDE.md`, `docs/README.md`,
  `system_documentation.md` (v3.0, replaces the docx), `hardware_guide.md`,
  `operations.md`, this file, `roadmap.md`.
- Image refresh: rebuilt `ugv_bot:latest` with current Jazzy packages —
  slam_toolbox 2.8.3 → 2.8.5, navigation2 1.3.10 → 1.3.14,
  robot_localization 3.8.3 → 3.8.4 (old image kept as `ugv_bot:2026-02`).
  The unpinned pip install pulled Adafruit-Blinka 10.4 and broke
  `bno085_imu` (needs `gpiod`); Adafruit packages now pinned to the Feb set.
  Verified on the rover: no node deaths, IMU 50 Hz, both ultrasonics live,
  SLAM + all Nav2 servers active, power 4.98 V / not throttled.
- New launch argument `slam_precise_motion_check` (slam_toolbox
  `check_min_dist_and_heading_precisely`, fixes in-place turns not updating
  the map). Default false pending an A/B mapping test.
- Found: Ctrl+C shutdowns escalate to SIGTERM and `sllidar_node` writes core
  dumps (7 more today); docs said map_update_interval 3 s, config is 1 s.

## Phase 5 — Integrated operator console (December 2026)

### 2026-12-23

- The [Python console](operator_console.md) brings the
  camera, map, telemetry, Pi health and manual drive into one window. The
  standard `ugvsession` workflow and installed ROS package are unchanged.
- Restored the rover's tuned teleop commands. The initial GUI reduced
  speeds and cleared the ramps on turns and release. Normal changes now
  use the stock bridge. Replaying all 36 ordered key pairs and releases
  produced matching motor commands in the offline comparison.
- Separated a temporary pause from disarming. Removed idle disarming and
  kept late packets from hiding the original stop reason. Increased the
  command timeout from 250 to 500 ms after repeated pauses. Local sensor
  freshness remains 450 ms. The operator reported smoother driving.
- Reduced FFmpeg frame buffering. Across 155 matching live frames, the
  revised decoder delivered frames a median 1.266 s earlier than the
  original GUI decoder. Kept RTSP over TCP at 15 fps. This comparison
  measures the change on the laptop and excludes the physical display.
- Added the [console source and tests](../laptop/ugv02-console/README.md),
  simulated previews and setup instructions to the repository. The
  [printable driving reference](UGV02-driving-reference.pdf) covers
  controls and recovery. Drive tests now use the serial bridge in this checkout.

### 2026-12-23 — Unified rover controller

- Installed the [shared drive controller](drive_controller.md) in
  `ugv_bringup`. The GUI no longer uploads a temporary motor bridge.
  Manual and ROS modes both enforce command expiry, stale sensor stops,
  power checks and exclusive control. The Pi reads its own active power
  flags regardless of laptop telemetry.
- Split the safety inputs. The old ultrasonic node always published rear
  clear, which could overwrite a LiDAR block. Only the bridge now publishes
  combined flags. ROS velocity commands expire after 500 ms.
- Preserved the existing calibration. Compared 4,451 simulated UART frames
  against the previous bridge and exercised both modes in an isolated ROS
  Jazzy environment with simulated sensors and a serial recorder.
- Kept Pi low-voltage, frequency cap and throttling warnings visible on
  the dashboard without interrupting drive. The chassis battery, active
  temperature limit and missing health data still trigger protective stops.

### 2026-12-23 — GUI launcher shortcuts

- Added `ugvsession gui drive` with pre-flight and `ugvsession gui live` for
  read-only monitoring. Both open a single console window on the workstation.
  Updated the [A4 quick guide](UGV02-driving-reference.pdf) with both commands and the shutdown sequence.

### 2026-12-23 — Mission editor and offline simulation

- Added `ugvsession gui` and `ugvsession gui missions` for offline use.
  The [editor](operator_console.md#plan-and-test-a-mission) opens text plans,
  checks them and previews straight moves, forward arcs, waits and schematic
  goals. Radio loss is selectable per file and defaults to supervised.
- Opening Missions from the manual console locks drive. Radio-loss tests run
  locally. The rover controller, calibration and ROS executor are unchanged.

### 2026-12-24 — Managed missions and Nav2

- Added `ugvsession gui missions --live`, a dedicated launch and an onboard
  supervisor with separate upload and start, pause, resume, continue, skip
  and abort. Plans default to supervised radio loss and pause on failure.
- Kept the existing drive checks, calibrated speed selection and Nav2
  configuration. Tested in an isolated Jazzy container with synthetic
  telemetry and in-memory motors. Physical trials are pending.

### 2026-12-24 — M3.5 manual and mission handover

- Both live control commands share one operator connection and launch.
  [Switch control](operator_console.md#switch-control-without-losing-the-map)
  without restarting SLAM. A takeover stops movement, waits for navigation
  cancellation and fresh wheel standstill, then leaves manual drive locked.
- The rover excludes manual repositioning from relative progress. Returning
  to mission control requires an explicit decision. The original manual
  profiles, command deadlines, motor ramps and Nav2 tuning are unchanged.
- Console protocol 2 requires the matching laptop and Pi packages.
  Isolated Jazzy checks cover a manual reverse during a live Nav2 goal,
  replan and completion, and a separate simulated obstacle detour.
- Removed the duplicate Mission editor shortcut and its divider. The
  **Missions** tab now receives clicks from Monitor, Sensors and Session.

### 2026-12-24 — Five daily workstation commands

- Use `ugvsession sim`, `drive`, `live`, `status` and `stop`. Drive runs
  pre-flight automatically and opens the shared console. Open **Missions**
  to plan or follow a run, then **Mission control** to run a plan.
- Kept the [older shortcuts and terminal tools](laptop_setup.md#compatibility-and-terminal-tools)
  and added offline launcher tests. Updated the guides and printable reference.

### 2026-12-24 — Nav2 steering

- Converted the path controller's yaw rate to a per-wheel speed offset
  [on the rover](drive_controller.md#steering-on-a-nav2-goal). Added a
  separate steering gain. Manual driving, relative steps, acceleration
  limits and the motor writer retain their existing calibration.
- Updated the isolated Nav2 test to use wheel separation for yaw and
  publish raw wheel odometry. Added motor frame and drive policy tests.

### 2026-12-24 — Hardware profiles

- Preserved the tuning from `617fa67` as **UGV02 Original**. Added the
  [Hardware tab](hardware_profiles.md) for simulation, per-rover storage,
  validation, import, export and explicit next-launch selection.
- The SLAM launch shares one snapshot across manual drive, mission steps,
  wheel odometry and Nav2. Existing protections remain on the rover.
- Added profile, GUI and handover tests. Compared 1,196 relative mission
  motor frames against the previous build with identical output.

### 2026-12-25 — Camera latency and manual driving

- Reproduced growing delay with a synthetic H.264 stream and slow Qt
  rendering. The background reader now keeps a single pending frame.
  The initial [console](operator_console.md#camera-and-map) tried UDP first,
  reported skipped frames and distinguished sender timing from local age.
- Added a 250 ms warning and a 500 ms manual pause. The onboard command
  lease, safety sensors, mission policy and browser viewer are unchanged.
- Reduced the [MediaMTX template](operations.md#camera-server-settings)
  to 128 queued packets and one IDR per second on the camera path. The
  deployed configuration lives outside the Pi checkout.
- Tested both receivers and transports with a synthetic loopback camera.
  During a 900 ms GUI interruption the UDP receiver skipped 13 pending
  frames. TCP with a simulated 1.25 s sender delay triggered stale video
  despite continuous 15 fps delivery.

### 2026-12-25 — Live camera timing correction

- On the rover, MediaMTX v1.9.3 reported about 630 ms of delay even to a
  client on the Pi itself. Its [RTCP sender](https://github.com/bluenviron/gortsplib/blob/v4.11.1/pkg/rtcpsender/rtcpsender.go)
  encodes nanoseconds in the NTP fraction field. The console now checks
  the server version over the existing host connection and corrects each
  report for v1.9.3. The 500 ms manual pause threshold is unchanged.
- UDP had decoded frame gaps up to 3.69 s with the deployed four-second
  keyframe interval. Default to TCP, retain UDP as a startup fallback and
  skip isolated frames missing timing after synchronisation. The last
  verified frame continues to age.
- In a 65 s read-only run against the rover with map and telemetry, the
  offscreen console saw no stale or timing faults. Median sender age at Qt
  receipt was 18 ms. The longest frame gap was 462 ms. This excludes
  capture, encoding before MediaMTX timestamps and physical display delay.
  The Pi still used its original camera settings. No motor commands were sent.

### 2026-12-25 — 10 fps camera and one-second video pause

- Set the camera path to 10 fps and 670 kbps at 320 × 240 in the template
  and the Pi's mounted configuration. A 10-frame IDR interval gives one
  refresh per second. The Pi's global write queue was left at 512.
- The console warns at 250 ms and pauses manual drive at 1,000 ms of
  measured video age. The 500 ms motor command deadline, 450 ms sensor
  check and two-second video outage timeout are unchanged.
- Verified 10.0 fps, 667.8 kbps of H.264 RTP payload and 10 keyframes
  over 10.1 seconds in a temporary Pi loopback session. The camera test
  left ROS and the motors untouched. Offline tests cover continued input
  at 999 ms and a brake request at 1,000 ms with a fresh command link.

### 2026-12-25 — Long drive SLAM backlog

- The previous drive log contained 343 synchronous mapper queue warnings.
  The first appeared 26.8 minutes into the launch. The largest reported
  backlog was 44 waiting scans at 44.6 minutes. This confirms that the
  mapper fell behind. The log alone cannot separate grid rebuilds, loop
  closures and other possible contributors to the load.
- Changed the synchronous mapper's grid refresh target from 1 to 3 seconds
  and minimum travel distance from 5 to 10 cm. Kept the 5 cm grid, 0.08 rad
  heading setting, scan throttle, LiDAR safety path and drive policies.
- Added [SLAM performance](operator_console.md#slam-performance) to the
  console and a local numeric CSV. The Pi observer measures scan and pose
  timing and counts transform fallbacks and SLAM queue warnings.
- Tested on the Pi without starting the rover launch. With 120 identical
  synthetic inputs per trial at 10 Hz and 3 cm of travel per scan, the
  installed SLAM Toolbox 2.8.5 published 59 poses with the old parameters
  and 30 with the new ones. Median grid intervals were 1.001 and 3.001 s
  respectively. Both grids used 5 cm cells. A separate observer test
  detected an injected 1.35 s pose delay and two queue warnings. These
  short tests leave sustained performance and corner accuracy to be
  checked on the next long drive.

### 2026-12-25 — Restore the requested tab after a control link interruption

- Reproduced a handover where the strip showed the confirmed control mode
  but the previous tab stayed open. The same interruption affected the
  pre-video, video and SLAM builds.
- The laptop remembers the requested view for the same plan revision
  through a reconnect. Confirmation opens Monitor or Missions once. A
  different plan or an unconfirmed switch leaves the tab alone. The
  console sends no second handover, arm or mission resume request.
- Tested both directions with simulated rover feedback, including delayed
  confirmation, repeated disconnects and rejoining a different plan.
  See the [handover guide](operator_console.md#switch-control-without-losing-the-map).

### 2026-12-26 — Pi Wi-Fi and command timeouts

- The Pi logged 35 manual **Command timed out** stops in six bursts about
  23 seconds apart. Later monitoring showed `wlan0` starting a scan every
  22.8 seconds. Each scan lasted about 4.7 seconds.
- Pinning the current 2.4 GHz radio in NetworkManager removed the roaming
  scan setting, but four scans still ran in 110 seconds. The Pi's
  `wpa_supplicant` trace showed access-point steering requests triggering
  a new scan when cached candidates did not match.
- Kept the BSSID pin and disabled BSS Transition Management on this
  profile with a [Pi dispatcher script](operations.md#pi-wi-fi-and-command-timeouts).
  Verified that reconnecting applied both settings. No scans or disconnects
  occurred in 102 seconds of monitoring or in 125 seconds after reconnecting.
- In separate 69-second tests a Qt client echoed dummy timestamps over SSH
  and Docker every 50 ms. With the pin alone, the last valid timestamp
  reached 3.4 seconds of age after a missed deadline during a scan.
  With steering disabled, peak age was 200 ms and 250 ms after reconnecting.
  Both runs stayed within 500 ms. These stationary tests ran with ROS
  stopped and sent no motor commands.
- The operator reported no interruptions during the follow-up drive with
  both Wi-Fi settings active. The drive and video deadlines remained at
  500 ms and 1,000 ms respectively.

### 2026-12-26 — Configurable obstacle stop distances

- The sensor nodes and the drive controller now share [three limits](drive_controller.md#stop-distances)
  in `rover_params.yaml`. Either front sonar blocks at or below 15 cm.
  LiDAR blocks below 30 cm in front and below 15 cm behind. The scanner
  sits about 15 cm behind the sonars.
- The console shows the Pi's active values under **Hardware → Protection**.
  The offline simulator uses the local configuration.
- Checked the boundaries and a second configuration with synthetic scans,
  simulated sonar and a fake serial port in an isolated ROS Jazzy container.
  Physical stopping distances still need verification.

### 2026-12-26 — Mission speed limits and hardware settings

- Unified the preview, terminal executor and managed missions. Each
  straight leg uses its direction's profile speed, capped by `S` and
  the approach speed. The editor starts new speed steps at the profile's
  forward speed and warns when a request is limited. Terminal scripts
  accept trailing comments and fail to load on invalid speed values.
- Centralised [rover protections and device settings](drive_controller.md#configuration-and-protection)
  in `rover_params.yaml` and laptop preferences in `gui_params.yaml`.
  Core and EKF launches now share SLAM's selected chassis calibration.
  **Hardware → Protection** displays the Pi's active settings.
- Corrected the [sonar line](hardware_guide.md#2-physical-layout) to 15 cm
  ahead of the LiDAR centre. Kept the existing laser transform. Simulated
  ranges now start at the joint origins in the robot description.
- Preserved the one-sided pivot mixer. All 4,451 serial frames from the
  transition and rapid-input replays matched `1ce2a35` byte for byte.
  Both runs included 18 small opposing commands during transitions.
  Tested alternative limits in an isolated ROS Jazzy build with simulated
  sensors and UART. The image lacked Nav2, so the SLAM launch description
  check used a substitute for its parameter loader.

### 2026-12-26 — Nav2 recovery handover

- Four managed goals paused with **Other velocity source** within 28–47 ms
  of Nav2 starting backup. Reproduced the pause on the original bridge
  with Jazzy Nav2, a synthetic scan and an in-memory serial port.
- Added a [standstill check between Nav2 controllers](drive_controller.md#nav2-recovery-handover).
  Early commands are discarded. The same simulated mission then stopped,
  reversed, stopped and continued to the original goal. With a simulated
  rear wall, Nav2 rejected the backup and replanned once the path ahead
  cleared.
- Replayed 72 handovers through the motor mixer with 5–10 Hz commands and
  50–200 ms of simulated delay in wheel feedback. The original profile
  took 12 motor writes to ramp down from 0.30 m/s forward and six from
  0.15 m/s in reverse. Physical testing remains outstanding.

### 2026-12-26 — Saved maps and initial pose

- Added [New map, Continue mapping and Localisation only](operator_console.md#choose-a-map)
  to fresh console launches. The operator sets position and heading on the
  saved map or selects the original start. Reconnecting preserves the session.
- Added **Session → Save map** for parked, disarmed mapping sessions.
  The Pi stores each occupancy grid with its SLAM graph in the persistent
  source mount. Each save uses a new name and leaves older versions intact.
- Verified both reload modes with Jazzy SLAM Toolbox 2.8.5 and simulated
  LiDAR, odometry and wheel status. Checked initial position, heading,
  tracking after motion, the save interlock and preservation of the source
  files. Physical mapping and localisation tests are still pending.

### 2026-12-26 — Manual control and dashboard rendering

- During a five-second burst of eight manual timeouts, the laptop GUI
  thread used about 94% of one core. Status kept arriving near 20 Hz,
  while relay counters suggested only about five outgoing writes per
  second. The original session lacked individual paint timings.
- Made camera updates local to the visible video panel and reused
  unchanged map and instrument drawings. The same Qt thread now checks
  manual input before dashboard work. Kept the 500 ms command deadline
  and added [manual timing measurements](operator_console.md#manual-control-timing)
  to the existing session CSV.
- Compared with `ae194f5` using an offscreen keyboard drive, synthetic
  10 fps video and changing sensor data. In a five-second sample, GUI
  thread CPU fell from 49% to 32% of one core. In separate five-second
  tests with full redraws forced to take at least 100 or 130 ms, the
  previous build paused seven times at each setting. The updated build
  had no timeouts in either run. Physical driving still needs verification.

### 2026-12-26 — Saved map management

- Added [Rename and Delete](operator_console.md#rename-or-delete-a-saved-map)
  to both saved-map modes before launch. The Pi checks the previewed
  snapshot and serialises changes with startup. Deletion requires confirmation.
- Verified with temporary maps that both modes reload renamed snapshots,
  stale requests cannot affect a replacement map, and unrelated files
  survive. Offscreen GUI tests cover cancellation and interrupted requests.

### 2026-12-27 — Frontier preview for manual mapping

- Added [frontiers and ranked viewpoints](operator_console.md#frontier-preview)
  to both sizes of the live map in manual mapping sessions. The console
  uses the existing telemetry. All driving and Nav2 behaviour is unchanged.
- Moved grid analysis into one laptop process after an offscreen keyboard
  test showed that a Python worker thread could delay manual input. Synthetic
  maps cover narrower passages, disconnected areas, rotated origins and
  stale updates. The operator confirmed the suggestions worked during a drive.

### 2026-12-27 — Supervised frontier exploration

- Moved frontier detection and ranking to one worker on the Pi. The laptop
  displays matching results during manual mapping and supervised exploration.
- Added [Explore](operator_console.md#supervised-exploration) to mission
  control. The Pi checks short forward paths and a mapped route back to the
  start. Exploration always requires supervision. Normal waypoint missions
  retain their own radio, failure and recovery policies.
- Tested with synthetic grids, the offscreen console and real Jazzy Nav2
  servers in an isolated simulation. The first controller command can arrive
  before path acceptance. The bridge discards that early command. Physical
  verification of the onboard detector and autonomous motion remains open.

### 2026-12-27 — Antenna reflections and indoor exploration clearance

- Investigated **Low clearance** on a live map. Close LiDAR returns matched
  occupied cells at previous rover positions. The external Wi-Fi antenna
  stayed in place. The running SLAM Toolbox 2.8.5 node exposed no
  `min_laser_range` setting.
- Added [filtered scans for SLAM](drive_controller.md#stop-distances)
  below 12 cm. Kept the original scan for drive protection, the local
  costmap and display. Set exploration clearance to 30 cm for the original
  chassis and tightened the path deviation limit to 7 cm.
- Simulated the antenna in a room. The first stationary grid had an
  unseen patch. The console now distinguishes **Unmapped nearby** from
  **Low clearance**. After a short pass the floor was mapped without a
  trail of false obstacles. Physical testing of the changes remains open.

### 2026-12-27 — Right-angle turns and reverse exploration

- Live scan pairs confirmed the antenna filter was removing the close
  returns. After a Nav2 startup timeout and a relaunch, the rover reached
  a frontier. On a later attempt Nav2 found three paths. One failed the
  clearance check and the other two exceeded the former 45° turn limit.
- Raised the [exploration turn limit](drive_controller.md#supervised-frontier-exploration)
  to 90° inclusive. Explore checks forward options first, then permits a
  checked reverse leg at up to 0.15 m/s by default. Each leg ends with
  a stop and a new map check. The original 30 cm clearance and one-sided
  pivot protection remain in place.
- An angled reverse start in simulation produced a brief forward pivot.
  Reverse exploration now keeps steering straight through the low-speed
  part of the ramp. Isolated Nav2 tests verified reverse wheel direction,
  rear obstruction and link loss. Physical testing of this change is pending.

### 2026-12-27 — Adaptive exploration tracking

- During a live turn the path still passed its clearance check, but the
  rover centre moved over 7 cm from the path and Explore paused. The old
  message combined tracking error and a blocked route.
- Added [adaptive tracking](drive_controller.md#supervised-frontier-exploration)
  on forward and reverse legs. The Pi measures distance to path segments
  and allows 7–20 cm based on extra mapped space. The 30 cm clearance
  and one-sided pivot protection are unchanged. The console now reports
  the error and limit separately from a loss of route clearance.
- On the same simulated open turn, the fixed limit paused the run.
  Adaptive tracking allowed a peak error of about 14 cm and both legs
  completed. Physical verification is pending.

### 2026-12-27 — Shorter exploration legs before a blockage

- After five successful drives, Explore rejected six proposed paths for
  clearance near their ends. Three failed only at the final Nav2 point.
- [Explore](drive_controller.md#supervised-frontier-exploration) now sends
  only the continuous clear section from the rover, up to 1.50 m by
  default. It stops and plans again on a fresh map. A new obstruction
  on an active leg still causes a pause for operator intervention.
- Offline replay found first legs of 1.44–1.48 m on all six paths. An isolated
  Nav2 test verified the shortened drive, standstill and reassessment.
  Physical testing of this change is pending.

### 2026-12-27 — Fewer manual interventions during Explore

- Two shortened legs completed on the rover. Three drives exceeded their
  tracking limits. On one reverse start the previous selection excluded
  two nearly straight paths because their endpoints were near old stops.
- [Explore](operator_console.md#supervised-exploration) now prefers new
  ground and gentler starts. It can shorten a leg near an earlier stop
  or revisit familiar floor. Replaying the recorded plans selected a
  1.02 m reverse leg ending 64 cm from the nearest old stop. The initial
  turn estimate dropped from about 85° to 3°.
- After a tracking error alone, Explore can brake and replan up to
  three times on fresh maps. Isolated Nav2 tests verified continuation
  after one simulated slip and a pause after repeated slips. The
  clearance, tracking and pivot limits are unchanged. Physical testing
  of this change is pending.

### 2026-12-27 — Explore route choice and SLAM arrival checks

- Three supervised runs confirmed automatic replanning after a tracking
  error. They also showed repeated trips between familiar stops and six
  reverse legs where Nav2 reported success outside Explore's arrival limit.
- [Explore](drive_controller.md#supervised-frontier-exploration) now ranks
  new destinations ahead of revisits in both directions. Replaying the
  46 recorded decisions independently changed seven selections from a
  familiar forward route to a new checked reverse route.
- Nav2 now uses the latest SLAM correction for the checked endpoint.
  Explore verifies [arrival](drive_controller.md#supervised-frontier-exploration)
  after standstill. With the original recorded trajectories, three of the
  six short finishes were inside the limit on the first settled map.
  In an isolated Nav2 test, a 12 cm correction during reverse travel
  reproduced the short finish with the old timestamp. The updated leg
  finished within 24 cm of the same target.
- A velocity conflict coincided with cancellation. The bridge now drops
  a delayed pre-brake command from the expected controller while cancelling
  an off-course leg. Tests verified that a second writer or motion sent
  after braking still raises a conflict. Physical verification is pending.

### 2026-12-27 — Nav2 frontier goals and straight recovery

- [Explore](operator_console.md#supervised-exploration) now sends each
  forward destination through the same Nav2 navigator as `G`. Nav2 can
  replan while moving. The initial turn limit applies to goal selection.
  The Pi checks mapped clearance, a connected exit and settled SLAM arrival.
- The former square clearance check excluded viewpoints in a diagonal
  90 cm corridor. The new radial check keeps 30 cm around the original
  rover centre. A separate test showed a smoothed path cutting too close
  to an inside wall. Explore can now stop beside the turn and reassess.
- A [straight backup](drive_controller.md#supervised-frontier-exploration)
  replaces reverse frontier following. The default is one 30 cm backup
  at up to 0.15 m/s after checking the whole strip. Nav2 can request it
  during recovery. Explore can also request it if no forward approach
  works. The navigator now allows 250 ms for a cancellation result after
  braking. A normal `G` recovery still requests 50 cm.
- Isolated Jazzy tests reached a frontier in a diagonal 90 cm corridor
  and rounded a 90° bend in two forward drives. Tests also checked a
  changed map before reverse, a rear obstacle during reverse and loss
  of supervision. Physical testing is pending.

### 2026-12-27 — Let Nav2 handle large initial turns in Explore

- After a straight backup, Explore rejected a clear path starting about
  152° from the rover's heading. A separate `G` goal used the same initial
  route and reached the origin. [Explore](drive_controller.md#supervised-frontier-exploration)
  now uses the initial angle only to prefer gentler turns after prioritising
  new ground. Removed the 90° cutoff and its `max_turn_deg` setting.
- Replaying the recorded map, pose and path now selects a goal for Nav2.
  In an isolated open-floor test Nav2 completed the 152° turn with forward
  wheel commands. Clearance, exit, one-sided pivot and straight backup
  checks are unchanged. Physical testing of the new selection is pending.

### 2026-12-27 — Check short Explore movements past grid corners

- A 158° approach ended when the 7 cm forward check left only 27 cm of
  mapped clearance. Explore kept retrying the turn. No backup ran. In
  replay, a 5 cm grid square would have blocked the backup because one
  corner was 29.2 cm from an obstacle. The proposed centre line stayed
  34.3 cm from that obstacle and at least 33.2 cm from all obstacles.
- [Explore](drive_controller.md#supervised-frontier-exploration) now
  checks the actual line for the forward lookahead and straight backup.
  After two consecutive mapped stops ahead it can use the existing
  single backup if a fresh map still shows the blockage. The 30 cm
  clearance, exit check, replan limit and protective stops still apply.
- All seven recorded retry maps passed the backup check. In an isolated
  Jazzy simulation the rover stopped twice, backed up once, turned and
  reached the frontier. Physical verification is pending.

### 2026-12-27 — Repeat checked Explore recoveries and steer through near U-turns

- At 20:32 the rover recovered once and reached three more goals. Later,
  a path starting almost 177° behind it led to forward travel with
  little steering, even after a backup. A separate `G` retry eventually
  turned around after four longer Nav2 backups.
- [Explore](drive_controller.md#supervised-frontier-exploration)
  now allows up to three 30 cm backups between confirmed forward arrivals
  or explicit resumes. Each repeat needs a forward attempt and a change
  of 10 cm or 5° from that attempt's start and every earlier backup start.
  Nav2 can steer towards a checked offset waypoint before a near U-turn.
- A start with 30.7 cm of mapped clearance had a grid corner only 25.5 cm
  from an obstacle. The Pi now checks a short link to the clear grid
  from the actual pose, keeping the 30 cm margin and the original exit.
- In isolated Nav2 simulations using the recorded grids, the clipped
  start led to a confirmed arrival. Both U-turn cases reached a checked
  goal after two backups each. Physical verification is pending.

### 2026-12-27 — Check Nav2 starts, allow five Explore backups and brake earlier

- Three apartment runs reached 22 forward goals. The second run finished
  a U-turn with three automatic backups. In the first run a productive
  turn stopped after two backups because ordinary replans ran out.
- In the third run, two plans started at the same grid boundary. In
  replay, the nearest cell corner had 29.15 cm of clearance while the
  reconstructed first point had 36.06 cm. The Pi now checks this start
  precisely and can join the first reachable point within 7 cm. Both
  replayed paths passed with the original 30 cm margin.
- [Supervised Explore](drive_controller.md#supervised-frontier-exploration)
  allows five checked backups per confirmed arrival or explicit resume.
  An ongoing recovery can recheck the forward approach after all three
  ordinary replans. Repeats still require a forward attempt, measured
  SLAM progress or a turn, standstill and a fresh map.
- Nine 30 cm backups measured roughly 34–37 cm at rest in SLAM. The Pi
  now reserves 7 cm for braking, requests 23 cm of reverse, checks the
  full 30 cm strip and looks 14 cm ahead during forward travel. Replay
  flagged both low-clearance stops earlier and left all 22 successful
  approaches clear. Verify actual stopping distances on the rover.

### 2026-12-27 — Run Explore as successive G goals and return to map origin

- [Explore](operator_console.md#supervised-exploration) now selects a full
  frontier viewpoint on a fresh grid and runs the same `G` step as an
  uploaded mission. Nav2 handles routing, arrival and recovery. Removed
  the extra path checks, turn waypoints, short backups and leg limit.
  The detector retains its clearance filter for viewpoint selection.
- The Pi considers all ranked viewpoints beyond the three shown. It sets
  failed destinations aside and tries alternatives. A successful visit
  that adds mapped area can make a failed destination eligible again.
- Both normal completion and exhaustion of usable viewpoints trigger
  `G 0 0`. The latter reports incomplete coverage. A failed return pauses
  for operator action. Console protocol 3 requires matching software so
  an older confirmation cannot authorise automatic return.
- Isolated Jazzy tests covered alternative selection, automatic return,
  retry after a failed return, normal Nav2 recovery, protective stops,
  loss of supervision and manual takeover. Physical validation is pending.

### 2026-12-27 — Independent Explore

- [Explore](operator_console.md#frontier-exploration) now offers a radio
  policy per run. Supervised remains the default. Independent continues
  selecting viewpoints and returning to `G 0 0` without a console connection.
  Protective stops and failed returns still require operator intervention.
- Protocol 4 reports the Pi's policy on every survey update. The console
  warns about continued motion on disconnect. Rejoining never starts a run.
  Map saving remains manual.
- [Isolated Jazzy simulations](drive_controller.md#managed-mission-tests)
  verified disconnected exploration, recovery, both coverage outcomes,
  return to origin and a protective stop. Physical testing of Independent
  Explore is pending.

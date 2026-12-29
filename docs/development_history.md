# UGV02 Development History

[Documentation index](README.md) · [Wi-Fi findings](#2026-12-26--pi-wi-fi-and-command-timeouts) · [Explore trials](#2026-12-28--clearance-recovery-and-standstill) · [Field results](#2026-12-29--chassis-power-and-navigation-field-results)

This is a chronological record. Earlier settings describe the builds tested
at the time. For current instructions use the [operator guide](operator_console.md),
[drive controller](drive_controller.md) and [roadmap](roadmap.md). Add a
dated entry when behaviour, calibration, hardware or workflow changes.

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
  The earlier project overview reported closure below 5 cm on 1 m square
  tests. See [how to interpret closure](calibration_reference.md#geometry-and-interpretation)
  before comparing this result with another surface or chassis.
- 2026-02-09: jerkiness root cause — **manual teleop was publishing at the same
  time as the autonomous driver**. Rule: one `/cmd_vel` source at a time.
  `mission_executor` added.
- February 2026 (wiring rev 2.0). The original GPIO17/27 and 16/20
  connections were retired after a sensor failure. Both front sonars
  moved to the [current 3.3 V wiring](wiring_reference.md#3-ultrasonic-sensors-rcwl-1601).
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
  freshness remained 450 ms. With fresh sensors, the simulated bridge
  accepted a command at 499 ms and paused at 500 ms. A local relay test
  confirmed that reconnecting required standstill and fresh input. Live
  checks covered the camera, map, scan, pose, wheels, sonar, battery and
  Pi health. The operator reported smoother driving. No physical braking
  distance was measured.
- Reduced FFmpeg frame buffering. Across 155 matching live frames, the
  revised decoder delivered frames a median 1.266 s earlier than the
  original GUI decoder. The offscreen Qt monitor sustained 15 fps over
  TCP. The median time from receiving an RGB frame to completing the
  paint was 11 ms. These laptop measurements exclude physical display
  latency. No video was retained.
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
  telemetry and in-memory motors. This check used simulated inputs. Later field results are below.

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
  files. These checks did not validate saved-map localisation on hardware.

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
  The onboard implementation in `3bd117b` then moved the analysis to the Pi.
  The console now displays the Pi’s results.

### 2026-12-27 — Early exploration experiments and sensor filtering

- Early Supervised Explore builds added a separate route checker, segmented
  legs, tracking and arrival tolerances, special turn waypoints and a
  limited number of short backups. Narrow starts and map corrections caused
  repeated stops even when ordinary Nav2 goals worked. Those controls and
  their pending tuning experiments were retired in `af08079`.
- The external antenna produced close LiDAR returns. The retained
  [SLAM filter](drive_controller.md#stop-distances) masks returns below
  0.12 m on `/scan_slam`. The live safety feed, display and Nav2 local
  costmap still use `/scan`. Viewpoint selection still uses connected floor.

### 2026-12-27 — Run Explore as successive G goals and return to map origin

- [Explore](operator_console.md#frontier-exploration) now selects a full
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
  loss of supervision and manual takeover. The field results below follow the later recovery update.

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
  return to origin and a protective stop. A controlled physical disconnection remains to be verified.

### 2026-12-28 — Clearance recovery and standstill

- `d53b0d1` added short straight Nav2 clearance moves at selection time
  and a fresh stop check during command handover. Early motion requests
  are discarded. A new request after confirmed standstill can proceed.
  The console puts the original pause reason before any current resume
  blocker. See [Explore recovery](drive_controller.md#frontier-exploration).
- Five full field runs reached 26 selected viewpoints and completed all five
  automatic returns. No Explore pause occurred. Feedback showed stopped
  wheels before all 85 observed drive acquisitions. Standalone moves of
  approximately 10 cm back between waypoints and 5 cm forward at startup
  both led to new goals. These are Nav2 travel estimates.
- Each full run had remaining frontier edges when the Pi selected home,
  consistent with incomplete coverage. Several separate short starts had
  no eligible viewpoint. One return revealed new options while moving.
  The current run kept its home goal, and a subsequent Explore could
  use the new map. A return within tolerance can also end without motion.
- Earlier chassis interruptions coincided with implausible wheel odometry.
  [Task C](roadmap.md#task-c--chassis-odometry) remains open. These tests
  did not establish battery reliability or verify radio loss on hardware.
- Documentation review aligned the operator cards, system reference, setup,
  mission examples and roadmap with this build. The offline check passed
  131 drive, map, hardware and mission tests, five launcher tests and 126
  console tests.

### 2026-12-28 — Documentation structure

- The [project README](../README.md) provides the starting point.
  The [documentation index](README.md) links the operator, setup and
  engineering guides. The [roadmap](roadmap.md) holds open work.
- Consolidated GUI instructions, terminal procedures, component checks
  and mission syntax. Moved [assistant instructions](../.claude/CLAUDE.md)
  and folded the [camera sample note](../laptop/ugv02-console/README.md#camera-sample)
  into the console README. Rover and console behaviour stayed unchanged.
- The [wiring reference](wiring_reference.md) retains the installation
  verified in November (rev 2.1). The December review (rev 2.2) checked
  the IMU mounting, scanner port and network configuration.

### 2026-12-29 — Track protection, offline review

- Added [rolling turn limits, per-track ramps and encoder progress checks](drive_controller.md#track-protection)
  in the Pi serial bridge. The ESP32 firmware, hardware profiles, Nav2
  settings and command deadline are unchanged. Hardware → Protection
  displays the startup values.
- A simulated single zero at full commanded speed timed out with braking
  at 0.50 m/s². At 0.65 m/s² the default profile released ownership within
  the 500 ms deadline, including a 40 ms command delay and a simulated
  wheel confirmation on the following tick.
- [Shadow replay](drive_controller.md#replay-recorded-track-motion) of the
  two interrupted Explore captures and one backup capture used UGV02
  Original and 6,476 wheel packets. The initial 0.30 s window with 20%
  minimum progress flagged four episodes in two goals that later succeeded.
  A 0.35 s window with 10% minimum progress produced no alerts. Of the
  reconstructed frames, 3,541 had at least one track at or above 0.10 m/s.
  The independent frozen-counter checks produced 67 detections across
  both sides, 0.501–0.601 s after reaching the command threshold.
- Neither interruption showed a qualifying stall before feedback stopped.
  The last modelled left/right pairs were 0.181/0.046 and 0.220/0.055 m/s.
  The recordings contain velocity requests and historical encoder readings,
  not the actual serial writes. Tuning and evaluation used the same
  recordings. The results establish neither cause nor brownout prevention.
  Field validation of turn clearance, braking, false stops and electrical
  behaviour remains outstanding. No rover deployment or motion test.

### 2026-12-29 — Isolated Jazzy integration

- Added the [rootless Podman runner](../ugv_bot/jazzy_checks.py) for the
  [Jazzy checks](drive_controller.md#managed-mission-tests). The workstation
  build used Nav2 1.3.14 and SLAM Toolbox 2.8.5. Each case ran in a fresh
  container with network disabled and no rover devices.
- An early run sent a goal while the navigator was still activating.
  The test now checks its lifecycle state. A SLAM run finished its checks
  but hung while shutting down the filter. The test now requests an
  interrupt and bounds the shutdown wait. A rear-obstacle case hit Nav2
  acknowledgement timeouts under load and passed in isolation.
- All 27 existing cases and two new stall cases passed from a single build
  with three concurrent containers. The new tests passed type-1001
  feedback through the real serial reader using an in-memory UART.
  With the right encoder frozen and the left advancing, both supervised
  and disconnected independent Explore identified the right track,
  stopped both outputs and cancelled navigation. The 277 offline tests
  and the three recorded telemetry replays passed again.
- The parallel run logged occasional controller timing warnings during
  recovery and one planner acknowledgement timeout on the return turn.
  That turn completed and passed again alone without the timeout.
  The checks did not measure physical stall current or brownout timing.
  No rover deployment, firmware change or live drive took place.

### 2026-12-29 — Left and simultaneous track stalls

- Added [Jazzy cases 30–33](../ugv_bot/jazzy_checks.py) for a frozen left
  encoder and for both encoders frozen. The simulator kept sending fresh
  telemetry. In Independent Explore it closed the operator socket when
  the bridge commanded motion, even when both tracks stayed still.
- All eight targeted checks passed from one build. In supervised and
  disconnected Independent Explore, each single stall identified the
  correct track. Both simultaneous stalls reported the left track.
  The bridge stops on the first qualifying side and checks the left
  encoder first. All six stall cases held both motor commands at zero
  after the stop and paused without a backup or another goal. Both
  normal Explore runs returned to origin. No deployment took place.

### 2026-12-29 — Track protection field trial baseline

Before the trial, GitHub `main`, the workstation and the idle Pi all
pointed to [`8d0b85e930f68041a46fb7d464f5f8fd330ff1bb`](https://github.com/danielnugroho/ugv02-mapper/commit/8d0b85e930f68041a46fb7d464f5f8fd330ff1bb).
This is the tested Explore baseline with the chassis brownouts still
unresolved. It includes the documentation update after `d53b0d1`.

If the trial is rolled back, revert the trial changes on the workstation,
verify the resulting code against that commit and follow the
[rover update procedure](operations.md#7-updating-the-rover-software)
to restore the matching console and Pi package. Keep the stock ESP32
firmware and existing maps and hardware profiles.

### 2026-12-29 — Explore clearance reassessment

- The [track protection build](https://github.com/danielnugroho/ugv02-mapper/commit/cc7c4fd16cf537c23d53f37e1240af3e173962ce)
  is the rollback point for this Explore change. Four recorded launches
  on UGV02 Original had no observed chassis outage or stall trip. Four
  manual takeovers followed an unsuccessful search for a straight move.
  A fifth followed loss of the checked path during a backup. The captures
  did not include the grid or individual rejection reasons.
- Explore now searches from the current pose and can recheck once at
  standstill on a newer grid and pose. The [clearance diagnostics](drive_controller.md#clearance-diagnostics)
  preserve the candidate decisions and nearby cells. Motor limits, stall
  detection, range stops, map margins, Nav2 collision checks and the
  one-attempt limit per direction are unchanged.
- All 288 offline tests passed. The motor replay of seven recordings
  found no stall episodes. The simulated left and right encoder freezes
  each triggered detection in every replay.
- Across 2,400 synthetic combinations of pose, room and attempted
  directions, all 48,000 candidate path checks agreed with `cc7c4fd`.
  The new search found 189 usable exits missed by the previous shortlist.
  These counts describe synthetic inputs only. The [next trial](#2026-12-29--explore-backtracking)
  tested the new search on the rover.
- All 38 isolated Jazzy cases passed across the suite and reruns.
  The parallel run passed 37 cases, including all five new recovery
  and diagnostic checks. In case 32 a Nav2 lifecycle response timed out
  before any drive request. The isolated rerun verified cancellation
  and zero commands to both stalled tracks. Case 15 also passed alone
  without the parallel run's Nav2 goal acknowledgement warning.

### 2026-12-29 — Explore backtracking

- [The clearance reassessment build](https://github.com/danielnugroho/ugv02-mapper/commit/9952726512c1c0776233b20cbec7fc6fc7d1eb8e)
  is the rollback point for this change. In three field runs, two manual
  takeovers followed low clearance. A separate takeover followed a failed
  return. All three runs eventually reached the origin.
- The Pi can now [retrace the measured approach](drive_controller.md#backtracking)
  in reverse when no straight move qualifies. It checks the path against
  fresh observations, verifies the stopping point and screens future
  routes for re-entry. The normal navigation tree explicitly selects the
  forward controller and original goal checker. The ESP32 firmware, motor
  protections, directional stops and map clearance limits are unchanged.
- All 300 offline tests passed. The seven earlier motor recordings produced
  no stall alerts on replay. Injected left and right encoder freezes were
  detected in every recording. All 81 straight candidate checks across
  eight field decisions matched the saved diagnostics. One takeover began
  inside the minimum body clearance and would still require help. The
  recordings lack the continuous history of clear poses needed to verify
  a reverse path for the other incident.
- In simulation, a short retreat left too little turning room on a detour.
  The new destination check reserves room to steer away. The simulation
  also exposed a planner abort when the global costmap lagged newly revealed
  floor. A planner abort can now trigger one stationary reassessment. See
  the [remaining field checks](roadmap.md#explore-validation).
- A synthetic series of small pose shifts with stationary odometry could
  pass the individual displacement checks. The Pi now verifies cumulative
  agreement when choosing a path and while tracking it in reverse.
- All 45 isolated Jazzy cases passed across runs. After the first eight
  passed, the runner was interrupted. Cases 9–44 passed on restart.
  After adding the cumulative check, the persistent wall and all seven
  curved approach cases passed, including a stop on simulated map drift.
  Case 41 required a standalone rerun after a Nav2 lifecycle response
  timed out at startup. These tests used synthetic motion only.

### 2026-12-29 — Chassis power and navigation field results

**Keep the restored configuration as the comparison point.** The Pi ran
[`1eb7e33`](https://github.com/danielnugroho/ugv02-mapper/commit/1eb7e336631bb6fa221a16e708f842ed31449c79),
whose tracked files match `a0aab8b`. It retains per-track protection
(`cc7c4fd`), live clearance reassessment and diagnostics (`9952726`),
and backtracking (`a0aab8b`). The earlier [pre-trial baseline](#2026-12-29--track-protection-field-trial-baseline)
`8d0b85e` predates all three. The hardware and stock ESP32 firmware stayed
unchanged. The rollback passed 300 offline tests and 45 isolated ROS 2
Jazzy cases before deployment. All 49 installed files checked on the Pi
matched the restored build.

#### What happened in the field

| UGV02 Original build | Runs with outbound goals | Outbound goals reached | Manual takeovers | Runs that reached home |
|---|---:|---:|---:|---:|
| `a0aab8b` before the radius experiment | 3 | 24/27 | 4 | 3/3 |
| `96e98da` shared 23 cm experiment | 1 | 4/14 | 3 | 0/1, operator drove home |
| `1eb7e33` restored, first four runs | 4 | 30/33 | 3 | 4/4 |
| `1eb7e33` restored, final two runs | 2 | 8/8 | 0 | 2/2 |

Each dispatched outbound goal counts once, including cancellations and
retries. A takeover is a switch to Manual during an unfinished survey.
Repeated pause messages during that switch count once. Home-only starts
are excluded. The routes and run lengths differed, and the shared-radius
build had just one field run. Treat the comparison as descriptive.

#### Chassis brownouts and feedback

In two earlier interruptions the Pi kept reporting sensors after chassis
feedback stopped. The wheel pattern seen during those turns also occurred
on successful runs. Neither replay showed a qualifying stall before
feedback disappeared. Battery readings can miss a brief voltage drop.

The restored build reached **38 of 41 outbound goals** and returned home
in all six runs. We observed no chassis outage or stall stop during these
runs. We did not measure motor current or capture fast supply transients.
The cause of the earlier interruptions remains open, and we cannot say
that software prevented a brownout.

The [Pi supply](hardware_guide.md#32-known-power-behaviours) still showed
intermittent undervoltage and throttling, even while parked and disarmed.
Check active warnings separately from history flags and chassis outages.

**Manual stall warnings.** The bridge reported suspected left-track
stalls in Manual. Wheel feedback lagged changes in rear LiDAR range.
The comparison cannot determine the physical stopping time or prove
a jam on either side. Investigate feedback timing before changing the
[stall thresholds](drive_controller.md#track-protection).

#### Why the shared radius was reverted

The experiment enlarged both Nav2 costmap radii to 23 cm and checked
ordinary plans and travel against a 23 cm minimum. Viewpoint selection
and recovery destinations still required 30 cm. All nine plan rejections
paused Explore even though the current rover centre met the new minimum.
The pause bypassed alternative selection, so retries could encounter the
same route. A point can be farther from an occupied cell's centre than
from its nearest corner. Equal nominal radii did not make the costmap
and continuous path checks agree.

The rollback restored the [18 cm Nav2 footprint radius and 30 cm Explore
selection radius](drive_controller.md#navigation-clearances). On the first four
restored runs, all six short straight moves succeeded. Replaying their
endpoints at 50 cm rejected all six. This tests those exits only. It
cannot predict which routes a different selection radius would have produced.

All three post-rollback takeovers occurred in one run. The reverse path
failed its swept-path check. After a Manual move the trail had been
reset, leaving no earlier clear position to retrace.
The third takeover followed a failed return. The retry succeeded.
No recorded field run completed a curved retrace, so reverse tracking and
subsequent route exclusion still need [physical validation](roadmap.md#explore-validation).

The final two runs needed no takeover. New candidate viewpoints appeared
after the first run had selected home. The next run reached two of those
locations. A successful return establishes arrival at the origin.
Coverage remains a separate result.

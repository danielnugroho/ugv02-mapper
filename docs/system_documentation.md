# UGV02 Geospatial Rover — System Documentation

**Version 3.0 — November 2026** · Operator console addendum, 23 Dec 2026 · ROS 2 Jazzy · Raspberry Pi 5 · Waveshare UGV02

> **This is the starting point for understanding or rebuilding the system.**
> It is the living markdown successor of
> `UGV02_System_Documentation_v2.0.docx` (Feb 2026). The base system was
> checked against the code and the running rover on 2026-11-29. Section 11
> also covers the optional console verified in December. Changes since
> v2.0 are marked **(changed)**. Pins: see
> [wiring_reference.md](wiring_reference.md), which is authoritative.

Contents:
1. Project overview · 2. Hardware · 3. Wiring summary · 4. Software ·
5. Sensor fusion (EKF) · 6. SLAM · 7. Navigation (Nav2) · 8. Topic reference ·
9. Rebuild procedure · 10. Known issues and lessons learned ·
11. Operator workstations · 12. Future expansion · 13. Quick reference

---

## 1. Project Overview

The UGV02 Geospatial Rover is an autonomous indoor mapping and navigation
platform built on the Waveshare UGV02 differential-drive chassis, with a
Raspberry Pi 5 running ROS 2 Jazzy inside Docker. It is a learning testbed
for bridging geospatial analysis with robotics and AI, with the long-term goal
of automating manual, repetitive or dangerous tasks.

Indoor navigation was deliberately prioritised before GPS/RTK GNSS, forcing
the system to solve dead reckoning, scan matching and obstacle avoidance
without satellite positioning.

### 1.1 Design philosophy

- Prove each sensor independently before combining systems.
- Validate hardware before adding software complexity.
- Containerise for reproducibility (Docker on the rover, Distrobox on workstations).
- Document for the future self: every lesson goes into these docs.
- Calibrate systematically with surveying-grade closure-error analysis.
- Safety at the lowest level: all motor commands pass through one chokepoint (`serial_bridge`).

### 1.2 Capabilities (as of Nov 2026)

- SLAM mapping with SLAM Toolbox (sync mode, loop closure, graph optimisation)
- Autonomous navigation with Nav2 (SmacPlanner2D + Regulated Pure Pursuit)
- Missions mixing relative (`D:`/`T:`) and absolute Nav2 (`G:`) commands
- WASD teleoperation with arc turns and one-sided pivots
- Dual-layer obstacle detection: LiDAR 360° + two front ultrasonics
- EKF fusing wheel-odometry velocities and BNO085 gyro yaw rate
- Curses dashboard (batteries, sensors, SLAM/odom position, Pi health)
- WebRTC camera stream via MediaMTX
- Brownout protection (no full pivot turns, custom Nav2 behaviour tree)
- Sub-5 cm closure error on 1 m square traverses
- **(new)** One-command operator session from any workstation (`laptop/ugvsession`)
- **(new)** Git-based software deployment: workstation → GitHub → rover

---

## 2. Hardware

Details, power measurements and v2-build advice: [hardware_guide.md](hardware_guide.md).

### 2.1 Chassis and drive (Waveshare UGV02 + ESP32)

Tracked differential-drive chassis with an embedded ESP32 running the
**stock Waveshare firmware** (not modified, not in this repo). The ESP32
drives the motors, counts the encoders and reports chassis battery voltage
and its own IMU over UART.

| Parameter | Value |
|---|---|
| Drive | Differential (tracked, 3 wheels per side) |
| Footprint | 260 × 230 mm (L × W) |
| Nav2 robot radius | 0.18 m (both circular costmaps) |
| `wheel_base` | 0.175 m, calibrated |
| `dist_scale` | 0.01003 m/count, calibrated |
| Manual straight speed | 0.3 m/s forward/reverse (`SPEED_FORWARD`, `SPEED_REVERSE`) |
| Serial | `/dev/ttyAMA0` (mapped to `/dev/serial0` in the container), 115200 baud |

The values here describe [UGV02 Original](hardware_profiles.md). The SLAM
launch reads the Pi's hardware selection once and passes that calibration to
the shared bridge and Nav2. Use **Hardware** for another chassis.

⛔ `dist_scale` is per-chassis. The factory default 0.001 reported only ~8 %
of the real distance. Re-verify with `straight_test` on any new chassis
([calibration_reference.md](calibration_reference.md)).

#### ESP32 JSON protocol (as used by `serial_bridge.py`)

Newline-terminated JSON over UART at 115200 baud.

| Direction | Message | Meaning |
|---|---|---|
| Pi → ESP32 | `{"T":1,"L":<l>,"R":<r>}` | Left/right wheel speed command, each clamped to ±1.0 |
| ESP32 → Pi | `{"T":1001,"L":..,"R":..,"ax":..,"ay":..,"az":..,"gx":..,"gy":..,"gz":..,"mx":..,"my":..,"mz":..,"odl":..,"odr":..,"v":..}` | Feedback: wheel speeds, chassis IMU (accel/gyro/mag raw), cumulative odometry left/right (× `dist_scale` → m), battery voltage in centivolts (`1232` = 12.32 V) |

`serial_bridge` mixes `cmd_vel` as `L = lin − ang`, `R = lin + ang`, after
safety gating and rate limiting (see §4.3). A pure rotation request is turned
into a one-sided pivot (inner wheel 0, outer 2×ang, ang capped at 0.4).

The ESP32 firmware version has not been recorded. Updating ESP32 firmware is
an open item, see [roadmap.md](roadmap.md).

### 2.2 Main computer (Raspberry Pi 5)

Raspberry Pi 5 Model B 8 GB with active cooler. Connects to the ESP32 (UART),
LiDAR (USB), IMU + battery monitor (I2C), camera (CSI), WiFi (internal +
USB dongle).

Host OS state (2026-11-29): Debian 13 (trixie) Raspberry Pi OS, kernel
6.12.75+rpt-rpi-2712, Docker Engine 29.3, Docker Compose v5.1.
EEPROM `POWER_OFF_ON_HALT=1` (low-power halt, RTC wake alarms possible via
`piwake`). `/boot/firmware/config.txt` additions: `dtparam=uart0=on`,
`dtparam=i2c_arm=on`, `dtparam=i2c_arm_baudrate=100000` (BNO085 stability),
`dtparam=hdmi=off`.

### 2.3 Dual battery power

Two independent 3S 18650 packs, each on a Waveshare UPS Module 3S, so motor
current spikes cannot reset the computer.

| Pack | Powers | Monitoring |
|---|---|---|
| Chassis (3S 18650) | ESP32, motors | ESP32 telemetry `v` (centivolts) |
| Brain (3S 18650) | Pi 5, LiDAR, IMU, camera, WiFi | INA219 on I2C `0x41` |

⚠ **(new)** Under SLAM + Nav2 load the brain pack's 5 V output sagged to
4.68 V and the Pi throttled (see §10.13).

### 2.4 Sensors

| Sensor | Interface | Notes |
|---|---|---|
| Slamtec RPLidar C1 | USB (CP2102N, `10c4:ea60`) → `/dev/rplidar`, 460800 baud | ~10 Hz, DenseBoost mode. SLAM uses 0.12–8.0 m. Mounted rotated 180° (cable to the rear) in the URDF |
| Adafruit BNO085 | I2C `0x4A` @ 100 kHz | 50 Hz on `/imu/data`. Mounted Y-forward, rotated −90° about Z in software. Magnetometer **not** fused (motor interference) |
| 2× RCWL-1601 ultrasonic | GPIO (left trig 26/echo 19, right trig 6/echo 13), **3.3 V supply** | Front-left/right, angled outward ±0.26 rad in the URDF; 0.02–4.0 m |
| Raspberry Pi Global Shutter Camera (IMX296) + 6 mm lens | CSI CAM0 | Streamed by MediaMTX (WebRTC `:8889/cam`, RTSP `:8554/cam`) |

### 2.5 Networking

- On 26 December 2026 the Pi used its internal `wlan0` radio at 2.4 GHz.
  The optional USB adapter (`2357:010c`, RTL8188EUS, previously `wlan1`)
  was absent. The radio and band can differ from older installations.
- For single-access-point operation, the active NetworkManager profile
  pins the connected radio's BSSID. A Pi dispatcher script also sets
  `disable_btm=1` on that profile to stop scans requested by the access
  point. [Check or undo both settings](operations.md#pi-wi-fi-and-command-timeouts)
  before replacing the router, switching bands or enabling roaming.
- Docker uses `network_mode: host`, so ROS 2 DDS traffic goes straight onto the LAN.
- ROS 2 discovery: default Fast DDS multicast, `ROS_DOMAIN_ID` unset (= 0).
- Time: chrony on the rover syncs to the Debian NTP pool (internet). The
  v1 design (laptop as chrony server) is optional; both machines just need
  NTP sync (offset was < 2 ms on 2026-11-29).
- Hostname `ugv02`, SSH key login for the operator user.

---

## 3. Wiring summary

Authoritative tables: [wiring_reference.md](wiring_reference.md).

| Bus / signal | Pins |
|---|---|
| I2C1 (BNO085 0x4A + INA219 0x41) | SDA pin 3 (GPIO2), SCL pin 5 (GPIO3), 3.3 V pin 1, GND pin 9 |
| UART to ESP32 | TX pin 8 (GPIO14) → ESP32 RX, RX pin 10 (GPIO15) ← ESP32 TX, GND pin 6 |
| Ultrasonic power bus | 3.3 V pin 17, GND pin 14 |
| Ultrasonic left | trigger pin 37 (GPIO26), echo pin 35 (GPIO19) |
| Ultrasonic right | trigger pin 31 (GPIO6), echo pin 33 (GPIO13) |

**(changed)** v2.0 of the docx still listed the Jan 2026 ultrasonic pins
(GPIO17/27 and 16/20); the rewire to 26/19 and 6/13 happened in Feb 2026.

⚠ Never power the RCWL-1601 from 5 V: the echo pin outputs the supply
voltage and will damage the Pi's 3.3 V GPIO (this already killed one sensor).

---

## 4. Software

### 4.1 Host, container and repository layout

```
Rover (Pi 5, host)                     Container ugv_brain (ros:jazzy-ros-base)
~/ugv02-mapper/            (git clone)  /root/ros2_ws/
  ugv_bot/                              ├── src/  ← mount of ~/ugv02-mapper/ugv_bot/src
    Dockerfile, docker-compose.yaml     ├── build/, install/, log/  (container-local)
    src/ugv_bringup/   (tracked)        └── maps/                   (container-local!)
    src/sllidar_ros2/  (untracked copy) /root/mediamtx, /root/mediamtx.yml ← ~/videolink/
  utilities/  (rover_health.sh, ...)
~/videolink/mediamtx (+ .yml)  v1.9.3 arm64
```

Container (`ugv_bot/docker-compose.yaml`): image `ugv_bot:latest` (5.6 GB),
`network_mode: host`, `privileged: true`, devices `/dev/ttyAMA0:/dev/serial0`
and `/dev/rplidar`, `/dev` bind-mounted, timezone files mounted read-only.
It has **no restart policy**: after a reboot run `docker compose up -d` (or
`ugvsession`, which does it for you).

Image contents (`ugv_bot/Dockerfile`, **rebuilt 2026-11-29**): ROS 2 Jazzy
base, robot_localization 3.8.4, slam_toolbox 2.8.5, navigation2 1.3.14 +
nav2_bringup, nav2_map_server, python3-serial, python3-gpiozero 2.0.1,
python3-rpi-lgpio, python3-smbus, **pinned** pip set
`adafruit-circuitpython-bno08x==1.3.1` + `Adafruit-Blinka==8.69.0` (see
§10.18), sllidar_ros2 cloned and built at image build time. Exact versions
of each build are recorded on the rover in
`~/ugv_brain_backup/package_versions_<date>.txt`. The previous image is kept
as `ugv_bot:2026-02` for rollback (see `ugv_bot/DOCKER_README.md`). Shell aliases: `rebuild`, `cb`, `cbs`, `savemap`, `savegraph`,
`piwake`.

⚠ Anything saved under `/root/ros2_ws/maps` lives inside the container and
is lost if the container is recreated. Copy maps out (`docker cp`) or save
them under `src/` if they matter.

### 4.2 Package `ugv_bringup`

```
ugv_bot/src/ugv_bringup/
├── ugv_bringup/
│   ├── serial_bridge.py     ESP32 bridge: /odom, /cmd_vel → motors, safety gate, ramp, brownout guard
│   ├── bno085_imu.py        BNO085 driver, frame rotation, health monitor (/imu/healthy)
│   ├── laser_safety.py      LiDAR zones → /safety/*, exclusion zones
│   ├── virtual_bumper.py    Ultrasonics → /safety/dist_left|right, sonar/front_clear
│   ├── wasd_teleop.py       Keyboard teleop
│   ├── ugv_dashboard.py     Curses dashboard (runs on the rover: reads INA219, vcgencmd)
│   ├── mission_executor.py  D:/T:/G:/P:/S:/W:/R: missions
│   ├── map_store.py         Named snapshots, preview and SLAM launch settings
│   ├── square_test.py, straight_test.py   Calibration tools
│   ├── odometry_mover.py    Older odometry-driven mover (not registered in setup.py)
│   ├── drivers/ina219.py    INA219 driver (0x41)
│   └── utils/constants.py, math_helpers.py
├── launch/   ugv_slam_launch.py (production), ugv_ekf_launch.py, ugv_core_lidar.launch.py, ugv_core.launch.py (older copy)
├── config/   rover_params.yaml, ekf.yaml, slam_toolbox_online_sync.yaml (+ _async), nav2_params.yaml, ugv02_nav_to_pose.xml
├── missions/ cal_square_1m_ccw.txt, cal_triangle_1.5m.txt, nav2_test.txt, out_and_back_2m.txt
└── urdf/ugv02.urdf
```

### 4.3 Nodes

| Node | Purpose | Key parameters |
|---|---|---|
| `ugv_serial_bridge` | ESP32 UART, odometry, shared [drive controller](drive_controller.md), combined safety flags | `dist_scale` 0.01003, `wheel_base` 0.175, `publish_tf` false, heading correction off in SLAM, ramps 0.5 m/s² and 0.3 m/s² |
| `bno085_imu` | `/imu/data` 50 Hz, `/imu/mag`, `/imu/healthy`; re-init on errors (threshold 10, max 3, cooldown 10 s) | `i2c_address` 0x4A |
| `laser_safety` | Front/rear clear flags and min distances per sector | Below 0.30 m front or 0.15 m rear, ±30° zone. WiFi antenna at 70° ±5° ignored below 0.20 m |
| `slam_scan_filter` | Copies `/scan` to `/scan_slam` for SLAM Toolbox | `min_range` 0.12 m in all directions |
| `virtual_bumper` | Ultrasonic distances, front clear flag | At or below 0.15 m, max range 4.0 m, 10 Hz |
| `wasd_teleop` | `/cmd_vel` from keyboard | W/S 0.3 m/s, A/D arc 0.15 m/s with 0.10 m/s wheel offset, Q/E pivot input 0.25 m/s, 0.6 s key timeout |
| `ugv_dashboard` | Curses telemetry | must run on the rover |
| `mission_executor` | Mission files | see [mission_executor_reference.md](mission_executor_reference.md) |
| `robot_state_publisher` | URDF → TF | |
| `ekf_filter_node` | robot_localization EKF | `ekf.yaml` |
| `slam_toolbox` | `/map`, map→odom | `slam_toolbox_online_sync.yaml` and launch-specific map settings |
| Nav2 servers | controller, planner, behavior, bt_navigator, waypoint_follower + lifecycle manager | `nav2_params.yaml` |
| `mediamtx_service` | Camera streaming (ExecuteProcess) | `/root/mediamtx.yml` |

### 4.4 Launch files and startup order

`ugv_slam_launch.py` (production; what the operator normally runs):

| t | Started |
|---|---|
| 0 s | robot_state_publisher, MediaMTX, serial_bridge (`publish_tf: false`), sllidar_node, laser_safety, slam_scan_filter, virtual_bumper, EKF |
| 3 s | bno085_imu (**must** start after virtual_bumper, see §10.1) |
| 5 s | SLAM Toolbox (LifecycleNode, auto configure → activate) |
| 10 s | Nav2 stack + lifecycle manager (all reach "active") |

Other launches: `ugv_ekf_launch.py` (EKF, no SLAM/Nav2 — for calibration),
`ugv_core_lidar.launch.py` (drivers + safety + IMU + camera, no EKF; serial
bridge publishes odom→base_link itself). `ugv_core.launch.py` is an older
variant kept for reference. All four read the [selected profile](hardware_profiles.md)
for bridge calibration and the same [rover configuration](drive_controller.md#configuration-and-protection)
for hardware and protection settings. The standalone EKF launch now shares
the 4 m sonar range and defaults to heading correction off.

### 4.5 Coordinate frames

REP-103/105: X forward, Y left, Z up.

```
map            ← SLAM Toolbox (drift correction)
└── odom       ← EKF (or serial_bridge in core mode)
    └── base_link (chassis centre, ground level)
        ├── brain_link   (0, 0, 0.09)
        ├── camera_link  (-0.01, 0, 0.175)
        ├── sonar_left_link  (0.06, 0.075, 0.09) yaw +0.26
        ├── sonar_right_link (0.06, -0.075, 0.09) yaw -0.26
        ├── laser        (-0.09, 0, 0.205) yaw π
        ├── imu_link     (-0.02, +0.07, ...) see URDF
        └── [gps_link]   placeholder, commented out
```

Only one node may publish each transform (§10.12 in v2 terms: never let both
serial_bridge and the EKF publish odom→base_link).

---

## 5. Sensor Fusion (EKF)

robot_localization EKF, `ekf.yaml`, 20 Hz, `two_d_mode: true`, world frame
`odom`, output `/odometry/filtered` + TF odom→base_link.

Strategy: **velocity-only fusion**.

| Source | Fused | Not fused (why) |
|---|---|---|
| `/odom` (wheels) | vx, vyaw | x, y (would anchor the EKF and fight SLAM corrections) |
| `/imu/data` (BNO085) | vyaw (gyro) | absolute yaw (magnetometer corrupted by motors), linear accel (double-integration drift), roll/pitch (2D) |

Hierarchy: SLAM scan matching (truth in the map) > EKF (smooth local motion)
> IMU gyro (support). Surveyor's analogy: the EKF supplies traverse legs, SLAM
does the network adjustment.

---

## 6. SLAM

New and continued surveys run `sync_slam_toolbox_node` with the
[synchronous configuration](../ugv_bot/src/ugv_bringup/config/slam_toolbox_online_sync.yaml).
It processes accepted scans in order. The mapper considers every second
scan before motion filtering. Laser safety receives the full ~10 Hz
stream. The configured motion thresholds are **0.10 m** and **0.08 rad**.
The mapper uses Ceres with HuberLoss, loop closing and a 0.12–8 m range.
All three console modes read `/scan_slam`. SLAM Toolbox 2.8.5
[takes its minimum range from the scan message](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/laser_utils.cpp#L89-L134).
The running node did not declare the old `min_laser_range` parameter.
The [upstream filter](drive_controller.md#stop-distances) now masks near
returns before they can enter the pose graph.

The **5 cm** occupancy grid on `/map` is rebuilt every **3 s** when
subscribed. In SLAM Toolbox 2.8.5 [grid generation](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_mapper.cpp#L63-L70)
uses all processed scans and [shares the mapper lock](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp#L646-L663)
with scan processing. Less frequent rebuilds and wider spacing between
accepted poses reduce this work on long drives. New obstacles mapped into
the global grid can appear later, and slow travel can produce fewer pose
updates. The 50 Hz map→odom broadcasts may repeat the last correction.
Use [SLAM performance](operator_console.md#slam-performance) to check
correction delay separately from TF and grid updates.

Launch option (slam_toolbox ≥ 2.8.4):
`ros2 launch ugv_bringup ugv_slam_launch.py slam_precise_motion_check:=true`
sets `check_min_dist_and_heading_precisely`, so a scan is added as soon as
*either* the distance or the heading threshold is passed. Without it,
turning on the spot barely triggers map updates (upstream issue
SteveMacenski/slam_toolbox#807). Default `false` (previous behaviour) until
the A/B mapping test in [roadmap.md](roadmap.md) decides.

SLAM Toolbox is a LifecycleNode. The launch file sends configure, then
activate on reaching "inactive" (§10.10).

The [console map selector](operator_console.md#choose-a-map) passes a
per-launch `UGV02_SLAM` selection to the installed relay. The default
terminal launch starts a fresh survey. **Continue mapping** loads the
saved graph into the synchronous mapper. **Localisation only** runs
`localization_slam_toolbox_node` with `mode: localization`. Both receive
`map_file_name` without an extension and `map_start_pose` as [x, y,
counterclockwise yaw] in metres and radians. SLAM Toolbox continues
to supply `/map` and map→odom for Nav2 in all three modes.

[Map storage](../ugv_bot/src/ugv_bringup/ugv_bringup/map_store.py) runs in
a separate process on the Pi. It checks fresh `/safety/drive_state`,
waits for a new `/map` and calls `/slam_toolbox/serialize_map`. It writes
the occupancy grid and graph into a temporary folder and publishes the
named folder once all files are present. File hashes are checked before
preview and launch. [Storage and backup](operations.md#4-mapping-slam)
covers the persistent GUI library and the separate terminal exports.

---

## 7. Navigation (Nav2)

| Component | Implementation | Settings |
|---|---|---|
| Controller | Regulated Pure Pursuit | desired 0.3 m/s; lookahead 0.75 m (0.25–1.5, velocity-scaled); max angular 0.25 rad/s, accel 0.1 |
| Planner | SmacPlanner2D | on the 5 cm SLAM grid, no downsampling |
| Global costmap | static + inflation | frame `map`, robot radius 0.18 m |
| Local costmap | obstacle (from `/scan`) + inflation | frame `odom`, rolling 3 × 3 m |
| Behaviours | BackUp, Wait (Spin defined but not used by the BT) | |
| Navigator | bt_navigator with `ugv02_nav_to_pose.xml` | goal topic `/goal_pose`, action `/navigate_to_pose` |
| Odometry | `/odometry/filtered` | |

### 7.1 Brownout-safe behaviour tree

`config/ugv02_nav_to_pose.xml` replaces the default tree, whose first
recovery is a Spin (a full pivot — exactly what browns out the chassis
battery). Recovery uses clear-costmap, **BackUp 0.50 m at 0.15 m/s wrapped
in ForceSuccess** (so a blocked backup does not abort the recovery), and Wait
2 s after clearing. Top-level retries: 4 (default 6).

For a managed `G` goal, the [drive controller](drive_controller.md#nav2-recovery-handover)
waits for the outgoing Nav2 server to command zero and for the wheels to
stop before the other server can move the rover. The same rule applies
when returning to path following after backup. For a supervised frontier
goal, the Pi intercepts a reverse request and checks a separate
[short straight backup](drive_controller.md#straight-backup-during-exploration).

### 7.2 Sending goals

- RViz **2D Goal Pose** (laptop layout `laptop/ugv02_nav.rviz`).
- `ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"` (inside the container; the laptop box has no `nav2_msgs`).
- Mission files with `G:x, y[, yaw]`.

---

## 8. ROS 2 Topic Reference

| Topic | Type | Publisher |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | terminal teleop or calibration |
| `/drive/mission`, `/drive/nav2`, `/drive/behavior` | geometry_msgs/Twist | mission executor, Nav2 controller, Nav2 behaviour server respectively |
| `/odom` | nav_msgs/Odometry | serial_bridge (raw wheels, ~20 Hz) |
| `/odometry/filtered` | nav_msgs/Odometry | EKF |
| `/imu/data`, `/imu/mag`, `/imu/healthy` | Imu, MagneticField, Bool | bno085_imu |
| `/imu/data_raw` | Imu | serial_bridge (ESP32 chassis IMU) |
| `/scan` | LaserScan | sllidar_node (~10 Hz), raw safety, local costmap and display input |
| `/scan_slam` | LaserScan | slam_scan_filter, SLAM Toolbox input |
| `/map`, `/map_metadata` | OccupancyGrid, MapMetaData | SLAM Toolbox |
| `/pose` | PoseWithCovarianceStamped | SLAM Toolbox, stamped with the processed scan time |
| `/ugv/telemetry` | std_msgs/String | serial_bridge (raw ESP32 JSON) |
| `/safety/laser/front_clear`, `/safety/laser/rear_clear` | Bool | laser_safety |
| `/safety/sonar/front_clear` | Bool | virtual_bumper |
| `/safety/front_clear`, `/safety/rear_clear` | Bool | serial bridge, combined clearances |
| `/safety/drive_state` | String (JSON) | serial bridge, mode, source, armed, paused and reason |
| `/safety/dist_left`, `/safety/dist_right` | Float32 | virtual_bumper |
| `/safety/min_{front,rear,left,right}_dist` | Float32 | laser_safety |
| `/global_costmap/costmap`, `/local_costmap/costmap` | OccupancyGrid | Nav2 |
| `/plan` | nav_msgs/Path | planner |
| `/lookahead_point`, `/lookahead_collision_arc` | PointStamped, Path | RPP controller |
| `/local_costmap/published_footprint` | PolygonStamped | Nav2 |
| `/goal_pose` | PoseStamped | RViz 2D Goal Pose → bt_navigator |
| `/navigate_to_pose` (action) | nav2_msgs/NavigateToPose | mission_executor, CLI |
| `/robot_description`, `/joint_states`, `/tf`, `/tf_static` | | robot_state_publisher etc. |

Counts seen from a workstation: ~23 topics (core launch), ~65 (SLAM + Nav2).

---

## 9. Rebuild Procedure (From Scratch)

Assumes hardware wired per [wiring_reference.md](wiring_reference.md).
Long-form version with screenshots-level detail: [UGV02_SOP.md](UGV02_SOP.md).

### 9.1 Host OS

1. Flash Raspberry Pi OS Lite 64-bit (Debian trixie) with Raspberry Pi
   Imager: hostname `ugv02`, your user, SSH enabled, WiFi configured.
2. `sudo apt update && sudo apt full-upgrade -y`
3. `/boot/firmware/config.txt`, under `[all]`:
   ```
   dtparam=uart0=on
   dtparam=i2c_arm_baudrate=100000
   ```
   and make sure `dtparam=i2c_arm=on` is present. Optional: `dtparam=hdmi=off`
   (power saving), `dtoverlay=disable-wifi` if you want only the USB dongle.
4. Tools: `sudo apt install -y git chrony i2c-tools iw`
5. Docker: `curl -fsSL https://get.docker.com | sh && sudo usermod -aG docker $USER` (re-login).
   Compose v2 comes with it (`docker compose`).
6. Optional low-power halt for `piwake`: `sudo rpi-eeprom-config --edit` → `POWER_OFF_ON_HALT=1`.
7. Reboot.
8. For the single-access-point setup, reconnect to the intended radio and
   [restore the Pi Wi-Fi settings](operations.md#pi-wi-fi-and-command-timeouts).
   Both settings live on the host and need restoring after an SD card reimage.

### 9.2 Code, udev, MediaMTX

```bash
git clone https://github.com/danielnugroho/ugv02-mapper.git ~/ugv02-mapper
sudo cp ~/ugv02-mapper/ugv_bot/99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty   # scoped! see §10.12
ls -la /dev/rplidar /dev/gpiochip4                          # both must exist

mkdir -p ~/videolink && cd ~/videolink
wget https://github.com/bluenviron/mediamtx/releases/download/v1.9.3/mediamtx_v1.9.3_linux_arm64v8.tar.gz
tar -xzf mediamtx_v1.9.3_linux_arm64v8.tar.gz && rm mediamtx_v1.9.3_linux_arm64v8.tar.gz
cp ~/ugv02-mapper/videolink/mediamtx.yml ~/videolink/mediamtx.yml
```

`docker-compose.yaml` mounts `/home/<user>/videolink/...` with an absolute
path; edit it if your username differs.

Optional (keeps the LiDAR driver source alongside, so `rebuild` also
rebuilds it): `git clone https://github.com/Slamtec/sllidar_ros2.git ~/ugv02-mapper/ugv_bot/src/sllidar_ros2`
(the rover currently has commit `3430009`, 2024-06-17).

### 9.3 Container

```bash
cd ~/ugv02-mapper/ugv_bot
docker compose build --no-cache      # ~20 min on a Pi 5, ~5.6 GB image
docker compose up -d
docker exec -it ugv_brain bash -ic rebuild
```

### 9.4 Verify hardware

```bash
ls -la /dev/serial0 /dev/ttyAMA0 /dev/rplidar /dev/gpiochip4
i2cdetect -y 1                       # 0x41 (INA219) and 0x4a (BNO085)
stty -F /dev/ttyAMA0 115200 raw -echo; timeout 2 cat /dev/ttyAMA0   # ESP32 JSON lines
rpicam-hello --list-cameras          # IMX296
~/ugv02-mapper/utilities/rover_health.sh
```

### 9.5 Launch and test

From a workstation set up per [laptop_setup.md](laptop_setup.md):
`ugvsession` (opens everything), or manually inside the container:
`ros2 launch ugv_bringup ugv_slam_launch.py`. Then follow the first-drive
checks in [operations.md](operations.md).

---

## 10. Known Issues, Gotchas and Lessons Learned

Read this before modifying the system. 10.1–10.11 are from v2.0 (Feb 2026),
10.12+ were learned during the Nov 2026 revival.

### 10.1 Blinka vs gpiozero GPIO conflict
BNO085 (Adafruit Blinka) initialises its own GPIO layer and breaks gpiozero on
the Pi 5: both ultrasonics stuck at 2.0 m. Fix (both parts required):
`virtual_bumper.py` sets `Device.pin_factory = LGPIOFactory()` **before**
importing `DistanceSensor`; the launch starts `bno085_imu` 3 s after
`virtual_bumper` (TimerAction).

### 10.2 Odometry calibration
`dist_scale` 0.001 (factory) → 0.01003 (calibrated). `wheel_base` 0.185 →
0.175. Use `straight_test` / `square_test`.

### 10.3 BNO085 quaternion rotation
Mounted Y-forward. Rotating only the vectors (gyro/accel) but not the
quaternion caused a 90° heading offset. Both are rotated.

### 10.4 LiDAR coordinate convention
The C1 datasheet is left-handed (0° opposite the cable, clockwise). The ROS
driver converts to right-handed; the URDF rotates the laser 180° about Z so
the cable side faces the rear.

### 10.5 Front zone wraps ±180°
The front sector straddles the scan's ±180° seam; `laser_safety` defines the
rear sector and treats everything else as front.

### 10.6 5 V ultrasonic damage
RCWL-1601 echo voltage = supply voltage. 5 V supply destroys Pi GPIO. Use 3.3 V.

### 10.7 TF extrapolation in RViz
Usually clock skew between rover and workstation. Check `chronyc tracking`
on both (both NTP-synced is enough).

### 10.8 LiDAR exclusion zones
The external antenna returned 6.8–10.7 cm at roughly 69–84° in the raw
scan. The existing `laser_safety` exclusion covers 70° ±5° below 0.20 m
and affects only the safety node. The separate 12 cm SLAM filter keeps
antenna hits out of new scans used for mapping. Existing maps may still
contain old reflections. Start a new map for a clean test.

### 10.9 Magnetometer interference
Magnetometer heading fought SLAM's heading (crabbing). Only gyro yaw rate is fused.

### 10.10 SLAM Toolbox lifecycle silent failure
As a plain Node it stays "unconfigured" with no errors. The launch sends
configure/activate.

### 10.11 Brownout on pivot turns
Full pivots (tracks opposing) brown out the chassis battery and reset the
ESP32. `serial_bridge` converts pure rotation into one-sided pivots for every
`/cmd_vel` source, and the Nav2 BT avoids Spin.

### 10.12 (new) Unscoped `udevadm trigger` removes `/dev/gpiochip4`
Raspberry Pi OS creates a compatibility alias `/dev/gpiochip4 → gpiochip0`
(`/usr/lib/udev/rules.d/60-gpiochip4.rules`, rule guarded by
`test ! -c /dev/gpiochip4`). A bare `sudo udevadm trigger` replays it as a
"change" event; the guard now fails and udev drops the alias. The container's
gpiozero 2.0.1 hard-codes chip 4 on a Pi 5 ("revision 0x17"), so
`virtual_bumper` crashes with `lgpio.error: 'can not open gpiochip'`.
Fix: `sudo udevadm trigger --action=add --subsystem-match=gpio` or reboot.
Prevention: always scope triggers (`--subsystem-match=tty` for the LiDAR rule).

### 10.13 (new) Pi under-voltage with SLAM + Nav2 on battery
Measured 2026-11-29: with the full stack running, `throttled=0x50005`
(under-voltage and throttling **now**), 5 V rail 4.68 V, CPU capped at
1000 MHz. With the stack stopped: 4.85 V, history-only flags. The brain pack
cannot sustain full load. Use a proper 5 V / 5 A supply for long sessions;
for v2 see [hardware_guide.md](hardware_guide.md). Watch it live in the
"rover health" window.

### 10.14 (new) Cross-distro ROS 2
Workstations on newer Ubuntu (26.04 ships ROS 2 Lyrical) must not talk to the
Jazzy rover with Lyrical tools. Run Jazzy in a Distrobox (`ugv-dev`) and make
`.bashrc` source whichever distro exists ([laptop_setup.md](laptop_setup.md)).

### 10.15 (new) RViz Odometry covariance
serial_bridge publishes 1e6 variance for z/roll/pitch. RViz draws that as a
km-sized ellipsoid that tints the whole scene yellow. Covariance drawing is
off in the shipped `.rviz` layouts.

### 10.16 Container startup and map storage
No `restart:` policy in compose; after a reboot start it (`ugvsession` does).
Maps saved under `/root/ros2_ws/maps` vanish if the container is recreated.
Named GUI maps persist in the Pi source mount under `.ugv02-maps`.

### 10.17 (new) Firewall on workstations
Ubuntu's `ufw` blocks DDS. Allow UDP 7400–7700 from the LAN subnet.

### 10.18 (new) Unpinned pip packages break image rebuilds
The Nov 2026 rebuild (`--no-cache`) pulled Adafruit-Blinka 10.4 (was 8.69),
whose Pi 5 backend imports `gpiod`, which is not installed: `bno085_imu`
died at import (`ModuleNotFoundError: No module named 'gpiod'`). Fixed by
pinning the Feb 2026 pip set in the Dockerfile. Blinka also interacts with
gpiozero (§10.1), so change these pins only together with a full sensor
test (IMU data at 50 Hz **and** both ultrasonics reading changing values).

### 10.19 (new) Slow shutdown and sllidar core dumps
On Ctrl+C some launches don't stop within 5 s; ros2 launch escalates to
SIGTERM, and `sllidar_node` then aborts and writes a ~16 MB `core.*` file in
`/root/ros2_ws` (14 of them, 3.2 GB, had accumulated by Nov 2026).
Harmless at run time but fills the SD card. Check with
`docker exec ugv_brain ls /root/ros2_ws/core.*`; see roadmap Goal D.

---

## 11. Operator Workstations

Any Linux PC on the same LAN can operate the rover. Setup:
[laptop_setup.md](laptop_setup.md); daily use: [operations.md](operations.md).
Summary: Distrobox `ugv-dev` (osrf/ros:jazzy-desktop-full + imu-tools +
teleop), `.bashrc` distro switch, `ROS_DOMAIN_ID=0`, ufw rule, SSH key to the
rover, clone of this repo at `~/Dev/UGV02`, `laptop/ugvsession` to open the
session. Several workstations can be connected at once. Only one may drive.

### Optional operator console (24 December 2026)

The [PyQt6 console](../laptop/ugv02-console/README.md) runs on the
workstation. See the [operator guide](operator_console.md) for daily use.
The console reads ROS telemetry and Pi health over SSH. It uses
MediaMTX's [RTSP video](operator_console.md#camera-and-map) at 320 × 240
and 10 fps. The console tries TCP then UDP at startup. A background reader
keeps one pending frame. Manual driving pauses at 1,000 ms of measured video age. The standard launcher opens WebRTC in a browser.
`ugvsession live` opens a read-only viewer of a running launch. It leaves the rover services unchanged.

Open **Missions** in `ugvsession sim` to [edit and test plans](operator_console.md#plan-and-test-a-mission)
offline. For [onboard execution](operator_console.md#run-a-managed-mission),
run `ugvsession drive`, open **Missions** and choose **Mission control**.
The onboard supervisor enforces both per-mission policies and sends absolute
goals through NavigateToPose. The terminal executor ignores policy comments.

The shared console uses the installed [drive controller](drive_controller.md).
A new session starts in locked manual mode. Rejoining preserves the current
mode and plan. [Change control](operator_console.md#switch-control-without-losing-the-map)
inside the GUI to preserve the running SLAM map and paused mission.
It uses the installed SSH relay and a local
Unix socket. The same serial bridge handles terminal, mission and Nav2
inputs in ROS mode. It enforces exclusive control, a 500 ms command
deadline, 450 ms sensor checks, the chassis battery and Pi thermal
checks, the original ramps and the one-sided pivot. Pi voltage and
throttling warnings are advisory. The terminal's 0.6 s key repeat timeout is
independent. See [manual recovery](operator_console.md#recover-from-a-pause)
and [ROS recovery](drive_controller.md#recover-from-a-stop).

In mapping sessions the Pi [detects frontiers](drive_controller.md#supervised-frontier-exploration)
and publishes display hints on `/ugv/frontiers`. Manual driving remains
operator-controlled. After explicit [Explore](operator_console.md#supervised-exploration)
confirmation, the supervisor checks short approaches, mapped clearance
and a route to the original start. If the actual pose or Nav2's first
point falls in a clipped grid cell, the Pi checks a connection to
reachable floor within 7 cm. The Pi sends
each forward destination to the same Nav2 navigator as a `G` goal.
For a near U-turn it can select a checked waypoint to one side first.
The Pi verifies each
[arrival in the SLAM map](drive_controller.md#arrival-in-the-slam-map)
after standstill. Nav2 recovery, lack of a usable approach or two
consecutive stops for lost mapped clearance ahead can trigger a
[checked straight backup](drive_controller.md#straight-backup-during-exploration),
followed by a fresh survey. The default 7 cm braking allowance extends
the forward check to 14 cm and shortens the reverse command to 23 cm
within a checked 30 cm strip. The original 30 cm radial clearance
still applies. Explore allows five backups per confirmed forward arrival
or operator resume. A recovery can continue after three ordinary replans.
Each repeat requires a forward attempt and measurable SLAM progress or
heading change. A lost link or protective stop pauses exploration until
the operator intervenes.

---

## 12. Future Expansion

See [roadmap.md](roadmap.md). Highlights: control and software updates from
any workstation (in progress), recorded ESP32 firmware version and update
path, power-system upgrade, RTK GNSS (`gps_link` placeholder in the URDF,
second EKF + navsat_transform), arc-backup recovery.
18 GPIO pins and SPI0 are free ([wiring_reference.md](wiring_reference.md) §7).

---

## 13. Quick Reference

```bash
# Workstation
ugvsession sim          # offline driving and mission simulation
ugvsession drive        # pre-flight, manual drive, mapping and missions
ugvsession live         # read-only viewer for an existing launch
ugvsession status       # read-only health and launch state
ugvsession stop         # end the shared launch after saving the map

# Rover host
cd ~/ugv02-mapper && git pull                 # get new software
docker exec -it ugv_brain bash -ic rebuild    # rebuild ROS packages
docker compose -f ~/ugv02-mapper/ugv_bot/docker-compose.yaml up -d
~/ugv02-mapper/utilities/rover_health.sh
vcgencmd get_throttled                        # 0x0 = OK

# Inside ugv_brain
ros2 launch ugv_bringup ugv_slam_launch.py
ros2 run ugv_bringup wasd_teleop              # W/S/A/D, Q/E pivot, release = stop, Ctrl+C quit
ros2 run ugv_bringup ugv_dashboard
ros2 run ugv_bringup mission_executor --ros-args -p mission_file:=/root/ros2_ws/src/ugv_bringup/missions/nav2_test.txt
savemap ; savegraph
```

| Key value | |
|---|---|
| wheel_base / dist_scale | 0.175 m / 0.01003 |
| ESP32 serial | /dev/ttyAMA0, 115200 |
| LiDAR | /dev/rplidar, 460800, ~10 Hz |
| I2C | BNO085 0x4A, INA219 0x41, 100 kHz |
| IMU / EKF rate | 50 Hz / 20 Hz |
| Map resolution | 0.05 m |
| [Stop distances](drive_controller.md#stop-distances) | LiDAR 0.30 m front and 0.15 m rear, front sonar 0.15 m |
| Speeds | 0.3 m/s straight, arc 0.15 m/s + 0.10 rad/s, pivot 0.25 rad/s |
| ROS_DOMAIN_ID | 0 |

**Troubleshooting order:** ultrasonics dead or stuck at 2.0 m → §10.12 then
§10.1 · distances wrong → §10.2 · heading 90° off → §10.3 · LiDAR mirrored →
§10.4 · RViz TF errors → §10.7 · two TF publishers → §4.5 · no `/map` →
§10.10 · rover spins in recovery → §7.1 · Pi slow/throttled → §10.13.

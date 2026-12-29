# UGV02 system architecture

[Documentation index](README.md) · [Node diagram](ugv02_node_graph_v5.svg) · [ROS topics](#8-ros-2-topic-reference) · [Portable overview](UGV02_System_Documentation.docx)

## 1. Control and data flow

The Raspberry Pi 5 runs the ROS 2 Jazzy graph in `ugv_brain`. Sensor
drivers supply the [EKF](#5-sensor-fusion-ekf) and [SLAM](#6-slam).
Nav2 plans in the map frame and follows paths using filtered odometry.
Every velocity source passes through the installed [drive controller](drive_controller.md)
before the serial bridge writes a motor command.

The workstation sends manual inputs or uploads a plan over SSH. For
[Explore](#frontier-exploration), the Pi generates its own destinations.
The Pi enforces the selected radio policy for the duration of the run.
An Independent run can continue with the laptop disconnected.

## 2. Hardware

The [hardware guide](hardware_guide.md) identifies the components,
their positions and the two power supplies. Use the [wiring reference](wiring_reference.md)
for connections and the [Pi rebuild procedure](UGV02_SOP.md) for host setup.

### 2.1 Chassis interface

The stock ESP32 drives the two tracks, counts encoder pulses and reports
chassis voltage and IMU data. The bridge opens `/dev/ttyAMA0` through
the mounted `/dev`. [Compose](../ugv_bot/docker-compose.yaml) also maps
the UART to `/dev/serial0`. At launch the Pi applies its [selected profile](hardware_profiles.md#what-the-profile-controls) to the bridge
and Nav2. [Calibrate each chassis](calibration_reference.md) before relying
on the reported travel distance.

#### ESP32 JSON protocol (as used by `serial_bridge.py`)

Newline-terminated JSON over UART at 115200 baud.

| Direction | Message | Meaning |
|---|---|---|
| Pi → ESP32 | `{"T":1,"L":<l>,"R":<r>}` | Left/right wheel speed command, limited to ±0.25 m/s per track by default |
| ESP32 → Pi | `{"T":1001,"L":..,"R":..,"ax":..,"ay":..,"az":..,"gx":..,"gy":..,"gz":..,"mx":..,"my":..,"mz":..,"odl":..,"odr":..,"v":..}` | Feedback: wheel speeds, chassis IMU (accel/gyro/mag raw), cumulative odometry left/right (× `dist_scale` → m), battery voltage in centivolts (`1232` = 12.32 V) |

The bridge mixes wheel speeds after protection checks and ramping.
For manual arcs the steering value is a speed offset. For Nav2 controller
commands it [converts yaw rate](drive_controller.md#steering-on-a-nav2-goal)
to an offset using half the wheel separation and steering gain. A pure
rotation request becomes a one-sided pivot. [Track protection](drive_controller.md#track-protection)
limits rolling turns and acceleration and monitors encoder progress.
A chassis reset can still
invalidate wheel odometry. See [Task C](roadmap.md#task-c--chassis-odometry).

### 2.2 Pi host

On 29 November 2026 the Pi ran Raspberry Pi OS (Debian 13 trixie), kernel
`6.12.75+rpt-rpi-2712`, Docker Engine 29.3 and Compose v5.1. The recorded
EEPROM setting was `POWER_OFF_ON_HALT=1` and the firmware configuration
included `dtparam=hdmi=off`. See [host configuration](UGV02_SOP.md#2-prepare-the-hardware-and-host)
for the required UART and I2C settings.

### 2.3 Networking

- The December installation used internal `wlan0` at 2.4 GHz with the
  BSSID pinned and `disable_btm=1` for that profile. See the
  [Wi-Fi scan diagnosis, verification and rollback](operations.md#pi-wi-fi-and-command-timeouts)
  before changing routers or bands.
- The host is `ugv02.local` and accepts SSH keys. Docker uses host
  networking. ROS 2 uses Fast DDS multicast on domain 0 by default.
- Chrony on the rover uses the Debian NTP pool. Synchronise both machines
  before diagnosing [TF or video timing](operations.md#other-symptoms).
  The measured clock offset was below 2 ms on 29 November 2026.

## 3. Workstation connections

| Path | Responsibility |
|---|---|
| Control over SSH | The installed relay connects to a local Unix socket. Only one console owns control. [Mode changes](drive_controller.md#choose-a-starting-mode) keep the ROS launch alive. |
| [Telemetry readers](../laptop/ugv02-console/README.md#live-data-path) | The host reader reports Pi health. The ROS reader in the container forwards the map, scan, pose, safety flags and mission state. |
| [MediaMTX](operations.md#camera-server-settings) | The GUI consumes RTSP. The terminal launcher opens WebRTC in a browser. |
| [Optional terminal tools](laptop_setup.md#compatibility-and-terminal-tools) | Jazzy in the workstation's `ugv-dev` Distrobox uses DDS directly for RViz and teleop. The GUI needs no local ROS installation. |

## 4. Software

### 4.1 Host, container and repository layout

The Pi checkout lives at `~/ugv02-mapper`. Compose mounts `ugv_bot/src`
under `/root/ros2_ws/src`. The host runs the [health script](../utilities/rover_health.sh)
and supplies the camera files separately. The [container storage table](../ugv_bot/DOCKER_README.md#what-persists)
distinguishes these mounts from the installed workspace. Bringing up the
container leaves ROS idle until the launcher starts or joins a session.

### 4.2 Package `ugv_bringup`

| Component | Responsibility |
|---|---|
| `serial_bridge.py`, `track_protection.py`, `drive_policy.py`, `manual_input.py` | Serial feedback, validation, arbitration, motor ramp and output |
| `mission_relay.py`, `mission_transport.py` | Installed SSH relay and local control protocol 4 |
| `mission_supervisor.py`, `mission_runtime.py`, `mission_motion.py` | Onboard run state, action clients, motion and recovery |
| `frontier_observer.py`, `frontiers.py`, `exploration.py` | Fresh grid processing, ranked viewpoints, clearance moves and coverage outcome |
| `backtrack.py` | Recent measured Explore poses, reverse path checks and failed approach exclusions |
| `clearance_log.py` | [Private clearance decisions and local map crops](drive_controller.md#clearance-diagnostics) in the Pi container, written off the control thread |
| `map_store.py`, `profile_store.py` | Private persistent map snapshots and hardware selection under the host source mount |
| `config/rover_params.yaml`, `ugv_bringup/ugv02_original.yaml` | [Protection and device settings](drive_controller.md#configuration-and-protection) and [profile defaults](hardware_profiles.md) |
| `config/nav2_params.yaml`, `config/ugv02_nav_to_pose.xml` | Nav2 defaults and the recovery tree loaded from the source mount |

### 4.3 Nodes

| Node | Purpose | Key parameters |
|---|---|---|
| `ugv_serial_bridge` | ESP32 UART, odometry, shared [drive controller](drive_controller.md), combined safety flags | [Profile calibration and ramps](hardware_profiles.md#what-the-profile-controls), heading correction off in SLAM |
| `bno085_imu` | `/imu/data` 50 Hz, `/imu/mag`, `/imu/healthy`; re-init on errors (threshold 10, max 3, cooldown 10 s) | `i2c_address` 0x4A |
| `laser_safety` | Front/rear clear flags and min distances per sector | [Directional stops](drive_controller.md#stop-distances) and [antenna exclusion](#102-lidar-and-imu-frames) |
| `slam_scan_filter` | Copies `/scan` to `/scan_slam` for SLAM Toolbox | `min_range` 0.12 m in all directions |
| `virtual_bumper` | Ultrasonic distances, front clear flag | [Sonar stops](drive_controller.md#stop-distances), 0.02–4.0 m, 10 Hz |
| `wasd_teleop` | `/cmd_vel` from keyboard | [Terminal input and timeout](operations.md#terminal-controls) |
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
| 3 s | bno085_imu ([must start after virtual_bumper](#101-blinka-vs-gpiozero-gpio-conflict)) |
| 5 s | SLAM Toolbox (LifecycleNode, auto configure → activate) |
| 10 s | Nav2 servers and lifecycle manager start. Verify activation before use |

Other launches: `ugv_ekf_launch.py` (EKF, no SLAM/Nav2 — for calibration),
`ugv_core_lidar.launch.py` (drivers + safety + IMU + camera, no EKF; serial
bridge publishes odom→base_link itself). `ugv_core.launch.py` provides the older core variant without the BNO085 node. All four read the [selected profile](hardware_profiles.md)
for bridge calibration and the same [rover configuration](drive_controller.md#configuration-and-protection)
for hardware and protection settings. The standalone EKF launch now shares
the 4 m sonar range and defaults to heading correction off.

### 4.5 Coordinate frames

The robot frame uses X forward, Y left and Z up. SLAM Toolbox
publishes `map → odom`. The robot state publisher supplies the fixed
transforms from `base_link` to `brain_link`, `camera_link`, `sonar_left_link`,
`sonar_right_link`, `laser` and `imu_link`. See [physical layout](hardware_guide.md#2-physical-layout)
for offsets and rotations in the URDF.

For `odom → base_link`, the EKF owns TF in EKF and SLAM launches.
The bridge owns it in the core launches. Never run both broadcasters.

## 5. Sensor Fusion (EKF)

robot_localization EKF, `ekf.yaml`, 20 Hz, `two_d_mode: true`, world frame
`odom`, output `/odometry/filtered` + TF odom→base_link.

Strategy: **velocity-only fusion**.

| Source | Fused | Not fused (why) |
|---|---|---|
| `/odom` (wheels) | vx, vyaw | x, y (would anchor the EKF and fight SLAM corrections) |
| `/imu/data` (BNO085) | vyaw (gyro) | absolute yaw (magnetometer corrupted by motors), linear accel (double-integration drift), roll/pitch (2D) |

SLAM scan matching adjusts the global map alignment. The EKF provides
smooth local motion. Neither can guarantee a valid map after an encoder
discontinuity. Check the scan against known features after a fault.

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

SLAM Toolbox requires a lifecycle launch. A plain node can remain
unconfigured without reporting an error. The launch requests configuration
and activates the node when it reaches the inactive state.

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
| Controller | Regulated Pure Pursuit | `FollowPath` uses velocity-scaled lookahead and [profile limits](hardware_profiles.md#what-the-profile-controls). `Checked` uses a 22 cm lookahead for approved forward paths. `Retrace` uses 16 cm for checked reverse paths. |
| Planner | SmacPlanner2D | 5 cm grid, no downsampling, unknown cells excluded |
| Global costmap | static + inflation | frame `map`, both costmaps share Explore's minimum radius (23 cm on UGV02 Original) |
| Local costmap | obstacle (from `/scan`) + inflation | frame `odom`, rolling 3 × 3 m. Ray clearing stays on. Footprint clearing is disabled to retain close returns. |
| Behaviours | BackUp, Wait, DriveOnHeading. Spin is registered but absent from the tree | Explore can also call BackUp and DriveOnHeading directly |
| Navigator | bt_navigator with `ugv02_nav_to_pose.xml` | goal topic `/goal_pose`, action `/navigate_to_pose` |
| Odometry | `/odometry/filtered` | |

### 7.1 Nav2 recovery

The [custom tree](../ugv_bot/src/ugv_bringup/config/ugv02_nav_to_pose.xml)
omits Spin to reduce chassis current spikes. It allows four top-level
retries. Recovery alternates between a backup and a backup with costmap
clearing and a two-second wait. Both request 0.50 m at 0.15 m/s.
`ForceSuccess` permits replanning even if a backup cannot finish. The
drive controller can still stop the run.

For a managed `G` goal, the [drive controller](drive_controller.md#nav2-recovery-handover)
waits for the outgoing Nav2 server to command zero and for the wheels to
stop before the other server can move the rover. The same rule applies
when returning to path following after backup. [Explore](drive_controller.md#frontier-exploration)
uses this same recovery sequence from clear starts before a backtrack.

### 7.2 Sending goals

The [managed console](operator_console.md#run-a-managed-mission) sends
an uploaded `G:x,y[,yaw]` through the Pi supervisor. With UGV02 Original
the Nav2 goal checker accepts a 0.25 m position tolerance and effectively
unrestricted final heading (6.28 rad). The managed timeout is 120 s per goal.
For RViz, direct action requests or the terminal executor use a
[separate ROS-mode launch](operations.md#5-navigate-nav2) with teleop closed.

### Frontier exploration

The Pi's frontier observer ranks viewpoints on the current grid. Explore
normally uses the same managed Nav2 action as a mission. It checks the
measured pose and received plans against the shared minimum. With UGV02
Original, a start between 23 and 30 cm from a mapped obstacle can use a
checked departure to a 30 cm viewpoint. With no usable departure or straight
exit it can request a [checked reverse path](drive_controller.md#backtracking)
through `/follow_path`. Afterward the Pi checks each `/compute_path_to_pose`
result before sending it to `/follow_path`, including the `G 0 0` return.
Coverage and return success are
separate results. See [selection and recovery](drive_controller.md#frontier-exploration),
[operator decisions](operator_console.md#frontier-exploration) and
[field results](development_history.md#2026-12-28--clearance-recovery-and-standstill).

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
| `/ugv/frontiers` | String (JSON) | Onboard frontier hints, selection state and preview messages |
| `/navigate_to_pose` (action) | NavigateToPose | Nav2 navigator, requested by managed goals, terminal executor or CLI |
| `/backup`, `/drive_on_heading` (actions) | BackUp, DriveOnHeading | Nav2 behaviour server |
| `/robot_description`, `/joint_states`, `/tf`, `/tf_static` | | robot_state_publisher etc. |

## 9. Diagnostics

Use [component checks](hardware_guide.md#5-bring-up-and-test-procedure-per-component)
for individual feeds and [troubleshooting](operations.md#10-troubleshooting)
for launch faults. Inspect [the active profile](hardware_profiles.md#use-a-profile-on-a-rover)
before comparing a reading with the defaults. A chassis reset can
[corrupt the odometry](operations.md#chassis-interruption) even if telemetry resumes.

## 10. Integration constraints

### 10.1 Blinka vs gpiozero GPIO conflict

Blinka initialising GPIO before gpiozero left both sonars stuck at 2.0 m.
`virtual_bumper.py` sets `Device.pin_factory = LGPIOFactory()` before
importing `DistanceSensor`. The launch starts `bno085_imu` three seconds
after `virtual_bumper`. Preserve both measures. Check the [Pi GPIO alias](../ugv_bot/DOCKER_README.md#troubleshooting)
and [pinned Python packages](../ugv_bot/DOCKER_README.md#build-and-verify)
before changing the drivers.

### 10.2 LiDAR and IMU frames

The C1 datasheet measures clockwise from the direction opposite the cable.
The driver converts to right-handed coordinates. The URDF applies a 180°
yaw rotation. In the raw scan, the front sector crosses the ±180° seam
and the rear centres on 0°. Both extend 30° either side of centre.

The antenna produced returns 6.8–10.7 cm away around 69–84°.
`laser_safety` excludes readings below 0.20 m at 70° ±5° for its own
checks. The separate [SLAM filter](drive_controller.md#stop-distances)
masks short returns in all directions on `/scan_slam`. Earlier maps
can still contain old reflections.

The BNO085 is mounted Y-forward. The driver rotates the vectors and the
orientation quaternion by −90° around Z. Rotating the vectors alone left
a 90° heading offset. The [EKF](#5-sensor-fusion-ekf) uses the gyro yaw rate.

### 10.3 Shutdown and storage

Some launches take longer than five seconds to stop after Ctrl+C.
When ROS escalates to SIGTERM, `sllidar_node` can abort and leave a core
dump in `/root/ros2_ws`. Inspect the files with
`docker exec ugv_brain find /root/ros2_ws -maxdepth 1 -name 'core.*' -ls`.
See the [deployment backlog](roadmap.md#hardware-and-deployment-backlog).

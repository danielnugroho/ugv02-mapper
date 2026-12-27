# UGV02 Geospatial Rover

An autonomous indoor mapping and navigation platform built on the Waveshare UGV02 chassis, designed as a learning testbed for bridging geospatial analysis with robotics and AI.

The rover runs ROS 2 Jazzy on a Raspberry Pi 5, with SLAM Toolbox for mapping, Nav2 for autonomous navigation, and EKF sensor fusion — all containerized in Docker for reproducibility.

## Current Capabilities

- **Autonomous navigation** via Nav2 with SmacPlanner2D and Regulated Pure Pursuit controller
- **SLAM mapping** using SLAM Toolbox with loop closure and graph optimization
- **[Frontier exploration](docs/operator_console.md#frontier-exploration)** with Supervised or Independent operation, Pi-selected `G` goals, automatic return to map origin and manual takeover
- **EKF sensor fusion** combining wheel odometry velocities with BNO085 IMU gyroscope
- **Pre-programmed missions** with mixed relative (drive/turn) and absolute (Nav2 waypoint) commands
- **WASD teleoperation** with real-time WebRTC video feed
- **[Python operator console](laptop/ugv02-console/README.md)** with a live camera, SLAM map, control stick, proximity sensors, battery readings and Pi health in one window
- **Dual-layer obstacle detection** from 360° LiDAR and front-facing ultrasonics
- **Brownout protection** that prevents pivot turns from crashing the chassis battery
- **Calibration tools** with surveying-grade closure error analysis
- **Sub-5cm closure error** on 1-meter square traverse tests

## Hardware

| Component | Model | Purpose |
|-----------|-------|---------|
| Chassis | Waveshare UGV02 (ESP32) | Differential drive, encoders |
| Computer | Raspberry Pi 5 8GB | ROS 2 host, sensor processing |
| LiDAR | Slamtec RPLidar C1 | 360° scanning, SLAM, obstacle detection |
| IMU | Adafruit BNO085 | 9-DOF orientation (gyro fused by EKF) |
| Camera | RPi Global Shutter (IMX296) | WebRTC in the browser or RTSP in the operator console |
| Ultrasonics | RCWL-1601 x2 | Close-range front obstacle detection |
| WiFi | TP-Link USB dongle (lsusb: TL-WN722N v2/v3) + Pi internal WiFi | Extended-range connectivity |
| Power | 2x Waveshare UPS-3S (3×18650) | Separate chassis and computer batteries |

## Architecture

![Node Graph](docs/ugv02_node_graph_v5.svg)

The system uses a layered architecture:

- **Hardware layer:** ESP32 motor control, sensors on GPIO/I2C/USB/CSI
- **Driver layer:** ROS 2 nodes bridging hardware to topics (`serial_bridge`, `sllidar_node`, `bno085_imu`, `laser_safety`, `virtual_bumper`)
- **Fusion layer:** EKF for odometry, SLAM Toolbox for mapping and drift correction
- **Navigation layer:** Nav2 stack with custom behavior tree (eliminates spin recovery for brownout safety)
- **Application layer:** Teleoperation, mission execution, dashboard, calibration tools

All motor commands pass through `serial_bridge` as a single chokepoint, where safety gating, velocity ramping, heading correction, and brownout protection are enforced universally.

## Quick Start

### Prerequisites
- Raspberry Pi 5 with Raspberry Pi OS Lite (Debian Trixie)
- Docker with the Compose v2 plugin (`docker compose`, not the old `docker-compose`)
- Hardware wired per the System Documentation

### Build and Run

```bash
# Clone the repository
git clone https://github.com/danielnugroho/ugv02-mapper.git
cd ugv02-mapper

# Install udev rule for LiDAR (one time)
sudo cp ugv_bot/99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger --action=add --subsystem-match=tty

# Build the Docker container
cd ugv_bot
docker compose build --no-cache    # ~20 min on Pi 5

# Start the container
docker compose up -d

# Enter and build ROS 2 package
docker exec -it ugv_brain bash
cd /root/ros2_ws && colcon build && source install/setup.bash

# Launch the full system (SLAM + Nav2)
ros2 launch ugv_bringup ugv_slam_launch.py
```

In separate terminals (inside the container):
```bash
ros2 run ugv_bringup wasd_teleop      # Keyboard control
ros2 run ugv_bringup ugv_dashboard    # System monitoring
```

### Operate from a Workstation

After [workstation setup](docs/laptop_setup.md#python-console-on-the-host),
run one of these commands in a laptop terminal. From a checkout, substitute
`./laptop/ugvsession` for `ugvsession`.

| Workstation command | What it does |
|---|---|
| `ugvsession sim` | Practise offline and test plans in **Missions**. No rover required. |
| `ugvsession drive` | Run pre-flight and open one console for driving, mapping and missions. |
| `ugvsession live` | Watch an existing session with read-only video and telemetry. |
| `ugvsession status` | Read rover health and launch state without starting the container. |
| `ugvsession stop` | Stop the shared ROS launch for everyone. Save the map first. The Pi stays on. |

### Python operator console

The [console](laptop/ugv02-console/README.md) combines the dashboards,
live camera, map and controls. With Python 3.10+, PyQt6 and PyYAML installed,
`ugvsession sim` opens the simulator. Select **Missions** to
[edit a plan and simulate radio loss](docs/operator_console.md#plan-and-test-a-mission).

![Offline simulator showing the camera, map, stick, proximity, batteries and Pi health](docs/console-previews/drive.png)

For live driving, use a [matching Pi controller](docs/operations.md#7-updating-the-rover-software).
`ugvsession drive` starts the container if needed. On a fresh launch,
[choose a map](docs/operator_console.md#choose-a-map) with **New map**,
**Continue mapping** or **Localisation only**. Drag on a saved map to set
the starting position and heading. The drive starts locked. Park and use
**Session → Save map** to keep a named copy on the Pi.
Rejoining keeps the current map, mode and plan. Use **Missions** to
view the plan and **Mission control** to [run it](docs/operator_console.md#run-a-managed-mission).
**Take manual control** lets you reposition without restarting SLAM.
Open **Hardware** to [tune a different chassis](docs/hardware_profiles.md).
**UGV02 Original** preserves the tested drive, mission and Nav2 settings.
Each Pi keeps its own selection. Editing a profile leaves the running session unchanged.
Straight mission steps use the profile's forward and reverse limits. An
`S` step can reduce the requested speed. See [configuration and protection](docs/drive_controller.md#configuration-and-protection)
for onboard hardware settings and laptop video thresholds.

See the [operator guide](docs/operator_console.md) or [print the one-page reference](docs/UGV02-driving-reference.pdf).

The original [terminal workflow](docs/operations.md#standard-terminal-session)
and [older commands](docs/laptop_setup.md#compatibility-and-terminal-tools) remain available.

### Run a Mission

The following command uses the terminal executor inside a standard ROS session.
For the GUI, use the [managed mission guide](docs/operator_console.md#run-a-managed-mission).

```bash
ros2 run ugv_bringup mission_executor \
  --ros-args -p mission_file:=/root/ros2_ws/src/ugv_bringup/missions/nav2_test.txt
```

### Updating the Rover

Develop on the laptop, push to GitHub, then pull on the rover. The rover's clone
is pull-only; the container mounts `ugv_bot/src`, so no image rebuild is needed
for code changes.

```bash
# On the laptop: commit and push as usual, then
ssh <user>@ugv02.local 'cd ~/ugv02-mapper && git pull'

# Rebuild ugv_bringup inside the container, then restart your launch
ssh -t <user>@ugv02.local docker exec -it ugv_brain bash -ic rebuild
```

Only `Dockerfile` changes need `docker compose build`. The LiDAR driver
source (`ugv_bot/src/sllidar_ros2/`) is not tracked; the prebuilt copy in the
image is used unless you clone it into `src/` yourself.

> **Udev caution:** never run a bare `sudo udevadm trigger` on the rover. It
> re-plays every rule as a "change" event, which drops Raspberry Pi OS's
> `/dev/gpiochip4` compatibility alias and makes `virtual_bumper` fail with
> `can not open gpiochip`. Always scope it with `--subsystem-match=...`.

## Documentation

**Start at [docs/README.md](docs/README.md)** — it maps every document to the
situation it is for. The main ones:

- **[System Documentation](docs/system_documentation.md)** — the whole system as it is today (v3.0, Nov 2026): hardware, software, EKF/SLAM/Nav2, topics, rebuild, lessons learned
- **[Rover drive controller](docs/drive_controller.md)** explains common safety checks, command ownership and stop recovery for manual driving, missions and Nav2.
- **[Operator console guide](docs/operator_console.md)** covers the keyboard, stick, camera, paused motion and disarming.
- **[Printable driving reference](docs/UGV02-driving-reference.pdf)** covers both GUI commands, driving, recovery and shutdown on one A4 page.
- **[Operations Runbook](docs/operations.md)** — sessions, driving, mapping, Nav2 goals, missions, updating the rover, troubleshooting
- **[Operator Workstation Setup](docs/laptop_setup.md)** — any Ubuntu PC: Jazzy in Distrobox, firewall, RViz layouts, `ugvsession`
- **[Hardware Guide](docs/hardware_guide.md)** — bill of materials, power measurements, bring-up tests, recommendations for a v2 build
- **[Wiring Reference](docs/wiring_reference.md)** — authoritative pin assignments
- **[Standard Operating Procedure](docs/UGV02_SOP.md)** — detailed step-by-step rebuild from a blank SD card
- **[Calibration Reference](docs/calibration_reference.md)** and **[Mission Executor Reference](docs/mission_executor_reference.md)**
- **[Development History](docs/development_history.md)** and **[Roadmap](docs/roadmap.md)**
- [System Documentation v2.0 (.docx, Feb 2026 snapshot)](docs/UGV02_System_Documentation_v2.0.docx)
- **[CLAUDE.md](CLAUDE.md)** — orientation and rules for working on this repo with an AI assistant

## Project Context

This rover is the first phase of a 15–20 year project to bridge geospatial analysis with autonomous robotics. The UGV02 serves as a classroom for mastering indoor SLAM and navigation fundamentals before expanding to outdoor RTK GNSS integration and more complex autonomous systems.

The approach emphasizes empirical validation (surveying-grade closure testing), systematic calibration, and proving each subsystem independently before integration — principles borrowed from professional surveying methodology.

## Future Plans

- RTK GNSS module integration for outdoor centimeter-level positioning
- Field validation of both Explore modes in larger indoor spaces
- Custom Nav2 recovery behaviors (arc-backup instead of spin)
- Enhanced BNO085 IMU handling with UWB beacon support

## License

This project is licensed under the GNU General Public License v3.0 — see [LICENSE](LICENSE) for details.

## Author

Daniel Nugroho — Geospatial Analyst / Robotics Researcher

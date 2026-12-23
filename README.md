# UGV02 Geospatial Rover

An autonomous indoor mapping and navigation platform built on the Waveshare UGV02 chassis, designed as a learning testbed for bridging geospatial analysis with robotics and AI.

The rover runs ROS 2 Jazzy on a Raspberry Pi 5, with SLAM Toolbox for mapping, Nav2 for autonomous navigation, and EKF sensor fusion — all containerized in Docker for reproducibility.

## Current Capabilities

- **Autonomous navigation** via Nav2 with SmacPlanner2D and Regulated Pure Pursuit controller
- **SLAM mapping** using SLAM Toolbox with loop closure and graph optimization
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

On any Ubuntu PC set up per [docs/laptop_setup.md](docs/laptop_setup.md),
one command runs pre-flight checks and opens the rover launch, health
monitor, dashboard, goals shell, teleop, RViz and camera:

```bash
ugvsession            # SLAM + Nav2;  'ugvsession core' for the basic stack
```

See [docs/operations.md](docs/operations.md) for driving keys, mapping,
Nav2 goals and shutdown.

### Python operator console

The [console](laptop/ugv02-console/README.md) combines both dashboards,
the camera, map and manual controls. With Python 3.10+ and PyQt6 on the
workstation, try the simulator from the repository root. The default mode
starts offline and needs no rover or ROS installation.

```bash
python3 laptop/ugv02-console/console.py
```

Run `ugvsession gui missions` for the [offline mission editor](docs/operator_console.md#plan-and-test-a-mission).
Create or open text plans, validate steps and simulate the route and radio loss.
Use `ugvsession gui` for the full simulator.

![Offline simulator showing the camera, map, stick, proximity, batteries and Pi health](docs/console-previews/drive.png)

For a real rover, [update and rebuild the Pi package](docs/operations.md#7-updating-the-rover-software) with the matching controller. Follow the [workstation setup](docs/laptop_setup.md#python-console-on-the-host)
and [operator guide](docs/operator_console.md). Use `ugvsession gui live` to
observe a running launch. For manual control, `ugvsession gui drive`
runs pre-flight and starts a new session locked. Use the standard launcher for
terminal Nav2 goals and missions. After installing the matching rover build,
`ugvsession gui missions --live` opens [managed mission control](docs/operator_console.md#run-a-managed-mission).
Both commands share one live session. [Take manual control and return to a mission](docs/operator_console.md#switch-control-without-losing-the-map)
without restarting SLAM. Rejoining leaves the current mode unchanged.
Upload and start are separate actions. New plans default to supervised radio
loss and pause for intervention on failure.

### Run a Mission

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
- Frontier exploration for autonomous area coverage
- Custom Nav2 recovery behaviors (arc-backup instead of spin)
- Enhanced BNO085 IMU handling with UWB beacon support

## License

This project is licensed under the GNU General Public License v3.0 — see [LICENSE](LICENSE) for details.

## Author

Daniel Nugroho — Geospatial Analyst / Robotics Researcher

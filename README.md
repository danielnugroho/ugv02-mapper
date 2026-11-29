# UGV02 Geospatial Rover

An autonomous indoor mapping and navigation platform built on the Waveshare UGV02 chassis, designed as a learning testbed for bridging geospatial analysis with robotics and AI.

The rover runs ROS 2 Jazzy on a Raspberry Pi 5, with SLAM Toolbox for mapping, Nav2 for autonomous navigation, and EKF sensor fusion — all containerized in Docker for reproducibility.

## Current Capabilities

- **Autonomous navigation** via Nav2 with SmacPlanner2D and Regulated Pure Pursuit controller
- **SLAM mapping** using SLAM Toolbox with loop closure and graph optimization
- **EKF sensor fusion** combining wheel odometry velocities with BNO085 IMU gyroscope
- **Pre-programmed missions** with mixed relative (drive/turn) and absolute (Nav2 waypoint) commands
- **WASD teleoperation** with real-time WebRTC video feed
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
| Camera | RPi Global Shutter (IMX296) | Visual feedback via WebRTC |
| Ultrasonics | RCWL-1601 x2 | Close-range front obstacle detection |
| WiFi | TP-Link TL-WN725N | Extended-range connectivity |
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

- **[System Documentation](docs/UGV02_System_Documentation_v2.0.docx)** — Complete hardware/software reference with wiring, architecture, and rebuild procedures
- **[Standard Operating Procedure](docs/UGV02_SOP.md)** — Step-by-step system rebuild and recovery guide
- **[Calibration Reference](docs/calibration_reference.md)** — How to calibrate odometry and validate with closure tests
- **[Operator Laptop Setup](docs/laptop_setup.md)** — Jazzy in Distrobox on a newer Ubuntu, firewall, RViz layout, driving from the laptop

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

# UGV02 Docker Container - Rebuild Guide

## What's Included in This Container

The Dockerfile creates a fully self-contained environment with:

| Component | Purpose |
|-----------|---------|
| ROS 2 Jazzy | Robot Operating System framework |
| sllidar_ros2 | Pre-compiled RPLidar C1 driver |
| python3-serial | ESP32 communication |
| python3-gpiozero | GPIO for ultrasonic sensors |
| python3-smbus | I2C for battery monitor (INA219) |
| tf2-ros | Transform broadcasting |
| Build tools | cmake, git, gcc (for future packages) |

## Files Overview

```
├── Dockerfile           # Container build instructions
├── docker-compose.yaml  # Container runtime configuration
├── 99-rplidar.rules     # udev rule for LiDAR (install on Pi host)
└── src/                 # Your ROS 2 packages (mounted, not copied)
    └── ugv_bringup/
        ├── serial_bridge.py
        ├── wasd_teleop.py
        ├── ugv_dashboard.py
        ├── laser_safety.py
        └── ...
```

## Fresh Install / Rebuild Instructions

### Step 1: Install udev Rule (Pi Host - One Time Only)

```bash
# On Raspberry Pi (not in Docker)
sudo cp 99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty

# Verify (with LiDAR plugged in)
ls -la /dev/rplidar
# Should show: /dev/rplidar -> ttyUSB0
```

### Step 2: Stop Existing Container (If Running)

```bash
cd ~/ugv02-mapper/ugv_bot  # the git clone on the rover
docker compose down
```

### Step 3: Build Fresh Container

```bash
# Full rebuild (recommended for fresh start)
docker compose build --no-cache

# This will take 5-10 minutes as it:
#   1. Pulls ros:jazzy-ros-base
#   2. Installs all apt packages
#   3. Clones sllidar_ros2 from GitHub
#   4. Compiles sllidar_ros2
```

### Step 4: Start Container

```bash
docker compose up -d

# Verify it's running
docker ps
# Should show: ugv_brain container
```

### Step 5: Build Your Package (Inside Container)

```bash
# Enter the container
docker exec -it ugv_brain bash

# Build your ugv_bringup package
cd /root/ros2_ws
colcon build --packages-select ugv_bringup
source install/setup.bash

# Test it
ros2 launch ugv_bringup ugv_core_lidar.launch.py
```

## Quick Reference Commands

```bash
# Enter container
docker exec -it ugv_brain bash

# Rebuild your package (inside container)
rebuild   # alias for: cd /root/ros2_ws && colcon build && source install/setup.bash

# Or manually
cd /root/ros2_ws
colcon build
source install/setup.bash

# View logs
docker compose logs -f

# Restart container
docker compose restart

# Full rebuild from scratch
docker compose down
docker compose build --no-cache
docker compose up -d
```

## What's NOT in the Container (Mounted from Host)

These are mounted as volumes, so changes persist and don't require rebuild:

1. **Your code** (`./src` → `/root/ros2_ws/src`)
   - Edit on Pi, changes appear instantly in container
   - Still need `colcon build` after code changes

2. **MediaMTX** (`/home/dnugroho/videolink/`)
   - Video streaming server binary and config

3. **Timezone** (`/etc/timezone`, `/etc/localtime`)
   - Keeps container time synced with Pi

## Troubleshooting

### "Cannot open serial port /dev/rplidar"

```bash
# On Pi host, check device exists
ls -la /dev/rplidar

# If missing, check LiDAR is plugged in
lsusb | grep -i silicon

# Reload udev rules
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty
```

### virtual_bumper dies with "can not open gpiochip"

The container's `gpiozero` opens `/dev/gpiochip4` on a Pi 5, but newer kernels
expose the header GPIO as `gpiochip0`. Raspberry Pi OS provides a `gpiochip4`
alias via `/usr/lib/udev/rules.d/60-gpiochip4.rules`; a bare
`sudo udevadm trigger` removes it. Restore it (or simply reboot):

```bash
# On Pi host
sudo udevadm trigger --action=add --subsystem-match=gpio
ls -la /dev/gpiochip4          # Should show: /dev/gpiochip4 -> gpiochip0
```

Then restart the launch inside the container.

### "Package not found: ugv_bringup"

```bash
# Inside container
cd /root/ros2_ws
colcon build
source install/setup.bash
```

### Container won't start / crashes

```bash
# Check logs
docker compose logs

# Try running interactively
docker compose down
docker run -it --privileged --network host ugv_bot:latest bash
```

### Need to add a new apt package

Add to the Dockerfile RUN apt-get line, then rebuild:

```bash
docker compose build --no-cache
docker compose up -d
```

### Rolling back to the previous image

Before a rebuild, tag the working image (`docker tag ugv_bot:latest ugv_bot:<date>`).
To go back (on the Pi host):

```bash
docker tag ugv_bot:<date> ugv_bot:latest      # e.g. ugv_bot:2026-02
cd ~/ugv02-mapper/ugv_bot && docker compose up -d
docker exec -it ugv_brain bash -ic rebuild
```

`docker compose build` would overwrite `latest` again, so don't rebuild
while rolled back unless that's intended.

### After any rebuild: verify

IMU publishing at ~50 Hz (`/imu/data`), both ultrasonics reading changing
values (`/safety/dist_left|right`), no `process has died` in the launch log,
`ros2 lifecycle get /slam_toolbox` and `/bt_navigator` → `active [3]`.
Record versions: see docs/system_documentation.md §4.1.

## Version Info

- Base image: `ros:jazzy-ros-base`
- sllidar_ros2: Latest from GitHub main branch (unchanged since 2024-06-17, commit 3430009)
- Adafruit pip packages: pinned (see Dockerfile STAGE 3)
- Created: January 2026; rebuilt 29 November 2026 (slam_toolbox 2.8.5, navigation2 1.3.14, robot_localization 3.8.4)

# UGV02 GEOSPATIAL ROVER
## Standard Operating Procedure: System Rebuild & Recovery

**Document Version:** 1.0  
**Last Updated:** January 2026 (corrections and status note: November 2026)  
**Purpose:** Complete instructions to rebuild the UGV02 robot system from scratch after hardware failure, SD card corruption, or disaster recovery.

> **Read first — status as of November 2026.** This SOP was written in
> January 2026 and is still the detailed walk-through for OS, network, RTC and
> Docker setup, but parts of it are out of date. Where they disagree, these
> are authoritative:
>
> | Topic | Use instead |
> |---|---|
> | Current system state, condensed rebuild steps, lessons learned | [system_documentation.md](system_documentation.md) (§9 rebuild) |
> | Pins (ultrasonics moved to GPIO26/19 and 6/13 on 3.3 V in Feb 2026) | [wiring_reference.md](wiring_reference.md) |
> | Getting the code (sections 10.2–10.3 copy files by hand) | `git clone https://github.com/danielnugroho/ugv02-mapper.git ~/ugv02-mapper`, build from `~/ugv02-mapper/ugv_bot` |
> | Operator workstation (Appendix E describes a Fedora/LMDE distrobox) | [laptop_setup.md](laptop_setup.md) |
> | Driving, sessions, updates | [operations.md](operations.md) |
> | Calibration values | `wheel_base` 0.175, `dist_scale` 0.01003 ([UGV02 Original profile](hardware_profiles.md)) |
> | WiFi | Internal WiFi is currently enabled (wlan0); the USB dongle (lsusb: TL-WN722N v2/v3) is wlan1 |
> | Time sync | Rover and workstation both on internet NTP is sufficient; the laptop-as-chrony-server setup below is optional |
>
> Commands in this file already use `docker compose` (v2) and scoped
> `udevadm trigger --action=add --subsystem-match=tty`. Never run a bare
> `sudo udevadm trigger` (it breaks `/dev/gpiochip4`, see
> system_documentation.md §10.12).

---

# Table of Contents

1. [System Overview](#1-system-overview)
2. [Hardware Architecture](#2-hardware-architecture)
3. [Required Materials](#3-required-materials)
4. [Phase 1: Operating System Installation](#4-phase-1-operating-system-installation)
5. [Phase 2: Network Configuration](#5-phase-2-network-configuration)
6. [Phase 3: RTC Battery & Time Synchronization](#6-phase-3-rtc-battery--time-synchronization)
7. [Phase 4: Docker & ROS 2 Setup](#10-phase-7-docker--ros-2-setup)
8. [Phase 5: Hardware Integration](#10-phase-7-hardware-integration)
9. [Phase 6: Video Streaming Setup](#10-phase-7-video-streaming-setup)
10. [Phase 7: Verification & Testing](#10-phase-7-verification--testing)
11. [Appendix A: File Reference](#appendix-a-file-reference)
12. [Appendix B: GPIO Pin Assignments](#appendix-b-gpio-pin-assignments)
13. [Appendix C: Troubleshooting](#appendix-c-troubleshooting)
14. [Appendix D: Future Sensor Integration](#appendix-d-future-sensor-integration)
15. [Appendix E: Operator Workstation Setup (Distrobox)](#appendix-e-operator-workstation-setup-distrobox)

---

# 1. System Overview

## 1.1 Architecture Summary

The UGV02 Geospatial Rover is a mobile robotics platform designed for mapping autonomy research. It uses a **two-tier computing architecture**:

| Component | Role | Communication |
|-----------|------|---------------|
| **ESP32** (Embedded in UGV02 chassis) | Low-level motor control, encoder reading, basic telemetry | Serial UART (115200 baud) |
| **Raspberry Pi 5** (Main Brain) | ROS 2 stack, sensor fusion, autonomy algorithms | WiFi, GPIO, I2C, USB |

## 1.2 Communication Flow

```
┌──────────────────────────────────────────────────────────────────┐
│                    OPERATOR'S LAPTOP                              │
│  ┌─────────────┐  ┌─────────────┐  ┌──────────────────────────┐  │
│  │ SSH Terminal│  │ Web Browser │  │ RViz2 (Optional)         │  │
│  │ (wasd_teleop│  │ (WebRTC     │  │ (ROS 2 Visualization)    │  │
│  │  dashboard) │  │  Video)     │  │                          │  │
│  └──────┬──────┘  └──────┬──────┘  └────────────┬─────────────┘  │
└─────────┼────────────────┼──────────────────────┼────────────────┘
          │                │                      │
          ▼                ▼                      ▼
    ══════════════════ WiFi Network ══════════════════════════
          │                │                      │
          ▼                ▼                      ▼
┌─────────────────────────────────────────────────────────────────┐
│                    RASPBERRY PI 5 (Docker Container)             │
│  ┌─────────────────────────────────────────────────────────────┐│
│  │                    ROS 2 JAZZY (ugv_brain)                  ││
│  │                                                             ││
│  │  ┌──────────────┐ ┌──────────────┐ ┌──────────────────────┐││
│  │  │serial_bridge │ │laser_safety  │ │robot_state_publisher │││
│  │  │  /cmd_vel    │ │  /scan       │ │  /tf                 │││
│  │  │  /odom       │ │  /safety/*   │ │  URDF transforms     │││
│  │  └──────┬───────┘ └──────┬───────┘ └──────────────────────┘││
│  │         │                │                                  ││
│  │  ┌──────────────┐ ┌──────────────┐ ┌──────────────────────┐││
│  │  │virtual_bumper│ │ sllidar_ros2 │ │      MediaMTX        │││
│  │  │  GPIO        │ │  /dev/rplidar│ │  WebRTC/RTSP video   │││
│  │  └──────┬───────┘ └──────┬───────┘ └──────────┬───────────┘││
│  └─────────┼────────────────┼────────────────────┼─────────────┘│
└────────────┼────────────────┼────────────────────┼──────────────┘
             │                │                    │
             ▼                ▼                    ▼
     ┌───────────────┐ ┌───────────────┐  ┌────────────────────┐
     │ Ultrasonic    │ │ RPLidar C1    │  │ Global Shutter     │
     │ Sensors (2x)  │ │ (USB)         │  │ Camera (CSI)       │
     │ RCWL-1601     │ │               │  │ IMX296             │
     └───────────────┘ └───────────────┘  └────────────────────┘
             │
             ▼
┌─────────────────────────────────────────────────────────────────┐
│                    ESP32 (UGV02 Chassis)                         │
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────────────────┐  │
│  │ Motor Driver│  │ Encoders    │  │ Built-in IMU (MPU6050) │  │
│  │ L/R tracks  │  │ Odometry    │  │ ax, ay, az, gx, gy, gz │  │
│  └─────────────┘  └─────────────┘  └─────────────────────────┘  │
│                                                                  │
│  JSON Protocol: {"T":1,"L":0.5,"R":0.5} → {"odl":1234,"odr":1235}│
└─────────────────────────────────────────────────────────────────┘
```

## 1.3 Key Design Decisions

| Decision | Rationale |
|----------|-----------|
| **Docker Containerization** | ROS 2 runs in Docker to isolate dependencies and enable reproducible builds |
| **Dual Battery System** | Separate UPS modules for chassis and computer provide independent power management and graceful shutdowns |
| **Redundant Safety** | Both ultrasonic sensors (close-range) and LiDAR (360°) provide obstacle detection |
| **External WiFi Antenna** | TL-WN725N dongle with large antenna improves range for outdoor operations |
| **URDF-based Transforms** | All sensor frames defined in one file for easy maintenance and RViz visualization |

---

# 2. Hardware Architecture

## 2.1 Complete Hardware Inventory

| Component | Model/Part | Purpose | Interface |
|-----------|-----------|---------|-----------|
| Chassis | Waveshare UGV02 | Tracked mobile platform | - |
| Embedded MCU | ESP32 (built into UGV02) | Motor control, encoders | Serial UART |
| Main Computer | Raspberry Pi 5 8GB | ROS 2 host, sensor processing | - |
| LiDAR | Slamtec RPLidar C1 | 360° obstacle detection, SLAM | USB (460800 baud) |
| Camera | RPi Global Shutter (IMX296) | Visual feedback, machine vision | CSI (CAM0) |
| Lens | 6mm CS-mount | Field of view adjustment | - |
| Ultrasonics (2x) | RCWL-1601 | Close-range obstacle detection | GPIO |
| WiFi Adapter | TP-Link TL-WN725N | Extended-range connectivity | USB |
| UPS (Computer) | Waveshare UPS-3S (3×18650) | Raspberry Pi power | USB-C output, I2C monitoring |
| UPS (Chassis) | Waveshare UPS-3S (3×18650) | Chassis/ESP32 power | Built-in connection |

## 2.2 Physical Dimensions (URDF Reference)

These measurements are critical for the URDF file and localization accuracy:

| Element | Dimension | Notes |
|---------|-----------|-------|
| Chassis (L×W×H) | 160mm × 120mm × 50mm | base_link dimensions |
| Wheelbase | 185mm (nominal) | Distance between track centers; the calibrated `wheel_base` parameter is 0.175 m |
| Raspberry Pi 5 | 85mm × 56mm × 20mm | brain_link dimensions |
| RPLidar C1 | 38mm diameter × 36mm tall | laser link, mounted 70mm above ground |
| Camera height | 80mm above ground | camera_link position |

## 2.3 Power Budget

| Component | Typical Draw | Peak Draw | Notes |
|-----------|-------------|-----------|-------|
| Raspberry Pi 5 | 3-5W | 8W | With heatsink, active cooling |
| RPLidar C1 | 1.5W | 2W | During spin-up |
| Camera | 0.5W | 0.5W | Continuous |
| WiFi Dongle | 0.5W | 1W | During transmission |
| **Total (Computer)** | **~6W** | **~12W** | UPS-3S capacity: ~37Wh |

**Estimated runtime on full charge:** 3-6 hours (depending on workload)

---

# 3. Required Materials

## 3.1 Hardware for Rebuild

- [ ] microSD card (minimum 32GB, Class 10 or faster)
- [ ] SD card reader for your computer
- [ ] USB keyboard (for initial setup if needed)
- [ ] Monitor with mini-HDMI adapter (optional, SSH preferred)
- [ ] Ethernet cable (optional, for initial network setup)

## 3.2 Software Downloads

| Software | URL | Purpose |
|----------|-----|---------|
| Raspberry Pi Imager | https://www.raspberrypi.com/software/ | OS installation |
| MediaMTX (ARM64) | https://github.com/bluenviron/mediamtx/releases | Video streaming |

## 3.3 Source Code Files Checklist

These files should be backed up and available for restoration:

| File | Location in Container | Purpose |
|------|----------------------|---------|
| `Dockerfile` | `~/ugv02/` | Container build instructions |
| `docker-compose.yaml` | `~/ugv02/` | Container runtime configuration |
| `serial_bridge.py` | `ugv_bringup/ugv_bringup/` | ESP32 communication, odometry, TF broadcast |
| `virtual_bumper.py` | `ugv_bringup/ugv_bringup/` | Ultrasonic obstacle detection |
| `laser_safety.py` | `ugv_bringup/ugv_bringup/` | LiDAR-based safety with exclusion zones |
| `wasd_teleop.py` | `ugv_bringup/ugv_bringup/` | Keyboard manual control |
| `ugv_dashboard.py` | `ugv_bringup/ugv_bringup/` | Curses-based telemetry display |
| `ugv_core_lidar.launch.py` | `ugv_bringup/launch/` | Main launch file |
| `ugv02.urdf` | `ugv_bringup/urdf/` | Robot description (transforms) |
| `mediamtx.yml` | `~/videolink/` | Video streaming configuration |
| `setup.py` | `ugv_bringup/` | ROS 2 package setup |
| `package.xml` | `ugv_bringup/` | ROS 2 package manifest |

---

# 4. Phase 1: Operating System Installation

**Estimated time: 30-45 minutes**

## 4.1 Flash the SD Card

1. Launch **Raspberry Pi Imager** on your computer
2. **Select Device:** Raspberry Pi 5
3. **Select OS:** Raspberry Pi OS Lite (64-bit) — based on Debian Trixie
4. **Select Storage:** Your microSD card
5. **Click Next → Edit Settings**

### OS Customization Settings

**General Tab:**
- **Hostname:** `ugv02` (or your preferred name)
- **Username:** Your username (e.g., `dnugroho`)
- **Password:** Set a strong password
- **WiFi SSID & Password:** Enter your network credentials
- **Locale:** Set your timezone (e.g., `Australia/Sydney`)

**Services Tab:**
- [x] Enable SSH (Use password authentication)

6. Click **Save → Yes** to apply settings → **Yes** to confirm write
7. Wait for write and verification to complete

## 4.2 First Boot

1. Insert the SD card into Raspberry Pi 5
2. Connect power via the computer UPS USB-C output
3. Wait 2-3 minutes for first boot to complete
4. Find the Pi on your network:
   ```bash
   ping ugv02.local
   # Or check your router's DHCP client list
   ```
5. SSH into the Pi:
   ```bash
   ssh username@ugv02.local
   ```

## 4.3 System Update

```bash
sudo apt update && sudo apt upgrade -y
```

This may take 10-15 minutes. Reboot after completion:

```bash
sudo reboot
```

## 4.4 Enable Hardware Interfaces

```bash
sudo raspi-config
```

Navigate to **Interface Options** and enable:

| Interface | Setting | Purpose |
|-----------|---------|---------|
| I2C | Enable | UPS battery monitoring (INA219) |
| Serial Port | Enable port, Disable login shell | ESP32 communication |
| Camera (Legacy) | Not needed | We use libcamera (modern) |

Reboot after making changes.

---

# 5. Phase 2: Network Configuration

**Estimated time: 15-20 minutes**

## 5.1 Install Network Tools

```bash
sudo apt install -y wireless-tools wpasupplicant
```

## 5.2 Configure WiFi Adapter Priority

The TL-WN725N USB adapter should have higher priority than built-in WiFi.

Check interface names:
```bash
ip link show
# Typically: wlan0 = built-in, wlan1 = USB dongle

# Confirm which is which:
dmesg | grep wlan
```

Set priority (if using NetworkManager):
```bash
sudo nmcli connection modify "YourWiFiSSID" connection.autoconnect-priority 100
```

## 5.3 Static IP (Optional but Recommended)

For consistent SSH access:

```bash
sudo nmcli connection modify "YourWiFiSSID" ipv4.addresses 192.168.1.100/24
sudo nmcli connection modify "YourWiFiSSID" ipv4.gateway 192.168.1.1
sudo nmcli connection modify "YourWiFiSSID" ipv4.dns "8.8.8.8 8.8.4.4"
sudo nmcli connection modify "YourWiFiSSID" ipv4.method manual
```

## 5.4 Verify Network Configuration

```bash
# Check active interface
ip addr show

# Test connectivity
ping -c 4 google.com

# Check WiFi signal strength
iwconfig wlan1
```

---

# 6. Phase 3: RTC Battery & Time Synchronization

**Estimated time: 20-30 minutes**

This phase is **critical for ROS 2 multi-machine setups**. Without proper time synchronization, you will encounter TF extrapolation errors, SLAM failures, and sensor fusion problems.

## 6.1 Why This Matters

ROS 2 timestamps all messages using the system clock. When the robot (Raspberry Pi) and operator workstation (laptop/desktop) have different times—even by a few hundred milliseconds—you will see errors like:

```
[ERROR] Lookup would require extrapolation into the future. Requested time 1769839655.139822 
but the latest data is at time 1769839655.128258
```

**The Solution:**
1. **RTC Battery** - Preserves Pi's clock across power cycles (no more starting at 1970!)
2. **Chrony** - Synchronizes clocks between all machines in your ROS 2 network

## 6.2 Install RTC Battery (Raspberry Pi 5)

The Raspberry Pi 5 has a built-in RTC module. Unlike previous Pi models, it does **not** require an external RTC HAT—just a backup battery.

### Hardware Required

| Option | Part | Notes |
|--------|------|-------|
| **Recommended** | LIR2032 (rechargeable) | Safe with Pi 5's trickle charging |
| Alternative | CR2032 (non-rechargeable) | **Must disable charging** or battery may leak/explode |

**⚠️ CRITICAL:** Using CR2032 with charging enabled is dangerous!

### Physical Installation

1. Locate the **J5 connector** (labeled "BAT") next to the USB-C power connector
2. Connect battery holder with JST-PH 2-pin connector
3. Observe polarity! Positive (+) toward USB-C side

### Configuration

**For LIR2032 (rechargeable battery):**

```bash
# Edit boot config
sudo nano /boot/firmware/config.txt

# Add at the end, under [all]:
dtparam=rtc_bbat_vchg=3000000
```

This sets charging voltage to 3.0V (safe for LIR2032).

**For CR2032 (non-rechargeable) - Charging MUST be disabled:**

```bash
# Do NOT add rtc_bbat_vchg - charging is disabled by default
# Just verify charging is off:
cat /sys/devices/platform/soc/soc:rpi_rtc/rtc/rtc0/charging_voltage
# Should show: 0
```

### Enable Low-Power Wake Mode

This allows the Pi to wake from shutdown on a timer (useful for scheduled autonomous missions):

```bash
# Edit bootloader config
sudo rpi-eeprom-config --edit

# Set POWER_OFF_ON_HALT to 1:
POWER_OFF_ON_HALT=1
```

Reboot for changes to take effect.

### Verify RTC Operation

```bash
# Check RTC time
sudo hwclock -r

# Check system time
date

# After power cycle (unplug completely), verify time is preserved:
dmesg | grep rtc
# Should show: rpi-rtc soc:rpi_rtc: setting system clock to 2026-01-31...
```

### Using Wake Alarms (piwake function)

The `piwake` function is included in your Dockerfile's `.bashrc`. On the Pi host, add it manually:

```bash
# Add to ~/.bashrc on Pi host (not just Docker container):
piwake() {
  if [ -z "$1" ]; then
    echo "Usage: piwake <seconds>"
    return 1
  fi
  echo "Setting wake alarm for $1 seconds..."
  echo 0 | sudo tee /sys/class/rtc/rtc0/wakealarm > /dev/null
  echo "+$1" | sudo tee /sys/class/rtc/rtc0/wakealarm > /dev/null
  echo "Shutting down..."
  sudo poweroff
}
```

Usage:
```bash
# Shutdown and wake in 1 hour (3600 seconds)
piwake 3600

# Shutdown and wake in 30 minutes
piwake 1800
```

## 6.3 Install Chrony (Time Synchronization)

Chrony is superior to ntpd for robotics because it handles network interruptions gracefully and converges faster.

### Install on Raspberry Pi (Robot)

```bash
sudo apt install chrony -y
```

### Install on Operator Workstation (Laptop/Desktop)

On Ubuntu/Debian-based systems:
```bash
sudo apt install chrony -y
```

On Fedora:
```bash
sudo dnf install chrony -y
```

## 10.4 Configure Chrony - Server Mode (Operator Workstation)

Your laptop/desktop will act as the NTP server. The robot syncs to it.

**Why this architecture?** The workstation typically has internet access for accurate time. The robot syncs to the workstation, ensuring they're tightly coupled even if both drift from "true" time.

Edit `/etc/chrony/chrony.conf` on the **workstation**:

```bash
sudo nano /etc/chrony/chrony.conf
```

Add these lines at the end:

```conf
# Allow the robot (and any device on local network) to sync to this machine
allow 192.168.0.0/16
allow 10.0.0.0/8

# Serve time even if not synchronized to external source
# (useful for isolated networks without internet)
local stratum 10
```

Restart chrony:
```bash
sudo systemctl restart chronyd
```

Verify server is running:
```bash
chronyc tracking
chronyc clients   # Will show connected clients after robot connects
```

## 10.5 Configure Chrony - Client Mode (Robot/Raspberry Pi)

Edit `/etc/chrony/chrony.conf` on the **robot**:

```bash
sudo nano /etc/chrony/chrony.conf
```

Add these lines (replace `WORKSTATION_IP` with your laptop's IP or hostname):

```conf
# Sync to operator workstation as primary time source
# Use minpoll 0 and maxpoll 2 for fast convergence (important for robotics)
server WORKSTATION_IP iburst minpoll 0 maxpoll 2

# Alternative: if workstation has a static hostname
# server operator-laptop.local iburst minpoll 0 maxpoll 2

# Allow large time jumps on startup (robot may be way off after battery dies)
makestep 1 3

# Keep tracking even if server is unreachable
local stratum 12
```

Restart chrony:
```bash
sudo systemctl restart chronyd
```

## 10.6 Verify Time Synchronization

### On Robot (Client)

```bash
# Check sync status
chronyc tracking

# Look for:
# - Reference ID: Should show workstation IP
# - Stratum: Should be one higher than workstation (e.g., 11 if workstation is 10)
# - System time: Offset should be < 0.001 seconds for good sync

# Check sources
chronyc sources -v

# Force immediate sync (useful for testing)
sudo chronyc makestep
```

### Compare Clocks Directly

Run this simultaneously on both machines:
```bash
date +%s.%N
```

The values should match to within ~0.001 seconds (1ms) for good ROS 2 operation.

### Test During ROS 2 Operation

If you still see TF extrapolation errors after chrony setup:

```bash
# On robot - check offset
chronyc tracking | grep "System time"

# If offset is large, force a step correction
sudo chronyc makestep
```

## 10.7 Chrony Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| "Not synchronized" | Firewall blocking NTP | Open UDP port 123: `sudo ufw allow 123/udp` |
| Large offset persists | makestep not configured | Add `makestep 1 3` to chrony.conf |
| Robot can't find server | Wrong IP or hostname | Verify with `ping WORKSTATION_IP` |
| Offset creeps after initial sync | Polling interval too long | Use `minpoll 0 maxpoll 2` |

---

# 10. Phase 7: Docker & ROS 2 Setup

**Estimated time: 45-60 minutes (mostly waiting for builds)**

## 10.1 Install Docker

```bash
# Install Docker using convenience script
curl -fsSL https://get.docker.com -o get-docker.sh
sudo sh get-docker.sh

# Add your user to docker group (avoid sudo)
sudo usermod -aG docker $USER

# Log out and back in for group change to take effect
exit
```

After logging back in, verify Docker:
```bash
docker run hello-world
```

## 10.2 Create Project Directory Structure

```bash
mkdir -p ~/ugv02/src/ugv_bringup/ugv_bringup
mkdir -p ~/ugv02/src/ugv_bringup/launch
mkdir -p ~/ugv02/src/ugv_bringup/urdf
mkdir -p ~/ugv02/src/ugv_bringup/resource

# Create required empty files
touch ~/ugv02/src/ugv_bringup/resource/ugv_bringup
touch ~/ugv02/src/ugv_bringup/ugv_bringup/__init__.py
```

## 10.3 Copy Source Files

Copy all source files from your backup:

| Source File | Destination Path |
|-------------|-----------------|
| `Dockerfile` | `~/ugv02/` |
| `docker-compose.yaml` | `~/ugv02/` |
| `serial_bridge.py` | `~/ugv02/src/ugv_bringup/ugv_bringup/` |
| `virtual_bumper.py` | `~/ugv02/src/ugv_bringup/ugv_bringup/` |
| `laser_safety.py` | `~/ugv02/src/ugv_bringup/ugv_bringup/` |
| `wasd_teleop.py` | `~/ugv02/src/ugv_bringup/ugv_bringup/` |
| `ugv_dashboard.py` | `~/ugv02/src/ugv_bringup/ugv_bringup/` |
| `ugv_core_lidar.launch.py` | `~/ugv02/src/ugv_bringup/launch/` |
| `ugv02.urdf` | `~/ugv02/src/ugv_bringup/urdf/` |
| `setup.py` | `~/ugv02/src/ugv_bringup/` |
| `package.xml` | `~/ugv02/src/ugv_bringup/` |

## 10.4 Create LiDAR udev Rule

Create the udev rule for consistent LiDAR device naming:

```bash
sudo nano /etc/udev/rules.d/99-rplidar.rules
```

Add this line (single line, no breaks):
```
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", SYMLINK+="rplidar"
```

Apply the rule:
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger --action=add --subsystem-match=tty
```

Verify (with LiDAR plugged in):
```bash
ls -la /dev/rplidar
# Should show: /dev/rplidar -> ttyUSB0
```

## 10.5 Build Docker Container

**⚠️ IMPORTANT:** This step takes 20-30 minutes on a Raspberry Pi 5 as it compiles the sllidar_ros2 driver.

```bash
cd ~/ugv02
docker compose build --no-cache
```

The Dockerfile performs these steps automatically:
1. Pulls `ros:jazzy-ros-base` image
2. Installs system packages (python3-serial, python3-gpiozero, python3-smbus, etc.)
3. Clones and builds sllidar_ros2 driver from GitHub
4. Configures shell environment with helpful aliases

## 10.6 Start Container

```bash
docker compose up -d

# Verify it's running
docker ps
# Should show: ugv_brain container
```

## 10.7 Build ROS 2 Package

```bash
# Enter the container
docker exec -it ugv_brain bash

# Build your package
cd /root/ros2_ws
colcon build --packages-select ugv_bringup
source install/setup.bash
```

---

# 10. Phase 7: Hardware Integration

**Estimated time: 20-30 minutes**

## 10.1 ESP32 Serial Connection

Verify the serial device exists:
```bash
ls -la /dev/ttyAMA0
# Should return: crw-rw---- 1 root dialout 204, 64 Jan 31 12:00 /dev/ttyAMA0
```

### Physical Wiring (Pi 5 to ESP32)

| Pi 5 Pin | Signal | ESP32 Connection |
|----------|--------|------------------|
| Pin 6 | GND | GND |
| Pin 8 (GPIO14) | TX | RX |
| Pin 10 (GPIO15) | RX | TX |

**⚠️ CRITICAL:** TX and RX are crossed (Pi TX → ESP32 RX, Pi RX → ESP32 TX)

## 10.2 LiDAR Connection

1. Connect RPLidar C1 USB cable to any USB port on the Pi
2. Verify the symlink was created:
   ```bash
   ls -la /dev/rplidar
   # Should show: /dev/rplidar -> ttyUSB0
   ```

### RPLidar C1 Specifications
| Parameter | Value |
|-----------|-------|
| Baud rate | 460800 |
| Range | 0.05m - 12m |
| Scan rate | ~10 Hz (600 RPM) |
| Angular resolution | ~0.72° |
| Interface | USB (CP2102 chip, vendor 10c4, product ea60) |

## 10.3 Ultrasonic Sensors Wiring

| Function | Left Sensor | Right Sensor |
|----------|-------------|--------------|
| VCC (3.3V) | Pin 17 (shared) | Pin 17 (shared) |
| Trigger | Pin 37 (GPIO26) | Pin 31 (GPIO6) |
| Echo | Pin 35 (GPIO19) | Pin 33 (GPIO13) |
| GND | Pin 14 (shared) | Pin 14 (shared) |

> Updated Nov 2026 to the Feb 2026 rewiring (wiring_reference.md rev 2.0).
> Never power these sensors from 5 V.

## 10.4 I2C Connection (Battery Monitor)

The computer UPS module connects via I2C for voltage/current monitoring:

| Pi 5 Pin | Signal | UPS Module |
|----------|--------|------------|
| Pin 3 (GPIO2) | SDA | SDA |
| Pin 5 (GPIO3) | SCL | SCL |
| Pin 39 | GND | GND |

Verify I2C device detection:
```bash
sudo i2cdetect -y 1
# Should show address 0x40 (INA219)
```

## 10.5 Camera Connection

1. Connect ribbon cable from Global Shutter camera to **CAM0** port on Pi 5
2. Blue side of ribbon faces away from Pi's PCB
3. Verify camera detection:
   ```bash
   libcamera-hello --list-cameras
   # Should show: imx296 at 1-0010
   ```

---

# 10. Phase 7: Video Streaming Setup

**Estimated time: 15-20 minutes**

## 10.1 Download MediaMTX

```bash
# Create videolink directory
mkdir -p ~/videolink
cd ~/videolink

# Download MediaMTX (check for latest ARM64 version)
wget https://github.com/bluenviron/mediamtx/releases/download/v1.X.X/mediamtx_v1.X.X_linux_arm64v8.tar.gz

# Extract
tar -xzf mediamtx_*.tar.gz

# Make executable
chmod +x mediamtx
```

## 10.2 Configure MediaMTX

Copy `mediamtx.yml` to `~/videolink/`. Key settings for low-bandwidth teleop:

| Setting | Value | Purpose |
|---------|-------|---------|
| `source` | `rpiCamera` | Use libcamera |
| `rpiCameraWidth` | `320` | Low bandwidth |
| `rpiCameraHeight` | `240` | Matching aspect ratio |
| `rpiCameraFPS` under `paths.cam` | `10` | Reduced for WiFi |
| `rpiCameraBitrate` under `paths.cam` | `670000` | Target 670 kbps for H.264 |
| `rpiCameraCodec` | `softwareH264` | Software encoding |
| `rpiCameraIDRPeriod` under `paths.cam` | `10` | Refresh every second at 10 fps |
| Global `writeQueueSize` | `128` | Limit outgoing packet backlog |

For an existing installation, [merge the camera settings](operations.md#camera-server-settings)
and verify the mounted file before relaunching.

## 10.3 Update docker-compose.yaml Volume Mounts

Edit `docker-compose.yaml` to match your username:

```yaml
volumes:
  - /home/YOUR_USERNAME/videolink/mediamtx:/root/mediamtx
  - /home/YOUR_USERNAME/videolink/mediamtx.yml:/root/mediamtx.yml
```

## 10.4 Test Video Stream

After launching ROS 2 nodes:

| Protocol | URL |
|----------|-----|
| WebRTC (Browser) | `http://ugv02.local:8889/cam` |
| RTSP (VLC) | `rtsp://ugv02.local:8554/cam` |

---

# 10. Phase 7: Verification & Testing

**Estimated time: 30 minutes**

## 10.1 Launch ROS 2 System

```bash
# Enter container
docker exec -it ugv_brain bash

# Source environment (automatic if .bashrc is set up)
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash

# Launch all nodes
ros2 launch ugv_bringup ugv_core_lidar.launch.py
```

## 10.2 Verify All Components

### Check ROS 2 Topics

```bash
# In another terminal, enter container
docker exec -it ugv_brain bash

# List all topics
ros2 topic list
```

Expected topics:

| Topic | Type | Source |
|-------|------|--------|
| `/cmd_vel` | geometry_msgs/Twist | wasd_teleop |
| `/odom` | nav_msgs/Odometry | serial_bridge |
| `/scan` | sensor_msgs/LaserScan | sllidar_ros2 |
| `/tf` | tf2_msgs/TFMessage | robot_state_publisher, serial_bridge |
| `/ugv/telemetry` | std_msgs/String | serial_bridge |
| `/safety/front_clear` | std_msgs/Bool | laser_safety, virtual_bumper |
| `/safety/rear_clear` | std_msgs/Bool | laser_safety, virtual_bumper |
| `/imu/data_raw` | sensor_msgs/Imu | serial_bridge |

### Test Motor Control

```bash
# In a new terminal
ros2 run ugv_bringup wasd_teleop
```

Controls (hold the key; corrected Nov 2026):
- **W/S:** Forward/Backward
- **A/D:** Arc left/right
- **Q/E:** One-sided pivot left/right (Q does **not** quit)
- **Release the key:** stop (0.6 s dead-man)
- **Ctrl+C:** Quit

### Test Dashboard

```bash
ros2 run ugv_bringup ugv_dashboard
```

Verify all telemetry displays:
- Chassis battery voltage
- Computer battery voltage/current
- Ultrasonic distances
- LiDAR distances
- CPU temperature
- WiFi signal strength

### Test LiDAR

```bash
# Echo scan data
ros2 topic echo /scan --once

# Or with debug mode
ros2 run ugv_bringup laser_safety --ros-args -p debug:=true
```

## 10.3 RViz Visualization (From Laptop)

On your laptop with ROS 2 installed:

```bash
# Set ROS_DOMAIN_ID to match robot (default 0)
export ROS_DOMAIN_ID=0

# Launch RViz
rviz2
```

Add displays:
1. **TF** - Shows coordinate frames
2. **LaserScan** - Topic: `/scan`
3. **RobotModel** - Parameter: `robot_description`

---

# Appendix A: File Reference

## A.1 Directory Structure

```
~/ugv02/
├── Dockerfile                    # Container build instructions
├── docker-compose.yaml           # Container runtime config
└── src/
    └── ugv_bringup/
        ├── package.xml           # ROS 2 package manifest
        ├── setup.py              # Python package setup
        ├── resource/
        │   └── ugv_bringup       # Empty marker file
        ├── ugv_bringup/
        │   ├── __init__.py       # Python package init
        │   ├── serial_bridge.py  # ESP32 communication
        │   ├── virtual_bumper.py # Ultrasonic safety
        │   ├── laser_safety.py   # LiDAR safety
        │   ├── wasd_teleop.py    # Manual control
        │   └── ugv_dashboard.py  # Telemetry display
        ├── launch/
        │   └── ugv_core_lidar.launch.py
        └── urdf/
            └── ugv02.urdf

~/videolink/
├── mediamtx                      # Streaming server binary
└── mediamtx.yml                  # Configuration
```

## A.2 Key Configuration Parameters

### serial_bridge.py

All launches apply the selected [hardware profile](hardware_profiles.md).
The [rover parameters](drive_controller.md#configuration-and-protection)
set shared protections, device settings and standalone defaults.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `serial_port` | `/dev/ttyAMA0` | ESP32 serial device |
| `baud_rate` | `115200` | Serial communication speed |
| `wheel_base` | `0.175` | Calibrated distance between tracks (m) |
| `dist_scale` | `0.01003` | Calibrated odometry scale (m/count) |
| `protection.command_timeout_s` | `0.50` | Drive command expiry (s) |
| `protection.sensor_timeout_s` | `0.45` | Required sensor freshness (s) |
| `protection.chassis_cutoff_v` | `9.75` | Chassis battery cutoff (V) |

### laser_safety.py

Change [stop distances](drive_controller.md#stop-distances) for both sensor nodes and the serial bridge in `config/rover_params.yaml`.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `front_stop_distance` | `0.30` | Block below this range in front (meters) |
| `rear_stop_distance` | `0.15` | Block below this range behind (meters) |
| `zone_half_width` | `30.0` | Half-width of each detection zone (degrees) |
| `min_valid_range` | `0.05` | Shortest accepted scan range (m) |
| `min_blocked_points` | `3` | Points needed for the LiDAR flag. The bridge checks the nearest return too. |
| `debug` | `false` | Print distance diagram |

### virtual_bumper.py

| Setting | Value | Description |
|----------|-------|-------------|
| `stop_distance` | `0.15` | Block at or below this range on either front sonar (meters) |
| `max_range` | `4.0` | Max range (meters), raised from 2.0 in Feb 2026 |
| `left_trigger_gpio` / `left_echo_gpio` | `26` / `19` | Left sensor BCM GPIO pins |
| `right_trigger_gpio` / `right_echo_gpio` | `6` / `13` | Right sensor BCM GPIO pins |
| `queue_length` | `3` | Samples in the sonar filter |

---

# Appendix B: GPIO Pin Assignments

The January 2026 pin map that used to be here is obsolete (ultrasonics were
rewired in February 2026). The authoritative, complete 40-pin table is
[wiring_reference.md](wiring_reference.md). Summary:

| Pin | BCM GPIO | Function | Connected To |
|-----|----------|----------|--------------|
| 1 | - | 3.3V | BNO085 + INA219 VCC |
| 3 | GPIO2 | I2C SDA | BNO085 (0x4A) + INA219 (0x41) |
| 5 | GPIO3 | I2C SCL | BNO085 + INA219 |
| 6 | - | GND | ESP32 GND |
| 8 | GPIO14 | UART TX | ESP32 RX |
| 9 | - | GND | BNO085 + INA219 GND |
| 10 | GPIO15 | UART RX | ESP32 TX |
| 14 | - | GND | Ultrasonics L + R GND |
| 17 | - | 3.3V | Ultrasonics L + R VCC |
| 31 | GPIO6 | Output | Right ultrasonic trigger |
| 33 | GPIO13 | Input | Right ultrasonic echo |
| 35 | GPIO19 | Input | Left ultrasonic echo |
| 37 | GPIO26 | Output | Left ultrasonic trigger |

---

# Appendix C: Troubleshooting

## C.1 Common Issues

### Container Won't Start

**Symptoms:** `docker compose up` fails or container exits immediately

**Check:**
```bash
docker compose logs ugv_brain
```

**Common causes:**
1. Missing device: `/dev/ttyAMA0` or `/dev/rplidar` not present
2. Permission denied: Run `sudo chmod 666 /dev/ttyAMA0`
3. Docker daemon not running: `sudo systemctl start docker`

### No Serial Communication

**Symptoms:** `serial_bridge` shows errors, no telemetry

**Check:**
```bash
# Test serial directly
cat /dev/ttyAMA0
# Should see JSON data from ESP32
```

**Common causes:**
1. Serial port disabled in raspi-config
2. Wrong wiring (TX/RX not crossed)
3. Baud rate mismatch (should be 115200)
4. ESP32 not powered

### LiDAR Not Working

**Symptoms:** No `/scan` topic or scan is empty

**Check:**
```bash
ls -la /dev/rplidar
ls -la /dev/ttyUSB*
```

**Common causes:**
1. udev rule not applied: Re-run `sudo udevadm trigger --action=add --subsystem-match=tty`
2. Wrong baud rate: C1 uses 460800, not 115200
3. USB cable issue: Try different cable/port
4. LiDAR not spinning: Check 5V power supply

### Video Stream Not Working

**Symptoms:** Browser shows black screen or connection error

**Check:**
```bash
# Inside container
ps aux | grep mediamtx
```

**Common causes:**
1. Camera not detected: Run `libcamera-hello --list-cameras`
2. MediaMTX not running: Launch manually to see errors
3. Wrong port: WebRTC is 8889, RTSP is 8554
4. Firewall blocking: Check `sudo iptables -L`

### Poor WiFi Connection

**Symptoms:** Lag, disconnections, low throughput

**Check:**
```bash
iwconfig wlan1
# Look for Signal level and Link Quality
```

**Solutions:**
1. Use external antenna on TL-WN725N
2. Reduce video resolution/framerate
3. Move closer to access point
4. Switch to 5GHz if available

### TF Extrapolation Errors (Time Sync Issues)

**Symptoms:** RViz shows errors like:
```
[ERROR] Lookup would require extrapolation into the future. 
Requested time 1769839655.139822 but the latest data is at time 1769839655.128258
```

**Root Cause:** Robot and workstation clocks are not synchronized.

**Diagnosis:**
```bash
# On robot
date +%s.%N

# On workstation (at same moment)
date +%s.%N

# Difference should be < 0.01 seconds
```

**Fix:**
```bash
# On robot - force chrony to step correct immediately
sudo chronyc makestep

# Check sync status
chronyc tracking
# Look for "System time" offset - should be very small
```

**If chrony isn't set up:** See Phase 3, Section 6.3-6.6 for full chrony configuration.

## C.2 Diagnostic Commands

```bash
# System health
htop                                  # CPU/Memory usage
vcgencmd measure_temp                 # CPU temperature
df -h                                 # Disk space

# Network
ip addr show                          # IP addresses
iwconfig                              # WiFi status
ping -c 4 google.com                  # Internet connectivity

# Hardware
sudo i2cdetect -y 1                   # I2C devices
ls /dev/tty*                          # Serial ports
libcamera-hello --list-cameras        # Camera detection

# ROS 2
ros2 topic list                       # Available topics
ros2 topic hz /scan                   # Topic frequency
ros2 node list                        # Running nodes
```

---

# Appendix D: Future Sensor Integration

## D.1 Planned Additions

### BNO085 IMU

**Purpose:** High-quality orientation data for sensor fusion

**Integration plan:**
1. Connect to I2C bus (address 0x4A or 0x4B)
2. Create new ROS 2 node `imu_node.py`
3. Publish to `/imu/data` (sensor_msgs/Imu)
4. Uncomment `imu_link` in URDF

**Mounting:** Center of robot, as close to base_link as possible

### RTK GNSS Module

**Purpose:** Centimeter-level positioning for outdoor mapping

**Integration plan:**
1. Connect via USB or serial
2. Use existing ROS 2 GNSS packages
3. Publish to `/fix` (sensor_msgs/NavSatFix)
4. Uncomment `gps_link` in URDF

**Mounting:** High position, clear sky view, typically on a mast

## D.2 URDF Placeholders

The `ugv02.urdf` file already contains commented placeholders for future sensors:

```xml
<!-- IMU_LINK - Uncomment when BNO085 is installed -->
<!--
<joint name="imu_joint" type="fixed">
  <parent link="base_link"/>
  <child link="imu_link"/>
  <origin xyz="0.0 0.0 0.05" rpy="0 0 0"/>
</joint>
-->

<!-- GPS_LINK - Uncomment when RTK GNSS is installed -->
<!--
<joint name="gps_joint" type="fixed">
  <parent link="base_link"/>
  <child link="gps_link"/>
  <origin xyz="0.0 0.0 0.15" rpy="0 0 0"/>
</joint>
-->
```

---

# Appendix E: Operator Workstation Setup (Distrobox)

> **Superseded (Nov 2026):** the current, tested workstation procedure for
> Ubuntu (Jazzy in a `ugv-dev` distrobox, firewall rule, `.bashrc` distro
> switch, `ugvsession` launcher) is [laptop_setup.md](laptop_setup.md). This
> appendix is kept for Fedora/LMDE hosts.

This appendix covers setting up ROS 2 Jazzy on **non-Ubuntu operator workstations** using Distrobox. This approach enables full ROS 2 compatibility (including RViz2, GUI tools) on distributions that are not Tier-1 supported by ROS 2.

**Tested configurations:**
- LMDE 7 (Linux Mint Debian Edition) on laptop
- Fedora 43 on desktop

## E.1 Why Distrobox?

| Approach | Pros | Cons |
|----------|------|------|
| **Native ROS 2** | Best performance | Only works on Ubuntu 24.04 |
| **Docker** | Isolated | GUI apps difficult, separate network namespace |
| **Virtual Machine** | Full isolation | Heavy resource usage, poor USB passthrough |
| **Distrobox** ✓ | Native GUI, seamless integration, easy setup | Slight overhead |

Distrobox runs an Ubuntu container that shares your home directory, network, and display—making ROS 2 GUI tools work seamlessly.

## E.2 Install Distrobox

### On Fedora

```bash
sudo dnf install distrobox podman -y
```

### On LMDE / Debian-based

```bash
sudo apt install podman -y

# Install distrobox (may need to download from GitHub if not in repos)
curl -s https://raw.githubusercontent.com/89luca89/distrobox/main/install | sudo sh
```

### Verify Installation

```bash
distrobox version
podman --version
```

## E.3 Create Ubuntu 24.04 Container for ROS 2

```bash
# Create the container with Ubuntu 24.04 (Noble)
distrobox create --name ros2-jazzy --image ubuntu:24.04

# Enter the container
distrobox enter ros2-jazzy
```

**First time entering:** Distrobox will set up the container, which takes a few minutes.

## E.4 Install ROS 2 Jazzy Inside Distrobox

Once inside the container (`ros2-jazzy`), run these commands:

### Set Locale

```bash
sudo apt update && sudo apt install locales -y
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### Add ROS 2 Repository

```bash
# Install prerequisites
sudo apt install software-properties-common curl -y
sudo add-apt-repository universe

# Add ROS 2 GPG key
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

# Add ROS 2 repository
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
```

### Install ROS 2 Desktop (includes RViz2)

```bash
sudo apt update
sudo apt install ros-jazzy-desktop -y
```

This installs ~2-3 GB of packages and takes 10-20 minutes.

### Install Additional ROS 2 Packages

```bash
# Development tools
sudo apt install ros-dev-tools -y

# Useful packages for visualization and control
sudo apt install ros-jazzy-tf2-tools -y
sudo apt install ros-jazzy-rqt* -y
```

### Configure Shell Environment

```bash
# Add ROS 2 sourcing to bashrc (inside container)
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## E.5 Verify ROS 2 Installation

Still inside the distrobox container:

```bash
# Check ROS 2 is working
ros2 --help

# Test with talker/listener
# Terminal 1:
ros2 run demo_nodes_cpp talker

# Terminal 2 (open new terminal, enter distrobox):
distrobox enter ros2-jazzy
ros2 run demo_nodes_py listener
```

### Test RViz2

```bash
# For Wayland display servers (Fedora default)
export QT_QPA_PLATFORM=xcb

# Launch RViz2
rviz2
```

If RViz2 opens successfully, your setup is complete!

## E.6 Connect to Robot from Distrobox

Since Distrobox shares the host's network, no special configuration is needed.

```bash
# Enter distrobox
distrobox enter ros2-jazzy

# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Set domain ID (must match robot - default is 0)
export ROS_DOMAIN_ID=0

# Verify you can see robot topics
ros2 topic list
```

You should see topics like `/scan`, `/odom`, `/tf`, `/cmd_vel`.

### Launch RViz2 with Robot

```bash
# View robot model and sensor data
rviz2
```

Add displays:
1. **TF** - Shows coordinate frames
2. **LaserScan** - Topic: `/scan`, Frame: `laser`
3. **RobotModel** - Description Source: Topic, Topic: `/robot_description`

## E.7 Create Shell Alias for Quick Access

Add to your **host** shell's rc file (`~/.bashrc` or `~/.zshrc`):

```bash
# Quick ROS 2 entry
alias ros2env='distrobox enter ros2-jazzy -- bash -c "source /opt/ros/jazzy/setup.bash && exec bash"'

# Direct RViz2 launch
alias rviz2='distrobox enter ros2-jazzy -- bash -c "source /opt/ros/jazzy/setup.bash && rviz2"'

# Direct ros2 command access
ros2() {
    distrobox enter ros2-jazzy -- bash -c "source /opt/ros/jazzy/setup.bash && ros2 $*"
}
```

Now you can run from your host terminal:
```bash
ros2env          # Enter ROS 2 environment
rviz2            # Launch RViz2 directly
ros2 topic list  # Run ros2 commands directly
```

## E.8 Chrony Setup on Workstation (Inside or Outside Distrobox)

**Important:** Chrony should be installed on the **host** system, not inside Distrobox, since time synchronization is a system-level service.

On Fedora (host):
```bash
sudo dnf install chrony -y
sudo systemctl enable --now chronyd
```

On LMDE/Debian (host):
```bash
sudo apt install chrony -y
sudo systemctl enable --now chronyd
```

Configure as the NTP server for your robot (see Phase 3, Section 6.4).

## E.9 Troubleshooting Distrobox + ROS 2

### RViz2 Won't Start (Wayland)

```bash
# Inside distrobox
export QT_QPA_PLATFORM=xcb
rviz2
```

Or add permanently:
```bash
echo "export QT_QPA_PLATFORM=xcb" >> ~/.bashrc
```

### Can't See Robot Topics

1. **Check network:** `ping ugv02.local` from inside distrobox
2. **Check ROS_DOMAIN_ID:** Must match on robot and workstation
3. **Check firewall:** Distrobox shares host network, so check host firewall

```bash
# On Fedora
sudo firewall-cmd --add-port=7400-7500/udp --permanent
sudo firewall-cmd --reload
```

### Permission Denied on /dev Devices

Distrobox doesn't automatically get access to all devices. If you need USB device access:

```bash
# From host, export device to distrobox
distrobox enter ros2-jazzy -- sudo chmod 666 /dev/ttyUSB0
```

### Container Becomes Slow/Large

```bash
# Clean up apt cache
distrobox enter ros2-jazzy -- sudo apt clean
distrobox enter ros2-jazzy -- sudo apt autoremove -y
```

## E.10 Alternative: Pre-built ROS 2 Container

If you prefer not to install ROS 2 manually, use the official OSRF image:

```bash
# Create distrobox with pre-installed ROS 2
distrobox create --name ros2-desktop --image osrf/ros:jazzy-desktop-full

# Enter
distrobox enter ros2-desktop

# ROS 2 is already installed, just source it
source /opt/ros/jazzy/setup.bash
```

This approach is faster but gives less control over what's installed.

---

# Document Revision History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | January 2026 | Initial release |
| 1.1 | January 2026 | Added RTC battery setup, Chrony time sync, Distrobox workstation setup |

---

**End of Document**

*This SOP is designed to be used with the assistance of Claude AI for troubleshooting, clarification, and step-by-step guidance during the rebuild process.*

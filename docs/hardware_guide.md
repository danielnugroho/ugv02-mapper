# UGV02 Hardware Guide

[Documentation index](README.md) · [Physical layout](#2-physical-layout) · [Power](#3-power-architecture) · [Component checks](#5-bring-up-and-test-procedure-per-component)

Use this guide to identify parts, check the installation and interpret
power measurements. The [wiring reference](wiring_reference.md) owns pin
assignments. The [system reference](system_documentation.md) describes
software interfaces and the [development history](development_history.md)
records earlier builds.

## 1. Bill of Materials (as built)

| # | Part | Model / identifier | Role | Notes |
|---|---|---|---|---|
| 1 | Chassis | Waveshare UGV02 (tracked, ESP32 controller) | Drive, encoders, chassis IMU, battery telemetry | Stock Waveshare ESP32 firmware; JSON over UART |
| 2 | Computer | Raspberry Pi 5 Model B 8 GB (Rev 1.1) + active cooler | ROS 2 host | microSD boot, check free space with `df -h` |
| 3 | RTC battery | Pi 5 RTC cell | Preserves clock while the Pi is off | Charging disabled (default) |
| 4 | LiDAR | Slamtec RPLidar C1 | 360° scan, SLAM, obstacle detection | USB CP2102N `10c4:ea60`, 460800 baud. Firmware 1.02, HW rev 18. Serial number in launch log |
| 5 | IMU | Adafruit BNO085 breakout | Orientation, gyro (fused), accel | I2C 0x4A, mounted Y-forward, 2 cm behind / 7 cm left of centre |
| 6 | Ultrasonics | 2× RCWL-1601 | Close-range front obstacle detection | **3.3 V supply only**; angled outward ~15° (±0.26 rad) |
| 7 | Camera | Raspberry Pi Global Shutter Camera (IMX296) + 6 mm lens | Video for teleoperation | CSI CAM0 |
| 8 | WiFi dongle | TP-Link, USB ID `2357:010c` (lsusb: TL-WN722N v2/v3, RTL8188EUS) | 2.4 GHz link with external antenna | Optional, previously `wlan1`. Internal `wlan0` was in use at the December network check |
| 9 | Chassis battery | 3× 18650 (3S) on Waveshare UPS Module 3S | Motors + ESP32 | Telemetry `v`, 9.75 V software cutoff. Voltage alone cannot rule out a reset under load |
| 10 | Brain battery | 3× 18650 (3S) on Waveshare UPS Module 3S | Pi 5 + all sensors | INA219 at I2C 0x41 on the UPS module |
| 11 | Wiring | Dupont jumpers to the Pi header | Sensors, UART | See §7 for v2 advice |

Reference links: Waveshare UPS Module 3S — https://www.waveshare.com/ups-module-3s.htm ·
Slamtec sllidar_ros2 — https://github.com/Slamtec/sllidar_ros2 ·
MediaMTX — https://github.com/bluenviron/mediamtx

---

## 2. Physical layout

Positions relative to `base_link` (chassis centre at ground level), from
[the robot description](../ugv_bot/src/ugv_bringup/urdf/ugv02.urdf). Offsets are joint origins in metres.

| Part | x | y | z | Rotation |
|---|---|---|---|---|
| Chassis body | — | — | 0.055 | 260 × 230 × 60 mm box |
| Pi 5 (`brain_link`) | 0 | 0 | 0.09 | |
| Camera | −0.01 | 0 | 0.175 | |
| Sonar left | 0.06 | 0.075 | 0.09 | yaw +0.26 rad |
| Sonar right | 0.06 | −0.075 | 0.09 | yaw −0.26 rad |
| LiDAR (`laser`) | −0.09 | 0 | 0.205 | yaw π (cable to the rear) |
| IMU | −0.02 | +0.07 | 0.09 | Y-forward mount, corrected in software |
| GPS | — | — | — | placeholder `gps_link`, commented out |

The measured longitudinal separation from the LiDAR scanner centre to the
line joining the two ultrasonic sensors is **15 cm**. With the LiDAR at
−0.09 m this gives +0.06 m for both sonars. The two transducers point
outwards, so their individual range readings depend on the target angle.

If you move a sensor, update its joint `<origin>` and repeat the
[component checks](#5-bring-up-and-test-procedure-per-component).
Keep protrusions out of the scan plane. See the [antenna measurements and frame conventions](system_documentation.md#102-lidar-and-imu-frames).

## 3. Power architecture

```
 Chassis pack 3S 18650 ──► UPS Module 3S ──► UGV02 chassis: ESP32 + drive motors
                                             (voltage reported in ESP32 JSON "v")

 Brain pack 3S 18650 ──► UPS Module 3S (INA219 @0x41) ──► 5 V ──► Pi 5 USB-C
                                                                 ├─ USB: RPLidar C1, optional Wi-Fi adapter
                                                                 ├─ 3.3 V header: BNO085, INA219, 2× RCWL-1601
                                                                 └─ CSI: camera

 Common ground between Pi and ESP32 for UART
```

Separate packs isolate the Pi supply from motor current spikes. Check both under load.

### 3.1 Measurements (2026-11-29)

| Condition | Reading |
|---|---|
| Chassis pack, idle | 12.32 V (ESP32 `v`=1232) — healthy for 3S (4.1 V/cell) |
| Pi 5 V input, core launch / idle | 4.77–4.85 V, `throttled=0x50000` (under-voltage happened earlier, not now) |
| Pi 5 V input, SLAM + Nav2 running | **4.68 V, `throttled=0x50005` — under-voltage and throttling now, CPU capped at 1000 MHz** |

The Pi supply sagged under full load. With the stack stopped, the rail
returned to 4.85 V with only historical flags. For long sessions, use a
suitable 5 V / 5 A USB-C supply. Monitor **Rover health** or use
[monitor_power.sh](../utilities/monitor_power.sh) for a timestamped log.

### 3.2 Known power behaviours

- **Chassis.** The original chassis has lost power during navigation.
  With the stock ESP32, the Pi [limits track commands](drive_controller.md#track-protection),
  ramps speed changes and stops both tracks on insufficient encoder
  progress. One-sided pivots and the no-Spin tree remain in use. These
  measures can reduce load but cannot guarantee a stop before a voltage
  collapse. Compare the ESP32 battery reading with the continuity of
  type-1001 packets. A power loss can interrupt feedback before the
  bridge sees a reading below its 9.75 V cutoff. Check
  [pose integrity after an interruption](operations.md#chassis-interruption).
- **Pi.** Read [`get_throttled`](https://www.raspberrypi.com/documentation/computers/os.html#get_throttled)
  separately. In the [December trials](development_history.md#2026-12-29--chassis-power-and-navigation-field-results),
  `0x50005` indicated active undervoltage and throttling. `0x50000`
  retained only their history since boot. Active warnings occurred even
  with the tracks stopped. Pi undervoltage remains advisory in the bridge.
  An active temperature limit or stale Pi health can inhibit driving.
- Shut down the Pi before switching off the brain pack.

---

## 4. Before applying power

Disconnect power and check the [Pi header](wiring_reference.md#6-complete-40-pin-header-summary).
Confirm the UART crossover and common ground. Verify polarity and **3.3 V**
for both sonars. Follow the [host setup](UGV02_SOP.md#2-prepare-the-hardware-and-host)
for bus speed and [scanner identification](UGV02_SOP.md#3-install-docker-and-the-project)
before starting the drivers.

## 5. Bring-up and test procedure (per component)

Use [the host checks](UGV02_SOP.md#2-prepare-the-hardware-and-host) with
the ROS launch stopped. Avoid competing with active UART, I2C, GPIO or
camera drivers. During a locked session, use **Sensors** and **Monitor**
or the following read-only checks inside a sourced `ugv_brain` shell.

| Component | Check | Expected |
|---|---|---|
| ESP32 | `ros2 topic echo /ugv/telemetry --once` | Recent `T=1001` packets with `L`, `R`, `odl`, `odr` and `v` |
| Chassis | `ros2 topic echo /safety/drive_state --once` | Locked at startup, no missing readings after settling |
| BNO085 | `ros2 topic hz /imu/data` | Live gyro and orientation from the 100 kHz I2C installation |
| Front sonars | `ros2 topic echo /safety/dist_left` and repeat for `/safety/dist_right` | Both respond to a stationary test target |
| C1 LiDAR | `ros2 topic hz /scan` | Approximately 10 Hz. The SLAM-only copy is `/scan_slam` |
| Camera | **Monitor** on the workstation | Live video and plausible [timing](operator_console.md#camera-and-map) |
| Pi power | `ugvsession status` on the workstation | Review present and historical flags separately |

Stop continuous topic readers with Ctrl+C. Skip the legacy utilities
`test_sensors.py` (old pin assignments) and `test_imu.py` (400 kHz request).
They do not match this installation. Before a motion test, support the
tracks clear of the ground and follow the [first-drive procedure](operator_console.md#first-manual-drive).

## 6. After changing hardware

- If the IMU or LiDAR moved, check [frame alignment](system_documentation.md#102-lidar-and-imu-frames)
  and repeat the [sonar and scan checks](drive_controller.md#stop-distances)
  with the new geometry.
- If the chassis changed, [measure odometry](calibration_reference.md)
  and use a separate [hardware profile](hardware_profiles.md).
- If power was interrupted, inspect [pose and map integrity](operations.md#chassis-interruption)
  before resuming. Record hardware changes in the [history](development_history.md).

## 7. Recommendations for a more mature (v2) build

These are design options for a future chassis. Validate each on the bench
before use. The [roadmap](roadmap.md#hardware-and-deployment-backlog)
tracks the work selected for investigation.

**Power (highest priority)**
- Give the Pi 5 a dedicated, regulated 5.1 V supply rated ≥ 5 A (the Pi 5's
  official requirement for full USB current), fed from the brain pack through
  a high-efficiency buck converter, or move to a battery system with a
  USB-PD 5 V/5 A output. Verify with `vcgencmd pmic_read_adc EXT5V_V` under
  SLAM + Nav2 load: target ≥ 4.9 V and `throttled=0x0`.
- Add current sensing on the chassis pack too (an INA219/INA226 per pack) so
  brownouts can be predicted, not just observed.
- Consider higher-capacity or higher-discharge cells for the chassis pack, so
  pivot turns become possible again.
- Add a physical **emergency stop** that cuts motor power independently of
  software (there is none today).

**Compute and storage**
- Boot from an NVMe SSD (Pi 5 M.2 HAT) instead of microSD for reliability,
  and keep a dated SD/SSD image backup (one was taken before Nav2 in Feb 2026).

**Sensors and mounting**
- Keep the LiDAR plane free of antennas/masts (no exclusion zones needed).
- Mount the IMU on the rotation centre, rigidly, away from motors.
- Replace Dupont jumpers with locking connectors (JST-GH/XH) or a custom HAT
  PCB carrying I2C, UART, ultrasonics and a 3.3 V regulator for sensors.
- Consider ToF sensors (e.g. VL53L1X, I2C/3.3 V) as an alternative to the
  ultrasonics; they avoid the 5 V echo hazard.
- Plan the RTK GNSS antenna mount above the LiDAR plane.

**Networking**
- Use one well-placed WiFi adapter and disable the other, so the rover has a
  single address on the LAN (simpler DDS discovery and fewer surprises).

See the [firmware recovery work](roadmap.md#hardware-and-deployment-backlog) before changing the ESP32.

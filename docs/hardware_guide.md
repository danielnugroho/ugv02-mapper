# UGV02 Hardware Guide

What the rover is physically made of, how it is powered and wired, how to
bring each part up and test it, what has gone wrong, and what to change in a
more mature (v2) build. Pins are in [wiring_reference.md](wiring_reference.md)
(authoritative); software side in [system_documentation.md](system_documentation.md).

Status: reflects the rover as found on 2026-11-29.

---

## 1. Bill of Materials (as built)

| # | Part | Model / identifier | Role | Notes |
|---|---|---|---|---|
| 1 | Chassis | Waveshare UGV02 (tracked, ESP32 controller) | Drive, encoders, chassis IMU, battery telemetry | Stock Waveshare ESP32 firmware; JSON over UART |
| 2 | Computer | Raspberry Pi 5 Model B 8 GB (Rev 1.1) + active cooler | ROS 2 host | microSD boot (29 GB card, ~65 % used) |
| 3 | RTC battery | Pi 5 RTC cell | Keeps time while off, enables `piwake` alarms | Charging disabled (default) |
| 4 | LiDAR | Slamtec RPLidar C1 | 360° scan, SLAM, obstacle detection | USB CP2102N bridge `10c4:ea60`, S/N in launch log; firmware 1.02, HW rev 18 |
| 5 | IMU | Adafruit BNO085 breakout | Orientation, gyro (fused), accel | I2C 0x4A, mounted Y-forward, 2 cm behind / 7 cm left of centre |
| 6 | Ultrasonics | 2× RCWL-1601 | Close-range front obstacle detection | **3.3 V supply only**; angled outward ~15° (±0.26 rad) |
| 7 | Camera | Raspberry Pi Global Shutter Camera (IMX296) + 6 mm lens | Video for teleoperation | CSI CAM0 |
| 8 | WiFi dongle | TP-Link, USB ID `2357:010c` (lsusb: TL-WN722N v2/v3, RTL8188EUS) | 2.4 GHz link with external antenna | Older docs call it TL-WN725N; appears as `wlan1` |
| 9 | Chassis battery | 3× 18650 (3S) on Waveshare UPS Module 3S | Motors + ESP32 | ~12.3 V when healthy (telemetry `v`) |
| 10 | Brain battery | 3× 18650 (3S) on Waveshare UPS Module 3S | Pi 5 + all sensors | INA219 at I2C 0x41 on the UPS module |
| 11 | Wiring | Dupont jumpers to the Pi header | Sensors, UART | See §6 for v2 advice |

Reference links: Waveshare UPS Module 3S — https://www.waveshare.com/ups-module-3s.htm ·
Slamtec sllidar_ros2 — https://github.com/Slamtec/sllidar_ros2 ·
MediaMTX — https://github.com/bluenviron/mediamtx

---

## 2. Physical layout

Positions relative to `base_link` (chassis centre at ground level), from
`ugv_bot/src/ugv_bringup/urdf/ugv02.urdf` (joint origins, metres):

| Part | x | y | z | Rotation |
|---|---|---|---|---|
| Chassis body | — | — | 0.055 | 260 × 230 × 60 mm box |
| Pi 5 (`brain_link`) | 0 | 0 | 0.09 | |
| Camera | −0.01 | 0 | 0.175 | |
| Sonar left | 0.06 | 0.075 | 0.09 | yaw +0.26 rad |
| Sonar right | 0.06 | −0.075 | 0.09 | yaw −0.26 rad |
| LiDAR (`laser`) | −0.09 | 0 | 0.205 | yaw π (cable to the rear) |
| IMU | −0.02 | +0.07 | see URDF | Y-forward mount, corrected in software |
| GPS | — | — | — | placeholder `gps_link`, commented out |

The measured longitudinal separation from the LiDAR scanner centre to the
line joining the two ultrasonic sensors is **15 cm**. With the LiDAR at
−0.09 m this gives +0.06 m for both sonars. The two transducers point
outwards, so their individual range readings depend on the target angle.

If you move a sensor, update the joint `<origin>` and re-run the checks in
§5. The external Wi-Fi antenna produces LiDAR returns about 7–11 cm away.
`laser_safety` masks part of that sector. The [SLAM scan filter](drive_controller.md#stop-distances)
removes returns below 12 cm in all directions for mapping and localisation.

---

## 3. Power architecture

```
 Chassis pack 3S 18650 ──► UPS Module 3S ──► UGV02 chassis: ESP32 + drive motors
                                             (voltage reported in ESP32 JSON "v")

 Brain pack 3S 18650 ──► UPS Module 3S (INA219 @0x41) ──► 5 V ──► Pi 5 USB-C
                                                                 ├─ USB: RPLidar C1, WiFi dongle
                                                                 ├─ 3.3 V header: BNO085, INA219, 2× RCWL-1601
                                                                 └─ CSI: camera

 Common ground: Pi pin 6 ↔ ESP32 GND (required for UART)
```

Why two packs: motor current spikes on a shared pack reset the Pi.

### 3.1 Measurements (2026-11-29)

| Condition | Reading |
|---|---|
| Chassis pack, idle | 12.32 V (ESP32 `v`=1232) — healthy for 3S (4.1 V/cell) |
| Pi 5 V input, core launch / idle | 4.77–4.85 V, `throttled=0x50000` (under-voltage happened earlier, not now) |
| Pi 5 V input, SLAM + Nav2 running | **4.68 V, `throttled=0x50005` — under-voltage and throttling now, CPU capped at 1000 MHz** |

Interpretation: the brain pack + UPS module cannot hold 5 V at the Pi 5's
full-load current. Symptoms: slower SLAM, possible brownouts. Interim
workaround: run long sessions on a 5 V / 5 A USB-C supply; watch the "rover
health" window (`utilities/rover_health.sh`) or run
`utilities/monitor_power.sh` for a timestamped log.

### 3.2 Known power behaviours

- **Full pivot turns brown out the chassis pack** and reset the ESP32 (lost
  odometry). Software prevents them (one-sided pivots, no Nav2 Spin). Any new
  motion code must go through `serial_bridge`.
- `POWER_OFF_ON_HALT=1` in the Pi EEPROM: after `sudo poweroff` the Pi draws
  almost nothing and can be woken by the RTC (`piwake <seconds>`).
- Shut down the Pi before switching off the brain pack.

---

## 4. Wiring rules (summary)

Full tables: [wiring_reference.md](wiring_reference.md).

- I2C1 (pins 3/5) shared by BNO085 (0x4A) and INA219 (0x41), run at
  **100 kHz** (`dtparam=i2c_arm_baudrate=100000`) — 400 kHz caused BNO085 glitches.
- UART pins 8/10 crossed to the ESP32, **plus common GND (pin 6)**.
- Ultrasonics on their own 3.3 V / GND pair (pins 17/14), triggers GPIO26/6,
  echoes GPIO19/13.
- Never use the 5 V header pins for sensors whose outputs go to GPIO.
- Reversing VCC/GND on an RCWL-1601 destroys it instantly.

---

## 5. Bring-up and test procedure (per component)

Run on the Pi host unless noted. Stop the ROS launch first if a test needs
exclusive access (GPIO, I2C, serial).

| Component | Test | Expected |
|---|---|---|
| ESP32 link | `stty -F /dev/ttyAMA0 115200 raw -echo; timeout 2 cat /dev/ttyAMA0` | JSON lines `{"T":1001,...,"v":12xx}` |
| ESP32 port discovery | `python3 utilities/find_serial_ugv.py` | finds the port/baud that emits JSON |
| I2C devices | `i2cdetect -y 1` | `41` and `4a` |
| Brain battery | `python3 utilities/INA219.py` (`sudo` may be needed) | bus voltage/current/power of the brain pack |
| IMU | `python3 utilities/test_imu.py` | quaternion changes as you rotate the rover. ⚠ script opens I2C at 400 kHz; prefer testing via the ROS node (`/imu/data`) |
| Ultrasonics | via ROS: `/safety/dist_left`, `/safety/dist_right` | real distances, not a constant 2.0 / 4.0 |
| Ultrasonics (standalone) | `utilities/test_sensors.py` | ⚠ **stale**: still uses the Jan-2026 pins (27/17, 16/20). Edit to TRIG 26/ECHO 19 and TRIG 6/ECHO 13 before use |
| LiDAR | `ls -la /dev/rplidar`; launch log shows "health status : OK"; `/scan` ≈ 10 Hz | |
| Camera | `rpicam-hello --list-cameras`; browser `http://ugv02.local:8889/cam` | IMX296 listed; live video |
| GPIO alias | `ls -la /dev/gpiochip4` | `-> gpiochip0` (else see system_documentation §10.12) |
| Power | `utilities/rover_health.sh` | `POWER OK`, 5 V input ≥ 4.8 V |

First motion test: tracks off the ground, run teleop, press each of W/S/A/D/Q/E
briefly, confirm direction and that releasing the key stops within ~0.6 s.

---

## 6. Hardware lessons learned

1. 5 V-powered RCWL-1601 killed a GPIO-facing sensor → 3.3 V supply only.
2. VCC/GND reversal destroys RCWL-1601 instantly.
3. Magnetometer is useless 7 cm from the motors → never fuse it; place a future
   compass far from motors/batteries.
4. BNO085 at 400 kHz I2C glitched → 100 kHz.
5. Full pivot turns brown out the chassis pack → one-sided pivots only.
6. Pi 5 under full ROS load exceeds what the brain UPS supplies (§3.1).
7. Fixed protrusions in the LiDAR plane (antenna) need exclusion zones; keep
   the LiDAR plane clear in new builds.
8. Ultrasonics angled more toward the front improved detection (Feb 2026).
9. LiDAR enumerates as a generic CP210x; the udev rule (`99-rplidar.rules`)
   gives it a stable `/dev/rplidar` name.

---

## 7. Recommendations for a more mature (v2) build

These are suggestions based on the issues above, not tested designs. Validate
each one on the bench before committing to it.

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
- Plan the RTK GNSS antenna mount above the LiDAR plane (see roadmap).

**Networking**
- Use one well-placed WiFi adapter and disable the other, so the rover has a
  single address on the LAN (simpler DDS discovery and fewer surprises).

**Chassis firmware**
- Record the ESP32 firmware version and keep a copy of the exact binary
  (and how to flash it) in this repo before changing anything.

---

## 8. Change log

| Date | Change |
|---|---|
| 2026-01 | Initial build; ultrasonics on GPIO17/27 + 16/20 at 5 V |
| 2026-01-24 | Separate power module for the Pi 5; both batteries on the dashboard |
| 2026-01-31 | RPLidar C1 added; RTC/`piwake` |
| 2026-02-04 | I2C bus with INA219 + BNO085 |
| 2026-02 | Ultrasonics rewired to GPIO26/19 + 6/13 on 3.3 V; I2C 100 kHz |
| 2026-02-28 | Ultrasonics angled more toward the front |
| 2026-11-29 | Revival: measured power behaviour (§3.1); internal WiFi found enabled; dongle ID recorded |

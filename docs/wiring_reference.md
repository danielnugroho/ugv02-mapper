# UGV02 Wiring Reference

**Raspberry Pi 5 GPIO Pin Assignments**
Revision 2.1 | November 2026 | Author: Daniel Nugroho

> **This is the authoritative wiring reference.** If other documents disagree, THIS document is correct. Since Nov 2026 this markdown file is the canonical source (the original `UGV02_Wiring_Reference_v2.docx` is not kept in the repository).

---

## 1. Bus Architecture

### 1.1 I2C Bus (Shared)

Two devices share the I2C1 bus, powered from the 3.3V rail.

| Pin | GPIO | Signal | Device | I2C Address |
|-----|------|--------|--------|-------------|
| Pin 1 | — | 3.3V VCC | BNO085 + INA219 | — |
| Pin 3 | GPIO2 | I2C1 SDA | BNO085 + INA219 | 0x4A / 0x41 |
| Pin 5 | GPIO3 | I2C1 SCL | BNO085 + INA219 | — |
| Pin 9 | — | GND | BNO085 + INA219 | — |

### 1.2 3.3V Power Bus (Ultrasonic Sensors)

Separate from the I2C bus to reduce noise coupling.

| Pin | Signal | Devices |
|-----|--------|---------|
| Pin 17 | 3.3V VCC | Left + Right Ultrasonic |
| Pin 14 | GND | Left + Right Ultrasonic |

> ⚠ **WARNING:** NEVER power RCWL-1601 sensors from 5V pins (Pin 2, Pin 4). The echo output voltage matches the supply voltage. At 5V, the echo pin outputs 5V which WILL DAMAGE the Raspberry Pi 5 GPIO (rated for 3.3V only). This has already caused a sensor failure on this rover.

---

## 2. ESP32 Chassis Serial Connection

UART serial link carrying motor commands, wheel odometry, and chassis battery voltage.

| Pin | GPIO | Function | Connects To |
|-----|------|----------|-------------|
| Pin 8 | GPIO14 | UART TX | ESP32 RXD |
| Pin 10 | GPIO15 | UART RX | ESP32 TXD |
| Pin 6 | — | GND | ESP32 GND |

Serial device: `/dev/ttyAMA0` | Baud rate: 115200 | Protocol: JSON over UART

---

## 3. Ultrasonic Sensors (RCWL-1601)

### 3.1 Front Left Sensor

| Pin | GPIO | Function |
|-----|------|----------|
| Pin 17 | — | 3.3V VCC (shared power bus) |
| Pin 14 | — | GND (shared power bus) |
| Pin 37 | GPIO26 | Trigger (output) |
| Pin 35 | GPIO19 | Echo (input) |

### 3.2 Front Right Sensor

| Pin | GPIO | Function |
|-----|------|----------|
| Pin 17 | — | 3.3V VCC (shared power bus) |
| Pin 14 | — | GND (shared power bus) |
| Pin 31 | GPIO6 | Trigger (output) |
| Pin 33 | GPIO13 | Echo (input) |

> ⚠ **WARNING:** Reversing VCC and GND on an RCWL-1601 will instantly destroy the sensor. Always double-check polarity before powering on.

---

## 4. BNO085 IMU Mounting Position

The BNO085 is mounted with its Y-axis pointing forward on the rover. A -90° quaternion rotation around Z is applied in software (bno085_imu.py) to align with the ROS REP-103 convention (X-forward).

Physical offset from base_link center (defined in URDF `ugv02.urdf`):

| Axis | Offset | Direction |
|------|--------|-----------|
| X | -0.02 m | 2 cm behind center |
| Y | +0.07 m | 7 cm to the left of center |
| Z | defined in URDF | above chassis |

---

## 5. Non-GPIO Connections

These devices connect to the Pi 5 but not via the GPIO header:

| Device | Interface | Connection |
|--------|-----------|------------|
| RPLidar C1 | USB | `/dev/rplidar` (udev symlink → `/dev/ttyUSB0`) |
| Global Shutter Camera (IMX296) | CSI ribbon | CAM0 port |
| TP-Link WiFi dongle (USB ID 2357:010c; lsusb: TL-WN722N v2/v3, earlier docs: TL-WN725N) | USB | `wlan1` — internal WiFi is currently **enabled** as `wlan0` (Nov 2026) |

---

## 6. Complete 40-Pin Header Summary

| Pin | GPIO / Signal | Assignment | Subsystem |
|-----|---------------|------------|-----------|
| 1 | 3.3V | I2C Bus VCC | BNO085 + INA219 |
| 2 | 5V | — UNUSED — | DO NOT USE for sensors |
| 3 | GPIO2 (SDA) | I2C1 Data | BNO085 + INA219 |
| 4 | 5V | — UNUSED — | DO NOT USE for sensors |
| 5 | GPIO3 (SCL) | I2C1 Clock | BNO085 + INA219 |
| 6 | GND | Serial GND | ESP32 Chassis |
| 7 | GPIO4 | — AVAILABLE — | |
| 8 | GPIO14 (TX) | UART TX | ESP32 Chassis |
| 9 | GND | I2C Bus GND | BNO085 + INA219 |
| 10 | GPIO15 (RX) | UART RX | ESP32 Chassis |
| 11 | GPIO17 | — AVAILABLE — | |
| 12 | GPIO18 | — AVAILABLE — | |
| 13 | GPIO27 | — AVAILABLE — | |
| 14 | GND | 3.3V Bus GND | Ultrasonics L + R |
| 15 | GPIO22 | — AVAILABLE — | |
| 16 | GPIO23 | — AVAILABLE — | |
| 17 | 3.3V | 3.3V Bus VCC | Ultrasonics L + R |
| 18 | GPIO24 | — AVAILABLE — | |
| 19 | GPIO10 | — AVAILABLE — | |
| 20 | GND | — UNUSED — | |
| 21 | GPIO9 | — AVAILABLE — | |
| 22 | GPIO25 | — AVAILABLE — | |
| 23 | GPIO11 | — AVAILABLE — | |
| 24 | GPIO8 | — AVAILABLE — | |
| 25 | GND | — UNUSED — | |
| 26 | GPIO7 | — AVAILABLE — | |
| 27 | GPIO0 (ID_SD) | — RESERVED — | EEPROM (do not use) |
| 28 | GPIO1 (ID_SC) | — RESERVED — | EEPROM (do not use) |
| 29 | GPIO5 | — AVAILABLE — | |
| 30 | GND | — UNUSED — | |
| 31 | GPIO6 | Trigger (Right) | Ultrasonic R |
| 32 | GPIO12 | — AVAILABLE — | |
| 33 | GPIO13 | Echo (Right) | Ultrasonic R |
| 34 | GND | — UNUSED — | |
| 35 | GPIO19 | Echo (Left) | Ultrasonic L |
| 36 | GPIO16 | — AVAILABLE — | |
| 37 | GPIO26 | Trigger (Left) | Ultrasonic L |
| 38 | GPIO20 | — AVAILABLE — | |
| 39 | GND | — UNUSED — | |
| 40 | GPIO21 | — AVAILABLE — | |

---

## 7. Available GPIO for Future Payloads

18 GPIO pins are currently unassigned:

GPIO4, GPIO5, GPIO7, GPIO8, GPIO9, GPIO10, GPIO11, GPIO12, GPIO16, GPIO17, GPIO18, GPIO20, GPIO21, GPIO22, GPIO23, GPIO24, GPIO25, GPIO27

Available interfaces on unused pins:

- **SPI0:** GPIO8 (CE0), GPIO7 (CE1), GPIO10 (MOSI), GPIO9 (MISO), GPIO11 (SCLK)
- **PWM:** GPIO12 (PWM0)
- **Second UART:** available via GPIO overlay configuration

Unused GND pins: Pin 20, Pin 25, Pin 30, Pin 34, Pin 39

---

## 8. Lessons Learned & Warnings

1. **RCWL-1601 must be powered from 3.3V** when connected to Pi GPIO. 5V supply = 5V echo = dead GPIO pin.

2. **Reversing VCC/GND on RCWL-1601** instantly destroys the sensor.

3. **Adafruit Blinka vs gpiozero conflict:** LGPIOFactory must be set in `virtual_bumper.py` BEFORE importing DistanceSensor, AND the BNO085 IMU node must start 3 seconds AFTER virtual_bumper via TimerAction. Both fixes are required.

4. **If ultrasonics read constant 2.0m**, check in order: (1) powered from 3.3V? (2) echo/trigger wires swapped? (3) LGPIOFactory fix present? (4) TimerAction delay present? (5) raw GPIO test with lgpio.

---

## 9. Revision History

| Rev | Date | Changes |
|-----|------|---------|
| 1.0 | Jan 2026 | Initial wiring with GPIO17/27 (left) and GPIO16/20 (right). Sensors powered from 5V. |
| 2.1 | Nov 2026 | No pin changes. Re-verified against the running rover (virtual_bumper reports GPIO26/19 and GPIO6/13). WiFi row corrected: internal WiFi enabled (wlan0), dongle is wlan1. |
| 2.0 | Feb 2026 | Rewired ultrasonics to GPIO26/19 (left) and GPIO6/13 (right). Moved power from 5V to 3.3V bus. Added I2C documentation, IMU mounting offset, Blinka/gpiozero conflict docs. |

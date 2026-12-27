# UGV02 Wiring Reference

[Documentation index](README.md) · [Header pinout](#6-complete-40-pin-header-summary) · [Device connections](#5-non-gpio-connections)

**Raspberry Pi 5 GPIO Pin Assignments**
Revision 2.2, 28 December 2026. Author Daniel Nugroho.

Use the physical pin numbers for the header and BCM GPIO numbers for
the software. Reviewed against [rover parameters](../ugv_bot/src/ugv_bringup/config/rover_params.yaml)
and the [URDF](../ugv_bot/src/ugv_bringup/urdf/ugv02.urdf). No rewiring
is implied. Remove power and verify the actual connections before making changes.

## 1. Bus Architecture

### 1.1 I2C Bus (Shared)

The BNO085 and INA219 share I2C1 at 100 kHz and draw power from the 3.3 V rail.
See [host bus settings](UGV02_SOP.md#2-prepare-the-hardware-and-host).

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

> **Use 3.3 V for both ultrasonics.** Keep the echo inputs at the
> [Pi's 3.3 V GPIO level](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html).
> Never connect a 5 V echo signal directly to a GPIO pin.

## 2. ESP32 Chassis Serial Connection

The [UART protocol](system_documentation.md#21-chassis-interface) carries motor commands, wheel odometry and chassis voltage.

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

> Check the supply and ground polarity of both sensors before powering on.

---

## 4. BNO085 IMU Mounting Position

Mount the BNO085 with Y pointing forward. Check the [measured position](hardware_guide.md#2-physical-layout)
and the [software rotation](system_documentation.md#102-lidar-and-imu-frames)
if the heading appears to be 90° out.

## 5. Non-GPIO Connections

These devices connect to the Pi 5 but not via the GPIO header:

| Device | Interface | Connection |
|--------|-----------|------------|
| RPLidar C1 | USB | Verify `/dev/rplidar` resolves to the configured port (`/dev/ttyUSB0` by default) |
| Global Shutter Camera (IMX296) | CSI ribbon | CAM0 port |
| Optional TP-Link USB adapter `2357:010c` | USB | Previously `wlan1`. The [December Wi-Fi setup](operations.md#pi-wi-fi-and-command-timeouts) uses internal `wlan0` |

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

## 8. After connecting the sensors

Verify left and right sonar independently with the [live sensor checks](hardware_guide.md#5-bring-up-and-test-procedure-per-component).
Rear protection uses LiDAR. If readings stay constant, check the [GPIO
alias](../ugv_bot/DOCKER_README.md#troubleshooting) and [driver startup order](system_documentation.md#101-blinka-vs-gpiozero-gpio-conflict).
The older standalone GPIO and IMU test scripts use incompatible settings.
See [development history](development_history.md) for prior wiring changes.

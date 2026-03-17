#!/usr/bin/env python3
"""
ina219.py — INA219 Current/Voltage/Power Monitor Driver

PURPOSE:
========
Communicates via I2C (SMBus) with the INA219 chip on the Waveshare UPS
Module 3S to read battery voltage, current draw, and power consumption.

EXTRACTED FROM:
===============
Previously embedded as an inline class inside ugv_dashboard.py (lines 16-103).
Extracted into its own module so it can be used by multiple consumers:
  - ugv_dashboard.py  (display battery status)
  - future: battery_monitor node (low-voltage shutdown, charge logging)
  - future: power budget node (track per-mission energy consumption)

HARDWARE:
=========
  Chip:     Texas Instruments INA219
  Bus:      I2C bus 1 (default on Raspberry Pi 5)
  Address:  0x41 (Waveshare UPS Module 3S default)
  Battery:  3S Li-Ion (9.0V empty — 12.6V full)

  The INA219 sits between the battery and the load (Raspberry Pi 5).
  It measures:
    - Bus voltage:  voltage at the load side (≈ battery voltage minus shunt drop)
    - Shunt voltage: voltage across a precision resistor (proportional to current)
    - Current:      calculated from shunt voltage and calibration
    - Power:        voltage × current, calculated on-chip

CONFIGURATION:
==============
  Bus voltage range: 16V (sufficient for 3S Li-Ion max 12.6V)
  Gain:              /2 (±80mV shunt range)
  ADC resolution:    12-bit, 32 samples averaged
  Mode:              Continuous shunt + bus voltage

  Calibration value 26868 and current LSB 0.1524 mA/bit are set by the
  Waveshare firmware. These match a 0.01Ω shunt resistor at ±5A range.
  DO NOT change these unless you replace the shunt resistor.

USAGE:
======
    from ugv_bringup.drivers.ina219 import INA219

    sensor = INA219(i2c_bus=1, addr=0x41)
    voltage = sensor.get_bus_voltage()    # Returns Volts (float)
    current = sensor.get_current()        # Returns Amps (float)
    power   = sensor.get_power()          # Returns Watts (float)

ERROR HANDLING:
===============
  All I2C operations are wrapped in try/except. If the I2C bus is
  unavailable or the chip doesn't respond, methods return 0 rather
  than raising exceptions. This is intentional — a failed battery
  reading should not crash the rover.

  The caller (e.g., dashboard) should check for sustained zero readings
  and flag them as sensor failures.

Author: Daniel Nugroho
Date: February 2026
"""

import smbus


class INA219:
    """
    INA219 bidirectional current/power monitor.

    Configured for 16V bus, 5A max current, matching the Waveshare UPS
    Module 3S hardware.
    """

    # =========================================================================
    # INA219 REGISTER MAP
    # =========================================================================
    # See Texas Instruments INA219 datasheet, Table 1
    _REG_CONFIG = 0x00          # Configuration register (R/W)
    _REG_SHUNT_VOLTAGE = 0x01  # Shunt voltage register (R)
    _REG_BUS_VOLTAGE = 0x02    # Bus voltage register (R)
    _REG_POWER = 0x03          # Power register (R)
    _REG_CURRENT = 0x04        # Current register (R)
    _REG_CALIBRATION = 0x05    # Calibration register (R/W)

    def __init__(self, i2c_bus: int = 1, addr: int = 0x41):
        """
        Initialize INA219 and configure for 16V/5A operation.

        Args:
            i2c_bus: I2C bus number (1 = default on Raspberry Pi)
            addr:    I2C address (0x41 = Waveshare UPS Module 3S)

        Raises:
            OSError: If the I2C bus cannot be opened (missing /dev/i2c-1)
        """
        self.bus = smbus.SMBus(i2c_bus)
        self.addr = addr

        # Calibration constants for 16V, 5A configuration
        # These are hardware-specific to the Waveshare UPS Module 3S.
        # Derived from: Cal = trunc(0.04096 / (current_LSB × R_shunt))
        # With R_shunt = 0.01Ω and current_LSB = 0.1524 mA/bit:
        #   Cal = trunc(0.04096 / (0.0001524 × 0.01)) = 26868
        self._cal_value = 26868
        self._current_lsb = 0.1524      # mA per ADC bit
        self._power_lsb = 0.003048      # W per ADC bit (= 20 × current_LSB)

        self._configure()

    def _configure(self):
        """Write calibration and configuration registers to the INA219."""
        # Write calibration first (required before reading current/power)
        self._write_register(self._REG_CALIBRATION, self._cal_value)

        # Build configuration word:
        #   Bits [13]:    Bus voltage range = 0 → 16V
        #   Bits [12:11]: Gain = 01 → /2 (±80mV)
        #   Bits [10:7]:  Bus ADC = 1101 → 12-bit, 32 samples averaged
        #   Bits [6:3]:   Shunt ADC = 1101 → 12-bit, 32 samples averaged
        #   Bits [2:0]:   Mode = 111 → continuous shunt + bus voltage
        config = (0x00 << 13 |      # 16V bus voltage range
                  0x01 << 11 |      # Gain /2 (±80mV shunt range)
                  0x0D << 7  |      # Bus ADC: 12-bit, 32 samples
                  0x0D << 3  |      # Shunt ADC: 12-bit, 32 samples
                  0x07)             # Mode: continuous shunt + bus
        self._write_register(self._REG_CONFIG, config)

    def _read_register(self, register: int) -> int:
        """
        Read a 16-bit unsigned value from an INA219 register.

        Args:
            register: Register address (0x00 through 0x05)

        Returns:
            16-bit unsigned integer, or 0 on I2C error.
        """
        try:
            data = self.bus.read_i2c_block_data(self.addr, register, 2)
            return (data[0] << 8) | data[1]
        except Exception:
            return 0

    def _write_register(self, register: int, value: int):
        """
        Write a 16-bit value to an INA219 register.

        Args:
            register: Register address (0x00 through 0x05)
            value:    16-bit value to write
        """
        try:
            self.bus.write_i2c_block_data(
                self.addr, register,
                [(value >> 8) & 0xFF, value & 0xFF]
            )
        except Exception:
            pass

    # =========================================================================
    # PUBLIC MEASUREMENT METHODS
    # =========================================================================

    def get_bus_voltage(self) -> float:
        """
        Read the bus voltage (load-side voltage) in Volts.

        The bus voltage register has the voltage in bits [15:3], with
        each LSB = 4 mV. Bits [2:0] are status/overflow flags.

        For the Waveshare UPS Module 3S, this is approximately equal
        to the battery pack voltage (minus the small shunt resistor drop).

        Returns:
            Voltage in Volts (float), or 0.0 on read error.
        """
        # Re-write calibration before reading (INA219 errata workaround)
        self._write_register(self._REG_CALIBRATION, self._cal_value)
        raw = self._read_register(self._REG_BUS_VOLTAGE)
        # Shift right 3 bits to remove status flags, multiply by 4mV LSB
        return (raw >> 3) * 0.004

    def get_current(self) -> float:
        """
        Read the current flow in Amps.

        Positive current = battery discharging (powering the Pi).
        The raw register value is in units of current_LSB (0.1524 mA/bit).

        Returns:
            Current in Amps (float), or 0.0 on read error.
            Note: Returns Amps, not milliamps.
        """
        raw = self._read_register(self._REG_CURRENT)
        # Handle signed 16-bit value (two's complement)
        if raw > 32767:
            raw -= 65535
        # Convert from mA (raw × current_LSB) to Amps (÷ 1000)
        return (raw * self._current_lsb) / 1000.0

    def get_power(self) -> float:
        """
        Read the power consumption in Watts.

        Calculated on-chip as bus_voltage × current. More accurate than
        computing voltage × current from separate readings because the
        INA219 captures both simultaneously.

        Returns:
            Power in Watts (float), or 0.0 on read error.
        """
        # Re-write calibration before reading (INA219 errata workaround)
        self._write_register(self._REG_CALIBRATION, self._cal_value)
        raw = self._read_register(self._REG_POWER)
        # Handle signed 16-bit value
        if raw > 32767:
            raw -= 65535
        return raw * self._power_lsb

# Copyright 2025 The adxl345_accel Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""ADXL345 I2C Driver - 3-axis digital accelerometer."""

import random
import struct


class FakeADXL345Driver:
    """Fake driver that generates random accelerometer data without I2C hardware."""

    GRAVITY = 9.80665

    def __init__(self, **kwargs):
        """Initialize fake driver (no hardware needed)."""

    def read_accel(self):
        """Read fake accelerometer data (m/s^2)."""
        ax = random.gauss(0.0, 0.3)
        ay = random.gauss(0.0, 0.3)
        az = self.GRAVITY + random.gauss(0.0, 0.3)
        return (ax, ay, az)

    def who_am_i(self) -> int:
        """Return the default ADXL345 device ID."""
        return 0xE5

    def close(self):
        """Close fake driver (no-op)."""


class ADXL345Driver:
    """Low-level I2C driver for Analog Devices ADXL345."""

    # Register Map
    DEVID = 0x00
    BW_RATE = 0x2C
    POWER_CTL = 0x2D
    DATA_FORMAT = 0x31
    DATAX0 = 0x32  # 6 bytes: X0, X1, Y0, Y1, Z0, Z1 (little-endian)

    # Full-Scale Range Tables (DATA_FORMAT bits)
    #  range setting -> (register bits, scale in mg/LSB for 10-bit mode)
    ACCEL_RANGES = {
        0: (0x00, 3.9),    # +/-2g
        1: (0x01, 7.8),    # +/-4g
        2: (0x02, 15.6),   # +/-8g
        3: (0x03, 31.2),   # +/-16g
    }

    # Full resolution: always 3.9 mg/LSB regardless of range
    FULL_RES_SCALE = 3.9  # mg/LSB

    GRAVITY = 9.80665  # m/s^2

    def __init__(self, bus: int = 1, address: int = 0x53,
                 accel_range: int = 0, full_resolution: bool = True,
                 data_rate: int = 0x0A):
        """Initialize ADXL345 driver on the given I2C bus and address."""
        from smbus2 import SMBus

        self.address = address
        self.bus = SMBus(bus)
        self.full_resolution = full_resolution

        if full_resolution:
            self._scale = self.FULL_RES_SCALE / 1000.0 * self.GRAVITY
        else:
            self._scale = self.ACCEL_RANGES[accel_range][1] / 1000.0 * self.GRAVITY

        self._init_device(accel_range, full_resolution, data_rate)

    def _init_device(self, accel_range: int, full_resolution: bool,
                     data_rate: int):
        """Configure ADXL345 registers."""
        # Standby mode first
        self.bus.write_byte_data(self.address, self.POWER_CTL, 0x00)

        # Set data rate (default 100 Hz)
        self.bus.write_byte_data(self.address, self.BW_RATE, data_rate)

        # Set data format: FULL_RES bit + range bits
        fmt = self.ACCEL_RANGES[accel_range][0]
        if full_resolution:
            fmt |= 0x08  # FULL_RES bit
        self.bus.write_byte_data(self.address, self.DATA_FORMAT, fmt)

        # Start measurement
        self.bus.write_byte_data(self.address, self.POWER_CTL, 0x08)

    def _read_raw_block(self, reg: int, length: int) -> bytes:
        """Read *length* bytes starting at *reg* in a single I2C transaction."""
        return bytes(self.bus.read_i2c_block_data(self.address, reg, length))

    def read_accel(self):
        """Read 3-axis acceleration and return (ax, ay, az) in m/s^2."""
        buf = self._read_raw_block(self.DATAX0, 6)

        # ADXL345 data is little-endian signed 16-bit
        ax_raw = struct.unpack_from('<h', buf, 0)[0]
        ay_raw = struct.unpack_from('<h', buf, 2)[0]
        az_raw = struct.unpack_from('<h', buf, 4)[0]

        ax = ax_raw * self._scale
        ay = ay_raw * self._scale
        az = az_raw * self._scale

        return (ax, ay, az)

    def who_am_i(self) -> int:
        """Read DEVID register (should return 0xE5 for genuine ADXL345)."""
        return self.bus.read_byte_data(self.address, self.DEVID)

    def close(self):
        """Put device in standby and close the I2C bus."""
        try:
            self.bus.write_byte_data(self.address, self.POWER_CTL, 0x00)
        except OSError:
            pass
        self.bus.close()

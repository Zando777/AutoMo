"""Bosch BMI160 over I²C. Both sensors at 100 Hz, headerless filtered FIFO."""

import math
import struct
import time

CHIP_ID = 0x00
ERR_REG = 0x02
PMU_STATUS = 0x03
FIFO_LENGTH = 0x22
FIFO_DATA = 0x24
CMD = 0x7E
CONFIG = (
    (0x40, 0x28),  # ACC_CONF: normal filtering, 100 Hz
    (0x41, 0x05),  # ACC_RANGE: ±4 g
    (0x42, 0x28),  # GYR_CONF: normal filtering, 100 Hz
    (0x43, 0x04),  # GYR_RANGE: ±125 degrees/s
    (0x45, 0x88),  # Filtered data, no additional decimation
    (0x47, 0xC0),  # Gyro + accel, no header, tags or sensor-time trailer
)
FRAME = struct.Struct("<6h")
PERIOD_NS = 10_000_000
MAX_FRAMES = 10  # Keep the oldest sample within the EKF queue and freshness budget.


def configure(bus, address):
    if address not in (0x68, 0x69):
        raise ValueError("BMI160 address must be 0x68 or 0x69")
    chip = bus.read_byte_data(address, CHIP_ID)
    if chip != 0xD1:
        raise OSError(f"BMI160 expected 0xd1 at {address:#x}, found {chip:#x}")
    # Respect suspend-mode and power-up delays before the next command.
    for command, delay in ((0xB6, 0.100), (0x11, 0.010), (0x15, 0.100)):
        bus.write_byte_data(address, CMD, command)
        time.sleep(delay)
    if bus.read_byte_data(address, PMU_STATUS) & 0x3C != 0x14:
        raise OSError("BMI160 failed to enter normal mode")
    for reg, value in CONFIG:
        bus.write_byte_data(address, reg, value)
        time.sleep(0.001)
        if bus.read_byte_data(address, reg) != value:
            raise OSError(f"BMI160 configuration mismatch at register {reg:#x}")
    bus.write_byte_data(address, CMD, 0xB0)  # Discard any startup transients.
    time.sleep(0.002)
    if bus.read_byte_data(address, ERR_REG):
        raise OSError("BMI160 reported a configuration error")


def _read(bus, address, reg, size):
    block = bytes(bus.read_i2c_block_data(address, reg, size))
    if len(block) != size:
        raise OSError(f"BMI160 short read from {reg:#x}")
    return block


def read_fifo(bus, address):
    """Drain one length snapshot. Never publish a partly read or stale batch."""
    size = int.from_bytes(_read(bus, address, FIFO_LENGTH, 2), "little") & 0x7FF
    if size >= 1024 - FRAME.size:
        raise OSError("BMI160 FIFO full or overflowed")
    if size % FRAME.size:
        raise OSError(f"BMI160 unaligned FIFO length {size}")
    if size > MAX_FRAMES * FRAME.size:
        raise OSError(f"BMI160 stale FIFO backlog ({size // FRAME.size} frames)")
    samples = []
    while size:
        # SMBus block reads max out at 32 bytes. Never split a 12-byte frame.
        length = min(size, 2 * FRAME.size)
        data = _read(bus, address, FIFO_DATA, length)
        for gx, gy, gz, ax, ay, az in FRAME.iter_unpack(data):
            accel = tuple(v * 9.80665 / 8192 for v in (ax, ay, az))
            gyro = tuple(math.radians(v / 262.4) for v in (gx, gy, gz))
            samples.append((accel, gyro))
        size -= length
    return samples


def stamps(newest_ns, count, previous_ns):
    """Estimate capture times from FIFO order. Re-anchor after polling jitter."""
    oldest = newest_ns - (count - 1) * PERIOD_NS
    if previous_ns is not None and oldest <= previous_ns:
        # An early poll can put the reconstructed oldest sample before the
        # previous one. Spread the batch within the available interval.
        step = (newest_ns - previous_ns) // count
        if step <= 0:
            raise OSError("BMI160 clock discontinuity")
        return [previous_ns + i * step for i in range(1, count + 1)]
    return [oldest + i * PERIOD_NS for i in range(count)]

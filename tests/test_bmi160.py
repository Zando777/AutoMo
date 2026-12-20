"""Register-level tests independent of ROS and real I²C hardware."""

import math
import struct
import unittest
from unittest.mock import patch

from automo_drive import bmi160


class FifoBus:
    def __init__(self, address=0x68):
        self.address = address
        self.registers = {0: 0xD1, 2: 0, 3: 0x14}
        self.writes = []
        self.reads = []
        self.buffer = bytearray()
        self.closed = False

    def close(self):
        self.closed = True

    def write_byte_data(self, address, reg, val):
        assert address == self.address
        self.writes.append((reg, val))
        self.registers[reg] = val
        if (reg, val) == (0x7E, 0xB0):
            self.buffer.clear()

    def read_byte_data(self, address, reg):
        assert address == self.address
        return self.registers[reg]

    def read_i2c_block_data(self, address, reg, length):
        assert address == self.address
        if reg == 0x22:
            assert length == 2
            return list(struct.pack("<H", len(self.buffer)))
        assert reg == 0x24
        self.reads.append(length)
        data = self.buffer[:length]
        del self.buffer[:length]
        return list(data)


class TestBMI160(unittest.TestCase):
    @patch("automo_drive.bmi160.time.sleep")
    def test_startup(self, sleep):
        bus = FifoBus(0x69)
        bmi160.configure(bus, 0x69)
        self.assertEqual(
            bus.writes,
            [
                (0x7E, 0xB6),
                (0x7E, 0x11),
                (0x7E, 0x15),
                (0x40, 0x28),
                (0x41, 5),
                (0x42, 0x28),
                (0x43, 4),
                (0x45, 0x88),
                (0x47, 0xC0),
                (0x7E, 0xB0),
            ],
        )

    def test_wrong_device_never_written(self):
        bus = FifoBus()
        bus.registers[0] = 0x68
        with self.assertRaisesRegex(OSError, "expected 0xd1"):
            bmi160.configure(bus, 0x68)
        with self.assertRaises(ValueError):
            bmi160.configure(bus, 0x67)
        self.assertEqual(bus.writes, [])

    @patch("automo_drive.bmi160.time.sleep")
    def test_configuration_faults(self, sleep):
        for reg, value in [(2, 1), (3, 0)]:
            bus = FifoBus()
            bus.registers[reg] = value
            with self.assertRaises(OSError):
                bmi160.configure(bus, 0x68)
        bus = FifoBus()
        with patch.object(bus, "write_byte_data"):
            bus.registers[0x40] = 0
            with self.assertRaisesRegex(OSError, "mismatch"):
                bmi160.configure(bus, 0x68)

    def test_frames(self):
        bus = FifoBus()
        self.assertEqual(bmi160.read_fifo(bus, 0x68), [])
        for i in range(5):
            bus.buffer.extend(struct.pack("<6h", 2624, -2624, i, 8192, -4096, 0))
        samples = bmi160.read_fifo(bus, 0x68)
        self.assertEqual(bus.reads, [24, 24, 12])
        self.assertEqual(len(samples), 5)
        for i, (accel, gyro) in enumerate(samples):
            self.assertEqual(accel, (9.80665, -9.80665 / 2, 0))
            self.assertAlmostEqual(gyro[0], math.radians(10))
            self.assertAlmostEqual(gyro[1], math.radians(-10))
            self.assertAlmostEqual(gyro[2], math.radians(i / 262.4))

    def test_bad_lengths_and_short_reads(self):
        bus = FifoBus()
        for size in (1, 11, 13, 132, 768, 1020, 1024):
            bus.buffer = bytearray(size)
            with self.assertRaises(OSError):
                bmi160.read_fifo(bus, 0x68)
        self.assertFalse(bus.reads)
        with patch.object(bus, "read_i2c_block_data", side_effect=[[36, 0], [0] * 24, [0] * 11]):
            with self.assertRaisesRegex(OSError, "short read"):
                bmi160.read_fifo(bus, 0x68)

    def test_timing(self):
        self.assertEqual(bmi160.stamps(30000000, 3, None), [10000000, 20000000, 30000000])
        self.assertEqual(bmi160.stamps(40000000, 2, 30000000), [35000000, 40000000])
        with self.assertRaises(OSError):
            bmi160.stamps(20, 2, 30)

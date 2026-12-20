import math
import operator
import os
import pty
import struct
import termios
import unittest
from binascii import crc_hqx
from functools import reduce
from pathlib import Path

from automo_drive.link import STATUS, Decoder, Wheels, delta, mix, open_port, request
from automo_drive.sensors import LD06, crc8, gyro_bias, imu_sample
from automo_navigation.coverage import Plan, load

from tools.probe import inspect

ROOT = Path(__file__).resolve().parents[1]


def status(left=4, right=5):
    body = STATUS.pack(
        b"S1", 12, 1, 0, 5, 3, 2, 0xABCD, 0, 10, 3, -1, right, left, 3576, 250, 0, 0, 0
    )[:-2]
    return body + struct.pack("<H", crc_hqx(body, 0xFFFF))


def ld_packet(start, mm=2200, confidence=220):
    packet = bytearray(struct.pack("<BBHH", 0x54, 0x2C, 3600, start))
    packet.extend(12 * struct.pack("<HB", mm, confidence))
    packet.extend(struct.pack("<HH", (start + 1100) % 36000, 100))
    packet.append(crc8(packet))
    return packet


class Protocol(unittest.TestCase):
    def test_serial_reopen(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        attrs = termios.tcgetattr(slave)
        attrs[2] |= termios.CSTOPB
        termios.tcsetattr(slave, termios.TCSANOW, attrs)
        port = open_port(os.ttyname(slave))
        self.addCleanup(os.close, port)
        settings = termios.tcgetattr(port)
        self.assertEqual(settings[4:6], [termios.B115200] * 2)
        self.assertEqual(settings[2] & termios.CSIZE, termios.CS8)
        self.assertFalse(settings[2] & (termios.CSTOPB | termios.PARENB | termios.CRTSCTS))

    def test_probe(self):
        for length in (18, 22, 26):
            words = [0xABCD] + list(range(1, length // 2 - 1))
            frame = struct.pack("<%dH" % (length // 2), *words, reduce(operator.xor, words))
            counts = inspect(b"junk" + frame * 20)
            self.assertEqual(counts["aligned", length], 19)
            self.assertEqual(counts[length], 20)

    def test_noise(self):
        self.assertEqual(len(request(17)), 13)
        for i in range(38):
            dec = Decoder()
            damaged = bytearray(status())
            damaged[i] ^= 1
            data = b"boot log S1" + damaged + status()
            results = []
            for b in data:
                results += list(dec.feed(bytes([b])))
            self.assertEqual(len(results), 1)
            self.assertEqual(results[0].battery, 3576)

    def test_geometry(self):
        self.assertEqual(delta(0, 8999), 1)
        self.assertEqual(delta(8999, 0), -1)
        self.assertEqual(mix(0.1, 0, 0.0825, 0.276), (0, 12))
        self.assertLess(mix(0, 0.5, 0.0825, 0.276)[0], 0)
        for bad in (1.0, -1.0, math.inf, math.nan):
            with self.assertRaises(ValueError):
                mix(bad, 0, 0.0825, 0.276)
        wheels = Wheels(0.0825, 0.276, 90)
        frames = list(
            Decoder().feed(status(8999, 8999) + status(1, 1) + status(0, 2) + status(400, 400))
        )
        self.assertIsNone(wheels.update(frames[0], 1))
        v, w = wheels.update(frames[1], 1.02)
        self.assertGreater(v, 0)
        self.assertEqual(w, 0)
        self.assertGreater(wheels.update(frames[2], 1.04)[1], 0)
        with self.assertRaises(ValueError):
            wheels.update(frames[3], 1.06)


class Sensors(unittest.TestCase):
    def test_scan(self):
        self.assertEqual(crc8([1]), 0x4D)
        dec = LD06(bins=360)
        corrupt = ld_packet(0)
        corrupt[8] ^= 4
        stream = (
            b"x"
            + corrupt
            + ld_packet(34800)
            + b"".join(ld_packet(i, mm=1100 if i == 8400 else 2200) for i in range(0, 36000, 1200))
        )
        stream += ld_packet(0)
        scans = []
        for i in range(0, len(stream), 7):
            scans.extend(dec.feed(stream[i : i + 7]))
        self.assertEqual(dec.errors, 1)
        self.assertEqual(len(scans), 1)
        self.assertEqual(scans[0][270], 1.1)
        self.assertEqual(scans[0][90], 2.2)
        self.assertEqual(scans[0][0], 2.2)

    def test_weak_scan(self):
        dec = LD06()
        stream = b"".join(ld_packet(i, confidence=1) for i in range(0, 36000, 1200))
        self.assertFalse(list(dec.feed(stream * 3)))
        self.assertEqual(dec.rejected, 1)

    def test_bias(self):
        raw = struct.pack(">7h", 0, 0, 16384, 0, 0, 0, -131)
        sample = imu_sample(raw)
        self.assertAlmostEqual(gyro_bias([sample] * 300)[2], -math.pi / 180)
        with self.assertRaises(ValueError):
            gyro_bias([sample] * 299 + [((0, 0, 9.81), (0, 0, 1.0))])


class Coverage(unittest.TestCase):
    def test_preview(self):
        plan = load(ROOT / "ros2/automo_navigation/examples/garden.yaml")
        self.assertTrue(plan.example)
        self.assertTrue(plan.lawn.covers(plan.path))
        self.assertGreater(plan.lawn.boundary.distance(plan.path), 0.699)
        self.assertFalse(plan.contains((3.4, 1.8)))
        self.assertFalse(plan.contains((0.05, 1)))

    def test_rotation_and_islands(self):
        for angle in (0, 15, 37, 45, 90, 128, 180):
            plan = Plan(
                dict(
                    boundary=[[0, 0], [11, 0], [11, 8], [0, 8]],
                    exclude=[[[4, 2], [6, 2], [6, 4], [4, 4]]],
                    body_radius=0.4,
                    clearance=0.3,
                    lane_spacing=0.32,
                    angle_deg=angle,
                )
            )
            self.assertGreater(plan.strips, 15)
            self.assertTrue(plan.lawn.covers(plan.path))
            self.assertGreaterEqual(plan.lawn.boundary.distance(plan.path), 0.7)

    def test_bad_boundaries(self):
        for boundary in (
            [[0, 0], [1, 0], [1, 1], [0, 1]],
            [[0, 0], [4, 4], [4, 0], [0, 4]],
            [
                [0, 0],
                [3, 0],
                [3, 1],
                [5, 1],
                [5, 0],
                [8, 0],
                [8, 3],
                [5, 3],
                [5, 2],
                [3, 2],
                [3, 3],
                [0, 3],
            ],
        ):
            with self.assertRaises(ValueError):
                Plan(
                    dict(
                        boundary=boundary,
                        body_radius=0.4,
                        clearance=0.3,
                        lane_spacing=0.3,
                        angle_deg=0,
                    )
                )


if __name__ == "__main__":
    unittest.main()

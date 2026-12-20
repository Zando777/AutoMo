"""Wired ESP32 protocol and differential drive math. No ROS dependencies."""

import fcntl
import math
import os
import struct
import termios
import tty
from binascii import crc_hqx
from dataclasses import dataclass

STATUS = struct.Struct("<2sIBBHHHHhhhhhhhhHHH")
REQUEST = struct.Struct("<2sIBhh")
STOP, ARM, DRIVE = range(3)
FAULTS = (
    "boot",
    "disarmed",
    "host_timeout",
    "board_timeout",
    "invalid_command",
    "armed",
    "echo_timeout",
    "board_inhibited",
)


def request(token, mode=STOP, steer=0, speed=0):
    body = REQUEST.pack(b"C1", token, mode, steer, speed)
    return body + struct.pack("<H", crc_hqx(body, 0xFFFF))


@dataclass(frozen=True)
class Status:
    token: int
    flags: int
    fault: int
    good: int
    bad: int
    rejected: int
    magic: int
    steer: int
    speed: int
    rpm_r: int
    rpm_l: int
    right: int
    left: int
    battery: int
    temperature: int
    leds: int
    check: int

    @property
    def ready(self):
        return bool(self.flags & 1)

    @property
    def armed(self):
        return bool(self.flags & 2)


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buf.extend(data)
        while len(self.buf) >= STATUS.size:
            if not self.buf.startswith(b"S1"):
                del self.buf[0]
                continue
            packet = self.buf[: STATUS.size]
            *values, crc = STATUS.unpack(packet)
            if crc != crc_hqx(packet[:-2], 0xFFFF):
                self.errors += 1
                del self.buf[0]
                continue
            del self.buf[: STATUS.size]
            yield Status(*values[1:])


def open_port(path, baud=termios.B115200):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = baud
        attrs[2] |= termios.CLOCAL | termios.CREAD
        # setraw() can inherit two stop bits from a previous port owner.
        attrs[2] &= ~(termios.CRTSCTS | termios.CSTOPB)
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        return fd
    except Exception:
        os.close(fd)
        raise


def mix(v, w, radius, track):
    if not (math.isfinite(v) and math.isfinite(w) and abs(v) <= 0.2 and abs(w) <= 1.0):
        raise ValueError("out of bench limits")
    # STM32: R = speed - steer/2, L = speed + steer/2. Positive yaw turns left.
    rpm = 60 / (math.tau * radius)
    steer, speed = round(-w * track * rpm), round(v * rpm)
    if abs(steer) > 40 or abs(speed) > 25:
        raise ValueError("out of firmware limits")
    return steer, speed


def delta(new, old):
    return (new - old + 4500) % 9000 - 4500


class Wheels:
    def __init__(self, radius, track, ticks):
        self.metres = math.tau * radius / ticks
        self.track = track
        self.x = self.y = self.yaw = 0.0
        self.previous = None

    def update(self, s, now):
        old = self.previous
        self.previous = s, now
        if old is None:
            return None
        prev, t = old
        dt = now - t
        dl = delta(s.left, prev.left) * self.metres
        dr = delta(s.right, prev.right) * self.metres
        if dt <= 0 or max(abs(dl), abs(dr)) > 1.0 * dt + 3 * self.metres:
            raise ValueError("implausible encoder jump")
        ds, da = (dl + dr) / 2, (dr - dl) / self.track
        self.x += ds * math.cos(self.yaw + da / 2)
        self.y += ds * math.sin(self.yaw + da / 2)
        self.yaw += da
        return ds / dt, da / dt

"""LD06 and MPU6050 conversion code, independent of ROS and the I/O devices."""

import math
import statistics
import struct


def crc8(data):
    result = 0
    for b in data:
        result ^= b
        for _ in range(8):
            result = ((result << 1) ^ (0x4D if result & 0x80 else 0)) & 255
    return result


class LD06:
    def __init__(self, confidence=100, bins=450):
        self.confidence, self.bins = confidence, bins
        self.buf = bytearray()
        self.errors = self.rejected = 0
        self.previous = None
        self.ranges = None

    def feed(self, data):
        self.buf.extend(data)
        while len(self.buf) >= 47:
            if not self.buf.startswith(b"\x54\x2c"):
                del self.buf[0]
                continue
            p = self.buf[:47]
            if crc8(p[:-1]) != p[46]:
                self.errors += 1
                del self.buf[0]
                continue
            del self.buf[:47]
            start = int.from_bytes(p[4:6], "little")
            end = int.from_bytes(p[42:44], "little")
            span = (end - start) % 36000
            if start >= 36000 or end >= 36000 or not 0 < span <= 2500:
                self.errors += 1
                continue
            for i in range(12):
                angle = (start + span * i / 11) % 36000
                if self.previous is not None and self.previous - angle > 18000:
                    if self.ranges is not None:
                        if sum(math.isfinite(r) for r in self.ranges) >= self.bins // 4:
                            yield self.ranges
                        else:
                            self.rejected += 1
                    self.ranges = [math.inf] * self.bins
                self.previous = angle
                if self.ranges is None:
                    continue  # discard the partial first revolution
                mm, confidence = struct.unpack_from("<HB", p, 6 + 3 * i)
                if self.confidence <= confidence and 20 <= mm <= 12000:
                    # Device angles increase clockwise. ROS uses +Z counterclockwise.
                    j = round(-angle * self.bins / 36000) % self.bins
                    self.ranges[j] = min(self.ranges[j], mm / 1000)


def imu_sample(data):
    x, y, z, _, gx, gy, gz = struct.unpack(">7h", bytes(data))
    accel = tuple(v * 9.80665 / 16384 for v in (x, y, z))
    gyro = tuple(math.radians(v / 131) for v in (gx, gy, gz))
    return accel, gyro


def gyro_bias(samples):
    if len(samples) < 100:
        raise ValueError("insufficient samples")
    for accel, gyro in samples:
        if not 9.0 < math.hypot(*accel) < 10.6 or math.hypot(*gyro) > 0.15:
            raise ValueError("motion or excessive bias")
    axes = list(zip(*(gyro for _, gyro in samples)))
    if any(statistics.pstdev(a) > 0.01 for a in axes):
        raise ValueError("gyro unstable")
    return tuple(statistics.mean(a) for a in axes)

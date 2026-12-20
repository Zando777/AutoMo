"""Jazzy sensor nodes, PTY LD06 stream and simulated MPU6050 register reads."""

import math
import os
import pty
import struct
import time
from unittest.mock import patch

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

from automo_drive.sensor_nodes import Lidar, MPU
from test_automo import ld_packet


class Bus:
    def __init__(self):
        self.config = {}
        self.sample = 0
        self.frozen = False
        self.closed = False

    def write_byte_data(self, address, reg, val):
        assert address == 0x68
        self.config[reg] = val

    def read_byte_data(self, address, reg):
        assert address == 0x68
        return {0x75: 0x68, 0x3A: int(not self.frozen)}[reg]

    def read_i2c_block_data(self, address, reg, length):
        assert (address, reg, length) == (0x68, 0x3B, 14)
        self.sample += 1
        # +1 degree/s bias. Add a true +10 degrees/s after calibration.
        gz = 131 if self.sample <= 300 else 1441
        return list(struct.pack(">7h", 0, 0, 16384, 0, 0, 0, gz))

    def close(self):
        self.closed = True


master, slave = pty.openpty()
rclpy.init(args=["--ros-args", "-p", "port:=" + os.ttyname(slave)])
executor = rclpy.executors.SingleThreadedExecutor()
laser, imu = Lidar(), MPU()
reader = rclpy.create_node("sensor_test")
scans, rates = [], []
reader.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
reader.create_subscription(Imu, "imu/data_raw", rates.append, qos_profile_sensor_data)
for node in (laser, imu, reader):
    executor.add_node(node)
bus = Bus()
revolution = b"".join(ld_packet(i, mm=1200 if i == 8400 else 2200) for i in range(0, 36000, 1200))
bad = bytearray(ld_packet(0))
bad[12] ^= 1
deadline = time.monotonic() + 6
next_scan = 0
with patch("smbus.SMBus", return_value=bus):
    while len(rates) < 15 and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.005)
        now = time.monotonic()
        if now >= next_scan and laser.fd is not None:
            os.write(master, bad + revolution)
            next_scan = now + 0.1
    assert bus.config[0x19] == 9 and bus.config[0x1A] == 3
    assert len(scans) > 12 and len(rates) >= 15
    assert laser.decoder.errors >= len(scans)
    msg = scans[-1]
    assert msg.header.frame_id == "laser" and len(msg.ranges) == 450
    assert abs(min(msg.ranges[334:341]) - 1.2) < 0.001
    assert rates[-1].header.frame_id == "imu_link"
    assert rates[-1].orientation_covariance[0] == -1.0
    assert math.isclose(rates[-1].angular_velocity.z, math.radians(10), abs_tol=1e-6)
    bus.frozen = True
    deadline = time.monotonic() + 0.6
    while time.monotonic() < deadline and not bus.closed:
        executor.spin_once(timeout_sec=0.005)
    assert bus.closed and imu.bus is None
    print("PASS LD06 packet recovery, MPU6050 bias removal, gyro units and frozen sensor timeout")
executor.shutdown()
os.close(laser.fd)
os.close(master)
os.close(slave)
for node in (laser, imu, reader):
    node.destroy_node()
rclpy.shutdown()

"""Jazzy, real ROS publisher/subscriber and simulated BMI160 FIFO bursts."""

import math
import struct
import time
from unittest.mock import patch

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from automo_drive.sensor_nodes import BMI160
from test_bmi160 import FifoBus


class Sensor(FifoBus):
    count = 0
    overflow = False

    def read_i2c_block_data(self, address, reg, length):
        if reg == 0x22:
            assert not self.buffer
            if self.overflow:
                return [0, 4]
            # Stationary bias followed by a +10 deg/s rotation.
            z = 200 + (2624 if self.count >= 500 else 0)
            self.buffer.extend(struct.pack("<6h", 0, 0, z, 0, 0, 8192) * 2)
            self.count += 2
        return super().read_i2c_block_data(address, reg, length)


rclpy.init()
imu = BMI160()
reader = rclpy.create_node("fifo_test")
messages = []
reader.create_subscription(Imu, "imu/data_raw", messages.append, qos_profile_sensor_data)
executor = rclpy.executors.SingleThreadedExecutor()
executor.add_node(imu)
executor.add_node(reader)
bus, replacement = Sensor(), Sensor()
with patch("smbus.SMBus", side_effect=[bus, replacement]):
    end = time.monotonic() + 9
    while len(messages) < 10 and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
        if bus.count <= 500:
            assert not messages
    assert len(messages) >= 10
    for msg in messages:
        assert msg.header.frame_id == "imu_link"
        assert msg.orientation_covariance[0] == -1
        assert math.isclose(msg.angular_velocity.z, math.radians(10), abs_tol=1e-6)
        assert math.isclose(msg.linear_acceleration.z, 9.80665)
    stamps = [Time.from_msg(msg.header.stamp).nanoseconds for msg in messages]
    assert all(a < b for a, b in zip(stamps, stamps[1:]))
    assert any(b - a == 10_000_000 for a, b in zip(stamps, stamps[1:]))
    bus.overflow = True
    end = time.monotonic() + 4
    while replacement.count < 8 and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
    assert bus.closed and imu.bus is replacement and replacement.count >= 8
    assert imu.bias is None and len(imu.samples) == replacement.count
executor.shutdown()
imu.destroy_node()
reader.destroy_node()
rclpy.shutdown()
print("PASS BMI160 FIFO calibration, burst timestamps, units, overflow and reconnect")

import math
import os
import termios
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

from .link import open_port
from .sensors import LD06, gyro_bias, imu_sample


class Lidar(Node):
    def __init__(self):
        super().__init__("ld06")
        self.path = self.declare_parameter("port", "/dev/ld06").value
        self.confidence = self.declare_parameter("confidence", 100).value
        self.pub = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.fd = None
        self.retry = 0
        self.create_timer(0.005, self.poll)

    def poll(self):
        now = time.monotonic()
        if now < self.retry:
            return
        try:
            if self.fd is None:
                self.fd = open_port(self.path, termios.B230400)
                self.decoder = LD06(self.confidence)
                self.last_scan = now
            if now - self.last_scan > 2.0:
                raise OSError(
                    f"no usable scan, CRC/geometry errors={self.decoder.errors}, "
                    f"weak scans={self.decoder.rejected}"
                )
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                return
            if not data or len(data) >= 4096:
                raise OSError("LD06 disconnected or serial backlog")
            for ranges in self.decoder.feed(data):
                duration = now - self.last_scan
                self.last_scan = now
                if not 0.045 <= duration <= 0.25:
                    continue
                msg = LaserScan()
                msg.header.frame_id = "laser"
                msg.header.stamp = (
                    self.get_clock().now() - rclpy.duration.Duration(seconds=duration)
                ).to_msg()
                msg.angle_min = 0.0
                msg.angle_increment = math.tau / len(ranges)
                msg.angle_max = math.tau - msg.angle_increment
                msg.scan_time = duration
                # Reordered into positive angle bins. No per-ray motion compensation.
                msg.time_increment = 0.0
                msg.range_min, msg.range_max = 0.02, 12.0
                msg.ranges = ranges
                self.pub.publish(msg)
        except OSError as exc:
            self.get_logger().error(str(exc))
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            self.retry = now + 2


class MPU(Node):
    def __init__(self):
        super().__init__("mpu6050")
        self.bus_id = self.declare_parameter("bus", 1).value
        self.address = self.declare_parameter("address", 0x68).value
        self.pub = self.create_publisher(Imu, "imu/data_raw", qos_profile_sensor_data)
        self.bus = None
        self.retry = 0
        self.create_timer(0.01, self.poll)

    def poll(self):
        from smbus import SMBus

        now = time.monotonic()
        if now < self.retry:
            return
        try:
            if self.bus is None:
                self.bus = SMBus(self.bus_id)
                if self.bus.read_byte_data(self.address, 0x75) != 0x68:
                    raise OSError("unexpected MPU6050 WHO_AM_I")
                for reg, val in [(0x6B, 1), (0x1A, 3), (0x19, 9), (0x1B, 0), (0x1C, 0), (0x38, 1)]:
                    self.bus.write_byte_data(self.address, reg, val)
                self.samples, self.bias = [], None
                self.retry = now + 0.25
                self.last = self.retry
                self.get_logger().info("Keep chassis stationary for gyro calibration")
                return
            if not self.bus.read_byte_data(self.address, 0x3A) & 1:
                if now - self.last > 0.2:
                    raise OSError("MPU6050 data-ready timeout")
                return
            self.last = now
            accel, gyro = imu_sample(self.bus.read_i2c_block_data(self.address, 0x3B, 14))
            if self.bias is None:
                self.samples.append((accel, gyro))
                if len(self.samples) >= 300:
                    try:
                        self.bias = gyro_bias(self.samples)
                        self.get_logger().info(f"Gyro bias rad/s {self.bias}")
                    except ValueError as exc:
                        self.get_logger().warning(f"{exc}, retry while stationary")
                        self.samples.clear()
                return
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "imu_link"
            msg.orientation_covariance[0] = -1.0
            for i, axis in enumerate("xyz"):
                setattr(msg.angular_velocity, axis, gyro[i] - self.bias[i])
                setattr(msg.linear_acceleration, axis, accel[i])
                msg.angular_velocity_covariance[i * 4] = 0.0004
                msg.linear_acceleration_covariance[i * 4] = 0.1
            self.pub.publish(msg)
        except OSError as exc:
            self.get_logger().error(str(exc))
            if self.bus is not None:
                self.bus.close()
                self.bus = None
            self.retry = now + 2


def spin(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def lidar():
    spin(Lidar)


def imu():
    spin(MPU)

import math
import os
import termios
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan

from . import bmi160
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


class ImuNode(Node):
    def __init__(self, name, calibration_count, poll_period):
        super().__init__(name)
        self.bus_id = self.declare_parameter("bus", 1).value
        self.address = self.declare_parameter("address", 0x68).value
        self.calibration_count = calibration_count
        qos = QoSProfile(depth=bmi160.MAX_FRAMES, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Imu, "imu/data_raw", qos)
        self.bus = None
        self.retry = 0
        self.create_timer(poll_period, self.poll)

    def close_bus(self):
        if self.bus is not None:
            self.bus.close()
            self.bus = None

    def destroy_node(self):
        self.close_bus()
        return super().destroy_node()

    def poll(self):
        from smbus import SMBus

        now = time.monotonic()
        if now < self.retry:
            return
        try:
            if self.bus is None:
                self.bus = SMBus(self.bus_id)
                self.configure()
                self.samples, self.bias, self.previous_ns = [], None, None
                self.last = time.monotonic()
                self.get_logger().info("Keep chassis stationary for gyro calibration")
                return
            if now - self.last >= 0.2:
                raise OSError(f"{self.get_name()} sample timeout")
            stamp = self.get_clock().now().nanoseconds
            samples = self.read_samples()
            if not samples:
                return
            if time.monotonic() - self.last >= 0.2:
                raise OSError(f"{self.get_name()} I²C read timeout")
            self.last = now
            times = bmi160.stamps(stamp, len(samples), self.previous_ns)
            self.previous_ns = times[-1]
            for (accel, gyro), ns in zip(samples, times):
                if self.bias is None:
                    self.samples.append((accel, gyro))
                    if len(self.samples) >= self.calibration_count:
                        try:
                            self.bias = gyro_bias(self.samples)
                            self.get_logger().info(f"Gyro bias rad/s {self.bias}")
                        except ValueError as exc:
                            self.get_logger().warning(f"{exc}, retry while stationary")
                        self.samples.clear()
                    continue
                self.publish_sample(accel, gyro, ns)
        except OSError as exc:
            self.get_logger().error(str(exc))
            self.close_bus()
            self.retry = time.monotonic() + 2

    def publish_sample(self, accel, gyro, ns):
        msg = Imu()
        msg.header.stamp = Time(nanoseconds=ns).to_msg()
        msg.header.frame_id = "imu_link"
        msg.orientation_covariance[0] = -1.0
        for i, axis in enumerate("xyz"):
            setattr(msg.angular_velocity, axis, gyro[i] - self.bias[i])
            setattr(msg.linear_acceleration, axis, accel[i])
            msg.angular_velocity_covariance[i * 4] = 0.0004
            msg.linear_acceleration_covariance[i * 4] = 0.1
        self.pub.publish(msg)


class BMI160(ImuNode):
    def __init__(self):
        super().__init__("bmi160", 500, 0.02)

    def configure(self):
        bmi160.configure(self.bus, self.address)

    def read_samples(self):
        return bmi160.read_fifo(self.bus, self.address)


class MPU(ImuNode):
    def __init__(self):
        super().__init__("mpu6050", 300, 0.01)

    def configure(self):
        if self.bus.read_byte_data(self.address, 0x75) != 0x68:
            raise OSError("unexpected MPU6050 WHO_AM_I")
        for reg, val in [(0x6B, 1), (0x1A, 3), (0x19, 9), (0x1B, 0), (0x1C, 0), (0x38, 1)]:
            self.bus.write_byte_data(self.address, reg, val)
        time.sleep(0.25)

    def read_samples(self):
        if not self.bus.read_byte_data(self.address, 0x3A) & 1:
            return []
        return [imu_sample(self.bus.read_i2c_block_data(self.address, 0x3B, 14))]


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


def bosch_imu():
    spin(BMI160)

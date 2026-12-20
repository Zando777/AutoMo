"""Single-threaded, feedback-paced drive for ROS 2 Jazzy."""

import math
import os
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool

from .link import ARM, DRIVE, FAULTS, STOP, Decoder, Wheels, mix, open_port, request


class Drive(Node):
    def __init__(self):
        super().__init__("automo_drive")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.path = param("port", "/dev/automo")
        self.radius = param("wheel_radius", 0.0825)
        self.track = param("wheel_track", 0.276)
        ticks = param("ticks_per_turn", 90)
        if not (0.02 <= self.radius <= 0.3 and 0.1 <= self.track <= 1 and ticks > 0):
            raise ValueError("Check wheel geometry")
        self.wheels = Wheels(self.radius, self.track, ticks)
        self.fd = self.status = None
        self.decoder = Decoder()
        self.reopen_at = self.last_rx = self.last_cmd = 0.0
        self.mode = STOP
        self.pending_arm = False
        self.target = None
        self.reason = "startup"
        self.last_poll = time.monotonic()
        self.peak_poll_ms = self.peak_status_ms = 0.0
        self.disarms = 0
        self.last_disarm = "none"
        self.last_disarm_poll_ms = self.last_disarm_status_ms = 0.0
        self.odom = self.create_publisher(Odometry, "wheel/odom", 5)
        self.diagnostics = self.create_publisher(DiagnosticArray, "diagnostics", 5)
        self.create_subscription(TwistStamped, "cmd_vel", self.velocity, 1)
        self.create_service(SetBool, "drive/enable", self.enable)
        self.create_timer(0.005, self.poll)
        self.create_timer(0.5, self.report)

    def stop(self, reason):
        if self.mode != STOP:
            self.disarms += 1
            self.last_disarm = reason
            now = time.monotonic()
            self.last_disarm_poll_ms = max(self.peak_poll_ms, (now - self.last_poll) * 1000)
            self.last_disarm_status_ms = max(self.peak_status_ms, (now - self.last_rx) * 1000)
            self.get_logger().warning(
                f"Disarming: {reason}. Peak gaps this arm "
                f"poll={self.last_disarm_poll_ms:.1f} ms, status={self.last_disarm_status_ms:.1f} ms"
            )
        self.mode, self.pending_arm, self.target = STOP, False, None
        self.reason = reason

    def velocity(self, msg):
        stamp = msg.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
        if not -0.05 <= age <= 0.15:
            self.stop("stale command stamp")
            return
        try:
            target = mix(msg.twist.linear.x, msg.twist.angular.z, self.radius, self.track)
        except ValueError as exc:
            self.stop(str(exc))
            return
        now = time.monotonic()
        if self.mode != STOP and now - self.last_cmd >= 0.2:
            self.stop("command gap")
        if self.mode == ARM and target != (0, 0):
            self.stop("motion requested before arm confirmation")
            return
        self.target, self.last_cmd = target, now

    def enable(self, req, reply):
        now = time.monotonic()
        if not req.data:
            self.stop("operator disarm")
            reply.success, reply.message = True, "Disarm requested"
        elif (
            self.mode == STOP
            and self.status
            and self.status.ready
            and not self.status.armed
            and now - self.last_rx < 0.08
            and self.target == (0, 0)
            and now - self.last_cmd < 0.15
        ):
            self.peak_poll_ms = self.peak_status_ms = 0.0
            self.mode = ARM
            self.reason = "waiting for ESP32"
            reply.success, reply.message = True, "Arm requested, verify /diagnostics"
        else:
            reply.message = "Need disarmed, fresh board feedback and a live stamped zero command"
        return reply

    def disconnect(self, reason):
        self.stop(reason)
        self.wheels.previous = self.status = None
        self.decoder.buf.clear()
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
        self.reopen_at = time.monotonic() + 1

    def poll(self):
        now = time.monotonic()
        if self.mode != STOP:
            self.peak_poll_ms = max(self.peak_poll_ms, (now - self.last_poll) * 1000)
            self.peak_status_ms = max(self.peak_status_ms, (now - self.last_rx) * 1000)
        self.last_poll = now
        try:
            if self.fd is None:
                if now < self.reopen_at:
                    return
                self.fd = open_port(self.path)
                self.last_rx = now
                self.stop("waiting for USB status")
            if now - self.last_rx >= 0.12 and self.status:
                self.stop("USB status timeout")
                self.wheels.previous = self.status = None
                self.decoder.buf.clear()
            if now - self.last_rx >= 4:
                self.disconnect("no valid USB status, reopening")
                return
            if self.mode != STOP and now - self.last_cmd >= 0.2:
                self.stop("command timeout")
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                return
            if not data:
                self.disconnect("USB disconnected")
                return
            # Never play out queued velocity commands to catch up after a stall.
            reports = list(self.decoder.feed(data))
            if not reports:
                return
            if len(reports) > 3:
                self.stop("USB backlog")
            s = reports[-1]
            prev = self.status
            if prev and not 0 < ((s.token - prev.token) & 0xFFFFFFFF) <= 6:
                self.stop("ESP32 sequence discontinuity")
                self.wheels.previous = None
                prev = None
            self.status, self.last_rx = s, now
            if not s.ready:
                self.stop("no fresh 22-byte feedback")
                self.wheels.previous = None
            elif not prev or not prev.ready or prev.good != s.good:
                if self.mode == STOP and self.reason in (
                    "waiting for USB status",
                    "no fresh 22-byte feedback",
                ):
                    self.reason = "feedback ready, disarmed"
                try:
                    motion = self.wheels.update(s, now)
                    if motion:
                        self.publish_odom(*motion)
                except ValueError as exc:
                    self.stop(str(exc))
            if self.mode == ARM and self.pending_arm:
                if s.armed:
                    self.mode, self.reason = DRIVE, "armed"
                else:
                    self.stop("ESP32 did not confirm arm")
            if self.mode == DRIVE and not s.armed:
                self.stop("ESP32 disarmed")
            target = self.target if self.mode == DRIVE else (0, 0)
            packet = request(s.token, self.mode, *target)
            if os.write(self.fd, packet) != len(packet):
                raise OSError("short USB write")
            self.pending_arm = self.mode == ARM
        except OSError as exc:
            self.disconnect(str(exc))

    def publish_odom(self, v, w):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
        pose = msg.pose.pose
        pose.position.x, pose.position.y = self.wheels.x, self.wheels.y
        pose.orientation.z = math.sin(self.wheels.yaw / 2)
        pose.orientation.w = math.cos(self.wheels.yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
        # Initial estimates only. Tune from measured slip before fusion.
        for i, variance in enumerate((0.05, 0.05, 1e6, 1e6, 1e6, 0.2)):
            msg.pose.covariance[7 * i] = msg.twist.covariance[7 * i] = variance
        self.odom.publish(msg)

    def report(self):
        s = self.status
        ready = bool(s and s.ready)
        d = DiagnosticStatus(name="AutoMo drive", hardware_id=self.path, message=self.reason)
        d.level = (
            DiagnosticStatus.ERROR
            if not ready
            else (DiagnosticStatus.OK if self.mode == DRIVE and s.armed else DiagnosticStatus.WARN)
        )
        values = dict(
            usb_open=self.fd is not None,
            usb_crc_errors=self.decoder.errors,
            disarms=self.disarms,
            last_disarm=self.last_disarm,
            last_disarm_poll_ms=round(self.last_disarm_poll_ms, 1),
            last_disarm_status_ms=round(self.last_disarm_status_ms, 1),
            feedback_ready=ready,
            armed=bool(s and s.armed),
        )
        if s:
            values.update(
                esp=FAULTS[s.fault] if s.fault < len(FAULTS) else "unknown",
                good_frames=s.good,
                bad_frames=s.bad,
                rejected_requests=s.rejected,
            )
            values.update(inhibited=bool(s.leds & 0x8000), motor_fault=bool(s.leds & 0x4000))
            if ready:
                values.update(
                    left=s.left,
                    right=s.right,
                    battery_v=s.battery / 100,
                    steer_echo=s.steer,
                    speed_echo=s.speed,
                )
        d.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
        msg = DiagnosticArray(status=[d])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(msg)


def main():
    rclpy.init()
    node = Drive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # The ESP watchdog also handles unclean exits or an unplugged Pi.
        if node.fd is not None:
            os.close(node.fd)
        node.destroy_node()
        rclpy.try_shutdown()

"""Supervised, blade-free coverage trial. Only this node forwards Nav2 to the drive."""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from shapely.geometry import LineString, Point
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .coverage import load


def path_message(points, stamp, step=0.05):
    path = Path()
    path.header.frame_id, path.header.stamp = "map", stamp
    for a, b in zip(points, points[1:]):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        pieces = max(1, math.ceil(math.dist(a, b) / step))
        for i in range(0 if not path.poses else 1, pieces + 1):
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x = a[0] + (b[0] - a[0]) * i / pieces
            p.pose.position.y = a[1] + (b[1] - a[1]) * i / pieces
            p.pose.orientation.z = math.sin(yaw / 2)
            p.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(p)
    return path


def scan_clear(msg, radius, offset):
    x, y, _, roll, pitch, yaw = offset
    if abs(roll) > 0.1 or abs(pitch) > 0.1 or len(msg.ranges) < 100:
        return False
    hits = 0
    for i, r in enumerate(msg.ranges):
        if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
            continue
        hits += 1
        angle = msg.angle_min + i * msg.angle_increment + yaw
        if math.hypot(x + r * math.cos(angle), y + r * math.sin(angle)) < radius + 0.10:
            return False
    return hits >= len(msg.ranges) // 4


class Mission(Node):
    def __init__(self):
        super().__init__("mission")
        self.plan = load(self.declare_parameter("garden", "").value)
        if self.plan.example is not False:
            raise ValueError("Example plans cannot be driven")
        self.offset = self.declare_parameter("laser_offset", [0.0] * 6).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.follow = ActionClient(self, FollowPath, "follow_path")
        self.enable = self.create_client(SetBool, "drive/enable")
        self.update = self.create_client(Empty, "request_nomotion_update")
        self.create_service(Trigger, "mission/start", self.start)
        self.create_service(Trigger, "mission/stop", self.stop)
        self.out = self.create_publisher(TwistStamped, "mission/cmd_vel", 1)
        preview = self.create_publisher(
            Path, "coverage_path", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        preview.publish(path_message(self.plan.points, self.get_clock().now().to_msg()))
        self.state, self.leg, self.generation = "idle", 0, 0
        self.goal = self.nav = self.arm_future = None
        self.samples = {}
        self.pose_request = None
        self.ready = self.armed = self.clear = self.localized = False
        self.create_subscription(LaserScan, "scan", self.scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "imu/data_raw", self.imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, "wheel/odom", self.odom, 1)
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.pose, 1)
        self.create_subscription(DiagnosticArray, "diagnostics", self.diag, 1)
        self.create_subscription(TwistStamped, "nav/cmd_vel", self.velocity, 1)
        self.create_timer(0.04, self.tick)
        self.create_timer(0.5, self.refresh_pose)
        self.get_logger().info(f"Idle. Position at {self.plan.points[0]} and initialise AMCL.")

    def age(self, msg):
        return (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9

    def remember(self, key, msg):
        self.samples[key] = time.monotonic(), msg

    def scan(self, msg):
        self.clear = scan_clear(msg, self.plan.radius, self.offset)
        self.remember("scan", msg)
        if not self.clear and self.state != "idle":
            self.halt("obstruction or weak scan")

    def imu(self, msg):
        self.remember("imu", msg)

    def odom(self, msg):
        self.remember("odom", msg)

    def pose(self, msg):
        c = msg.pose.covariance
        self.localized = (
            msg.header.frame_id == "map"
            and all(0 <= c[i] <= (self.plan.clearance / 4) ** 2 for i in [0, 7])
            and 0 <= c[35] <= 0.04
        )
        self.remember("pose", msg)

    def refresh_pose(self):
        if self.update.service_is_ready() and "pose" in self.samples:
            if time.monotonic() - self.samples["pose"][0] > 0.4 and (
                self.pose_request is None or self.pose_request.done()
            ):
                self.pose_request = self.update.call_async(Empty.Request())

    def diag(self, msg):
        for d in msg.status:
            if d.name == "AutoMo drive":
                values = {kv.key: kv.value for kv in d.values}
                self.armed = values.get("armed") == "True"
                self.ready = values.get("feedback_ready") == "True"
                self.remember("drive", msg)

    def velocity(self, msg):
        if self.state == "tracking":
            self.nav = msg

    def health(self):
        now = time.monotonic()
        for key, limit in [
            ("scan", 0.4),
            ("imu", 0.2),
            ("odom", 0.2),
            ("pose", 1.6),
            ("drive", 1.1),
        ]:
            if key not in self.samples:
                return "missing " + key
            received, msg = self.samples[key]
            if now - received > limit or not -0.05 <= self.age(msg) < limit:
                return "stale " + key
        if not self.ready or not self.clear or not self.localized:
            return "check drive, scan clearance and AMCL uncertainty"
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            return "no map to base transform"
        if not -0.05 <= self.age(tf) < 0.3:
            return "stale robot transform"
        p = tf.transform.translation
        self.xy = (p.x, p.y)
        if not self.plan.contains(self.xy):
            return "outside operating margin"
        leg = LineString(self.plan.points[self.leg : self.leg + 2])
        if leg.distance(Point(self.xy)) > min(0.12, self.plan.clearance / 2):
            return "off planned strip"
        return None

    def start(self, req, reply):
        if self.state != "idle" or self.armed:
            reply.message = "Stop and disarm before starting"
        elif not self.follow.server_is_ready() or not self.enable.service_is_ready():
            reply.message = "Drive or controller not ready"
        elif self.leg >= len(self.plan.points) - 1:
            reply.message = "Route complete. Restart bring-up for a new run."
        elif reason := self.health():
            reply.message = reason
        elif math.dist(self.xy, self.plan.points[self.leg]) > 0.08:
            reply.message = f"Position at the current leg start {self.plan.points[self.leg]}"
        else:
            self.generation += 1
            self.state, self.since = "arming", time.monotonic()
            reply.success, reply.message = True, "Starting supervised trial"
        return reply

    def stop(self, req, reply):
        self.halt("operator stop")
        reply.success, reply.message = True, "Stop requested"
        return reply

    def zero(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.out.publish(msg)

    def halt(self, reason):
        self.state = "idle"
        self.generation += 1
        self.zero()
        if self.enable.service_is_ready():
            self.enable.call_async(SetBool.Request(data=False))
        if self.goal:
            self.goal.cancel_goal_async()
        self.goal = self.nav = self.arm_future = None
        self.get_logger().warning(f"Stopped on segment {self.leg}: {reason}")

    def send_leg(self):
        generation = self.generation
        self.state, self.since = "requesting", time.monotonic()
        goal = FollowPath.Goal()
        goal.path = path_message(
            self.plan.points[self.leg : self.leg + 2], self.get_clock().now().to_msg()
        )
        goal.controller_id, goal.goal_checker_id = "FollowPath", "goal"
        goal.progress_checker_id = "progress"

        def accepted(future):
            handle = future.result()
            if generation != self.generation:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.halt("controller rejected path")
                return
            self.goal, self.state, self.since = handle, "tracking", time.monotonic()
            handle.get_result_async().add_done_callback(done)

        def done(future):
            if generation != self.generation:
                return
            self.goal = self.nav = None
            self.zero()
            if future.result().status != GoalStatus.STATUS_SUCCEEDED:
                self.halt("controller failed")
                return
            self.leg += 1
            if self.leg == len(self.plan.points) - 1:
                self.halt("coverage complete")
            else:
                self.state = "next"

        self.follow.send_goal_async(goal).add_done_callback(accepted)

    def tick(self):
        if self.state == "idle":
            return
        if reason := self.health():
            self.halt(reason)
            return
        elapsed = time.monotonic() - self.since
        if self.state == "arming":
            self.zero()
            if elapsed > 2:
                self.halt("arm timeout")
            elif self.arm_future is None and elapsed > 0.3:
                self.arm_future = self.enable.call_async(SetBool.Request(data=True))
            elif self.arm_future and self.arm_future.done():
                if not self.arm_future.result().success:
                    self.halt("drive refused arm")
                elif self.armed:
                    self.send_leg()
        elif not self.armed:
            self.halt("drive disarmed")
        elif self.state == "next":
            self.zero()
            self.send_leg()
        elif self.state == "requesting" or self.nav is None:
            self.zero()
            if elapsed > 1.0:
                self.halt("controller timeout")
        elif not -0.05 <= self.age(self.nav) <= 0.14:
            self.halt("stale controller command")
        else:
            self.out.publish(self.nav)


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

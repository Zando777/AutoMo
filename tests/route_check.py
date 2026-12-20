"""Ideal kinematic rover with real ROS mission, Nav2 controller and map server.

Runs only on a dedicated localhost test domain. No serial driver or motor hardware.
"""

import math
import os
import signal
import subprocess
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from automo_navigation.mission import Mission
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import SetBool, Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

share = Path(get_package_share_directory("automo_navigation"))


class Robot(Node):
    def __init__(self, plan):
        super().__init__("sim_rover")
        self.plan = plan
        self.armed = self.blocked = self.moved = self.localized_bad = False
        self.reset()
        self.cmd_at = self.last = time.monotonic()
        self.create_subscription(TwistStamped, "mission/cmd_vel", self.command, 1)
        self.create_service(SetBool, "drive/enable", self.enable)
        self.start = self.create_client(Trigger, "mission/start")
        self.tf_static = StaticTransformBroadcaster(self)
        self.tf = TransformBroadcaster(self)
        self.tf_static.sendTransform(
            [self.transform("map", "odom"), self.transform("base_link", "laser")]
        )
        self.odom = self.create_publisher(Odometry, "wheel/odom", 5)
        self.filtered = self.create_publisher(Odometry, "odometry/filtered", 5)
        self.imu = self.create_publisher(Imu, "imu/data_raw", 5)
        self.scan = self.create_publisher(LaserScan, "scan", 5)
        self.diag = self.create_publisher(DiagnosticArray, "diagnostics", 5)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, "amcl_pose", 5)
        self.create_timer(0.025, self.step)

    def reset(self):
        self.x, self.y = self.plan.points[int(os.environ.get("AUTOMO_TEST_LEG", "0"))]
        self.yaw = self.v = self.w = 0.0

    def transform(self, parent, child):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.header.stamp = self.get_clock().now().to_msg()
        t.transform.rotation.w = 1.0
        return t

    def enable(self, req, res):
        self.armed = req.data
        res.success = True
        return res

    def command(self, msg):
        self.cmd_at = time.monotonic()
        self.v, self.w = msg.twist.linear.x, msg.twist.angular.z
        assert abs(self.v) <= 0.2 and abs(self.w) <= 1.0, (self.v, self.w)
        if self.v or self.w:
            assert self.armed
            self.moved = True

    def step(self):
        now = time.monotonic()
        dt = now - self.last
        self.last = now
        if self.armed and now - self.cmd_at < 0.2:
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            self.yaw += self.w * dt
        assert self.plan.contains((self.x, self.y))
        t = self.transform("odom", "base_link")
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf.sendTransform(t)
        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation = t.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odom.publish(odom)
        self.filtered.publish(odom)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp, pose.header.frame_id = t.header.stamp, "map"
        pose.pose = odom.pose
        if self.localized_bad:
            pose.pose.covariance[0] = 1.0
        self.pose.publish(pose)
        imu = Imu()
        imu.header.stamp = t.header.stamp
        self.imu.publish(imu)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = t.header.stamp, "laser"
        scan.angle_increment, scan.angle_max = math.tau / 360, math.tau * 359 / 360
        scan.range_min, scan.range_max = 0.02, 12.0
        scan.ranges = [4.0] * 360
        if self.blocked:
            scan.ranges[0] = 0.45
        self.scan.publish(scan)
        status = DiagnosticStatus(name="AutoMo drive")
        status.values = [
            KeyValue(key="armed", value=str(self.armed)),
            KeyValue(key="feedback_ready", value="True"),
        ]
        diag = DiagnosticArray(status=[status])
        diag.header.stamp = t.header.stamp
        self.diag.publish(diag)


def run(folder, stack):
    cfg = dict(
        boundary=[[0, 0], [2.4, 0], [2.4, 2], [0, 2]],
        body_radius=0.4,
        clearance=0.3,
        lane_spacing=0.32,
        angle_deg=0,
    )
    field = os.environ.get("AUTOMO_FIELD") == "1"
    if field:
        cfg.update(
            boundary=[[0, 0], [24, 0], [24, 26], [0, 26]],
            exclude=[[[9, 3], [13, 3], [13, 7], [9, 7]]],
        )
    (folder / "garden.yaml").write_text(yaml.safe_dump(cfg))
    (folder / "map.yaml").write_text(
        yaml.safe_dump(
            dict(
                image="map.pgm",
                resolution=0.05,
                origin=[-4.0, -4.0, 0.0],
                negate=0,
                occupied_thresh=0.65,
                free_thresh=0.196,
            )
        )
    )
    (folder / "map.pgm").write_bytes(b"P5\n640 640\n255\n" + b"\xfe" * 409600)
    rclpy.init(args=["--ros-args", "-p", "garden:=" + str(folder / "garden.yaml")])
    mission = Mission()
    # Only the fixture may select a known leg from a previous interrupted test.
    # Reposition at that segment start, then issue both start requests normally.
    mission.leg = int(os.environ.get("AUTOMO_TEST_LEG", "0"))
    if not 0 <= mission.leg < len(mission.plan.points) - 1:
        raise ValueError("Test leg outside route")
    print("Fixture positioned at leg", mission.leg, flush=True)
    sim = Robot(mission.plan)
    if field:
        print(
            f"Trial {mission.plan.strips} strips, {mission.plan.path.length:.1f} metres", flush=True
        )
        sim.create_timer(
            60.0,
            lambda: print(
                f"leg {mission.leg}/{len(mission.plan.points) - 1}, x={sim.x:.3f} y={sim.y:.3f}",
                flush=True,
            ),
        )
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(mission)
    executor.add_node(sim)

    def cleanup(proc):
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    def child(pkg, exe, *args):
        command = [
            str(Path(get_package_share_directory(pkg)).parents[1] / "lib" / pkg / exe),
            "--ros-args",
            *args,
        ]
        log = stack.enter_context(open(folder / "sim.log", "a", encoding="utf8"))
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        stack.callback(cleanup, proc)

    child("nav2_map_server", "map_server", "-p", "yaml_filename:=" + str(folder / "map.yaml"))
    child(
        "nav2_controller",
        "controller_server",
        "--params-file",
        str(share / "config/nav.yaml"),
        "-r",
        "cmd_vel:=nav/cmd_vel",
    )
    child(
        "nav2_lifecycle_manager",
        "lifecycle_manager",
        "-p",
        "autostart:=true",
        "-p",
        "node_names:=[map_server,controller_server]",
    )

    def wait(condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
            if condition():
                return
        raise AssertionError((mission.state, mission.leg, sim.x, sim.y, sim.yaw, sim.v, sim.w))

    def start():
        future = sim.start.call_async(Trigger.Request())
        wait(future.done, 2)
        assert future.result().success, future.result().message

    try:
        wait(
            lambda: (
                "Managed nodes are active" in (folder / "sim.log").read_text()
                and mission.health() is None
            ),
            20,
        )
        assert not sim.armed and not sim.moved
        start()
        wait(lambda: sim.moved, 5)
        sim.blocked = True
        wait(lambda: not sim.armed and mission.state == "idle" and not sim.v, 2)
        print("PASS obstacle cancelled tracking and requested disarm", flush=True)
        sim.blocked = False
        sim.reset()
        until = time.monotonic() + 1.5
        wait(lambda: time.monotonic() > until and mission.health() is None, 4)
        assert not sim.armed and mission.state == "idle"
        if not field:
            sim.moved = False
            start()
            wait(lambda: sim.moved, 5)
            sim.localized_bad = True
            wait(lambda: not sim.armed and mission.state == "idle" and not sim.v, 2)
            print("PASS high pose covariance cancelled motion")
            sim.localized_bad = False
            sim.reset()
            until = time.monotonic() + 1.0
            wait(lambda: time.monotonic() > until and mission.health() is None, 4)
            assert not sim.armed and mission.state == "idle"
        start()
        wait(lambda: mission.state == "idle" and not sim.armed, 15200 if field else 75)
        assert mission.leg == len(mission.plan.points) - 1, (mission.leg, sim.x, sim.y)
        assert math.dist((sim.x, sim.y), mission.plan.points[-1]) < 0.08
        print("PASS supervised Nav2 trial completed", mission.leg, "segments and disarmed")
    except BaseException:
        print((folder / "sim.log").read_text()[-2400:])
        raise
    finally:
        executor.shutdown()
        mission.destroy_node()
        sim.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("Use tests/jazzy.sh in an isolated test environment")
    with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
        run(Path(tmp), stack)

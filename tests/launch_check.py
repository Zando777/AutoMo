"""Jazzy launch check using disposable paths. Never open a real serial or I2C device."""

import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, TwistStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster

share = Path(get_package_share_directory("automo_navigation"))
rclpy.init()
node = rclpy.create_node("check_automo_launch")


def run(folder, mode, required):
    log = folder / (mode + ".log")
    args = [
        "ros2",
        "launch",
        "automo_navigation",
        "automo.launch.py",
        "mode:=" + mode,
        "robot:=" + str(folder / "robot.yaml"),
        "map:=" + str(folder / "map.yaml"),
        "garden:=" + str(folder / "garden.yaml"),
    ]
    with open(log, "w", encoding="utf8") as out:
        proc = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
    wheel = node.create_publisher(Odometry, "/wheel/odom", 5)
    sample = Odometry()
    sample.header.frame_id, sample.child_frame_id = "odom", "base_link"
    sample.pose.pose.orientation.w = 1.0
    sample.twist.covariance[0] = sample.twist.covariance[7] = sample.twist.covariance[35] = 0.02

    def publish():
        sample.header.stamp = node.get_clock().now().to_msg()
        wheel.publish(sample)

    pulse = node.create_timer(0.04, publish)
    if mode == "coverage":
        broadcaster = StaticTransformBroadcaster(node)
        origin = TransformStamped()
        origin.header.frame_id, origin.child_frame_id = "map", "odom"
        origin.header.stamp = node.get_clock().now().to_msg()
        origin.transform.rotation.w = 1.0
        broadcaster.sendTransform(origin)
    clients = [node.create_client(GetState, "/" + name + "/get_state") for name in required]
    preview = []
    commands = []
    subs = [
        node.create_subscription(
            PathMsg,
            "/coverage_path",
            preview.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        ),
        node.create_subscription(TwistStamped, "/mission/cmd_vel", commands.append, 1),
    ]
    try:
        end = time.monotonic() + 40
        while time.monotonic() < end and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            if not all(c.service_is_ready() for c in clients):
                continue
            futures = [c.call_async(GetState.Request()) for c in clients]
            for f in futures:
                rclpy.spin_until_future_complete(node, f, timeout_sec=1)
            if not all(f.done() and f.result().current_state.label == "active" for f in futures):
                time.sleep(0.25)
                continue
            if "Managed nodes are active" not in log.read_text():
                continue
            expected = {"ld06", "mpu6050", "automo_drive", "ekf_filter_node"}
            if not expected.issubset(node.get_node_names()):
                continue
            if mode == "coverage":
                if not preview or not preview[0].poses:
                    continue
                pubs = node.get_publishers_info_by_topic("/nav/cmd_vel")
                assert any(p.topic_type == "geometry_msgs/msg/TwistStamped" for p in pubs), pubs
                assert not commands, "must be idle on startup"
                assert "mission" in node.get_node_names()
            print("PASS", mode, required, "active, no automatic motion")
            break
        else:
            raise RuntimeError("Lifecycle startup timed out " + str(node.get_node_names()))
    except BaseException:
        print(log.read_text()[-5500:], file=sys.stderr)
        raise
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        node.destroy_timer(pulse)
        node.destroy_publisher(wheel)
        for c in clients:
            node.destroy_client(c)
        for sub in subs:
            node.destroy_subscription(sub)


with tempfile.TemporaryDirectory() as folder:
    folder = Path(folder)
    robot = yaml.safe_load((share / "config/robot.yaml").read_text())
    robot.update(
        measured=True,
        drive_port=str(folder / "fake-drive"),
        lidar_port=str(folder / "fake-laser"),
        imu_bus=999999,
    )
    (folder / "robot.yaml").write_text(yaml.safe_dump(robot))
    garden = yaml.safe_load((share / "examples/garden.yaml").read_text())
    garden["example"] = False
    (folder / "garden.yaml").write_text(yaml.safe_dump(garden))
    (folder / "map.yaml").write_text(
        yaml.safe_dump(
            dict(
                image="map.pgm",
                resolution=0.05,
                origin=[0.0, 0.0, 0.0],
                negate=0,
                occupied_thresh=0.65,
                free_thresh=0.196,
            )
        )
    )
    (folder / "map.pgm").write_bytes(b"P5\n200 120\n255\n" + b"\xfe" * 24000)
    run(folder, "map", ["slam_toolbox"])
    run(folder, "coverage", ["map_server", "amcl", "controller_server"])
node.destroy_node()
rclpy.shutdown()

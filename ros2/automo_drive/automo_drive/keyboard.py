"""Keyboard jog for supervised commissioning. Never connects to the cutter."""

import curses
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_srvs.srv import SetBool


def console(screen, node):
    screen.nodelay(True)
    pub = node.create_publisher(TwistStamped, "cmd_vel", 1)
    service = node.create_client(SetBool, "drive/enable")
    last_diag = 0
    state = "waiting for diagnostics"
    armed = False

    def diagnostic(msg):
        nonlocal state, armed, last_diag
        for d in msg.status:
            if d.name == "AutoMo drive":
                last_diag = time.monotonic()
                fields = {v.key: v.value for v in d.values}
                armed = fields.get("armed") == "True"
                state = ("ARMED" if armed else "disarmed") + " / " + d.message

    node.create_subscription(DiagnosticArray, "diagnostics", diagnostic, 1)
    jog = {
        ord("w"): (0.08, 0.0),
        ord("s"): (-0.08, 0.0),
        ord("a"): (0.0, 0.35),
        ord("d"): (0.0, -0.35),
    }
    status = ""
    expiry = 0
    msg = TwistStamped()
    msg.header.frame_id = "base_link"
    future = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            key = screen.getch()
            if key == ord("q"):
                break
            if now - last_diag > 1.1:
                armed = False
                state = "diagnostics stale"
            if key in (ord("e"), ord(" ")):
                expiry = 0
                if service.service_is_ready():
                    future = service.call_async(SetBool.Request(data=key == ord("e")))
                else:
                    status = "drive service unavailable"
            elif key in jog and armed:
                msg.twist.linear.x, msg.twist.angular.z = jog[key]
                expiry = now + 0.15
            if not armed or now >= expiry:
                msg.twist.linear.x = msg.twist.angular.z = 0.0
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            if future and future.done():
                status = future.result().message
                future = None
            screen.erase()
            for line, text in enumerate(
                [
                    "AutoMo | cutters physically disconnected",
                    "e arm   wasd jog   Space disarm   q quit",
                    state,
                    status,
                ]
            ):
                if line < screen.getmaxyx()[0] - 1:
                    screen.addnstr(line, 0, text, screen.getmaxyx()[1] - 1)
            screen.refresh()
            time.sleep(0.025)
    finally:
        if rclpy.ok():
            msg.twist.linear.x = msg.twist.angular.z = 0.0
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            if service.service_is_ready():
                off = service.call_async(SetBool.Request(data=False))
                rclpy.spin_until_future_complete(node, off, timeout_sec=0.3)


def main():
    rclpy.init()
    node = Node("automo_jog")
    try:
        curses.wrapper(console, node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

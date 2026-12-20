"""Run against the installed Jazzy package and the real ESP protocol compiled for the host."""

import ctypes
import os
import pty
import struct
import sys
import time
from collections import deque

import rclpy
from automo_drive.node import Drive
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool

sim = ctypes.CDLL(sys.argv[1])
master, slave = pty.openpty()
os.set_blocking(master, False)
rclpy.init(args=["--ros-args", "-p", "port:=" + os.ttyname(slave)])
drive = Drive()
client = rclpy.create_node("automo_test")
enable = client.create_client(SetBool, "drive/enable")
pub = client.create_publisher(TwistStamped, "cmd_vel", 1)
odom = deque(maxlen=1000)
client.create_subscription(Odometry, "wheel/odom", lambda msg: odom.append(msg), 5)
executor = rclpy.executors.SingleThreadedExecutor()
executor.add_node(drive)
executor.add_node(client)
report = ctypes.create_string_buffer(38)
command = ctypes.create_string_buffer(8)
start = time.monotonic()
deadline = start
speed = 0


def run(seconds, v=0.0, feedback=True, stale=False, usb=True):
    global deadline, speed
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.002)
        now = time.monotonic()
        ms = int(1000 * (now - start))
        if drive.fd is None:
            continue
        try:
            data = os.read(master, 4096)
            sim.receive(ms, data, len(data))
        except BlockingIOError:
            pass
        if now >= deadline:
            deadline = now + 0.02
            sim.tick(ms, report, feedback, command)
            magic, steer, speed, check = struct.unpack("<HhhH", command.raw)
            assert magic == 0xABCD and (magic ^ steer ^ speed ^ check) & 0xFFFF == 0
            if usb:
                os.write(master, report.raw)
            if v is not None:
                msg = TwistStamped()
                if not stale:
                    msg.header.stamp = client.get_clock().now().to_msg()
                msg.twist.linear.x = v
                pub.publish(msg)


def arm():
    run(0.25)
    result = enable.call_async(SetBool.Request(data=True))
    run(0.2)
    assert result.done() and result.result().success and drive.status.armed, drive.reason
    run(0.16, 0.1)
    assert 10 <= speed <= 13, (speed, drive.reason)


run(0.5, 0.1)
assert speed == 0 and odom and drive.status.ready
for failure in [
    dict(v=None),
    dict(v=0.1, feedback=False),
    dict(v=0.1, stale=True),
    dict(v=0.1, usb=False),
    dict(v=float("nan")),
    dict(v=1.0),
]:
    arm()
    run(0.35, **failure)
    assert speed == 0, failure
    run(0.3, 0.1)
    assert speed == 0 and not drive.status.armed, failure
    if failure.get("usb") is False:
        assert drive.last_disarm == "USB status timeout"
        assert drive.last_disarm_status_ms >= 120
    print("PASS", failure)
arm()
before = drive.disarms
time.sleep(0.32)  # Deliberate executor stall. Neither UART nor sensors are real.
run(0.3, 0.1)
assert speed == 0 and not drive.status.armed
assert drive.disarms == before + 1 and drive.last_disarm_poll_ms >= 300
print("PASS stalled executor disarmed with retained gap diagnostics")
arm()
off = enable.call_async(SetBool.Request(data=False))
run(0.2, 0.1)
assert off.done() and speed == 0 and not drive.status.armed
print("PASS explicit stop, received", len(odom), "odometry messages")
# Optional wall-clock run. Limit retained odometry and report sustained link health.
if len(sys.argv) > 2 and int(sys.argv[2]) > 0:
    deadline_end = time.monotonic() + int(sys.argv[2])
    cycles = unexpected = 0
    while time.monotonic() < deadline_end:
        run(0.3)
        future = enable.call_async(SetBool.Request(data=True))
        run(0.3)
        if (
            not future.done()
            or not future.result().success
            or not drive.status
            or not drive.status.armed
        ):
            unexpected += 1
        run(28.0, 0.1 if cycles % 2 else -0.1)
        if not speed:
            unexpected += 1
        run(0.55, None if cycles % 2 else 0.1, feedback=bool(cycles % 2))
        assert speed == 0, "timeout failed to neutralize the simulated board"
        run(0.65, 0.1)
        assert speed == 0 and (drive.status is None or not drive.status.armed), "unexpected restart"
        cycles += 1
        if cycles % 10 == 0:
            print(
                "SOAK",
                cycles,
                "recoveries, unexpected disarms or arm failures",
                unexpected,
                flush=True,
            )
    print("FINAL", cycles, "recoveries, unexpected disarms or arm failures", unexpected, flush=True)
drive.disconnect("test done")
executor.shutdown()
drive.destroy_node()
client.destroy_node()
rclpy.shutdown()
os.close(master)
os.close(slave)

"""Exercise map point input, exclusion editing, preview and exclusive file creation."""

from pathlib import Path
import tempfile
import rclpy
from geometry_msgs.msg import PointStamped
from std_srvs.srv import Trigger
from automo_navigation.coverage import load
from automo_navigation.survey import Survey

with tempfile.TemporaryDirectory() as folder:
    output = Path(folder) / "garden.yaml"
    rclpy.init(args=["--ros-args", "-p", "output:=" + str(output)])
    node = Survey()

    def click(x, y, frame="map"):
        msg = PointStamped()
        msg.header.frame_id = frame
        msg.point.x, msg.point.y = float(x), float(y)
        node.click(msg)

    def call(fn, expected=True):
        reply = fn(Trigger.Request(), Trigger.Response())
        assert reply.success == expected, reply.message

    click(1, 2, "odom")
    assert node.rings == [[]]
    call(node.exclude, False)
    call(node.save, False)
    for p in [(0, 0), (10, 0), (10, 5), (0, 5)]:
        click(*p)
    call(node.exclude)
    call(node.preview, False)
    for p in [(3, 2), (4, 2), (4, 3), (3, 3)]:
        click(*p)
    call(node.preview)
    call(node.undo)
    call(node.save, False)
    click(3, 3)
    call(node.preview)
    call(node.save)
    call(node.save, False)
    plan = load(output)
    assert not plan.contains((3.5, 2.5)) and plan.strips > 10
    node.destroy_node()
    rclpy.shutdown()
    print("PASS map frame, exclusion, undo, preview and save without overwrite")

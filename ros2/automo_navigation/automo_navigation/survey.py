"""Use RViz Publish Point to draw a boundary and exclusions in a saved map."""

import math
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Path as Route
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .coverage import Plan
from .mission import path_message


class Survey(Node):
    def __init__(self):
        super().__init__("survey")
        self.file = Path(self.declare_parameter("output", "garden.yaml").value).expanduser()
        self.geometry = {
            k: self.declare_parameter(k, v).value
            for k, v in [
                ("body_radius", 0.4),
                ("clearance", 0.3),
                ("lane_spacing", 0.32),
                ("angle_deg", 0.0),
            ]
        }
        self.rings = [[]]
        self.previewed = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markers = self.create_publisher(MarkerArray, "survey/rings", qos)
        self.route = self.create_publisher(Route, "survey/preview", qos)
        self.create_subscription(PointStamped, "clicked_point", self.click, 10)
        self.create_service(Trigger, "survey/undo", self.undo)
        self.create_service(Trigger, "survey/exclude", self.exclude)
        self.create_service(Trigger, "survey/preview_route", self.preview)
        self.create_service(Trigger, "survey/save", self.save)
        self.get_logger().info("Click perimeter vertices in the map frame. No motion is commanded.")

    def config(self):
        return {**self.geometry, "boundary": self.rings[0], "exclude": self.rings[1:]}

    def draw(self):
        self.previewed = False
        blank = Route()
        blank.header.frame_id = "map"
        self.route.publish(blank)
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        markers.markers[0].header.frame_id = "map"
        for i, ring in enumerate(self.rings):
            if not ring:
                continue
            line = Marker(
                ns="garden", id=i, type=Marker.LINE_STRIP if len(ring) > 1 else Marker.POINTS
            )
            line.header.frame_id = "map"
            line.pose.orientation.w = 1.0
            line.scale.x = line.scale.y = 0.04
            line.color.a = 1.0
            line.color.g = 1.0 if i == 0 else 0.25
            line.color.r = 0.2 if i == 0 else 1.0
            line.points = [Point(x=x, y=y, z=0.02) for x, y in ring]
            if len(ring) >= 3:
                line.points.append(line.points[0])
            markers.markers.append(line)
        self.markers.publish(markers)

    def click(self, msg):
        if msg.header.frame_id != "map" or not all(
            math.isfinite(x) for x in (msg.point.x, msg.point.y)
        ):
            self.get_logger().warning("Set RViz Fixed Frame to map")
            return
        xy = [round(msg.point.x, 3), round(msg.point.y, 3)]
        if xy not in self.rings[-1]:
            self.rings[-1].append(xy)
            self.draw()
            self.get_logger().info(
                f"Ring {len(self.rings) - 1}, point {len(self.rings[-1])} at {xy}"
            )

    def undo(self, req, res):
        if self.rings[-1]:
            self.rings[-1].pop()
        elif len(self.rings) > 1:
            self.rings.pop()
        self.draw()
        res.success, res.message = True, "Drawing updated"
        return res

    def exclude(self, req, res):
        if len(self.rings[-1]) < 3:
            res.message = "Complete at least three vertices first"
            return res
        self.rings.append([])
        self.draw()
        res.success, res.message = True, "Click vertices around the exclusion"
        return res

    def preview(self, req, res):
        self.previewed = False
        try:
            if any(len(ring) < 3 for ring in self.rings):
                raise ValueError("Each ring needs at least three vertices")
            plan = Plan(self.config())
            self.route.publish(path_message(plan.points, self.get_clock().now().to_msg()))
            self.previewed = True
            res.success, res.message = (
                True,
                f"{plan.strips} strips, {plan.path.length:.1f} m. Review before saving.",
            )
        except ValueError as exc:
            res.message = str(exc)
        return res

    def save(self, req, res):
        if not self.previewed:
            res.message = "Preview the current drawing before saving"
            return res
        try:
            with self.file.open("x", encoding="utf8") as dest:
                yaml.safe_dump(self.config(), dest, sort_keys=False)
            res.success, res.message = True, f"Wrote {self.file}"
        except OSError as exc:
            res.message = str(exc)
        return res


def main():
    rclpy.init()
    node = Survey()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

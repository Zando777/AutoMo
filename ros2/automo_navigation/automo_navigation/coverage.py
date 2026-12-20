"""Clip parallel strips to a manually surveyed polygon and route around exclusions."""

import argparse
import heapq
import json
import math

import yaml
from shapely.affinity import rotate
from shapely.geometry import LineString, Point, Polygon
from shapely.validation import explain_validity


def segments(geometry):
    if geometry.is_empty:
        return
    if geometry.geom_type == "LineString":
        yield geometry
    elif hasattr(geometry, "geoms"):
        for item in geometry.geoms:
            yield from segments(item)


def distance(p, q):
    return math.dist(p, q)


class Router:
    """Visibility graph over the static inset. Precompute once per garden."""

    def __init__(self, polygon):
        self.area = polygon
        self.vertices = [
            p for ring in [polygon.exterior, *polygon.interiors] for p in list(ring.coords)[:-1]
        ]
        if len(self.vertices) > 400:
            raise ValueError("Simplify the surveyed boundary to at most 400 inset vertices")
        self.edges = {p: [] for p in self.vertices}
        for i, p in enumerate(self.vertices):
            for q in self.vertices[:i]:
                if self.sees(p, q):
                    self.edges[p].append(q)
                    self.edges[q].append(p)

    def sees(self, p, q):
        return p == q or self.area.covers(LineString([p, q]))

    def route(self, a, b):
        if self.sees(a, b):
            return [b]
        queue = [(0.0, a, [])]
        visited = set()
        while queue:
            cost, p, path = heapq.heappop(queue)
            if p in visited:
                continue
            visited.add(p)
            if p == b:
                return path
            adjacent = [q for q in self.vertices if self.sees(a, q)] if p == a else self.edges[p]
            if self.sees(p, b):
                adjacent = [*adjacent, b]
            for q in adjacent:
                if q not in visited:
                    heapq.heappush(queue, (cost + distance(p, q), q, path + [q]))
        raise ValueError("Cannot connect strips within the permitted area")


class Plan:
    def __init__(self, cfg):
        self.example = cfg.get("example", False)
        self.radius = float(cfg["body_radius"])
        self.clearance = float(cfg["clearance"])
        spacing, angle = float(cfg["lane_spacing"]), float(cfg["angle_deg"])
        if not (
            0.15 <= self.radius <= 2
            and 0.2 <= self.clearance <= 5
            and 0.1 <= spacing <= 2
            and math.isfinite(angle)
        ):
            raise ValueError("Invalid radius, clearance, spacing or angle")
        self.lawn = Polygon(cfg["boundary"], cfg.get("exclude", []))
        if self.lawn.is_empty or not self.lawn.is_valid or not math.isfinite(self.lawn.area):
            raise ValueError("Invalid lawn polygon: " + explain_validity(self.lawn))
        # Mitred outward corners avoid shortcuts across excluded areas. Check
        # the entire path against the original polygon again after rotating.
        margin = self.radius + self.clearance
        inset = self.lawn.buffer(-margin - 0.002, join_style=2)
        if inset.is_empty or inset.geom_type != "Polygon":
            raise ValueError("Inset empty or disconnected. Survey reachable zones separately.")
        local = rotate(inset, -angle, origin=(0, 0))
        router = Router(local)
        lo, bottom, hi, top = local.bounds
        rows = math.ceil((top - bottom) / spacing)
        if rows > 2000 or hi - lo > 500:
            raise ValueError("Check map units and lane spacing")
        points = []
        self.strips = 0
        for i in range(rows):
            y = bottom + (i + 0.5) * (top - bottom) / rows
            cut = LineString([(lo - 1, y), (hi + 1, y)]).intersection(local)
            strips = sorted(segments(cut), key=lambda line: line.bounds[0], reverse=bool(i % 2))
            for line in strips:
                if line.length < 0.05:
                    continue
                # Move endpoints 1 mm into the polygon to avoid floating-point edge ambiguity.
                a, b = (
                    line.interpolate(0.001).coords[0],
                    line.interpolate(line.length - 0.001).coords[0],
                )
                if i % 2:
                    a, b = b, a
                points.extend(router.route(points[-1], a) if points else [a])
                points.append(b)
                self.strips += 1
        if len(points) < 2:
            raise ValueError("No usable strips")
        self.path = rotate(LineString(points), angle, origin=(0, 0))
        if not self.lawn.covers(self.path) or self.lawn.boundary.distance(self.path) < margin:
            raise ValueError("Route violates the required clearance")
        self.points = list(self.path.coords)

    def contains(self, xy):
        point = Point(xy)
        return self.lawn.contains(point) and self.lawn.boundary.distance(point) >= (
            self.radius + self.clearance / 2
        )


def load(path):
    with open(path, encoding="utf8") as src:
        return Plan(yaml.safe_load(src))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("garden")
    parser.add_argument("--output", help="Write map-frame route as JSON")
    args = parser.parse_args()
    plan = load(args.garden)
    print(
        f"{plan.strips} strips, {plan.path.length:.2f} m including turns, "
        f"start x={plan.points[0][0]:.3f} y={plan.points[0][1]:.3f}"
    )
    if args.output:
        with open(args.output, "w", encoding="utf8") as dest:
            json.dump({"frame": "map", "points": plan.points}, dest, indent=2)

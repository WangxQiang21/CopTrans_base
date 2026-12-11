"""Validate RViz map poses and apply them to the Gazebo models."""

from itertools import combinations
from math import cos, floor, sin

from geometry_msgs.msg import Pose
from visualization_msgs.msg import Marker, MarkerArray

from fwis_backends.multi_4wis.core import Grid
from fwis_backends.multi_4wis.formation import FormationModel, FormationPose, VehicleOffset
from fwis_backends.multi_4wis.formation_collision import (
    CargoFootprint, FormationCollisionChecker, VehicleShape,
)
from ranger_mini_gz.model_launch import SPAWN_HEIGHT
from ranger_mini_gz.scene_generator import clearance_summary, model_footprints
from ranger_mini_gz.scene_geometry import clearance, convex_distance, local_pose, normals, rectangle, transform
from ranger_mini_gz.transport_task import collision_outline


class FormationPlacement:
    def __init__(self, scene, cells, margin, *, staging_margin=None):
        from gz.transport13 import Node

        self.scene = scene
        self.margin = margin
        self.exact_map = scene.frozen_key is not None or scene.blade_site is not None or scene.source_map is not None
        self.staging_margin = margin if staging_margin is None else staging_margin
        self.cells = cells
        self.transport = Node()
        self.service = f"/world/{scene.name}/set_pose_vector/blocking"
        if not self.exact_map:
            model = FormationModel([VehicleOffset(i, *offset) for i, offset in
                                    zip(scene.vehicle_ids, scene.offsets, strict=True)])
            shapes = dict.fromkeys(scene.vehicle_ids, VehicleShape(*scene.vehicle_size[:2]))
            cargo = CargoFootprint(*scene.cargo.size[:2], *scene.cargo.offset)
            self.checker = FormationCollisionChecker(Grid(cells != 0, scene.resolution, 0., 0.),
                                                      model, shapes, margin, cargo_footprint=cargo)

    def vehicle_poses(self, reference):
        return {i: local_pose(reference, offset) for i, offset in
                zip(self.scene.vehicle_ids, self.scene.offsets, strict=True)}

    def obstruction(self, reference):
        gaps = clearance_summary(self.scene, "formation", [(reference, None)])
        for name, gap in gaps.items():
            if gap["distance_m"] <= 0.:
                return f"{name} 与 {gap['obstacle']} 重叠"
        if self.exact_map:
            bodies = list(model_footprints(self.scene, "formation", reference))
            if self.scene.cargo.outline and self.margin:
                outline = collision_outline(self.scene.cargo, self.margin)
                bodies[-1] = ("cargo", transform(outline, reference))
            return self.occupied_footprint(bodies, self.margin) or self.pair_obstruction(bodies[:-1], self.margin)
        report = self.checker.static_check(FormationPose(*reference),
                                           dict.fromkeys(self.scene.vehicle_ids, reference[2]))
        if not report.success:
            return f"{report.reason} · {report.detail}"
        return ""

    def place(self, reference):
        return self.place_poses(self.vehicle_poses(reference), reference)

    def staging_obstruction(self, vehicles, cargo=None):
        ranger = rectangle(*self.scene.vehicle_size[:2])
        bodies = [(f"robot{i}", transform(ranger, pose)) for i, pose in vehicles.items()]
        if cargo is not None:
            bodies.append(next((name, body) for name, body in model_footprints(self.scene, "formation", cargo)
                               if name == "cargo"))
        if self.exact_map:
            return (self.occupied_footprint(bodies, self.staging_margin) or
                    self.pair_obstruction(bodies, self.staging_margin))
        for name, polygon in bodies:
            distance, obstacle = clearance(polygon, self.scene.obstacles, self.scene.size, self.scene.map_origin[:2])
            if distance <= self.margin:
                return f"{name} 离 {obstacle} 太近"
        return self.pair_obstruction(bodies, self.margin)

    def occupied_footprint(self, bodies, vehicle_margin):
        """Use the authored footprints against the same occupied cells as the planner."""
        from shapely import Polygon, box, intersects

        step = self.scene.resolution
        ox, oy, _ = self.scene.map_origin
        height, width = self.cells.shape
        for name, vertices in bodies:
            footprint = Polygon(vertices)
            if vehicle_margin and name != "cargo":
                footprint = footprint.buffer(vehicle_margin, join_style="mitre")
            left, bottom, right, top = footprint.bounds
            left, bottom, right, top = left - ox, bottom - oy, right - ox, top - oy
            if left <= 0. or bottom <= 0. or right >= width * step or top >= height * step:
                return f"{name} 越出地图边界"
            x0, y0 = max(0, floor(left / step) - 1), max(0, floor(bottom / step) - 1)
            x1, y1 = floor(right / step) + 1, floor(top / step) + 1
            rows, columns = self.cells[y0:y1, x0:x1].nonzero()
            xs, ys = columns + x0, rows + y0
            blocked = box(ox + xs * step, oy + ys * step, ox + (xs + 1) * step, oy + (ys + 1) * step)
            if intersects(footprint, blocked).any():
                return f"{name} 与规划地图禁行区重叠"
        return ""

    def pair_obstruction(self, bodies, margin):
        if self.exact_map:
            from shapely import Polygon

            polygons = [(name, Polygon(vertices)) for name, vertices in bodies]
            for (name, a), (other, b) in combinations(polygons, 2):
                if a.distance(b) <= margin:
                    return f"{name} 与 {other} 间距不足"
            return ""
        for (name, a), (other, b) in combinations(bodies, 2):
            if convex_distance(a, b, normals(a), normals(b)) <= margin:
                return f"{name} 与 {other} 间距不足"
        return ""

    def place_poses(self, vehicles, cargo=None):
        """Apply a set of confirmed body poses together in one Gazebo request."""
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_v_pb2 import Pose_V

        request = Pose_V()
        models = [(f"robot{i}", pose, SPAWN_HEIGHT) for i, pose in vehicles.items()]
        if cargo is not None:
            models.append((self.scene.cargo.name, cargo, self.scene.cargo.bottom))
        for name, (x, y, heading), z in models:
            pose = request.pose.add(name=name)
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            pose.orientation.z, pose.orientation.w = sin(heading / 2), cos(heading / 2)
        received, reply = self.transport.request(self.service, request, Pose_V, Boolean, 750)
        return received and reply.data


def endpoint_markers(start, goal, stamp):
    markers = []
    for index, (value, color) in enumerate(((start, (.12, .86, .55)), (goal, (1., .61, .14)))):
        marker = Marker(ns="interactive_endpoint", id=index, type=Marker.ARROW)
        marker.header.frame_id, marker.header.stamp = "map", stamp
        marker.action = Marker.ADD if value is not None else Marker.DELETE
        if value is not None:
            x, y, heading = value
            marker.pose = Pose()
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, .12
            marker.pose.orientation.z, marker.pose.orientation.w = sin(heading / 2), cos(heading / 2)
            marker.scale.x, marker.scale.y, marker.scale.z = .70, .19, .16
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.
        markers.append(marker)
    return MarkerArray(markers=markers)


def workbench_markers(start, goal, vehicle_ids, vehicles, stamp):
    output = endpoint_markers(start, goal, stamp)
    colors = ((.13, .63, .96), (1., .64, .18), (.70, .39, .94), (.22, .74, .44))
    for ordinal, index in enumerate(vehicle_ids):
        color = colors[ordinal % len(colors)]
        value = vehicles.get(index)
        for kind in (Marker.ARROW, Marker.TEXT_VIEW_FACING):
            marker = Marker(ns="operator_vehicles", id=2*index + int(kind == Marker.ARROW), type=kind)
            marker.header.frame_id, marker.header.stamp = "map", stamp
            marker.action = Marker.ADD if value else Marker.DELETE
            if value:
                x, y, heading = value
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, .20
                marker.pose.orientation.z, marker.pose.orientation.w = sin(heading / 2), cos(heading / 2)
                marker.scale.x, marker.scale.y, marker.scale.z = .72, .13, .23
                marker.color.r, marker.color.g, marker.color.b = color
                marker.color.a = 1.
                if kind == Marker.TEXT_VIEW_FACING:
                    marker.pose.orientation.z, marker.pose.orientation.w = 0., 1.
                    marker.pose.position.y += .48
                    marker.pose.position.z = .65
                    marker.scale.z = .30
                    marker.text = f"robot{index}"
            output.markers.append(marker)
    return output

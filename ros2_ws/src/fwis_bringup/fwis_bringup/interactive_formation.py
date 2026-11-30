"""Validate RViz map poses and apply them to the Gazebo models."""

from itertools import combinations
from math import cos, sin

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


class FormationPlacement:
    def __init__(self, scene, cells, margin):
        from gz.transport13 import Node

        self.scene = scene
        self.margin = margin
        self.transport = Node()
        self.service = f"/world/{scene.name}/set_pose_vector/blocking"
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
        for name, polygon in bodies:
            distance, obstacle = clearance(polygon, self.scene.obstacles, self.scene.size)
            if distance <= self.margin:
                return f"{name} 离 {obstacle} 太近"
        for (name, a), (other, b) in combinations(bodies, 2):
            if convex_distance(a, b, normals(a), normals(b)) <= self.margin:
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


def workbench_markers(start, goal, vehicles, stamp):
    output = endpoint_markers(start, goal, stamp)
    colors = ((.13, .63, .96), (1., .64, .18), (.70, .39, .94))
    for index, color in enumerate(colors, 1):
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

"""Encode the resolved transport request for the ROS planner and executor."""

from fwis_v3_msgs.msg import FormationPlanRequest, FormationVehicleSpec
from geometry_msgs.msg import Point, Pose2D


def formation_message(request, header, plan_id):
    task = request.task

    def pose(values):
        return Pose2D(x=values[0], y=values[1], theta=values[2])

    length, width = task.vehicle_size[:2]
    return FormationPlanRequest(
        header=header, plan_id=plan_id, formation_id=task.formation_id, allow_reverse=task.allow_reverse,
        formation_start=pose(request.start), formation_goal=pose(request.goal),
        vehicles=[FormationVehicleSpec(vehicle_id=i, goal_heading_free=task.goal_heading_free,
                                       offset_in_formation=Point(x=offset[0], y=offset[1]),
                                       start_center=pose(start), goal_center=pose(goal),
                                       body_length_m=length, body_width_m=width)
                  for i, offset, start, goal in zip(task.vehicle_ids, request.offsets, request.starts,
                                                    request.goals, strict=True)])

"""Operator placement and repeated certified planning in a running simulator."""

from math import dist
from time import monotonic

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Int32, String, UInt32
import yaml

from fwis_bringup.cts_cases import cargo_reference
from fwis_bringup.formation_route import fit_reference, pose_tuple
from fwis_bringup.interactive_formation import workbench_markers
from fwis_control.model import Mode, wrap
from fwis_control.ros_state import planar_pose, stamp_ns
from ranger_mini_gz.scene_geometry import local_pose


EDITABLE_TRANSPORT = ("workbench_request", "initializing_planner", "planning",
                      "workbench_preview", "workbench_complete")


def near_pose(actual, target, position=.012, heading=.025):
    return dist(actual[:2], target[:2]) <= position and abs(wrap(actual[2] - target[2])) <= heading


class InteractiveWorkbench:
    def __init__(self, runner):
        self.node = runner
        self.vehicle_starts = {}
        self.active_pose = f"robot{next(iter(runner.spawns))}"
        self.cargo_start = None
        self.snapshot = None
        self.placement = None
        self.placed_since = self.placed_wall = None
        self.single_placed = False
        self.single_start_message = None
        self.ready_start = None
        self.rounds = []
        self.restore_count = 0
        self.release_pub = runner.create_publisher(UInt32, "/hybrid_joint/release_preview", 10)
        self.mode_pubs = {i: runner.create_publisher(Int32, f"/robot{i}/sim_request_mode", 1)
                          for i in runner.spawns}
        runner.create_subscription(PoseWithCovarianceStamped, "/coptrans/operator/start_pose", self.select_pose, 10)
        runner.create_subscription(PoseStamped, "/coptrans/operator/goal_pose", self.select_goal, 10)
        runner.create_subscription(String, "/coptrans/operator/action", self.on_action, 10)

    def endpoint_setup_complete(self):
        return (self.vehicle_starts.keys() == self.node.spawns.keys()
                and (not self.node.multi or self.cargo_start is not None)
                and self.node.pending_goal is not None)

    def load_setup(self, saved):
        owner = self.node
        vehicles = {int(index): tuple(pose) for index, pose in saved["vehicle_starts"].items()}
        cargo = tuple(saved["start"]) if owner.multi else None
        goal = tuple(saved["goal"])
        if (vehicles.keys() != owner.spawns.keys() or owner.placement.staging_obstruction(vehicles, cargo)
                or (owner.placement.obstruction(cargo) or owner.placement.obstruction(goal) if owner.multi
                    else owner.placement.staging_obstruction({1: goal}))):
            owner.log_operator("invalid_archived_workbench_setup")
            return
        self.vehicle_starts, self.cargo_start, owner.pending_goal = vehicles, cargo, goal
        self.active_pose = "goal"
        self.show_markers()

    def actions(self):
        owner = self.node
        if owner.phase == "interactive_selection":
            result = [f"robot{i}" for i in owner.spawns]
            if owner.multi and self.vehicle_starts.keys() == owner.spawns.keys():
                result.append("cargo_start")
            if self.cargo_start is not None or (not owner.multi and self.vehicle_starts):
                result.append("goal")
            if self.endpoint_setup_complete():
                result.append("assemble" if owner.multi else "plan")
            return result
        if owner.phase not in EDITABLE_TRANSPORT or not (owner.assembly_attached or self.single_placed):
            return []
        result = ["goal"]
        if owner.pending_goal is not None:
            result.append("plan")
        if owner.phase == "workbench_preview":
            result.append("execute")
        if self.snapshot is not None and owner.phase in ("workbench_preview", "workbench_complete"):
            result.append("restore")
        return result

    def ui_fields(self):
        return dict(workbench=True, active_pose=self.active_pose, operator_actions=self.actions(),
                    vehicle_ids=list(self.node.spawns), vehicle_starts=sorted(self.vehicle_starts),
                    cargo_selected=self.cargo_start is not None,
                    goal_selected=self.node.pending_goal is not None, coupled=self.node.assembly_attached)

    def show_markers(self):
        owner = self.node
        reference = (owner.selected_start if owner.assembly_attached or self.single_placed else self.cargo_start)
        goal = owner.pending_goal
        if owner.multi:
            reference, goal = (local_pose(p, owner.scene.cargo.offset) if p is not None else None
                               for p in (reference, goal))
        vehicles = {} if owner.assembly_attached or self.single_placed else self.vehicle_starts
        owner.endpoints_pub.publish(workbench_markers(reference, goal, owner.spawns, vehicles,
                                                      owner.get_clock().now().to_msg()))

    def show_selection(self, reason=""):
        labels = {f"robot{i}": f"拖动箭头标注 robot{i} 的位置和朝向" for i in self.node.spawns}
        labels.update(cargo_start="拖动箭头标注货物中心的起点和朝向", goal="拖动箭头标注终点和朝向")
        if self.endpoint_setup_complete():
            action = "开始集结" if self.node.multi else "规划预览"
            detail = f"位姿已选齐，可修改任一项或点击「{action}」"
        else:
            detail = labels[self.active_pose]
        self.node.ui("waiting_positions", reason=reason, detail=detail)

    def on_action(self, message):
        action = message.data
        owner = self.node
        if action not in self.actions():
            return
        if action == "goal":
            if owner.phase == "interactive_selection":
                self.active_pose = action
                self.show_selection()
        elif action in ("execute", "restore", "assemble", "plan"):
            owner.log_operator("workbench_action", action=action)
            if action == "execute":
                self.release()
            elif action == "restore":
                reference, vehicles = self.snapshot
                self.begin_placement(vehicles, reference, "restore")
            elif owner.phase == "interactive_selection":
                self.begin_placement(self.vehicle_starts, self.cargo_start, action)
            else:
                self.queue_plan()
        else:
            self.active_pose = action
            self.show_selection()

    def select_pose(self, message):
        owner = self.node
        if owner.phase != "interactive_selection" or self.active_pose == "goal":
            return
        pose = planar_pose(message.pose.pose) if message.header.frame_id == "map" else None
        if pose is None:
            self.show_selection("请在 map 坐标系选择有效位置和朝向")
            return
        value = pose_tuple(pose)
        vehicles, cargo = dict(self.vehicle_starts), self.cargo_start
        if self.active_pose == "cargo_start":
            cargo = cargo_reference(value, owner.scene.cargo.offset)
            if reason := owner.placement.obstruction(cargo):
                self.show_selection(reason)
                return
        else:
            vehicles[int(self.active_pose.removeprefix("robot"))] = value
        if reason := owner.placement.staging_obstruction(vehicles, cargo):
            self.show_selection(reason)
            return
        self.vehicle_starts, self.cargo_start = vehicles, cargo
        owner.log_operator("workbench_pose_selected", target=self.active_pose, pose=value)
        self.active_pose = next((f"robot{i}" for i in owner.spawns if i not in vehicles),
                                "cargo_start" if owner.multi and cargo is None else "goal")
        self.show_markers()
        self.show_selection()

    def select_goal(self, message):
        owner = self.node
        if "goal" not in self.actions():
            return
        pose = planar_pose(message.pose) if message.header.frame_id == "map" else None
        reason = "请选择 map 坐标系中的有效终点"
        if pose is not None:
            goal = pose_tuple(pose)
            if owner.multi:
                goal = cargo_reference(goal, owner.scene.cargo.offset)
                reason = owner.placement.obstruction(goal)
            else:
                reason = owner.placement.staging_obstruction({1: goal})
        if reason:
            if owner.phase == "interactive_selection":
                self.show_selection(reason)
            else:
                owner.ui("goal_rejected", reason=reason, detail="请选择可用终点")
            return
        owner.pending_goal = goal
        owner.log_operator("workbench_goal_selected", goal=goal)
        self.show_markers()
        if owner.phase == "interactive_selection":
            self.show_selection()
        else:
            self.queue_plan()

    def begin_placement(self, vehicles, cargo, action):
        owner = self.node
        owner.reset_workbench_transport()
        self.placement = (dict(vehicles), cargo, action)
        self.placed_since = self.placed_wall = None
        owner.phase = "workbench_placing"
        owner.execution_started_wall = monotonic()
        owner.ui("placing", detail="同步 Gazebo 位姿并等待停稳")

    def parking_ready(self, stale):
        owner = self.node
        # The single planner and executor receive the measured start on a
        # separate topic. Send it only after both subscribers are matched.
        ready = owner.planner_ready if owner.multi else owner.goal_subscribers_ready
        if stale or not ready() or not owner.fleet_stopped():
            return False
        for index, publisher in self.mode_pubs.items():
            if owner.modes[index][2] != int(Mode.ACKERMANN):
                publisher.publish(Int32(data=int(Mode.ACKERMANN)))
        return all(owner.modes[i][2] == int(Mode.ACKERMANN) for i in owner.spawns)

    def tick(self, now, wall, stale):
        owner = self.node
        if owner.phase == "workbench_request":
            if self.parking_ready(stale):
                self.prepare_transport(wall)
            return
        if owner.phase != "workbench_placing":
            return
        vehicles, cargo, action = self.placement
        if self.placed_wall is None:
            if not self.parking_ready(stale):
                return
            if not owner.placement.place_poses(vehicles, cargo):
                owner.finish("failed", "gazebo_placement_rejected", detail="Gazebo 拒绝摆位，可修改起点后再试")
                return
            self.placed_wall = monotonic()
            owner.previous_cargo_pose = None
        if wall - self.placed_wall >= 4.:
            owner.finish("failed", "gazebo_placement_timeout", detail="未收到摆位后的停稳回执")
            return
        valid = not stale and owner.fleet_stopped() and all(
            near_pose(owner.truth[i][1], p) and near_pose(owner.odom[i][2], p)
            and owner.truth[i][0] >= self.placed_wall and owner.odom[i][1] >= self.placed_wall
            for i, p in vehicles.items())
        if not valid:
            self.placed_since = None
        elif self.placed_since is None:
            self.placed_since = now
        elif now - self.placed_since >= .15:
            self.placement = None
            if action == "restore":
                self.restore_count += 1
                owner.trace("assembly_snapshot_restored", restored_reference=cargo)
            else:
                setup = dict(vehicle_starts=vehicles, start=cargo if owner.multi else vehicles[1],
                             goal=owner.pending_goal)
                (owner.directory / "workbench_setup.yaml").write_text(yaml.safe_dump(setup, sort_keys=False))
            if action == "assemble":
                owner.config.update(start=cargo, goal=owner.pending_goal)
                owner.selected_start = cargo
                owner.publish_cargo_feedback(now, cargo)
                owner.assembly.retries = 0
                owner.assembly.begin()
            else:
                self.single_placed = not owner.multi
                self.queue_plan()

    def docked(self, first_plan_id):
        owner = self.node
        self.snapshot = (owner.reference, dict(owner.initial))
        snapshot = dict(reference=owner.reference, vehicles=owner.initial, mounts=owner.scene.offsets)
        (owner.directory / "assembly_snapshot.yaml").write_text(yaml.safe_dump(snapshot, sort_keys=False))
        owner.transport_plan_id = first_plan_id - 1
        self.queue_plan()

    def queue_plan(self):
        owner = self.node
        owner.reset_workbench_transport()
        owner.phase = "workbench_request"
        owner.execution_started_wall = monotonic()
        owner.ui("planning", detail="等待实时位姿与停稳回执，准备规划预览")

    def prepare_transport(self, wall):
        owner = self.node
        poses = {i: owner.truth[i][1] for i in owner.spawns}
        if owner.multi:
            offsets = owner.scene.offsets
            reference = fit_reference(offsets, list(poses.values()))
            rebuilt = {i: (*local_pose(reference, offset)[:2], owner.odom[i][2][2])
                       for i, offset in zip(poses, offsets, strict=True)}
            if max(dist(poses[i][:2], rebuilt[i][:2]) for i in poses) > .06:
                owner.finish("failed", "coupled_mount_residual", detail="实测挂点偏差过大，可恢复集结状态")
                return
            owner.native_mount_starts = rebuilt
        else:
            reference = poses[1]
            self.single_start_message = owner.stamped_pose(reference)
            owner.start_pub.publish(self.single_start_message)
        self.ready_start = poses
        owner.initial, owner.reference = poses, reference
        owner.selected_start = reference
        owner.config.update(start=reference, goal=owner.pending_goal)
        endpoints = {k: list(owner.config[k]) for k in ("start", "goal")}
        (owner.directory / "selected_endpoints.yaml").write_text(yaml.safe_dump(endpoints, sort_keys=False))
        self.show_markers()
        owner.request_after = wall if owner.multi else wall + .25
        owner.phase = "initializing_planner"

    def start_ready(self, wall):
        message = self.single_start_message
        if message is None:
            return True
        owner = self.node
        if owner.native_ready.confirmed_start(stamp_ns(message.header.stamp)):
            self.single_start_message = None
            return True
        owner.start_pub.publish(message)
        owner.request_after = wall + .25
        return False

    def on_preview(self, message):
        owner = self.node
        if (owner.phase != "planning" or message.plan_id != owner.transport_plan_id
                or not message.trajectory.trajectories):
            return
        owner.plan_wall = monotonic() - owner.plan_started
        if owner.solver_elapsed_s is None:
            owner.solver_elapsed_s = owner.plan_wall
        if owner.solver_outcome == "running":
            owner.solver_outcome = "success"
        owner.phase = "workbench_preview"
        owner.execution_started_wall = None
        owner.trace("workbench_preview_ready", plan_id=message.plan_id, preview_sha256=message.model_sha256,
                    start=owner.config["start"], goal=owner.config["goal"])
        owner.ui("preview_ready", detail="轨迹已认证。可修改终点、重新规划或点击「执行」")

    def release(self):
        owner = self.node
        wall, now = monotonic(), owner.now()
        stale = [i for i in owner.spawns if not owner.feedback_fresh(i, now, wall)]
        if not self.parking_ready(stale):
            owner.ui("preview_ready", reason="尚未收到停稳反馈", detail="车辆停稳后可执行")
            return
        if any(not near_pose(owner.truth[i][1], p) or not near_pose(owner.odom[i][2], p)
               for i, p in self.ready_start.items()):
            self.queue_plan()
            return
        owner.phase = "releasing_preview"
        owner.execution_started_wall = wall
        owner.trace("workbench_execute_requested", plan_id=owner.transport_plan_id)
        self.release_pub.publish(UInt32(data=owner.transport_plan_id))
        owner.ui("arming", detail="按当前时钟发布选定轨迹，等待执行准入")

    def finished(self):
        owner = self.node
        status, reason, phase = (owner.result[k] for k in ("status", "reason", "phase_at_end"))
        if owner.solver_outcome == "running":
            owner.solver_outcome = "failed"
        if owner.solver_elapsed_s is None:
            owner.solver_elapsed_s = owner.plan_wall
        if owner.plan_started is not None:
            self.rounds.append(dict(plan_id=owner.transport_plan_id, status=status, reason=reason,
                                    start=owner.config["start"], goal=owner.config["goal"]))
        can_continue = owner.assembly_attached or self.single_placed
        if can_continue:
            owner.phase = "workbench_complete"
            detail = ("车辆已停稳。可选择下一段终点或重新规划。" if status == "passed" else
                      (owner.result["detail"] or "执行已停止。可重新规划。"))
        elif phase in ("waiting_for_simulation", "waiting_for_planner"):
            owner.phase = "workbench_unavailable"
            detail = owner.result["detail"] or "仿真环境未就绪"
        else:
            owner.phase = "interactive_selection"
            detail = owner.result["detail"] or "可修改起点后再试"
        owner.ui("finished" if status == "passed" else "failed", reason="" if status == "passed" else reason,
                 detail=detail)

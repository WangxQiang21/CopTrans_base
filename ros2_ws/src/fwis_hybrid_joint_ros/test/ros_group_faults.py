#!/usr/bin/env python3
"""Exercise the installed native ROS chain with a synthetic feedback plant and injected faults."""
import argparse
from copy import deepcopy
import json
import hashlib
import re
from math import cos, sin, isfinite
import os
from pathlib import Path
import subprocess
import sys
from time import monotonic
from tempfile import TemporaryDirectory
import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fwis_v3_msgs.msg import FormationPlanRequest, FormationPlaybackPlan, FormationVehicleSpec, HybridExecutionPermit
from geometry_msgs.msg import Point, Pose2D, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32, String
from rosgraph_msgs.msg import Clock
from rclpy.time import Time

DURABLE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
OFFSETS = ((1., 0.), (0., 1.), (0., -1.))


class Run(Node):
    def __init__(self, count, profile):
        super().__init__("hybrid_group_fault_fixture")
        self.count = count
        self.coupled = count > 1
        self.vehicle_ids = (2, 7) if count == 2 else tuple(range(1, count + 1))
        self.offsets = {
            1: ((0., 0.),),
            2: ((-1., 0.), (1., 0.)),
            3: OFFSETS,
            4: ((-.65, -.75), (-.65, .75), (.65, -.75), (.65, .75)),
        }[count]
        self.profile = profile
        self.temporary = TemporaryDirectory(prefix="coptrans-ros-faults-")
        registry_path = Path(get_package_share_directory("fwis_bringup")) / "config" / "test_defaults.yaml"
        registry = yaml.safe_load(registry_path.read_text())
        speed = registry["speed_profiles"][profile]
        task_name = "multi" if self.coupled else "single"
        self.overrides = speed.get(task_name,{})
        control_path = Path(get_package_share_directory("fwis_control")) / "config" / "ranger_tracking.yaml"
        control = yaml.safe_load(control_path.read_text())
        control["limits"].update(speed.get("controller",{}))
        self.tracker_config = Path(self.temporary.name) / "tracker.yaml"
        self.tracker_config.write_text(yaml.safe_dump(control))
        self.cancel = self.create_publisher(String,"/hybrid_joint/cancel",1)
        self.children, self.events, self.permits, self.feedback = [], [], [], set()
        self.disabled = set()
        self.commands, self.command_events, self.modes, self.last_plan = {}, [], {}, None
        self.model_topic = "/formation/playback_plan" if self.coupled else "/hybrid_joint/plan"
        self.poses = [list(offset) + [0.] for offset in self.offsets]
        self.expired_fixture = False
        self.clock_fixture = False
        self.group_clock_lag = False
        self.recover_clock = False
        self.delayed_role = None
        self.freeze_during_motion = False
        self.started_delayed_clock = False
        self.forge_source = False
        self.held_clock = None
        self.repeat_ack = False
        self.ack_before_envelope = False
        self.group_plan = self.create_publisher(FormationPlaybackPlan, "/fixture/group_plan", DURABLE)
        self.status_relays = []
        self.first_admission = set()
        self.clock_origin = monotonic()
        self.rollback = 0.
        self.bad_numeric = set()
        self.wrong_permit = None
        self.relay_permits = False
        self.block_permits = False
        self.nonfinite_commands = 0
        self.timeline = []
        self.check_reasons = {}
        self.reports = {}
        self.planner_clock = self.create_publisher(Clock, "/fixture/planner_clock", 5)
        self.executor_clock = self.create_publisher(Clock, "/fixture/executor_clock", 5)
        self.fake_clock = self.create_publisher(Clock, "/clock", 5)
        self.bad_permit = self.create_publisher(HybridExecutionPermit,"/hybrid_joint/execution_permit",1)
        self.original = None
        self.last_good_feedback = {}
        self.unsafe_after_stale = 0
        self.goal = self.create_publisher(FormationPlanRequest if self.coupled else PoseStamped,
                                          "/formation/plan_request" if self.coupled else "/move_base_simple/goal", 10)
        self.start = self.create_publisher(PoseStamped, "/start_pose", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", DURABLE)
        self.inject = self.create_publisher(FormationPlaybackPlan, self.model_topic, DURABLE)
        self.create_subscription(FormationPlaybackPlan, self.model_topic, self.model, DURABLE)
        self.create_subscription(String, "/hybrid_joint/admission", self.admission,
                                 QoSProfile(depth=30,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(HybridExecutionPermit, "/hybrid_joint/execution_permit",
                                 lambda m: self.permits.append((monotonic(), m.plan_id, m.enabled)), 10)
        self.outputs = []
        for i, vehicle_id in enumerate(self.vehicle_ids):
            self.status_relays.append(self.create_publisher(String,f"/fixture/ack{i+1}",30))
            prefix = f"/robot{vehicle_id}"
            self.outputs.append((self.create_publisher(Odometry, prefix + "/odom", 5),
                                 self.create_publisher(Int32, prefix + "/motion_state", 5)))
            self.commands[i] = (0., 0., 0.)
            self.modes[i] = 0
            self.create_subscription(Twist, prefix + "/cmd_vel", lambda m, i=i: self.cmd(i, m), 10)
            self.create_subscription(Int32, prefix + "/sim_request_mode", lambda m, i=i: self.mode(i, m), 5)
            self.create_subscription(String, prefix + "/controller_status", lambda m, i=i: self.status(i, m), 30)
        self.map = OccupancyGrid()
        self.map.header.frame_id = "map"
        self.map.info.width = self.map.info.height = 80
        self.map.info.resolution = .25
        self.map.info.origin.position.x = self.map.info.origin.position.y = -10.
        self.map.info.origin.orientation.w = 1.
        self.map.data = [0] * (80 * 80)
        self.map_pub.publish(self.map)
        self.previous = monotonic()
        self.create_timer(.02, self.update)

    def spawn(self):
        def launch(package, name, args):
            path = Path(get_package_prefix(package)) / "lib" / package / name
            self.children.append(subprocess.Popen([str(path), "--ros-args", *args]))
        parameters=["-p",f"speed_profile:={self.profile}", "-p", f"vehicle_ids:={list(self.vehicle_ids)}"]
        if self.count == 2:
            parameters.extend([
                "-p", "cargo_footprint.offset_x_m:=0.0", "-p", "cargo_footprint.length_m:=3.0",
                "-p", "cargo_footprint.width_m:=0.6",
                "-p", "cargo_footprint.polygon_xy_m:=[-1.5, -0.2, 1.5, -0.3, 1.5, 0.3, -1.5, 0.2]",
                "-p", "route.ordered_gates_xyxy_m:=[0.08, 10.0, -0.2, 0.2]",
            ])
        clock_args = ["-p","use_sim_time:=true"] if self.clock_fixture else []
        for key,value in self.overrides.items():
            prefix="timing_limits." if self.coupled else "quality.limits."
            if key!="target_v":
                parameters.extend(["-p",f"{prefix}{key}:={value}"])
        if self.relay_permits:
            self.create_subscription(HybridExecutionPermit,"/fixture/source_permit",
                                     lambda m: self.bad_permit.publish(m) if not self.block_permits else None,10)
        if self.expired_fixture:
            self.create_subscription(FormationPlaybackPlan, "/fixture/delayed_plan", self.generated, DURABLE)
        for role in ("planner", "executor"):
            remaps = (["-r",f"{self.model_topic}:=/fixture/delayed_plan"]
                      if self.expired_fixture and role=="planner" else [])
            if self.repeat_ack and role=="executor":
                for i, vehicle_id in enumerate(self.vehicle_ids):
                    remaps.extend(["-r",f"/robot{vehicle_id}/controller_status:=/fixture/ack{i+1}"])
            if self.relay_permits and role=="executor":
                remaps.extend(["-r","/hybrid_joint/execution_permit:=/fixture/source_permit"])
            if role=="planner" and self.delayed_role=="planner":
                remaps.extend(["-r","/clock:=/fixture/planner_clock"])
            if (self.group_clock_lag or self.delayed_role=="executor" or self.freeze_during_motion) and role=="executor":
                remaps.extend(["-r","/clock:=/fixture/executor_clock"])
            if (self.ack_before_envelope or self.forge_source) and role=="executor":
                remaps.extend(["-r",f"{self.model_topic}:=/fixture/group_plan"])
            launch("fwis_hybrid_joint_ros", f"hybrid_joint_{role}", [
                "-p", "task:=" + ("formation" if self.coupled else "single"), *parameters, *remaps, *clock_args])
        for vehicle_id in self.vehicle_ids:
            launch("fwis_control", "ranger_tracking_controller_cpp", [
                "-r", f"__ns:=/robot{vehicle_id}", "-p", "hybrid_joint:=true", "-p", f"vehicle_id:={vehicle_id}",
                "-p", f"hybrid_plan_topic:={self.model_topic}", "-p", "permit_topic:=/hybrid_joint/execution_permit",
                "-p", "future_start_window_s:=1.35", "-p", f"config_file:={self.tracker_config}",*clock_args])

    def observe_ready(self,role,msg):
        data=json.loads(msg.data)
        self.reports[role]=data
        self.ready_gate.observe(role,msg.data,monotonic())

    def generated(self, msg):
        self.original = msg

    def model(self, m):
        if self.last_plan is None or self.last_plan.plan_id != m.plan_id:
            self.plan_received_wall = monotonic()
        self.last_plan = m

    def admission(self, m):
        event=json.loads(m.data)
        self.events.append((monotonic(),event))
        if self.recover_clock and self.clock_lag_observed(event):
            self.started_delayed_clock=True
            self.held_clock=None

    @staticmethod
    def clock_lag_observed(event):
        # PRECHECK retains the original receipt stamp even if the depth-one
        # source delivered it before an observer could take WAIT_CLOCK.
        return (event["phase"] in ("WAIT_CLOCK","PRECHECK") and
                event.get("publication_ros_ns",0)-event.get("receipt_ros_ns",0)>100000000)

    def status(self, i, m):
        row = json.loads(m.data)
        if row.get("kind")=="execution":
            self.timeline.append((monotonic(),i,row["plan_id"],row["stamp"],row["phase"],row["command"]))
            self.timeline=self.timeline[-100:]
        if row.get("kind")=="admission" and row.get("result") in ("PASS","WARN"):
            self.first_admission.add((row["plan_id"],i))
        if (self.repeat_ack and row.get("kind")=="execution"
                and any(e["phase"]=="PRECHECK" and e["plan_id"]==row["plan_id"] for _,e in self.events)):
            self.status_relays[i].publish(m)
        if row.get("phase") in ("STOPPED","REJECTED") and row.get("reasons"):
            self.check_reasons.setdefault(row["plan_id"],set()).update(row["reasons"])
            print(f"tracker {self.vehicle_ids[i]} stopped {row['reasons']}",flush=True)
        if (i in self.disabled and i in self.last_good_feedback and row.get("kind")=="execution"
                and row["stamp"] - self.last_good_feedback[i] > .200001
                and any(abs(v)>1e-9 for v in row["command"])):
            self.unsafe_after_stale += 1
        if row.get("phase") == "COMPLETE":
            self.feedback.add((row["plan_id"], i))

    def cmd(self, i, m):
        self.commands[i] = m.linear.x, m.linear.y, m.angular.z
        if not all(isfinite(v) for v in self.commands[i]):
            self.nonfinite_commands += 1
        self.command_events.append((monotonic(), i, max(map(abs, self.commands[i]))))

    def mode(self, i, m):
        if m.data >= 0:
            self.modes[i] = m.data

    def update(self):
        wall = monotonic()
        dt = min(wall - self.previous, .10)
        self.previous = wall
        time = (Time(nanoseconds=round((wall-self.clock_origin + 1.-self.rollback)*1e9))
                if self.clock_fixture else self.get_clock().now())
        stamp = time.to_msg()
        if self.clock_fixture:
            self.fake_clock.publish(Clock(clock=stamp))
            if self.group_clock_lag or self.freeze_during_motion or self.delayed_role=="executor":
                local=stamp
                if self.group_clock_lag and not self.started_delayed_clock:
                    local=Time(nanoseconds=time.nanoseconds-400000000).to_msg()
                if (self.delayed_role!="executor" or self.started_delayed_clock):
                    self.latest_executor_clock=self.held_clock or local
                    self.executor_clock.publish(Clock(clock=self.latest_executor_clock))
            if self.delayed_role=="planner" and self.started_delayed_clock:
                self.planner_clock.publish(Clock(clock=stamp))
            self.latest_clock = stamp
        if self.wrong_permit and self.last_plan:
            bad = HybridExecutionPermit(plan_id=self.last_plan.plan_id, start=self.last_plan.header.stamp,
                                        model_sha256=self.last_plan.model_sha256, stamp=stamp, enabled=True)
            if self.wrong_permit=="wrong_epoch":
                bad.start=Time(nanoseconds=self.last_plan.header.stamp.sec*10**9+self.last_plan.header.stamp.nanosec+10**9).to_msg()
            elif self.wrong_permit=="future_permit":
                bad.stamp=Time(nanoseconds=time.nanoseconds+10**9).to_msg()
            else:
                bad.enabled=False
            self.bad_permit.publish(bad)
        for i, (odom, modes) in enumerate(self.outputs):
            p = self.poses[i]
            vx, vy, wz = self.commands[i]
            p[0] += (cos(p[2])*vx-sin(p[2])*vy)*dt
            p[1] += (sin(p[2])*vx+cos(p[2])*vy)*dt
            p[2] += wz*dt
            if i not in self.disabled:
                m = Odometry()
                m.header.frame_id, m.child_frame_id = "map", f"robot{self.vehicle_ids[i]}/base_link"
                m.header.stamp = stamp
                m.pose.pose.position.x, m.pose.pose.position.y = p[:2]
                m.pose.pose.orientation.w, m.pose.pose.orientation.z = cos(p[2]/2), sin(p[2]/2)
                m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = vx, vy, wz
                if i in self.bad_numeric:
                    m.twist.twist.linear.x = float("nan")
                self.last_good_feedback[i] = stamp.sec + stamp.nanosec*1e-9
                odom.publish(m)
                modes.publish(Int32(data=self.modes[i]))

    def until(self, predicate, timeout):
        end = monotonic() + timeout
        while monotonic() < end:
            if any(p.poll() is not None for p in self.children):
                raise RuntimeError("native process exited")
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=.02)
        raise TimeoutError(str(self.events[-5:]))

    def request(self, plan_id):
        self.map_pub.publish(self.map)
        if self.count == 1:
            start = PoseStamped()
            start.header.frame_id = "map"
            start.pose.orientation.w = 1.
            start.pose.position.x, start.pose.position.y = self.poses[0][:2]
            self.start.publish(start)
            self.pump(.12)
            goal = deepcopy(start)
            goal.pose.position.x += .24
            self.goal.publish(goal)
        else:
            m = FormationPlanRequest(plan_id=plan_id, formation_id="pair" if self.count == 2 else "wedge",
                                     allow_reverse=True)
            m.header.frame_id = "map"
            x, y = (p - dq for p, dq in zip(self.poses[0], self.offsets[0]))
            m.formation_start = Pose2D(x=x, y=y)
            m.formation_goal = Pose2D(x=x+.24, y=y)
            for vehicle_id, (dx, dy) in zip(self.vehicle_ids, self.offsets):
                m.vehicles.append(FormationVehicleSpec(vehicle_id=vehicle_id, goal_heading_free=True,
                    offset_in_formation=Point(x=dx, y=dy), start_center=Pose2D(x=x+dx, y=y+dy),
                    goal_center=Pose2D(x=x+dx+.24, y=y+dy), body_length_m=.738, body_width_m=.5))
            self.goal.publish(m)

    def pump(self, duration):
        until = monotonic() + duration
        while monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.02)

    def exercise(self, name, plan_id):
        if name == "missing_member":
            self.disabled = {self.count - 1}
            self.pump(.28)
        self.unsafe_after_stale = 0
        self.nonfinite_commands = 0
        cold=None
        if self.delayed_role:
            other="planner" if self.delayed_role=="executor" else "executor"
            self.until(lambda: self.reports.get(other,{}).get("ready") and
                       self.delayed_role in self.reports,3.)
            self.pump(.3)
            ros_ns=self.latest_clock.sec*10**9+self.latest_clock.nanosec
            cold=dict(delayed_role=self.delayed_role,initial=dict(self.reports),
                      permitted_before=self.ready_gate.ready(ros_ns, monotonic()))
            if cold["permitted_before"] or self.last_plan is not None or self.reports[self.delayed_role]["clock_ns"]!=0:
                raise AssertionError("Cold receiver incorrectly admitted a request")
            self.started_delayed_clock=True
            self.until(lambda:self.ready_gate.ready(self.latest_clock.sec*10**9+self.latest_clock.nanosec,monotonic()),3.)
            cold["after"]=dict(self.reports)
        self.request(plan_id)
        if name=="expired":
            self.until(lambda:self.original and self.original.plan_id==plan_id,12.)
            self.until(lambda:self.get_clock().now().nanoseconds >
                       self.original.header.stamp.sec*10**9+self.original.header.stamp.nanosec+10**8,3.)
            self.inject.publish(self.original)
        self.until(lambda: self.last_plan and self.last_plan.plan_id == plan_id, 12)
        clock_gap=0.
        if self.group_clock_lag:
            self.until(lambda:any(e["plan_id"]==plan_id and self.clock_lag_observed(e) for _,e in self.events),1.5)
            wait=next(e for _,e in self.events if e["plan_id"]==plan_id and self.clock_lag_observed(e))
            clock_gap=(wait["publication_ros_ns"]-wait["receipt_ros_ns"])*1e-9
            if clock_gap<=.1 or any(e["phase"]=="AUTHORIZED" and e["coordinator_ros_ns"]+100000000<e["publication_ros_ns"]
                                    for _,e in self.events if e["plan_id"]==plan_id):
                raise AssertionError("Expected an unreleased model ahead of the receiver clock window")
            if name=="clock_not_synchronized":
                self.held_clock=self.latest_executor_clock
        if self.forge_source:
            bad=deepcopy(self.last_plan)
            bad.model_json,n=re.subn(r'("publication_ros_ns":)([0-9]+)',
                        lambda m:m.group(1)+str(int(m.group(2))-200000000),bad.model_json)
            if n!=1:raise AssertionError("Missing publication ROS timestamp")
            bad.model_sha256=hashlib.sha256(bad.model_json.encode()).hexdigest()
            self.group_plan.publish(bad)
        if name=="ack_before_envelope":
            self.until(lambda:all((plan_id,i) in self.first_admission for i in range(self.count)),1.)
            self.group_plan.publish(self.last_plan)
        if name == "admission_only":
            self.until(lambda:any(e["plan_id"]==plan_id and e["phase"]=="AUTHORIZED" for _,e in self.events),2.)
            event=next(e for _,e in self.events if e["plan_id"]==plan_id and e["phase"]=="AUTHORIZED")
            if not 0. < event["delivery_and_admission_wall_s"] < 1.25:
                raise AssertionError("invalid measured delivery interval")
            self.cancel.publish(String(data="admission_benchmark_reset"))
            self.until(lambda:any(e["plan_id"]==plan_id and e["phase"]=="STOPPED" for _,e in self.events),2.)
            self.pump(.15)
            return {"task":self.count,"profile":self.profile,"fault":name,"id":plan_id,
                    "delivery_and_admission_wall_s":event["delivery_and_admission_wall_s"]}
        if name == "tamper":
            bad = deepcopy(self.last_plan)
            bad.model_json += " "
            self.inject.publish(bad)
        if name in ("stale_feedback","wrong_mode","map_replaced","permit_loss","clock_rollback","nan_feedback","wrong_epoch","future_permit","revoked_permit","running_clock_stall"):
            self.until(lambda: all(abs(c[0]) > .01 for c in self.commands.values()), 4.)
        if name=="running_clock_stall":
            self.held_clock=self.latest_executor_clock
        if name=="clock_rollback":
            self.rollback+=.8
        if name=="nan_feedback":
            self.bad_numeric={self.count-1}
        if name=="wrong_mode":
            self.modes[self.count-1]=2
        if name=="map_replaced":
            self.map.data[0]=100 if not self.map.data[0] else 0
            self.map_pub.publish(self.map)
        if name in ("permit_loss","wrong_epoch","future_permit","revoked_permit"):
            self.wrong_permit = name if name!="permit_loss" else None
            # Drop the coordinator's transport samples without freezing a DDS
            # participant while it may hold shared reader/writer resources.
            self.block_permits=True
            injection_ros = self.get_clock().now().nanoseconds * 1e-9
            cutoff = injection_ros + .20 + .04   # expiry and one 25 Hz release
            try:
                # Bind measurements to the controller's source stamp. A pre-fault cmd_vel
                # can remain the last Python callback observed when the test process is
                # descheduled. Every measured command after expiry must be zero.
                def post_expiry():
                    return [r for r in self.timeline if r[2]==plan_id and r[3]>=cutoff]
                self.until(lambda:len({r[1] for r in post_expiry()})==self.count, 1.5)
                if any(any(abs(v)>1e-9 for v in r[5]) for r in post_expiry()):
                    raise AssertionError(dict(fault=name, cutoff_ros=cutoff, controller=post_expiry()))
                self.until(lambda:all(abs(v)<=1e-9 for c in self.commands.values() for v in c),.25)
            finally:
                self.wrong_permit=None
                self.block_permits=False
        if name == "stale_feedback":
            self.disabled = {self.count - 1}
        expected = "COMPLETE" if name in ("success","repeat_ack","ack_before_envelope","clock_delivery_order","cold_executor_clock","cold_planner_clock") else "STOPPED"
        self.until(lambda: any(e["plan_id"] == plan_id and e["phase"] == expected for _, e in self.events), 12.)
        self.pump(.3)
        final = next(e for _, e in self.events if e["plan_id"] == plan_id and e["phase"] == expected)
        authorization = [(t, e) for t,e in self.events if e["plan_id"] == plan_id and e["phase"] == "AUTHORIZED"]
        if any(tuple(event["accepted_ids"]) != self.vehicle_ids for _, event in authorization):
            raise AssertionError("permit identity differs from the requested vehicles")
        if name in ("missing_member","clock_not_synchronized","forged_source_epoch") and any(allow for _, i, allow in self.permits if i==plan_id):
            raise AssertionError("partial group received motion permission")
        if any(abs(v) > 1e-9 for command in self.commands.values() for v in command):
            raise AssertionError("nonzero group output after stop")
        if expected == "COMPLETE" and not all((plan_id,i) in self.feedback for i in range(self.count)):
            raise AssertionError("incomplete group")
        if self.unsafe_after_stale:
            raise AssertionError("motion published with stale feedback")
        if self.nonfinite_commands:
            raise AssertionError("nonfinite command reached the plant")
        self.disabled.clear()
        self.bad_numeric.clear()
        self.modes=dict.fromkeys(self.modes,0)
        return {"task": self.count, "profile":self.profile, "fault": name, "id": plan_id, "phase": expected, "reason": final["reason"],
                "release_s": authorization[0][0]-self.plan_received_wall if authorization else None,
                "stale_feedback_moving_commands":self.unsafe_after_stale, "publication_clock_gap_s":clock_gap, "cold_start":cold,
                "nonfinite_commands":self.nonfinite_commands,
                "tracker_reasons":sorted(self.check_reasons.get(plan_id,()))}

    def close(self):
        for p in self.children:
            p.terminate()
        for p in self.children:
            try: p.wait(4)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--vehicles", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--speed-profile",choices=("baseline","standard"),default="baseline")
    parser.add_argument("--admission-trials",type=int,default=0)
    parser.add_argument("--cases", nargs="+", default=["success","tamper","missing_member","stale_feedback"])
    parser.add_argument("--out", type=Path, required=True)
    args=parser.parse_args()
    if not os.environ.get("ROS_DOMAIN_ID"):
        sys.exit("Set an isolated ROS_DOMAIN_ID for synthetic robot topics")
    rclpy.init()
    node=Run(args.vehicles,args.speed_profile)
    node.relay_permits=any(name in args.cases for name in
                            ("permit_loss","wrong_epoch","future_permit","revoked_permit"))
    if args.cases==["repeat_ack"]:
        node.repeat_ack=True
    if args.cases==["ack_before_envelope"]:
        node.ack_before_envelope=True
    if args.cases in (["clock_delivery_order"],["clock_not_synchronized"]):
        node.group_clock_lag=True
        node.recover_clock=args.cases==["clock_delivery_order"]
        node.clock_fixture=True
    if args.cases in (["cold_executor_clock"],["cold_planner_clock"]):
        from fwis_bringup.native_readiness import NativeReadiness
        node.delayed_role=args.cases[0].split("_")[1]
        node.clock_fixture=True
        node.ready_gate=NativeReadiness()
        for role,topic in (("planner","planner_readiness"),("executor","readiness")):
            node.create_subscription(String,"/hybrid_joint/"+topic,
                                     lambda m,role=role:node.observe_ready(role,m),DURABLE)
    if args.cases==["running_clock_stall"]:
        node.freeze_during_motion=True
        node.clock_fixture=True
    if args.cases==["forged_source_epoch"]:
        node.forge_source=True
    if "clock_rollback" in args.cases:
        if args.cases!=["clock_rollback"]:
            parser.error("clock rollback runs on a dedicated simulated clock")
        node.clock_fixture=True
    if "expired" in args.cases:
        if args.cases!=["expired"]:
            parser.error("the expired-delivery fixture needs a dedicated relay process")
        node.expired_fixture=True
    rows=[]
    try:
        node.spawn()
        node.until(lambda: node.goal.get_subscription_count()>=2 and
                   node.map_pub.get_subscription_count()>=args.vehicles+2 and
                   len(node.command_events)>args.vehicles*3, 12.)
        cases=(["admission_only"]*(args.admission_trials+5) if args.admission_trials else args.cases)
        for i, case in enumerate(cases,1):
            row=node.exercise(case,i)
            if args.admission_trials: row["warmup"]=i<=5
            rows.append(row)
            print(json.dumps(rows[-1]),flush=True)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
        args.out.parent.mkdir(parents=True,exist_ok=True)
        args.out.write_text(json.dumps(rows,indent=2)+"\n")
if __name__=="__main__":
    main()

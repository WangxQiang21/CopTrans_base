"""Harmonic system bridging independent Twist input to a static model's body."""
from collections import deque
import os
from pathlib import Path
from threading import Lock
import time

from gz.msgs10.int32_pb2 import Int32
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.twist_pb2 import Twist
from gz.sim8 import Model
from gz.transport13 import Node
import yaml

from ranger_mini_gz.body_sim import GazeboBody, PlantSettings, ZERO
from ranger_mini_gz.plant_timing import PlantTiming


class BodyTwistSystem:
    def configure(self, entity, sdf, ecm, _event_manager):
        config = yaml.safe_load(Path(sdf.get_string("settings")).read_text())
        self.name = Model(entity).name(ecm)
        perturbation = config.get("paper_robot2", {}) if self.name == "robot2" else {}
        policy = dict(perturbation)
        self.command_delay = policy.pop("command_delay_s", 0.)
        if not 0. <= self.command_delay <= .20:
            raise ValueError("invalid paper command delay")
        self.commands = deque()
        settings = PlantSettings(**(config["plant"] | policy))
        self.body = GazeboBody(entity, ecm, settings, sdf.get_bool("managed_switching"))
        self.timeout = settings.command_timeout
        self.lock = Lock()
        self.command = ZERO
        self.request = None
        self.sim_time = 0.
        self.command_time = self.request_time = self.command_wall = -float("inf")
        directory = os.environ.get("COPTRANS_TIMING_DIR")
        self.timing = PlantTiming(directory, self.name) if directory else None
        self.command_received_ns = 0
        self.transport = Node()
        self.transport.subscribe(Twist, f"/{self.name}/cmd_vel", self.on_twist)
        self.transport.subscribe(Int32, f"/{self.name}/sim_request_mode", self.on_mode_request)
        self.odom = self.transport.advertise(f"/{self.name}/odom", Odometry)
        self.mode = self.transport.advertise(f"/{self.name}/motion_state", Int32)
        self.sccc_mode = self.transport.advertise(f"/{self.name}/sccc_mode_state", StringMsg)
        self.observed_request = -1, 0

    def on_twist(self, message):
        received_ns = time.monotonic_ns() if self.timing else 0
        with self.lock:
            command = (message.linear.x, message.linear.y, message.angular.z)
            stamp = time.monotonic()
            if self.command_delay:
                self.commands.append((self.sim_time,stamp,command))
            else:
                self.command_time, self.command_wall, self.command = self.sim_time,stamp,command
            if self.timing:
                self.timing.sequence += 1
                self.command_received_ns = received_ns

    def on_mode_request(self, message):
        with self.lock:
            self.request = message.data
            self.request_time = self.sim_time

    def pre_update(self, info, ecm):
        if info.paused or not hasattr(self, "body"):
            return
        now = info.sim_time.total_seconds()
        if self.timing and self.name == "robot1":
            self.timing.physics_step(round(now * 1e9), time.monotonic_ns())
        capture = None
        with self.lock:
            self.sim_time = now
            while self.commands and now - self.commands[0][0] + 1e-9 >= self.command_delay:
                self.command_time, self.command_wall, self.command = self.commands.popleft()
            fresh = (0. <= now - self.command_time <= self.timeout
                     and time.monotonic() - self.command_wall <= self.timeout)
            command = self.command if fresh else ZERO
            request = self.request if fresh and 0. <= now - self.request_time <= self.timeout else None
            self.observed_request = ((request, round(self.request_time * 1e9))
                                     if request is not None else (-1, 0))
            if fresh and self.timing and self.timing.sequence != self.timing.last_consumed:
                capture = self.timing.sequence, self.command_received_ns
        consumed_ns = time.monotonic_ns() if capture else 0
        self.body.pre_update(now, info.dt.total_seconds(), ecm, command, request)
        if capture:
            self.timing.consumed(*capture, consumed_ns, time.monotonic_ns(), command)

    def post_update(self, info, ecm):
        if info.paused or not hasattr(self, "body"):
            return
        state = self.body.post_update(info.sim_time.total_seconds(), ecm)
        if state is None:
            return
        msg = Odometry()
        stamp = round(state.stamp * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nsec = divmod(stamp, 10**9)
        frame = msg.header.data.add()
        frame.key = "frame_id"
        frame.value.append("map")
        child = msg.header.data.add()
        child.key = "child_frame_id"
        child.value.append(f"{self.name}/base_link")
        p, q = state.pose.pos(), state.pose.rot()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p.x(), p.y(), p.z()
        msg.pose.orientation.x, msg.pose.orientation.y = q.x(), q.y()
        msg.pose.orientation.z, msg.pose.orientation.w = q.z(), q.w()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = state.velocity
        if self.timing:
            self.timing.odometry(stamp, time.monotonic_ns())
        self.odom.publish(msg)
        self.mode.publish(Int32(data=state.mode))
        if self.sccc_mode.has_connections():
            request, request_stamp = self.observed_request
            switching = int(self.body.response.pending_mode is not None)
            # This is the body-response model's applied mode, not a wheel-angle measurement.
            self.sccc_mode.publish(StringMsg(data=f"{stamp} {state.mode} {request} {request_stamp} {switching}"))


def get_system():
    return BodyTwistSystem()

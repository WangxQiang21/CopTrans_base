"""Bind the shared nonlinear C++ tracker to the paired Gazebo executor."""

from ctypes import CDLL, c_bool, c_char_p, c_double, c_int, c_size_t, c_void_p
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from numpy.ctypeslib import ndpointer

from .config import load


CONTROLLER = "fwis_control/cpp_nonlinear"


class PairedTracking:
    def __init__(self, plant):
        prefix = Path(get_package_prefix("fwis_control"))
        self.library = CDLL(str(prefix / "lib/libfwis_paired_tracking.so"))
        self.command = self.library.fwis_paired_tracking_command
        motion = ndpointer(dtype=np.float64, shape=(2, 3), flags="C_CONTIGUOUS")
        gains = ndpointer(dtype=np.float64, shape=(5,), flags="C_CONTIGUOUS")
        self.command.argtypes = [c_int, motion, motion, motion, gains, *([c_double] * 7), motion]
        self.command.restype = c_bool
        profile = Path(get_package_share_directory("fwis_control")) / "config/ranger_tracking.yaml"
        nonlinear = load(profile).nonlinear
        self.gains = np.array([nonlinear.ack_x, nonlinear.ack_y, nonlinear.ack_yaw,
                               nonlinear.oblique_xy, nonlinear.spin_yaw], dtype=np.float64)
        self.limits = (plant.max_speed, plant.max_yaw_rate, plant.switch_radius, plant.high_steer_speed,
                       plant.high_steer_angle, plant.wheelbase, plant.track)

    def __call__(self, mode, reference, observed, feedforward):
        output = np.empty((2, 3))
        if not self.command(mode, reference, observed, feedforward, self.gains, *self.limits, output):
            raise RuntimeError("shared C++ tracking rejected the paired control input")
        return output


class PairedPhase:
    """Drive the same C++ phase coordinator using one Gazebo fleet snapshot."""

    def __init__(self, library, plan, model, plant, position_limit, heading_limit, mount_limit):
        array = ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        create = library.fwis_sccc_create
        create.argtypes = [c_size_t, array, c_size_t, c_double, array, array, c_size_t, array]
        create.restype = c_void_p
        self.step_native = library.fwis_sccc_step
        self.step_native.argtypes = [c_void_p, c_double, array, c_bool, array]
        self.step_native.restype = c_char_p
        self.free = library.fwis_sccc_free
        self.free.argtypes = [c_void_p]
        self.free.restype = None
        start = 0.
        segments = []
        for phase in model["phases"]:
            end = start + phase["duration"]
            stationary = phase["kind"] in ("prepare", "hold")
            if stationary:
                interval = (plan.time >= start - 1e-8) & (plan.time <= end + 1e-8)
                pose = plan.interpolate(plan.poses, start)
                if (np.any(np.abs(plan.poses[interval] - pose) > 1e-7)
                        or np.any(np.abs(plan.feedforward[interval]) > 1e-7)):
                    raise ValueError("SCCC can only wait in a certified stationary phase")
            segments.append((start, end, "AOS".index(phase["mode"]), stationary))
            start = end
        if not segments or abs(start - plan.duration) > 1e-8:
            raise ValueError("SCCC phase schedule differs from the archived trajectory")
        self.time = np.ascontiguousarray(plan.time, dtype=np.float64)
        self.samples = np.ascontiguousarray(np.concatenate((plan.poses[:, 1:], plan.feedforward), axis=2))
        self.input = np.zeros((2, 13))
        self.output = np.zeros(15)
        limits = model["request"]["limits"]
        profile = np.array([1. / plant.frequency, plant.command_timeout * .65, plant.stopped_speed,
                            plant.stopped_yaw_rate, position_limit, heading_limit, mount_limit,
                            min(plant.max_speed, limits["speed"]), min(plant.max_yaw_rate, limits["yaw_rate"]),
                            min(plant.max_accel, limits["acceleration"]),
                            min(plant.max_yaw_accel, limits["yaw_acceleration"], limits["spin_acceleration"]),
                            plant.wheelbase, plant.track, limits["wheel_speed"]])
        self.handle = create(2, np.asarray(segments, dtype=np.float64), len(segments), 0., self.time, self.samples,
                             len(self.time), profile)
        if not self.handle:
            raise ValueError("invalid SCCC paired execution profile")

    def close(self):
        if self.handle:
            self.free(self.handle)
            self.handle = None

    def step(self, t, observations, modes, kinematics, elapsed_ack, last_command, clearance_ok):
        speeds, requested, _, switching = kinematics
        self.input[:, :3] = observations
        self.input[:, 3:6] = speeds
        self.input[:, 6:8] = t
        self.input[:, 8] = elapsed_ack
        self.input[:, 9] = modes
        self.input[:, 10] = requested
        self.input[:, 11] = np.all(last_command == 0., axis=1)
        self.input[:, 12] = switching
        error = self.step_native(self.handle, t, self.input, clearance_ok, self.output)
        if error:
            raise RuntimeError(error.decode())
        return self.output

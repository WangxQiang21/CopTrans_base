"""Bind the shared nonlinear C++ tracker to the paired Gazebo executor."""

from ctypes import CDLL, c_bool, c_double, c_int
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

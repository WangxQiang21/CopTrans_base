"""Translate blade scene inputs and guide curves to the common hybrid planner."""

from dataclasses import replace
import json
import math
import os
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np
import shapely as sg

from ranger_mini_gz.blade_certify import BladeCertifier
from ranger_mini_gz.blade_planner import Limits, certify_candidate, plan as road_guides, seed


def hybrid_call(operation, request, budget, **fields):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        executable = Path(get_package_prefix("fwis_hybrid_joint")) / "lib/fwis_hybrid_joint/hybrid_joint_case"
        message = json.dumps(dict(operation=operation, request=request, budget_s=budget, **fields),
                             allow_nan=False, separators=(",", ":"))
        result = subprocess.run([str(executable)], input=message + "\n", text=True, capture_output=True,
                                timeout=budget + 12., check=True,
                                env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
        return json.loads(result.stdout.splitlines()[-1])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError, PackageNotFoundError) as error:
        return dict(status="native_unavailable", reason=str(error))


def reference_guide(scene):
    poses = seed(scene, 0.)
    station = np.r_[0., np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1).cumsum()]
    good = np.r_[True, np.diff(station) > 1e-9]
    targets = np.linspace(0., station[-1], max(2, math.ceil(station[-1] / 2.) + 1))
    return np.column_stack([np.interp(targets, station[good], component[good])
                            for component in (poses[:, 0], poses[:, 1], np.unwrap(poses[:, 2]))])


def native_request(scene, metadata, occupied, limits, guide):
    edges = np.flatnonzero(np.diff(np.r_[False, occupied.ravel() != 0, False]))
    height, width = occupied.shape
    experiment = scene.experiments["blade_pair"]

    def boundary(pose):
        return dict(reference=pose, heading=[pose[2], pose[2], 0.], constrain_reference_yaw=True,
                    constrain_heading=[True, True, False])

    distance = np.linalg.norm(np.diff(guide[:, :2], axis=0), axis=1).sum()
    geometry = scene.transport_geometry(limits.clearance)
    # Use a circumscribed rounded offset so the physical clearance is already
    # required when the native search screens and ranks cargo geometry.
    quadrants = 8
    padding = limits.clearance / math.cos(math.pi / (4 * quadrants))
    envelope = sg.Polygon(geometry["cargo_polygon"]).buffer(padding, quad_segs=quadrants)
    geometry["cargo_polygon"] = [tuple(vertex) for vertex in envelope.exterior.coords[:-1]]
    return dict(**geometry,
                ordered_reference_gates=[[*gate["x"], *gate["y"]] for gate in experiment["ordered_gates"]],
                grid=dict(width=width, height=height, resolution=float(np.float32(metadata["resolution"])),
                          origin=metadata["origin"][:2],
                          occupied_runs=np.column_stack((edges[::2], edges[1::2]-edges[::2])).tolist()),
                start=boundary(experiment["start"]), goal=boundary(experiment["goal"]),
                allow_reverse=False, task_duration_cap=max(300., 4. * float(distance) / limits.body_speed + 60.),
                limits=dict(radius=limits.min_radius, speed=limits.body_speed, cargo_center_speed=limits.cargo_speed,
                            acceleration=limits.acceleration, jerk=limits.jerk, lateral_acceleration=.65,
                            yaw_rate=limits.yaw_rate, yaw_acceleration=.45, yaw_jerk=1.0,
                            spin_speed=.31, spin_acceleration=.38, spin_jerk=1.0,
                            wheelbase=limits.wheelbase, track=limits.track, wheel_speed=limits.wheel_speed,
                            steer_angle=math.pi/2, steer_rate=limits.steer_rate,
                            steer_acceleration=limits.steer_accel, prepare_time=limits.mode_dwell,
                            high_steer_speed=limits.high_steer_speed, high_steer_angle=limits.high_steer_angle))


def guide_phases(data):
    if "motion_pieces" not in data:
        return []
    coefficients = data["motion_pieces"]
    boundaries = data.get("motion_piece_counts", [len(coefficients)])
    modes = data.get("motion_seed_modes", [0])
    durations = data.get("motion_seed_durations", [data["time"][-1]])
    headings = data.get("motion_seed_headings", [data["vehicles"][[0, -1], :, 2]])
    phases = []
    begin = 0
    for count, mode, duration, heading in zip(boundaries, modes, durations, headings, strict=True):
        end = begin + count
        # Select a native cruise clock with a short acceleration shoulder for
        # long traverses. The shared retimer adjusts duration under its limits.
        ramps = (1/64, 1/32, 1/16, 1/8)
        ramp = min(ramps, key=lambda value: abs(value * duration - 3.6)) if mode != 2 else 0.
        phases.append(dict(kind="motion", mode="AOS"[mode], gear=[1, 1, 1], duration=float(duration),
                           cruise_ramp_fraction=ramp,
                           heading0=[*heading[0].tolist(), 0.], heading1=[*heading[1].tolist(), 0.],
                           pieces=coefficients[begin:end].tolist()))
        begin = end
    return phases


def check_candidate(request, response, limits, period, certifier):
    phases = response.get("plan")
    if not phases or not response.get("audit", {}).get("executable"):
        return None, dict(status=response.get("status"), reason=response.get("reason"), audit=response.get("audit"))
    exported = hybrid_call("sample", request, 18., plan=phases, period_s=period)
    if "trajectory" not in exported:
        return None, dict(status=exported.get("status"), reason=exported.get("reason"), audit=exported.get("audit"))
    trajectory = {key: np.asarray(value) for key, value in exported["trajectory"].items()}
    trajectory["cargo"][:, 2] = np.unwrap(trajectory["cargo"][:, 2])
    trajectory["vehicles"][:, :, 2] = np.unwrap(trajectory["vehicles"][:, :, 2], axis=0)
    certificate = certify_candidate(certifier, trajectory, limits.clearance)
    if not certificate["passed"]:
        return None, dict(status="road_certificate_failed", reason=certificate["reason"], certificate=certificate)
    # This is the same nominal plan validation used before tracking a replay.
    from ranger_mini_gz.blade_tracking import Plan

    poses = np.concatenate((trajectory["cargo"][:, None, :], trajectory["vehicles"]), axis=1)
    try:
        Plan(trajectory["time"], poses, trajectory["feedforward"], trajectory["motion_mode"]).validate_motion()
    except ValueError as error:
        return None, dict(status="tracker_preflight_failed", reason=str(error))
    modes = {"A": "Ackermann", "O": "Oblique", "S": "Spin"}
    sequence = [modes[p["mode"]] for p in phases if p["kind"] == "motion"]
    mode_events = [dict(mode=int(trajectory["motion_mode"][0]), time_s=0.)]
    offset = 0.
    for phase in phases:
        mode = "AOS".index(phase["mode"])
        if mode != mode_events[-1]["mode"]:
            mode_events.append(dict(mode=mode, time_s=offset, stationary_setup_s=phase["duration"]))
        offset += phase["duration"]
    source = response.get("actual_backend", "formation_hybrid_joint_cpp")
    return trajectory, dict(status="passed", planner=source, actual_backend=source, shared_core_used=True,
                            mode_sequence=sequence,
                            mode_switches=len(mode_events)-1, mode_events=mode_events,
                            duration_s=float(trajectory["time"][-1]), limits=vars(limits),
                            native_model=dict(phases=phases, request=request),
                            attempts=[dict(certificate=certificate)], native_audit=exported["audit"],
                            native_solver=dict(status=response.get("status"), reason=response.get("reason"),
                                               wall_s=response.get("wall_s"), trace=response.get("trace")))


def plan(scene, metadata, occupied, *, ackermann_only=False, period=.025):
    begin = perf_counter()
    guide = reference_guide(scene)
    limits = replace(Limits(), clearance=scene.blade_site.config.get("planning_clearance_m", Limits.clearance))
    request = native_request(scene, metadata, occupied, limits, guide)
    certifier = BladeCertifier(scene, occupied)
    options = dict(reference_seed=guide[:, :2].tolist(), reference_seed_yaw=guide[:, 2].tolist())
    if ackermann_only:
        options.update(sequence="A", enable_edits=False, movable_switches=False)
    response = hybrid_call("solve", request, 8., options=options)
    trajectory, report = check_candidate(request, response, limits, period, certifier)
    if trajectory is not None:
        return trajectory, dict(report, native_input="scene_reference", wall_s=perf_counter()-begin)

    # Tight geometry may require a scene guide with additional bend anchors.
    # Preserve that guide's exact curves and use the shared timing and proof.
    guided, guided_report = road_guides(scene, occupied, period, ackermann_only=ackermann_only)
    geometry = guide_phases(guided) if guided is not None else []
    if geometry:
        timed = hybrid_call("retime_geometry", request, 30., motion=geometry)
        trajectory, result = check_candidate(request, timed, limits, period, certifier)
        if trajectory is not None:
            return trajectory, dict(result, native_input="road_geometry_seed", native_search_attempt=report,
                                    wall_s=perf_counter()-begin)
        guided_report["native_retime_attempt"] = result
    # Keep validated historical maps runnable while the common solver is evaluated.
    # The archive explicitly records when the compatibility path was selected.
    guided_report.update(native_search_attempt=report, shared_core_used=False, wall_s=perf_counter()-begin)
    return guided, guided_report

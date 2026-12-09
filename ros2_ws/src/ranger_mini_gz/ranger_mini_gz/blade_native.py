"""Submit rigid blade requests to the shared action search and certify road clearance."""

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
from ranger_mini_gz.blade_planner import Limits, certify_candidate


def hybrid_call(operation, request, budget, *, solver=None, **fields):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        executable = (solver or Path(get_package_prefix("fwis_hybrid_joint")) /
                      "lib/fwis_hybrid_joint/hybrid_joint_case")
        message = json.dumps(dict(operation=operation, request=request, budget_s=budget, **fields),
                             allow_nan=False, separators=(",", ":"))
        result = subprocess.run([str(executable)], input=message + "\n", text=True, capture_output=True,
                                timeout=budget + 12., check=True,
                                env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
        return json.loads(result.stdout.splitlines()[-1])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError, PackageNotFoundError) as error:
        return dict(status="native_unavailable", reason=str(error))


def native_request(scene, metadata, occupied, limits):
    edges = np.flatnonzero(np.diff(np.r_[False, occupied.ravel() != 0, False]))
    height, width = occupied.shape
    experiment = scene.experiments["blade_pair"]

    def boundary(pose):
        return dict(reference=pose, heading=[pose[2], pose[2], 0.], constrain_reference_yaw=True,
                    constrain_heading=[True, True, False])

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
                allow_reverse=False, task_duration_cap=float(scene.blade_site.config.get("task_duration_cap_s", 300.)),
                limits=dict(radius=limits.min_radius, speed=limits.body_speed, cargo_center_speed=limits.cargo_speed,
                            acceleration=limits.acceleration, jerk=limits.jerk, lateral_acceleration=.65,
                            yaw_rate=limits.yaw_rate, yaw_acceleration=.45, yaw_jerk=1.0,
                            spin_speed=.31, spin_acceleration=.38, spin_jerk=1.0,
                            wheelbase=limits.wheelbase, track=limits.track, wheel_speed=limits.wheel_speed,
                            steer_angle=math.pi/2, steer_rate=limits.steer_rate,
                            steer_acceleration=limits.steer_accel, prepare_time=limits.mode_dwell,
                            high_steer_speed=limits.high_steer_speed, high_steer_angle=limits.high_steer_angle))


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
                                               wall_s=response.get("wall_s"), first_certified_s=response.get("first_certified_s"),
                                               trace=response.get("trace")))


def solve_mtcg(request, options, budget):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        entry = Path(get_package_prefix("fwis_hybrid_joint")) / "lib/fwis_hybrid_joint/mtcg_plan"
        process = subprocess.run(
            [str(entry)], input=json.dumps(dict(request=request, options=options, budget_s=budget)),
            text=True, capture_output=True, timeout=budget, check=True,
            env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
        output = json.loads(process.stdout)
        witness = output.get("witness") or {}
    except (OSError, subprocess.SubprocessError, ValueError, PackageNotFoundError) as error:
        return dict(status="mtcg_error", reason=str(error))
    response = dict(witness, actual_backend="formation_mtcg_v5",
                    reason=witness.get("reason", output.get("reason", output["status"])))
    if response.get("plan"):
        response["audit"] = hybrid_call("certify", request, 18., plan=response["plan"], options=options)
    return response


def plan(scene, metadata, occupied, *, ackermann_only=False, period=.025):
    begin = perf_counter()
    limits = replace(Limits(), clearance=scene.blade_site.config.get("planning_clearance_m", Limits.clearance))
    request = native_request(scene, metadata, occupied, limits)
    # The independent replay oracle inflates occupied cells in map axes.
    # Keep its fixed reserve during the action sweeps as well.
    options = dict(replay_cargo_polygon=scene.cargo.outline,
                   replay_cargo_padding=max(.01, limits.clearance-.03) + .75*limits.body_speed*period)
    if ackermann_only:
        options.update(sequence="A", enable_edits=False)
    # One deadline covers geometry search and timing. Previously these
    # shared 8 seconds for the seeded solve plus 30 seconds for retiming.
    version = os.environ.get("COPTRANS_TEST_VERSION")
    native_input = "map_action_search"
    if version in ("v3", "v4"):
        solver = os.environ.get("COPTRANS_BASELINE_SOLVER")
        native_input = {"v3": "pps_v3", "v4": "jmps_v4"}[version]
        if not solver:
            response = dict(status="native_unavailable", reason="missing pinned transport solver")
        else:
            response = hybrid_call("solve", request, 38., solver=solver, options=options)
        response["actual_backend"] = f"formation_{native_input}"
    elif version == "v5" and not ackermann_only:
        native_input = "mtcg_v5"
        response = solve_mtcg(request, options, 38.)
    else:
        response = hybrid_call("solve", request, 38., options=options)
    certifier = BladeCertifier(scene, occupied) if response.get("plan") else None
    trajectory, report = check_candidate(request, response, limits, period, certifier)
    if trajectory is None:
        report.update(status="failed", native_solver=dict(status=response.get("status"),
                      reason=response.get("reason"), trace=response.get("trace")))
    else:
        report["native_model"]["solve_options"] = options
        report["first_certified_s"] = response.get("first_certified_s")
    report["native_solver"]["budget_s"] = 38.
    return trajectory, dict(report, native_input=native_input, wall_s=perf_counter()-begin)

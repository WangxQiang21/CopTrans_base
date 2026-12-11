"""Connect the ROS assembly task to the native search and sample its result."""

import json
from math import atan2, cos, hypot, isfinite, sin
import os
from pathlib import Path
import subprocess
from time import monotonic

import numpy as np
import yaml

from ranger_mini_gz.scene_geometry import local_pose

_LENGTH_NODES, _LENGTH_WEIGHTS = np.polynomial.legendre.leggauss(8)
_LENGTH_NODES = (_LENGTH_NODES + 1) / 2
_LENGTH_WEIGHTS /= 2


def single_model(profile, speed=None):
    """Read the same single-vehicle geometry and profile as the native ROS node."""
    from ament_index_python.packages import get_package_share_directory

    common = Path(get_package_share_directory("fwis_common"))
    bringup = Path(get_package_share_directory("fwis_bringup"))
    geometry = yaml.safe_load((common / "config/ranger_mini_2.yaml").read_text())
    registry = yaml.safe_load((bringup / "config/test_defaults.yaml").read_text())
    single = registry["profiles"]["single"]
    vehicle = geometry["vehicle"] | single["vehicle"]
    quality = (geometry["quality"]["limits"] | single["quality"]["limits"] |
               registry["speed_profiles"][profile].get("single", {}))
    limits = {
        "radius": vehicle["r_min_ack"], "speed": quality["v_max"] if speed is None else speed,
        "acceleration": quality["a_max"], "jerk": quality["jerk_max"],
        "lateral_acceleration": quality["lateral_a_max"], "wheel_speed": quality["wheel_speed_max"],
        "spin_speed": quality["omega_max"], "spin_acceleration": quality["alpha_max"],
        "spin_jerk": quality["angular_jerk_max"], "yaw_rate": quality["translation_omega_max"],
        "yaw_acceleration": quality["translation_alpha_max"], "yaw_jerk": quality["translation_angular_jerk_max"],
        "wheelbase": vehicle["wheelbase"], "track": vehicle["track"],
        "steer_angle": quality["steer_angle_max"], "steer_rate": quality["steer_rate_max"],
        "steer_acceleration": quality["steer_accel_max"], "prepare_time": vehicle["mode_switch_duration"],
        "min_motion_duration": quality.get("min_mode_dwell_s", .30),
    }
    for name in ("high_steer_angle", "high_steer_speed"):
        if name in quality:
            limits[name] = quality[name]
    if not isfinite(limits["speed"]) or limits["speed"] <= 0:
        raise ValueError("assembly speed must be positive")
    return vehicle.get("safety_margin", .04), limits


def encode_grid(grid):
    metadata, array = grid
    cells = np.asarray(array)
    if cells.ndim != 2 or not cells.size or "resolution" not in metadata or "origin" not in metadata:
        raise ValueError("assembly requires a non-empty planar occupancy grid")
    if (metadata["resolution"] <= 0 or len(metadata["origin"]) < 2 or
            (len(metadata["origin"]) > 2 and abs(metadata["origin"][2]) > 1e-7)):
        raise ValueError("invalid assembly occupancy grid geometry")
    edges = np.flatnonzero(np.diff(np.r_[False, cells.ravel() != 0, False]))
    height, width = cells.shape
    return dict(width=width, height=height, resolution=float(np.float32(metadata["resolution"])),
                origin=metadata["origin"][:2], occupied_runs=np.c_[edges[::2], edges[1::2] - edges[::2]].tolist())


def native_executable():
    from ament_index_python.packages import get_package_prefix

    return Path(get_package_prefix("fwis_hybrid_joint")) / "lib/fwis_hybrid_joint/hybrid_joint_case"


def native_call(executable, operation, request, budget, **fields):
    message = json.dumps(dict(operation=operation, request=request, budget_s=budget, **fields),
                         allow_nan=False, separators=(",", ":"))
    try:
        allowance = 2. if fields.get("assembly_retime") else 0.
        reply = subprocess.run(
            [str(executable)], input=message + "\n", text=True, capture_output=True,
            timeout=budget + 2 + allowance, env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
        if reply.returncode:
            return dict(status="process_failed", reason=reply.stderr.strip()[-800:] or str(reply.returncode))
        return json.loads(reply.stdout.splitlines()[-1])
    except subprocess.TimeoutExpired:
        return dict(status="watchdog_timeout", reason="native_assembly_deadline")
    except (IndexError, OSError, ValueError) as error:
        return dict(status="native_assembly_error", reason=str(error))


def _bernstein(values, station):
    points = list(values)
    while len(points) > 1:
        points = [(1 - station) * a + station * b for a, b in zip(points, points[1:])]
    return points[0]


def _difference(values):
    return [(len(values) - 1) * (b - a) for a, b in zip(values, values[1:])]


def track_length(plan):
    """Arc length of the centre curve, independent of its clock and gear."""
    total = 0.
    for phase in plan:
        if phase["kind"] != "motion" or phase["mode"] == "S":
            continue
        for x, y, _yaw in phase["pieces"]:
            dx, dy = _difference(x), _difference(y)
            total += sum(weight * hypot(_bernstein(dx, u), _bernstein(dy, u))
                         for u, weight in zip(_LENGTH_NODES, _LENGTH_WEIGHTS))
    return float(total)


def _ramp(u, width):
    if not width:
        s = min(u, 1 - u)
        p = s**3 * (10 + s * (-15 + 6 * s))
        return (p if u <= .5 else 1 - p), 30 * u**2 * (1 - u)**2
    peak = 1 / (1 - width)
    if width < u < 1 - width:
        return (u - .5 * width) * peak, peak
    r = min(u, 1 - u) / width
    p = width * peak * r**3 * (1 - .5 * r)
    return (p if u <= .5 else 1 - p), peak * r**2 * (3 - 2 * r)


def _sample_phase(phase, elapsed):
    u = min(1., max(0., elapsed / phase["duration"]))
    width = phase.get("cruise_ramp_fraction", 0.)
    station, rate = _ramp(u, width)
    if 0 < width < .125:
        shoulder, shoulder_rate = _ramp(u, .125)
        station = .875 * station + .125 * shoulder
        rate = .875 * rate + .125 * shoulder_rate
    count = len(phase["pieces"])
    scaled = min(1., max(0., station)) * count
    index = min(count - 1, int(scaled))
    local = scaled - index
    cx, cy, _ = phase["pieces"][index]
    x, y = _bernstein(cx, local), _bernstein(cy, local)
    yaw = phase["heading0"][0]
    mode, kind = phase["mode"], phase["kind"]
    vx = vy = wz = 0.
    if kind == "motion":
        ds = rate / phase["duration"]
        if mode == "S":
            turn = phase["heading1"][0] - yaw
            yaw += turn * station
            wz = turn * ds
        else:
            dx, dy = _difference(cx), _difference(cy)
            tx, ty = _bernstein(dx, local), _bernstein(dy, local)
            if mode == "A":
                gear = phase["gear"][0]
                yaw = atan2(gear * ty, gear * tx)
                ax, ay = _bernstein(_difference(dx), local), _bernstein(_difference(dy), local)
                vx = gear * hypot(tx, ty) * count * ds
                wz = (tx * ay - ty * ax) / (tx * tx + ty * ty) * count * ds
            else:
                c, s = cos(yaw), sin(yaw)
                vx = (c * tx + s * ty) * count * ds
                vy = (-s * tx + c * ty) * count * ds
    return dict(pose=(x, y, yaw), twist=(vx, vy, wz), mode=mode, kind=kind)


def sample_track(track, elapsed_s):
    """Evaluate the native analytic trajectory on the common assembly clock."""
    elapsed = elapsed_s - track.get("delay_s", 0.)
    phases = track["plan"]
    if not phases:
        return dict(pose=track["start"], twist=(0., 0., 0.), mode="A", kind="hold")
    if elapsed < 0:
        sample = _sample_phase(phases[0], 0.)
        return dict(sample, kind="hold")
    for phase in phases:
        if elapsed < phase["duration"]:
            return _sample_phase(phase, elapsed)
        elapsed -= phase["duration"]
    sample = _sample_phase(phases[-1], phases[-1]["duration"])
    return dict(sample, kind="hold")


def _rectangle_gap(a, b, half_length, half_width):
    """Separation along a separating axis of two measured chassis poses."""
    c, s = cos(a[2]), sin(a[2])
    u, v = cos(b[2]), sin(b[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    parallel, crossed = abs(c * u + s * v), abs(c * v - s * u)
    longitudinal = half_length * (1 + parallel) + half_width * crossed
    lateral = half_width * (1 + parallel) + half_length * crossed
    return max(abs(dx * c + dy * s) - longitudinal, abs(dx * s - dy * c) - lateral,
               abs(dx * u + dy * v) - longitudinal, abs(dx * v - dy * u) - lateral)


def _assembly_path(track):
    limits = track["request"]["limits"]
    return dict(plan=track["plan"], start=track["start"], delay_s=track.get("delay_s", 0.),
                limits={key: limits[key] for key in ("speed", "yaw_rate", "spin_speed")})


def pair_clearance(first, second, shape):
    """Check the continuous sweep through the native assembly certifier."""
    reply = native_call(native_executable(), "assembly_pair", None, 4., shape=shape,
                        paths=[_assembly_path(first), _assembly_path(second)])
    if "passed" not in reply:
        raise RuntimeError(f"native pair clearance failed: {reply.get('reason')}")
    return reply


def _schedule(tracks, shape, time_limit=float("inf"), *, executable=None):
    """Receive the native timing changes and apply them to the original routes."""
    paths = [dict(_assembly_path(track), vehicle_id=index,
                  length_m=track["length_m"] if "length_m" in track else track_length(track["plan"]),
                  task_duration_cap=track["request"]["task_duration_cap"])
             for index, track in sorted(tracks.items())]
    reply = native_call(executable or native_executable(), "assembly_schedule", None, 4., shape=shape,
                        paths=paths, time_limit_s=time_limit if isfinite(time_limit) else None)
    if "rejected" not in reply:
        raise RuntimeError(f"native assembly scheduling failed: {reply.get('reason')}")
    schedule = reply.get("schedule")
    if schedule is None:
        return None, reply["rejected"]
    checks = schedule["pair_checks"]
    if len(checks) != len(tracks) * (len(tracks) - 1) // 2 or not all(c["passed"] for c in checks):
        raise RuntimeError("native assembly schedule lacks a complete pair certificate")
    timed, extensions = {}, {}
    for timing in schedule.pop("timing"):
        index = timing["vehicle_id"]
        track = dict(tracks[index], delay_s=timing["delay_s"])
        if "retimed_phase" in timing:
            phase_index = timing["retimed_phase"]
            extension = timing["added_motion_time_s"]
            phases = track["plan"][:]
            phase = phases[phase_index]
            phases[phase_index] = dict(phase, duration=phase["duration"] + extension)
            track.update(plan=phases, duration_s=track["duration_s"] + extension,
                         retimed_phase=phase_index, added_motion_time_s=extension)
            extensions[index] = extension
        timed[index] = track
    return dict(schedule, tracks=timed, delays={i: t["delay_s"] for i, t in timed.items()},
                motion_extensions_s=extensions), reply["rejected"]


def _boundary(pose, constrain_yaw=True):
    return dict(reference=pose, heading=[pose[2]], constrain_reference_yaw=constrain_yaw,
                constrain_heading=[constrain_yaw])


def plan_assembly(scene, grid, cargo_pose, *, fixed=None, starts=None, profile="standard",
                  executable=None, speed=None, overrides=None, strategy="full"):
    """Return a certified schedule, with IDs mapped to 1-based cargo mounts."""
    started = monotonic()
    ids = scene.vehicle_ids
    if starts is None:
        starts = dict(zip(ids, scene.assembly_starts))
    count = len(ids)
    if set(starts) != set(ids) or len(scene.offsets) != count or count < 2:
        raise ValueError("assembly requires one start pose and offset per scene vehicle")
    if any(len(pose) != 3 or not all(isfinite(v) for v in pose) for pose in (*starts.values(), cargo_pose)):
        raise ValueError("invalid assembly pose")
    if fixed is not None and (set(fixed) != set(ids) or sorted(fixed.values()) != list(range(1, count + 1))):
        raise ValueError("specified mounts must assign each vehicle to a different dock")
    if strategy not in ("full", "lazy", "hungarian", "spatial_st"):
        raise ValueError("unknown assembly strategy")
    reference = local_pose(cargo_pose, tuple(-value for value in scene.cargo.offset))
    docks = [local_pose(reference, offset) for offset in scene.offsets]
    executable = executable or native_executable()
    budget, duration_cap = 8., 300.
    if overrides is None:
        margin, limits = single_model(profile, speed)
    else:
        from fwis_bringup.test_config import planner_limits

        margin = overrides.get("vehicle", {}).get("safety_margin", .04)
        limits = planner_limits(overrides, formation=False)
        if speed is not None:
            limits["speed"] = speed
        budget = overrides.get("solve_budget_s", budget)
        duration_cap = overrides.get("task_duration_cap_s", duration_cap)
    pair_margin = (overrides or {}).get("vehicle", {}).get("assembly_pair_margin", .08)
    if (not isfinite(margin) or margin < 0 or not isfinite(pair_margin) or pair_margin < 0 or
            any(not isfinite(v) or v <= 0 for v in (budget, duration_cap, limits["speed"]))):
        raise ValueError("invalid assembly speed, margin, or budget")
    length, width = scene.vehicle_size[:2]
    base_request = dict(grid=encode_grid(grid), limits=limits, allow_reverse=True, task_duration_cap=duration_cap,
                        vehicles=[(0., 0., length + 2 * margin, width + 2 * margin)], cargo=None)
    start_poses = [starts[i] for i in ids]
    constrain_yaw = not (overrides or {}).get("free_dock_heading", False)
    request = dict(base_request, start=_boundary(start_poses[0]), goal=_boundary(docks[0], constrain_yaw))
    # The outer deadline covers successive batches, reserves and coordination.
    # Each individual path search retains the configured solve budget.
    search_budget = min(3600., max(16, count * count) * budget + 20.)
    result = native_call(executable, "assembly_search", request, search_budget, strategy=strategy,
                         assembly_approach=(overrides or {}).get("assembly_approach", False),
                         vehicle_ids=ids, starts=start_poses, docks=docks,
                         fixed=[fixed[i] for i in ids] if fixed is not None else None,
                         shape=(length + 2 * max(margin, .08, pair_margin), width + 2 * max(margin, .08, pair_margin)),
                         chassis_length_m=length, solve_budget_s=budget)
    result["reference"] = reference
    result["native_search_wall_s"] = result.get("wall_s")
    if result.get("status") == "passed":
        checks = result["pair_checks"]
        if len(checks) != count * (count - 1) // 2 or not all(check["passed"] for check in checks):
            raise RuntimeError("native assembly search lacks a complete pair certificate")
        for key in ("assignment", "tracks", "delays", "motion_extensions_s"):
            result[key] = {int(i): value for i, value in result[key].items()}
        for key in ("distance_m", "nearest_evaluated", "nearest_feasible"):
            cost = result["assignment_cost"]
            if key in cost:
                cost[key] = {int(i): value for i, value in cost[key].items()}
        result["docks"] = {i: (*docks[slot - 1][:2], result["tracks"][i]["goal"][2])
                           for i, slot in result["assignment"].items()}
        result["offsets"] = {i: scene.offsets[slot - 1] for i, slot in result["assignment"].items()}
        for i, track in result["tracks"].items():
            # Archive the certified route against the authoritative map. Any
            # extra reservations are search-only constraints.
            track["request"] = dict(base_request, start=_boundary(starts[i]),
                                    goal=_boundary(docks[result["assignment"][i] - 1], constrain_yaw))
    result["wall_s"] = monotonic() - started
    return result

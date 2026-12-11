"""Evaluate assembly and transport using archived plans and measured poses."""
from math import cos, dist, hypot, sin

from archive import STATUS, extremum, first, mapping, number


MODE = ("A", "O", "S")
KIND = ("motion", "prepare", "hold")
QUADRATURE = (
    (.0198550717512319, .0506142681451881), (.1016667612931866, .1111905172266872),
    (.2372337950418355, .1568533229389436), (.4082826787521751, .1813418916891810),
    (.5917173212478249, .1813418916891810), (.7627662049581645, .1568533229389436),
    (.8983332387068134, .1111905172266872), (.9801449282487681, .0506142681451881),
)


def token(value, choices):
    if type(value) is int and 0 <= value < len(choices):
        return choices[value]
    return value if value in choices else None


def phase_counts(phases):
    """Collapse repeated motion modes and sum actual scheduled Prepare phases."""
    if not phases or not isinstance(phases, list):
        return {}
    modes, prepare = [], 0.
    for phase in phases:
        kind = token(mapping(phase).get("kind"), KIND)
        mode = token(mapping(phase).get("mode"), MODE)
        duration = number(mapping(phase).get("duration"))
        if kind is None or mode is None or duration is None or duration <= 0.:
            return {}
        if kind == "prepare":
            prepare += duration
        elif kind == "motion" and (not modes or mode != modes[-1]):
            modes.append(mode)
    return dict(mode_sequence="".join(modes), switches=max(0, len(modes) - 1), prepare_s=prepare)


def bernstein(controls, u):
    while len(controls) > 1:
        controls = [(1-u)*a + u*b for a, b in zip(controls, controls[1:])]
    return controls[0]


def cargo_length(model, offset):
    if not model or not isinstance(offset, (list, tuple)) or len(offset) < 2 or any(
            number(v) is None for v in offset[:2]):
        return None
    dx, dy = offset[:2]
    length = 0.
    for phase in model["phases"]:
        if phase["kind"] != "motion":
            continue
        for x, y, yaw in phase["pieces"]:
            derivatives = [[5*(b-a) for a, b in zip(c[:5], c[1:6])] for c in (x, y, yaw)]
            for u, weight in QUADRATURE:
                vx, vy, turn = (bernstein(c, u) for c in derivatives)
                heading = bernstein(yaw[:6], u)
                c, s = cos(heading), sin(heading)
                # The planning reference may be offset from the physical cargo center.
                length += weight * hypot(vx - turn*(s*dx + c*dy), vy + turn*(c*dx - s*dy))
    return number(length)


def complete_sum(rows, key, count):
    values = [number(row.get(key)) for row in rows]
    return sum(values) if len(values) == count and all(value is not None for value in values) else None


def assembly_evaluation(run, plan, events):
    if run.record["task"] not in ("multi", "formation") or run.config.get("assembly") is False:
        return dict(applicable=False)
    raw = run.raw
    online = run.record["kind"] == "closed_loop"
    vehicle_ids = mapping(run.config.get("transport_task")).get("vehicle_ids")
    vehicle_count = len(vehicle_ids) if isinstance(vehicle_ids, list) and vehicle_ids else run.record.get("vehicle_count")
    planned = STATUS.get(first(raw.get("assembly_status"), plan.get("status")))
    timings = mapping(raw.get("assembly_vehicle_timing_s")) if online else {}
    timing = {str(car): mapping(value) for car, value in timings.items()}
    tracks = {str(car): mapping(value) for car, value in mapping(plan.get("tracks")).items()}
    cruise = {str(car): mapping(value) for car, value in mapping(raw.get("assembly_cruise")).items()}
    if not vehicle_count:
        vehicle_count = len(mapping(plan.get("assignment"))) or len(raw.get("formation_offsets_m") or []) or 3
    vehicles = {}
    for car in sorted(tracks.keys() | timing.keys() | cruise.keys()):
        track, measured = tracks.get(car, {}), timing.get(car, {})
        stats = phase_counts(track.get("plan")) or cruise.get(car, {})
        vehicles[car] = dict(path_m=number(track.get("length_m")), switches=number(stats.get("switches")),
                             prepare_s=number(stats.get("prepare_s")),
                             release_s=number(first(measured.get("scheduled_release_s"), track.get("delay_s"))),
                             first_motion_s=number(measured.get("first_motion_s")),
                             first_translation_s=number(measured.get("first_translation_s")),
                             plan_s=number(measured.get("scheduled_complete_s")),
                             execution_s=number(measured.get("docked_s")))
    for car, track in tracks.items():
        delay, duration = number(track.get("delay_s")), number(track.get("duration_s"))
        if vehicles[car]["plan_s"] is None and duration is not None and delay is not None:
            vehicles[car]["plan_s"] = delay + duration
    completed = next((row for row in reversed(events) if row.get("event") == "assembly_docked"), {})
    permit = next((row for row in reversed(events) if row.get("event") == "assembly_permit_enabled"), {})
    execution_status = None
    executed = None
    if online and (completed or (raw.get("docked") == vehicle_count
                                 and raw.get("reason") != "assembly_cargo_pose_residual")):
        execution_status = "passed"
        values = [row["execution_s"] for row in vehicles.values()]
        if len(values) == vehicle_count and all(value is not None and value >= 0. for value in values):
            executed = max(values)
        else:
            start, stop = number(permit.get("start_ns")), number(completed.get("ros_time_ns"))
            if start is not None and stop is not None and stop >= start:
                executed = (stop - start) * 1e-9
    elif online and (permit or str(raw.get("reason") or "").startswith("assembly_")) and planned != "failed":
        execution_status = run.record["status"] if run.record["status"] not in ("passed", "incomplete") else None
    exact = number(raw.get("assembly_min_vehicle_footprint_gap_m")) if online else None
    bound = number(raw.get("assembly_min_measured_pair_gap_m")) if online else None
    return dict(applicable=True, plan_status=planned, execution_status=execution_status,
                planner_s=number(first(raw.get("assembly_elapsed_s"), raw.get("assembly_s"), plan.get("wall_s"))),
                plan_s=number(first(raw.get("assembly_duration_s"), plan.get("duration_s"))), execution_s=executed,
                path_m=complete_sum(vehicles.values(), "path_m", vehicle_count),
                switches=complete_sum(vehicles.values(), "switches", vehicle_count),
                prepare_s=complete_sum(vehicles.values(), "prepare_s", vehicle_count),
                body_gap_m=first(exact, bound), body_gap_basis="SAT 下界" if exact is None and bound is not None else None,
                vehicles=vehicles)


def blade_geometry(run, request, scene, tracking):
    gap = number(tracking.get("min_vehicle_footprint_gap_m"))
    spacing = number(tracking.get("max_pairwise_spacing_error_m"))
    path = run.file("tracking.npz")
    if path is None or (gap is not None and spacing is not None):
        return gap, spacing
    size = scene.get("vehicle_size_m")
    mounts = request.get("vehicles")
    offsets = scene.get("formation_offsets_m")
    if isinstance(mounts, list) and len(mounts) == 2 and all(isinstance(v, (tuple, list)) and len(v) == 4 and
                                                             all(number(n) is not None for n in v) for v in mounts):
        offsets = offsets or [v[:2] for v in mounts]
        padding = number(mapping(run.manifest.get("limits")).get("clearance"))
        # Archived native blade requests inflated the chassis by the archived clearance on each side.
        if size is None and padding is not None and run.manifest.get("shared_core_used") is True:
            size = [d - 2*padding for d in mounts[0][2:]]
    if (not isinstance(size, (tuple, list)) or len(size) < 2 or
            not all(number(d) is not None and d > 0. for d in size[:2]) or
            not isinstance(offsets, list) or len(offsets) != 2):
        return gap, spacing
    try:
        import numpy as np
        from ranger_mini_gz.blade_certify import tracking_geometry_metrics

        if path.stat().st_size > 64 * 1024 * 1024:
            return gap, spacing
        with np.load(path, allow_pickle=False) as archive:
            poses = archive["vehicles"]
        if len(poses) > 400000:
            return gap, spacing
        result = tracking_geometry_metrics(poses, size[:2], dist(*offsets))
        return first(gap, result["min_vehicle_footprint_gap_m"]), first(spacing, result["max_pairwise_spacing_error_m"])
    except (ImportError, OSError, ValueError, KeyError, TypeError):
        return gap, spacing


def transport_evaluation(run, metrics, model, request, scene, events):
    if run.config.get("assembly_only"):
        return dict(applicable=False)
    raw, state = run.raw, run.record["status"]
    online = run.record["kind"] == "closed_loop"
    blade = run.record["task"] == "double"
    if blade:
        plan_status = STATUS.get(run.manifest.get("offline_status"))
    elif not online:
        plan_status = state if (state == "passed" or raw.get("transport_status") or metrics["planner_s"] is not None) else None
    else:
        submitted = run.manifest.get("request_submitted") is True or any(
            row.get("event") == "request_publish" for row in events)
        plan_status = ("passed" if raw.get("plan_received") is True or state == "passed" else
                       state if submitted and state in ("failed", "timed_out", "cancelled") else None)
    executed = None
    if online:
        permit = any(row.get("event") == "permit_enabled" for row in events)
        execution_status = state if (state == "passed" or permit or metrics["execution_s"] is not None or
                                     (blade and mapping(raw.get("tracking")).get("status"))) else None
        if execution_status == "passed":
            executed = metrics["execution_s"]
    else:
        execution_status = None
    offset = mapping(scene.get("cargo")).get("offset_m") or request.get("cargo")
    modes = phase_counts(model["phases"]) if model else {}
    proof = {}
    gap, spacing, clearance = (metrics[key] if online else None for key in ("body_gap_m", "spacing_m", "clearance_m"))
    clearance_basis = None
    if blade:
        attempts = run.manifest.get("attempts")
        if isinstance(attempts, list) and attempts:
            proof = mapping(mapping(attempts[-1]).get("certificate"))
        if online:
            gap, spacing = blade_geometry(run, request, scene, mapping(raw.get("tracking")))
            observed = mapping(raw.get("observed_trajectory_certificate"))
            distances = [number(observed.get(key)) for key in ("min_grid_clearance_m", "min_road_clearance_m")]
            if all(value is not None for value in distances):
                clearance = min(distances)
                clearance_basis = "道路与占据栅格"
            elif clearance is not None:
                clearance_basis = "道路边界"
    lower = [number(proof.get(f"swept_{space}_clearance_lower_bound_m")) for space in ("grid", "road")]
    return dict(applicable=True, plan_status=plan_status, execution_status=execution_status,
                planner_s=metrics["planner_s"], first_certified_s=metrics["first_certified_s"],
                plan_s=metrics["plan_s"], execution_s=executed, path_m=cargo_length(model, offset),
                switches=modes.get("switches", metrics["switches"]), prepare_s=modes.get("prepare_s", metrics["prepare_s"]),
                mode_sequence=modes.get("mode_sequence", metrics["mode_sequence"]), body_gap_m=gap,
                spacing_m=spacing, clearance_m=clearance, clearance_basis=clearance_basis,
                clearance_lower_m=min(lower) if proof.get("passed") is True and all(v is not None for v in lower) else None)

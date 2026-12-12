"""Run the frozen long-route suite through native planning without ROS nodes or Gazebo."""

import argparse
from datetime import datetime
import gzip
from hashlib import sha256
import json
import os
from pathlib import Path
import platform
import shlex
import subprocess
import sys
from time import perf_counter

import yaml

from fwis_bringup.assembly_plan import native_call, native_executable, plan_assembly
from fwis_bringup.cts_cases import load_cases
from fwis_bringup.experiment_log import development_fields
from fwis_bringup.formation_route import fit_reference
from fwis_bringup.test_config import planner_limits
from ranger_mini_gz.scene_generator import load_experiment_scene, read_map, write_map
from ranger_mini_gz.scene_geometry import local_pose
from ranger_mini_gz.transport_solver import solve_transport
from ranger_mini_gz.transport_task import transport_request


def formation_request(config, scene, grid, assembled):
    overrides = config["planner_overrides"]
    request = transport_request(scene.transport_task, assembled["reference"], config["goal"],
                                offsets=assembled["offsets"], starts=assembled["docks"])
    return request.native(grid, planner_limits(overrides, formation=True), overrides.get("collision_margin", .05),
                          overrides["task_duration_cap_s"],
                          align_terminal_chassis=overrides.get("align_terminal_chassis", False))


def save(path, data, compress=False):
    content = json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    temp = path.with_name(path.name + ".partial")
    if compress:
        with gzip.open(temp, "wt", encoding="utf-8") as file:
            file.write(content)
    else:
        temp.write_text(content, encoding="utf-8")
    temp.replace(path)


def cruise_metrics(plan):
    """Count physical mode changes separately from stationary preparation and endpoint spins."""
    motions = [p for p in plan if p["kind"] == "motion"]
    mode_sequence = "".join(p["mode"] for p in motions)
    moving = [i for i, mode in enumerate(mode_sequence) if mode != "S"]
    interior = mode_sequence[moving[0] + 1:moving[-1]] if moving else ""
    return dict(mode_sequence=mode_sequence,
                switches=sum(a != b for a, b in zip(mode_sequence, mode_sequence[1:])),
                enroute_spins=interior.count("S"),
                spin_s=sum(p["duration"] for p in motions if p["mode"] == "S"),
                reverse_ackermann_s=sum(p["duration"] for p in motions if p["mode"] == "A"
                                        and any(gear < 0 for gear in p["gear"])),
                prepare_s=sum(p["duration"] for p in plan if p["kind"] == "prepare"))


def run_case(config, scene, grid, executable, directory, *, transport_only=False, paper_protocol=False):
    directory.mkdir()
    assignment = config.get("dock_assignment")
    fixed = dict(zip(scene.vehicle_ids, assignment, strict=True)) if assignment else None
    recorded = None if paper_protocol else config.get("archived_docking")
    if recorded and (assignment is None or assignment == recorded["assignment"]):
        assignments = dict(zip(scene.vehicle_ids, recorded["assignment"], strict=True))
        docks = dict(zip(scene.vehicle_ids, recorded["observed_poses"], strict=True))
        offsets = {i: scene.offsets[slot - 1] for i, slot in assignments.items()}
        reference = fit_reference(tuple(offsets.values()), tuple(docks.values()))
        # The failed ROS request itself was not archived. Reconstruct its
        # reference and headings from the measured poses at handoff.
        assembled = dict(status="archived_docking", reference=reference, offsets=offsets,
                         assignment=assignments, docks=docks, source_experiment=config["cts_case"])
    elif transport_only:
        assignment = fixed or {i: slot for slot, i in enumerate(scene.vehicle_ids, 1)}
        offsets = {index: scene.offsets[slot - 1] for index, slot in assignment.items()}
        assembled = dict(status="not_run", reference=config["start"], offsets=offsets,
                         assignment=assignment, docks={i: local_pose(config["start"], offset) for i, offset in offsets.items()})
    else:
        center = local_pose(config["start"], scene.cargo.offset)
        parking = config.get("assembly_starts")
        starts = None if parking is None else dict(zip(scene.vehicle_ids, parking, strict=True))
        assembled = plan_assembly(scene, grid, center, fixed=fixed, starts=starts, profile=config["speed_profile"],
                                  overrides=config["assembly_planner_overrides"], executable=executable,
                                  strategy=config.get("assembly_strategy", "full"))
    save(directory / "assembly.json.gz", assembled, compress=True)
    row = dict(case=config["cts_case"], status="failed", assembly_status=assembled["status"],
               assembly_s=assembled.get("wall_s"), dock_assignment=assembled.get("assignment"),
               assembly_duration_s=assembled.get("duration_s"))
    if assembled["status"] == "failed":
        return dict(row, reason=assembled["reason"])
    if assembled.get("tracks"):
        row["assembly_cruise"] = {i: cruise_metrics(track["plan"]) for i, track in assembled["tracks"].items()}
    request = formation_request(config, scene, grid, assembled)
    solve_budget = config["planner_overrides"]["solve_budget_s"]
    version = os.environ.get("COPTRANS_TEST_VERSION")
    if version is None and (executable.parent / "mtcg_plan").is_file():
        version = "v5"
    begin = perf_counter()
    if paper_protocol:
        save(directory / "request.json.gz", request, compress=True)
    result = solve_transport(request, {}, solve_budget, version, audit=not paper_protocol)
    elapsed = perf_counter() - begin
    audit = result.get("audit", {})
    audit_s = None
    if result.get("plan"):
        if paper_protocol or "audit" not in result or version in ("v3", "v4"):
            audit_started = perf_counter()
            audit = native_call(executable, "certify", request, 8., plan=result["plan"])
            audit_s = perf_counter() - audit_started
        row["transport_cruise"] = cruise_metrics(result["plan"])
        metrics = result.get("metrics")
        if metrics:
            row["transport_cruise"].update(a_length_m=metrics.get("a_length_m"), longest_a_m=metrics.get("longest_A_m"),
                                           oblique_distance_m=metrics.get("oblique_distance_m"))
    save(directory / "transport.json.gz", dict(request=request, result=result, certificate=audit,
                                               transport_task=scene.transport_task.snapshot()), compress=True)
    plan = result.get("plan") or []
    passed = bool(plan and audit.get("executable") is True)
    return dict(row, status="passed" if passed else "failed", reason=result.get("reason"),
                planner_backend=result.get("actual_backend", config["planner_backend"]),
                transport_status=result.get("status"), transport_s=elapsed, audit_wall_s=audit_s,
                first_certified_s=result.get("first_certified_s"),
                transport_duration_s=sum(phase["duration"] for phase in plan) if plan else None,
                mode_sequence=row.get("transport_cruise", {}).get("mode_sequence"),
                terminal_alignment=result.get("terminal_alignment"), certificate=audit.get("reason"))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", required=True, type=Path)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--case", action="append", help="run a fixed case by ID, repeatable")
    cli.add_argument("--suite", choices=("paper", "paper_v41"), help="select part of the current case set")
    cli.add_argument("--dock-assignment", default="auto")
    cli.add_argument("--speed-profile", choices=("standard", "baseline"), default="standard")
    cli.add_argument("--transport-only", action="store_true", help="test the native transport planner from an already docked state")
    args = cli.parse_args()
    root = args.root.resolve()
    out = args.output.resolve()
    cases = load_cases(root / "ros2_ws/src/fwis_bringup/config")
    ids = args.case or [name for name, row in cases.items() if not args.suite or row["suite"] == args.suite]
    if len(ids) != len(set(ids)) or not set(ids) <= cases.keys():
        cli.error("each case must be a unique registered CTS case ID")
    if args.suite and any(cases[name]["suite"] != args.suite for name in ids):
        cli.error("selected cases must belong to the requested suite")
    out.mkdir(parents=True, exist_ok=True)
    layouts = {}
    configs = {}
    maps = {}
    for case_id in ids:
        command = ["bash", root / "test", "--task", "multi", "--case", case_id, "--dry-run",
                   "--dock-assignment", args.dock_assignment, "--speed-profile", args.speed_profile]
        config = yaml.safe_load(subprocess.check_output(command, text=True))
        configs[case_id] = config
        case = cases[case_id]
        layouts[(case["scenario"], case["scene_variant"])] = (case["map_sha256"], config)
    for (name, variant), (expected, config) in layouts.items():
        directory = out if len(layouts) == 1 else out / "maps" / name / variant
        directory.mkdir(parents=True, exist_ok=True)
        scene = load_experiment_scene(config)
        write_map(scene, directory, "map", scene.resolution)
        checksum = sha256((directory / "map.pgm").read_bytes()).hexdigest()
        if checksum != expected:
            raise SystemExit(f"Frozen CTS map checksum mismatch for {name}/{variant}")
        maps[(name, variant)] = read_map(directory / "map.yaml")
    executable = native_executable()
    summary = dict(code=subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip(),
                   source_sha256=subprocess.check_output(["python3", root / "scripts/source_fingerprint.py", root],
                                                         text=True).strip(),
                   map_checksums={f"{name}/{variant}": checksum for (name, variant), (checksum, _) in layouts.items()},
                   transport_only=args.transport_only, results=[])
    summary.update(development_fields(), test_type="offline", started_at=datetime.now().astimezone().isoformat(),
                   branch=subprocess.check_output(["git", "-C", str(root), "branch", "--show-current"],
                                                  text=True).strip() or None,
                   git_dirty=bool(subprocess.check_output(["git", "-C", str(root), "status", "--porcelain"])),
                   speed_profile=args.speed_profile, command=shlex.join(sys.argv),
                   machine_info={"architecture": platform.machine()})
    if len(layouts) == 1:
        summary["map_sha256"] = next(iter(layouts.values()))[0]
    save(out / "summary.json", summary)
    for case_id in ids:
        config = configs[case_id]
        scene = load_experiment_scene(config)
        grid = maps[(scene.name, scene.variant)]
        try:
            row = run_case(config, scene, grid, executable, out / case_id, transport_only=args.transport_only)
        except (RuntimeError, ValueError, OSError) as error:
            row = dict(case=case_id, status="failed", reason=str(error))
        row.setdefault("planner_backend", config["planner_backend"])
        row.update(scenario=scene.name, scene_variant=scene.variant, map_sha256=cases[case_id]["map_sha256"],
                   speed_profile=config["speed_profile"],
                   solve_budget_s=config["planner_overrides"]["solve_budget_s"],
                   cargo_start_xy_deg=cases[case_id]["start"], cargo_goal_xy_deg=cases[case_id]["goal"])
        summary["results"].append(row)
        save(out / "summary.json", summary)
        print(json.dumps(row, ensure_ascii=False, allow_nan=False), flush=True)
    summary["finished_at"] = datetime.now().astimezone().isoformat()
    save(out / "summary.json", summary)
    print(f"Offline results: {out / 'summary.json'}")
    return 0 if all(row["status"] == "passed" for row in summary["results"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())

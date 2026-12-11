#!/usr/bin/env python3
"""Replay the three strategies on the assembly-only experiments of Chapter 3."""

import argparse
from collections import Counter
from datetime import datetime
import gzip
from hashlib import sha256
from itertools import permutations
import json
from math import isclose, radians
from pathlib import Path
import subprocess

from fwis_bringup.assembly_plan import native_executable, plan_assembly
from fwis_bringup.cts_cases import cargo_reference, case_poses, load_cases
from fwis_bringup.experiment_log import development_fields, read_config
from ranger_mini_gz.scene_generator import load_scene, read_map, write_map
from ranger_mini_gz.scene_geometry import local_pose


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "ros2_ws/src/fwis_bringup/config"
SCENARIOS = {"INDOOR": "factory_indoor_01", "YARD": "paper_yard"}
STRATEGIES = ("full", "hungarian", "lazy")
PARALLEL_RUNS = (
    ("PARALLEL_NORTH", "20261206_000923_1m4rgu"),
    ("PARALLEL_WEST", "20261206_001256_TJVRGl"),
    ("PARALLEL_YARD", "20261206_001559_M3DjId"),
)
WIDE_STARTS = ((17.80, 21.90, 0), (17.80, 20.70, 0), (17.80, 19.50, 0))
WIDE_DOCK = (21.80, 20.70, 0)
CONTROLLED = {
    "C1": ("INDOOR", WIDE_STARTS, WIDE_DOCK),
    "C2": ("INDOOR", ((17.80, 21.45, 0), WIDE_STARTS[1], (17.80, 19.95, 0)), WIDE_DOCK),
    "C3": ("INDOOR", ((16.90, 21.90, 0), WIDE_STARTS[1], (18.70, 19.50, 0)), WIDE_DOCK),
    "C4": ("INDOOR", (WIDE_STARTS[0], (17.80, 20.70, 45), WIDE_STARTS[2]), WIDE_DOCK),
    "C5": ("INDOOR", ((12.60, 22.20, -90), (22.70, 21.80, 180), (19.90, 18.55, 90)), (17.00, 21.80, 0)),
    "C6": ("YARD", ((13.80, 22.50, 0), (17.10, 23.30, 90), (21.50, 22.30, 180)), (17.10, 29.75, -90)),
}


def write_json(path, data):
    temporary = path.with_suffix(path.suffix + ".partial")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def pose_radians(pose):
    return (*pose[:2], radians(pose[2]))


def fixture(group, case, scenario, start, starts, digest, **extra):
    return dict(group=group, case=case, scenario=scenario, scene_variant="paper_cts",
                reference=start, vehicle_starts=starts, map_sha256=digest, **extra)


def make_fixtures(output):
    cases = load_cases(CONFIG)
    scenes = {name: load_scene(name, "paper_cts") for name in SCENARIOS.values()}
    hashes = {}
    for case in cases.values():
        if case["suite"] == "paper":
            hashes[case["scenario"]] = case["map_sha256"]
    fixtures = []
    for case, archived_id in PARALLEL_RUNS:
        path = ROOT / "reports/runs" / archived_id
        manifest = read_config(path / "experiment.json")
        with gzip.open(path / "trajectories/assembly_1.json.gz", "rt") as stream:
            assembly = json.load(stream)
        scenario = manifest["scenario"]
        starts = [assembly["tracks"][str(i)]["start"] for i in scenes[scenario].vehicle_ids]
        if manifest["map_sha256"] != hashes[scenario]:
            raise ValueError(f"{archived_id}: map differs from the frozen paper scene")
        fixtures.append(fixture("parallel", case, scenario, assembly["reference"], starts,
                                hashes[scenario], original_run=archived_id))
    for name, case in cases.items():
        if case["suite"] == "paper":
            scenario = case["scenario"]
            scene = scenes[scenario]
            ref = cargo_reference(case_poses(case)["start"], scene.cargo.offset)
            fixtures.append(fixture("distributed", name, scenario, ref, scene.assembly_starts, hashes[scenario]))
    for name, (scene_key, starts, ref) in CONTROLLED.items():
        scenario = SCENARIOS[scene_key]
        fixtures.append(fixture("controlled", name, scenario, pose_radians(ref),
                                [pose_radians(pose) for pose in starts], hashes[scenario]))
    fixture_dir = output / "fixtures"
    fixture_dir.mkdir(parents=True, exist_ok=True)
    for row in fixtures:
        path = fixture_dir / (row["case"] + ".json")
        if path.exists() and json.loads(json.dumps(row)) != json.loads(path.read_text()):
            raise ValueError(f"{path}: frozen fixture differs")
        write_json(path, row)
    grids = {}
    for scenario, scene in scenes.items():
        directory = output / "maps" / scenario
        directory.mkdir(parents=True, exist_ok=True)
        write_map(scene, directory, "map", scene.resolution)
        if sha256((directory / "map.pgm").read_bytes()).hexdigest() != hashes[scenario]:
            raise ValueError(f"{scenario}: generated map differs from the frozen paper scene")
        grids[scenario] = read_map(directory / "map.yaml")
    return fixtures, scenes, grids


def nominal_sum(matrix, assignment):
    values = [matrix[i][dock - 1] for i, dock in enumerate(assignment)]
    return None if None in values else sum(values)


def verify(assembly, strategy, ids):
    if strategy == "hungarian":
        matrix = assembly["static_cost_s"]
        selected = assembly.get("static_assignment")
        possible = [value for p in permutations(range(1, 4)) if (value := nominal_sum(matrix, p)) is not None]
        assert bool(possible) == bool(selected), (matrix, selected)
        if selected:
            assert isclose(nominal_sum(matrix, selected), min(possible), abs_tol=1e-8), (matrix, selected)
        assert assembly["distinct_assignments_evaluated"] <= 1
    if assembly["status"] == "passed":
        assert len(assembly["pair_checks"]) == 3 and all(x["passed"] for x in assembly["pair_checks"])
        assert sorted(assembly["assignment"].values()) == [1, 2, 3]
        makespan = max(assembly["tracks"][i]["duration_s"] + assembly["delays"][i] for i in ids)
        assert isclose(assembly["duration_s"], makespan, abs_tol=1e-7)
        if strategy == "hungarian":
            assert list(assembly["assignment"].values()) == assembly["static_assignment"]


def summary_row(fix, strategy, repeat, assembly):
    keys = ("status", "reason", "wall_s", "native_search_wall_s", "dock_pair_queries",
            "route_search_calls", "schedule_calls", "distinct_assignments_evaluated", "weighted_wait_s",
            "duration_s", "assignment", "static_assignment", "static_cost_s", "delays", "motion_extensions_s",
            "assignment_policy", "planning_stages_s")
    row = {key: assembly[key] for key in keys if key in assembly}
    row.update(case=fix["case"], group=fix["group"], scenario=fix["scenario"],
               map_sha256=fix["map_sha256"], strategy=strategy, repeat=repeat)
    row["reason_counts"] = dict(Counter(record.get("reason") for record in assembly["evidence"] if record.get("reason")))
    if assembly["status"] == "passed":
        row["plan_gap_bound_m"] = min(c["min_separating_gap_m"] for c in assembly["pair_checks"])
        row["planned_timing"] = {
            i: dict(nominal_s=track["duration_s"] - track.get("added_motion_time_s", 0.),
                    wait_s=track["delay_s"], extension_s=track.get("added_motion_time_s", 0.),
                    arrival_s=track["duration_s"] + track["delay_s"], length_m=track["length_m"])
            for i, track in assembly["tracks"].items()}
    return row


def archive_path(args, fix, strategy, repeat):
    return args.output / "offline" / fix["case"] / strategy / str(repeat)


def one_run(args, fix, scenes, grids, base, executable, strategy, repeat):
    path = archive_path(args, fix, strategy, repeat)
    row_path = path / "metrics.json"
    if row_path.exists():
        return json.loads(row_path.read_text())
    path.mkdir(parents=True, exist_ok=True)
    scene = scenes[fix["scenario"]]
    starts = dict(zip(scene.vehicle_ids, fix["vehicle_starts"], strict=True))
    center = local_pose(fix["reference"], scene.cargo.offset)
    assembly = plan_assembly(scene, grids[fix["scenario"]], center, starts=starts, profile=base["speed_profile"],
                             overrides=base["assembly_planner_overrides"], executable=executable, strategy=strategy)
    temporary = path / "assembly.json.gz.partial"
    with gzip.open(temporary, "wt", encoding="utf-8") as stream:
        json.dump(assembly, stream, allow_nan=False, separators=(",", ":"))
    temporary.replace(path / "assembly.json.gz")
    verify(assembly, strategy, scene.vehicle_ids)
    row = summary_row(fix, strategy, repeat, assembly)
    write_json(row_path, row)
    print(f'{fix["case"]:15} {strategy:9} {repeat} {row["status"]:8} {row["wall_s"]:.2f} s '
          f'pairs={row.get("dock_pair_queries")} plan={row.get("duration_s", "-")}', flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--case", action="append")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--prepare", action="store_true")
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    fixtures, scenes, grids = make_fixtures(args.output)
    del scenes, grids
    if args.case:
        available = {fix["case"]: fix for fix in fixtures}
        fixtures = [available[name] for name in args.case]
    if args.prepare:
        return
    executable = native_executable()
    core = executable.parents[1] / "libfwis_hybrid_joint.so"
    base = read_config(ROOT / "reports/runs/20261206_001256_TJVRGl/resolved_config.yaml")
    provenance = dict(git_commit=subprocess.check_output(["git", "-C", ROOT, "rev-parse", "HEAD"], text=True).strip(),
                      branch=subprocess.check_output(["git", "-C", ROOT, "branch", "--show-current"], text=True).strip(),
                      executable_sha256=sha256(executable.read_bytes()).hexdigest(),
                      core_sha256=sha256(core.read_bytes()).hexdigest(), speed_profile=base["speed_profile"],
                      assembly_planner_overrides=base["assembly_planner_overrides"], **development_fields())
    manifest = args.output / "offline_protocol.json"
    if manifest.exists() and json.loads(manifest.read_text()) != provenance:
        raise ValueError("Offline results in this folder belong to a different solver or test profile")
    write_json(manifest, provenance)
    fixtures.sort(key=lambda fix: fix["case"] != "C6")
    # Rotate method order across repetitions. Only one experiment uses the CPU allocation at a time.
    rows = []
    for offset, fix in enumerate(fixtures):
        scene = load_scene(fix["scenario"], fix["scene_variant"])
        map_path = args.output / "maps" / fix["scenario"] / "map.yaml"
        for repeat in range(1, args.repeats + 1):
            rotation = (offset + repeat - 1) % len(STRATEGIES)
            for strategy in STRATEGIES[rotation:] + STRATEGIES[:rotation]:
                rows.append(one_run(args, fix, {scene.name: scene}, {scene.name: read_map(map_path)},
                                    base, executable, strategy, repeat))
    write_json(args.output / "offline_summary.json", {**provenance, "finished_at": datetime.now().astimezone().isoformat(),
                                                     "results": rows})


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Summarize the assembly trials without mixing planned and measured recording clocks."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from shutil import copyfile
from statistics import median

import yaml


METHODS = ("full", "hungarian", "lazy")
METHOD_LABELS = dict(zip(METHODS, ("全候选", "静态匈牙利", "按需分配"), strict=True))
GROUPS = ("distributed", "parallel", "controlled")
CASE_METRICS = ("wall_s", "dock_pair_queries", "route_search_calls", "distinct_assignments_evaluated",
                "schedule_calls", "duration_s", "plan_gap_bound_m", "max_wait_s", "max_extension_s")


def measure(rows, key):
    values = [row[key] for row in rows if row.get(key) is not None]
    return median(values) if values else None


def group_run(raw):
    by_case = {}
    for row in raw["results"]:
        by_case.setdefault(row["case"], {}).setdefault(row["strategy"], []).append(row)
        row["max_wait_s"] = max(row.get("delays", {}).values(), default=0.) if "delays" in row else None
        row["max_extension_s"] = max(row.get("motion_extensions_s", {}).values(), default=0.) if "delays" in row else None
    return by_case


def summarize(by_case):
    result = {}
    for case, methods in by_case.items():
        result[case] = {}
        for method, rows in methods.items():
            passed = [r for r in rows if r["status"] == "passed"]
            stats = {key: measure(rows, key) for key in CASE_METRICS}
            stats.update(group=rows[0]["group"], scenario=rows[0]["scenario"], trials=len(rows), passed=len(passed),
                         failures=dict(Counter(row["reason"] for row in rows if row not in passed)))
            if passed:
                target = stats["duration_s"]
                chosen = min(passed, key=lambda row: abs(row["duration_s"] - target))
            else:
                chosen = rows[0]
            stats["representative_repeat"] = chosen["repeat"]
            stats["assignment"] = chosen.get("assignment") or chosen.get("static_assignment")
            stats["assignment_policy"] = chosen.get("assignment_policy")
            stats["static_cost_s"] = chosen.get("static_cost_s")
            result[case][method] = stats
    return result


def aggregate(cases, groups):
    selected = [m for m in cases.values() if next(iter(m.values()))["group"] in groups]
    common = [m for m in selected if all(m[k]["passed"] == m[k]["trials"] for k in METHODS)]
    total = {}
    for method in METHODS:
        values = [m[method] for m in selected]
        total[method] = dict(trials=sum(m["trials"] for m in values), passes=sum(m["passed"] for m in values),
                             passed_all=sum(m["passed"] == m["trials"] for m in values),
                             wall_s=sum(m["wall_s"] for m in values),
                             dock_pair_queries=sum(m["dock_pair_queries"] for m in values),
                             route_search_calls=sum(m["route_search_calls"] for m in values),
                             distinct_assignments_evaluated=sum(m["distinct_assignments_evaluated"] for m in values),
                             schedule_calls=sum(m["schedule_calls"] for m in values),
                             common_plan_s=sum(m[method]["duration_s"] for m in common),
                             completed_plans_s=sum(m["duration_s"] for m in values if m["duration_s"] is not None))
    return dict(case_count=len(selected), common_case_count=len(common), methods=total)


def closed_runs(folder):
    rows = {}
    for line in (folder / "closed_runs.log").read_text().splitlines():
        if not line.startswith("END "):
            continue
        _, case, strategy, archive, *_ = line.split()
        path = Path(archive)
        with (path / "result.yaml").open() as stream:
            raw = yaml.safe_load(stream)
        config = yaml.safe_load((path / "resolved_config.yaml").read_text())
        ms = raw.get("assembly_vehicle_timing_s", {})
        completed = raw["status"] == "passed" and raw.get("docked") == 3 and len(ms) == 3
        row = dict(case=case, method=strategy, run_id=path.name, status=raw["status"], reason=raw["reason"],
                   plan_status=raw.get("assembly_status"), planned_s=raw.get("assembly_duration_s"),
                   plan_wall_s=raw.get("assembly_elapsed_s"), assignment=raw.get("dock_assignment"),
                   gazebo_gui=config["gazebo_gui"], rviz_gui=config["rviz_gui"], timing=ms)
        if completed:
            row["actual_s"] = max(t["docked_s"] for t in ms.values())
            row["min_footprint_gap_m"] = raw["assembly_min_vehicle_footprint_gap_m"]
            assert (path / "metrics/assembly_motion.jsonl.gz").exists()
        rows[(case, strategy)] = row
    return list(rows.values())


def history_batches(history, folder, meta, cases):
    for method in METHODS:
        batch = history / f"20261206_assembly_paper_{method}"
        batch.mkdir(exist_ok=True)
        rows = []
        maps = batch / "maps"
        for case, metrics in cases.items():
            m = metrics[method]
            fixture = json.loads((folder / "fixtures" / f"{case}.json").read_text())
            trial = batch / case
            trial.mkdir(exist_ok=True)
            plan = folder / "offline" / case / method / str(m["representative_repeat"]) / "assembly.json.gz"
            copyfile(plan, trial / "assembly.json.gz")
            scenario = fixture["scenario"]
            where = maps / scenario / fixture["scene_variant"]
            where.mkdir(parents=True, exist_ok=True)
            for file in ("map.pgm", "map.yaml"):
                if not (where / file).exists():
                    copyfile(folder / "maps" / scenario / file, where / file)
            scene = dict(assembly_starts=fixture["vehicle_starts"],
                         cargo=dict(size_m=[1.95, 2.70], center_offset=[.50, .0]),
                         formation_offsets_m=[[0., -1.], [1., 0.], [0., 1.]])
            (trial / "scene_meta.yaml").write_text(yaml.safe_dump(scene, sort_keys=False))
            config = dict(start=fixture["reference"], assembly=True, assembly_strategy=method,
                          assembly_planner_overrides=meta["assembly_planner_overrides"])
            row = dict(case=case, status="passed" if m["passed"] else "failed",
                       reason=next(iter(m["failures"]), "assembly_certified"),
                       scenario=scenario, scene_variant=fixture["scene_variant"], map_sha256=fixture["map_sha256"],
                       planner_backend=f"assembly_{method}", assembly_status="passed" if m["passed"] else "failed",
                       assembly_s=m["wall_s"], assembly_duration_s=m["duration_s"],
                       assembly_strategy=method, replay_repeat=m["representative_repeat"], assembly_config=config)
            rows.append(row)
        (batch / "summary.json").write_text(json.dumps(
            dict(batch_id=batch.name, test_type="offline", started_at=meta["finished_at"],
                 branch=meta["branch"], git_commit=meta["git_commit"], build_sha256=meta["core_sha256"],
                 optimization_title=f"第三章集结调度对照 / {METHOD_LABELS[method]}",
                 optimization_summary="每工况三次。统计用中位数，轨迹显示最接近中位数的一次。",
                 speed_profile=meta["speed_profile"], results=rows), ensure_ascii=False, indent=2) + "\n")


def csv_report(path, cases):
    fields = ("case", "method", "group", "scenario", "passed", "trials", *CASE_METRICS, "assignment",
              "assignment_policy", "representative_repeat", "failures")
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        out = csv.DictWriter(stream, fields)
        out.writeheader()
        for case, methods in cases.items():
            for method, stats in methods.items():
                data = {k: stats[k] for k in fields if k in stats}
                data["assignment"] = json.dumps(data["assignment"], ensure_ascii=False)
                out.writerow(dict(data, case=case, method=method))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("experiment", type=Path)
    cli.add_argument("--history", type=Path)
    args = cli.parse_args()
    result = json.loads((args.experiment / "offline_summary.json").read_text())
    by_case = group_run(result)
    if len(by_case) != 21 or any(set(m) != set(METHODS) or any(len(r) != 3 for r in m.values())
                                  for m in by_case.values()):
        raise ValueError("A complete result requires 21 cases × 3 methods × 3 repetitions")
    cases = summarize(by_case)
    groups = {group: aggregate(cases, (group,)) for group in GROUPS}
    data = dict(offline_total=aggregate(cases, GROUPS), offline_groups=groups, offline_cases=cases,
                closed_loop=closed_runs(args.experiment))
    (args.experiment / "report.json").write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    csv_report(args.experiment / "case-metrics.csv", cases)
    if args.history:
        history_batches(args.history, args.experiment, result, cases)


if __name__ == "__main__":
    main()

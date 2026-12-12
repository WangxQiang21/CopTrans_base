"""Index CopTrans run receipts without reading trajectories or telemetry."""
from dataclasses import dataclass
from datetime import datetime
from hashlib import blake2s
import json
from math import isfinite
from pathlib import Path
import re
import tempfile

import yaml


PROJECT = Path(__file__).resolve().parents[2]
CONFIG = PROJECT / "ros2_ws/src/fwis_bringup/config"
NOTE_FILE = "development_notes.json"
STATUS = {
    "passed": "passed", "success": "passed", "failed": "failed",
    "launch_failed": "failed", "stopped": "failed", "rejected": "failed",
    "no_solution": "failed", "certification_failed": "failed",
    "timed_out": "timed_out", "timeout": "timed_out", "cancelled": "cancelled",
    "started": "running", "running": "running",
}
SMALL = 8 * 1024 * 1024


def mapping(value):
    return value if isinstance(value, dict) else {}


def number(value):
    return value if type(value) in (int, float) and isfinite(value) else None


def first(*values):
    return next((value for value in values if value is not None and value != ""), None)


def extremum(sequence, fn):
    return fn((value for value in sequence if number(value) is not None), default=None)


def read_small(path):
    with path.open("rb") as stream:
        data = stream.read(SMALL + 1)
    if len(data) > SMALL:
        raise ValueError(f"{path.name} 超过摘要文件大小限制")
    return data.decode("utf-8-sig")


def read_object(path):
    raw = read_small(path)
    data = json.loads(raw) if path.suffix == ".json" or raw.lstrip().startswith("{") else yaml.load(
        raw, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    if not isinstance(data, dict):
        raise ValueError(f"{path.name} 顶层应为对象")
    return data


def within(base, name):
    """Confine archive references, including symlinks, to the selected directory."""
    reference = Path(name)
    if reference.is_absolute() or ".." in reference.parts:
        return None
    try:
        path = (base / reference).resolve()
        if path.is_relative_to(base.resolve()) and path.is_file():
            return path
    except (OSError, RuntimeError):
        pass
    return None


def stamp(value, name):
    if isinstance(value, datetime):
        return value.isoformat(), "archive"
    if isinstance(value, str):
        try:
            return datetime.fromisoformat(value).isoformat(), "archive"
        except ValueError:
            pass
    try:
        return datetime.strptime(name[:15], "%Y%m%d_%H%M%S").astimezone().isoformat(), "directory"
    except ValueError:
        return None, None


def paper_cases():
    result = []
    for area, scene in read_object(CONFIG / "cts_paper_routes.yaml").items():
        for station in scene["starts"]:
            for tail in (f"{station}_E", f"E_{station}"):
                result.append(dict(id=f"{area}_{tail}", area=area, task="multi", scenario=scene["scenario"],
                                   variant=scene["scene_variant"], direction=tail.replace("_", " → ")))
    for scene, title in read_object(CONFIG / "blade_paper_routes.yaml").items():
        result.append(dict(id=scene, area=title, task="double", scenario=scene, variant=None))
    v41 = CONFIG / "cts_paper_v41_routes.yaml"
    if v41.is_file():
        for case_id, case in read_object(v41).items():
            result.append(dict(id=case_id, area=case["name"], task="multi", scenario=case["scenario"],
                               variant="default", suite="v41"))
    return result


def loop_metrics(raw):
    metrics = mapping(raw.get("metrics"))
    if metrics.get("actual_samples") == 0:
        metrics = {}
    vehicles = mapping(metrics.get("vehicles"))
    clearance = metrics.get("min_environment_clearance")
    if isinstance(clearance, dict):
        clearance = extremum((mapping(row).get("m") for row in clearance.values()), min)
    return {
        "planner_s": number(raw.get("planner_wall_s")),
        "first_certified_s": number(raw.get("first_certified_s")),
        "assembly_s": number(raw.get("assembly_elapsed_s")),
        "plan_s": number(raw.get("plan_duration_s")),
        "execution_s": number(raw.get("transport_execution_sim_s")),
        "spacing_m": number(metrics.get("max_pairwise_spacing_error_m")),
        "mount_m": number(metrics.get("max_mount_error_m")),
        "body_gap_m": number(metrics.get("min_vehicle_footprint_gap_m")),
        "center_gap_m": number(metrics.get("min_vehicle_center_gap_m")),
        "clearance_m": number(clearance),
        "terminal_m": number(first(metrics.get("terminal_formation_position_error_m"),
                                   metrics.get("requested_goal_position_error_m"),
                                   extremum((mapping(v).get("terminal_position_error_m") for v in vehicles.values()), max))),
        "terminal_deg": number(first(metrics.get("terminal_formation_yaw_error_deg"),
                                     metrics.get("requested_goal_yaw_error_deg"),
                                     extremum((mapping(v).get("terminal_yaw_error_deg") for v in vehicles.values()), max))),
        "rmse_m": extremum((mapping(v).get("position_rmse_m") for v in vehicles.values()), max),
        "start_skew_s": number(metrics.get("start_skew_s")),
        "mode_sequence": raw.get("plan_mode_sequence"),
        "switches": number(raw.get("plan_mode_switches")),
        "prepare_s": number(raw.get("prepare_s")),
    }


def offline_metrics(raw):
    cruise = mapping(raw.get("transport_cruise"))
    return dict.fromkeys(loop_metrics({})) | {
        "planner_s": number(first(raw.get("transport_s"), raw.get("wall_s"))),
        "first_certified_s": number(raw.get("first_certified_s")),
        "assembly_s": number(raw.get("assembly_s")),
        "plan_s": number(first(raw.get("transport_duration_s"), raw.get("planned_duration_s"), raw.get("duration_s"))),
        "mode_sequence": first(raw.get("mode_sequence"), cruise.get("mode_sequence")),
        "switches": number(cruise.get("switches")),
        "prepare_s": number(cruise.get("prepare_s")),
    }


@dataclass
class Run:
    folder: Path
    batch_folder: Path
    record: dict
    config: dict
    manifest: dict
    raw: dict
    warnings: list

    def file(self, *names, batch=False):
        base = self.batch_folder if batch else self.folder
        for name in names:
            if isinstance(name, str) and (path := within(base, name)):
                return path
        return None


def paper_batch_id(folder):
    if folder.name == "sensitivity" and (folder.parent / "protocol.json").is_file():
        return folder.parent.name + "/sensitivity"
    return folder.name


class ArchiveIndex:
    def __init__(self, roots):
        self.roots = tuple(dict.fromkeys(path.expanduser().resolve() for path in roots))
        self.cases = paper_cases()
        self.runs = {}
        self.warnings = []

    def scan(self):
        runs, warnings = {}, []
        visited = set()

        def walk(folder, root, depth):
            if folder in visited:
                return
            visited.add(folder)
            try:
                names = {p.name for p in folder.iterdir()}
            except OSError as error:
                warnings.append(f"{folder} · {error.strerror}")
                return
            errors = []
            if "protocol.json" in names:
                protocol = self.load(folder, "protocol.json", errors)
                for trial in self.thesis_trials(folder, root, protocol):
                    runs[trial.record["id"]] = trial
                if protocol.get("study") == "single_planner_upgrade" and within(folder,"sensitivity/protocol.json"):
                    walk(folder / "sensitivity",root,depth+1)
                return
            if names & {"experiment.json", "result.yaml", "resolved_config.yaml"}:
                run = self.loop(folder, root, errors)
                runs[run.record["id"]] = run
                return
            if "summary.json" in names:
                summary = self.load(folder, "summary.json", errors)
                rows = summary.get("results")
                if isinstance(rows, list) and ("transport_only" in summary or summary.get("test_type") == "offline"):
                    for record in rows:
                        if not isinstance(record, dict):
                            continue
                        name = record.get("case")
                        if not isinstance(name, str) or not re.fullmatch(r"[\w.+-]{1,100}", name):
                            continue
                        trial = (folder / name).resolve()
                        if not trial.is_relative_to(folder):
                            continue
                        run = self.offline(trial, folder, root, summary, record, errors.copy())
                        runs[run.record["id"]] = run
                    return
            if "offline.json" in names:
                raw = self.load(folder, "offline.json", errors)
                if raw.get("scene") or folder.name.startswith("blade_"):
                    run = self.blade(folder, root, raw, errors, None)
                    runs[run.record["id"]] = run
                    for name in sorted(names):
                        trial = folder / name
                        if name.startswith("gazebo_") and not trial.is_symlink() and trial.is_dir():
                            run = self.blade(trial, root, raw, errors.copy(), folder)
                            runs[run.record["id"]] = run
                    return
            warnings.extend(f"{folder} · {item}" for item in errors)
            if depth < 3:
                for child in sorted(folder.iterdir()):
                    if (child.name.startswith(".") or child.is_symlink() or not child.is_dir()
                        or child.name in {"bag", "scene", "maps", "metrics", "trajectories", "ros", "screenshots"}):
                        continue
                    walk(child, root, depth + 1)

        for root in self.roots:
            walk(root, root, 0)
        self.runs, self.warnings = runs, warnings

    def thesis_trials(self, batch, root, protocol):
        sections = ("single", "assembly", "planning") if protocol.get("schema")=="thesis-v2.1/1" else ("assembly", "planning")
        for section in sections:
            for case, variant in mapping(protocol.get("cases")).get(section, []):
                if not all(isinstance(s, str) and re.fullmatch(r"[A-Za-z0-9_-]+", s) for s in (case, variant)):
                    continue
                receipt = within(batch, f"{section}/{case}/{variant}/result.json")
                if not receipt:
                    continue
                folder, warnings = receipt.parent, []
                row = self.load(folder, receipt.name, warnings)
                manifest = dict(started_at=protocol.get("started_at"), build_sha256=protocol.get("build"),
                                git_commit=mapping(protocol.get("baselines")).get(variant, protocol.get("commit")),
                                case_id=case, task="single" if section=="single" else "multi",
                                scenario=row.get("map"), planner_backend=variant)
                config = dict(assembly_only=section=="assembly", assembly_strategy=variant if section=="assembly" else None)
                metrics = offline_metrics({})
                if section in ("single", "planning"):
                    artifact = row.get("artifact")
                    if isinstance(artifact, str):
                        filename = "single.json.gz" if section=="single" else "transport.json.gz"
                        model = within(batch, artifact + "/" + filename)
                        if model and model.is_relative_to(folder):
                            manifest["model_artifact"] = str(model.relative_to(folder))
                    manifest["transport_only"] = section=="planning"
                    clock="solve_wall_s" if section=="single" and "solve_wall_s" in row else "planning_s"
                    metrics.update(planner_s=number(row.get(clock)), plan_s=number(row.get("planned_s")),
                                   switches=number(row.get("switches")))
                else:
                    metrics["assembly_s"] = number(row.get("planning_s"))
                run = self.base(folder, batch, root, manifest, row, config, {}, "offline", metrics, warnings)
                if section=="single" and protocol.get("single_labels"):
                    run.record["planner"] = mapping(protocol["single_labels"]).get(variant,variant)
                run.record.update(paper_batch=paper_batch_id(batch), paper_section=section, paper_variant=variant,
                                  vehicle_count=row.get("vehicle_count") or len(row.get("vehicle_starts", [])) or None)
                yield run

    @staticmethod
    def load(folder, name, warnings):
        path = within(folder, name)
        if path is None:
            return {}
        try:
            return read_object(path)
        except (OSError, ValueError, yaml.YAMLError, RecursionError) as error:
            warnings.append(f"{name} 无法读取（{type(error).__name__}）")
            return {}

    def base(self, folder, batch_folder, root, manifest, raw, config, notes, kind, metrics, warnings):
        batch_name = batch_folder.name
        date, date_source = stamp(manifest.get("started_at"), batch_name)
        finished, _ = stamp(manifest.get("finished_at"), "")
        original = first(raw.get("status"), manifest.get("status"))
        case = first(raw.get("case"), raw.get("cts_case"), manifest.get("case_id"), config.get("cts_case"))
        control = first(raw.get("effective_transport_control"),
                        mapping(raw.get("tracking")).get("effective_transport_control"),
                        raw.get("transport_control"), config.get("transport_control"), notes.get("transport_control"))
        record = dict(
            id=blake2s(str(folder).encode(), digest_size=12).hexdigest(),
            experiment_id=folder.name, batch_id=manifest.get("batch_id"),
            started_at=date, time_source=date_source, finished_at=finished,
            branch=first(manifest.get("branch"), manifest.get("git_branch")),
            commit=first(manifest.get("git_commit"), manifest.get("code")),
            git_dirty=manifest.get("git_dirty"),
            build_sha256=first(manifest.get("build_sha256"), manifest.get("source_sha256")),
            title=notes.get("optimization_title", manifest.get("optimization_title")) or None,
            summary=notes.get("optimization_summary", manifest.get("optimization_summary")) or None,
            comparison_id=manifest.get("comparison_id"), comparison_role=manifest.get("comparison_role"),
            kind=kind, status=STATUS.get(original, "incomplete"), original_status=original,
            reason=first(raw.get("reason"), manifest.get("reason")),
            task=first(raw.get("task"), manifest.get("task"), config.get("task")),
            experiment=first(raw.get("experiment") if isinstance(raw.get("experiment"), str) else None,
                             config.get("experiment")),
            scenario=first(raw.get("scenario"), raw.get("scene"), manifest.get("scenario"), config.get("scenario")),
            variant=first(raw.get("scene_variant"), manifest.get("scene_variant"), config.get("scene_variant")),
            case_id=case, planner=first(raw.get("planner_source"), manifest.get("planner_source"),
                                       raw.get("planner_backend"), manifest.get("planner_backend"),
                                       raw.get("planner"), config.get("planner_backend")),
            controller=first(raw.get("controller"), manifest.get("controller_backend"), config.get("controller_backend")),
            transport_control={"sync": "sec", "sync_ccc": "sccc"}.get(control, control),
            speed_profile=first(raw.get("speed_profile"), manifest.get("speed_profile"), config.get("speed_profile")),
            map_sha256=first(raw.get("map_sha256"), manifest.get("map_sha256")),
            metrics=metrics, warnings=warnings, root=str(root), path=str(folder),
        )
        return Run(folder, batch_folder, record, config, manifest, raw, warnings)

    def loop(self, folder, root, warnings):
        manifest = self.load(folder, "experiment.json", warnings)
        raw = self.load(folder, "result.yaml", warnings)
        config = self.load(folder, "resolved_config.yaml", warnings)
        env = {}
        if path := within(folder, "environment.txt"):
            try:
                env = dict(line.split("=", 1) for line in read_small(path).splitlines() if "=" in line)
            except (OSError, ValueError):
                warnings.append("environment.txt 无法读取")
        manifest = dict(manifest)
        for key, value in (("git_commit", env.get("git_commit")), ("git_dirty", env.get("git_dirty")),
                           ("branch", env.get("git_branch")), ("build_sha256", env.get("coptrans_source_sha256"))):
            if not manifest.get(key) and value:
                manifest[key] = value
        if not raw:
            warnings.append("缺少可读的 result.yaml")
        if not manifest:
            warnings.append("缺少实验清单，部分版本与来源信息未知")
        elif manifest.get("schema", 1) != 1:
            warnings.append(f"实验清单版本 {manifest.get('schema')}，仅显示可识别字段")
        notes = self.load(folder, NOTE_FILE, warnings)
        kind = "closed_loop" if (manifest.get("test_type") == "closed_loop" or config.get("mode") == "sim"
            or config.get("gazebo_gui") is not None
            or any(key in raw for key in ("last_ground_truth_step_m", "controller_status", "admitted"))) else "unknown"
        run = self.base(folder, folder, root, manifest, raw, config, notes, kind,
                        loop_metrics(raw) if kind == "closed_loop" else offline_metrics(raw), warnings)
        if kind == "closed_loop":
            method = mapping(config.get("planner_overrides")).get("single_method")
            if method in ("aos","hybrid_astar_a") and config.get("task")=="single":
                run.record["planner"] = "AOS Planner" if method=="aos" else "Hybrid A*"
            ids = mapping(config.get("transport_task")).get("vehicle_ids")
            if isinstance(ids, list) and ids:
                run.record["vehicle_count"] = len(ids)
            run.record["joint_gui"] = (bool(config["gazebo_gui"] and config["rviz_gui"])
                                       if "gazebo_gui" in config and "rviz_gui" in config else None)
        return run

    def offline(self, folder, batch, root, summary, raw, warnings):
        manifest = dict(summary, batch_id=summary.get("batch_id") or str(batch), task="multi")
        manifest.pop("results", None)
        notes = self.load(batch, NOTE_FILE, warnings)
        config = mapping(raw.get("assembly_config"))
        return self.base(folder, batch, root, manifest, raw, config, notes, "offline", offline_metrics(raw), warnings)

    def blade(self, folder, root, offline, warnings, planned_path):
        raw = self.load(folder, "result.json", warnings) if planned_path else offline
        manifest = dict(offline, task="double", planner_backend=first(offline.get("planner_backend"),
                                                                       offline.get("planner"), "blade"),
                        offline_status=offline.get("status"))
        scenario = first(raw.get("scene"), offline.get("scene"), folder.name)
        if any(case["task"] == "double" and case["id"] == scenario for case in self.cases):
            manifest["case_id"] = scenario
        if planned_path:
            manifest.pop("status", None)
            for key in ("started_at", "finished_at", "git_commit", "git_dirty", "branch", "command",
                        "optimization_title", "optimization_summary", "batch_id", "build_sha256",
                        "comparison_id", "comparison_role"):
                manifest[key] = raw.get(key)
        tracking = mapping(raw.get("tracking"))
        data = offline_metrics(offline)
        modes = {"Ackermann": "A", "Oblique": "O", "Spin": "S"}
        if isinstance(data["mode_sequence"], list):
            sequence = data["mode_sequence"]
            data["mode_sequence"] = "".join(modes[mode] for mode in sequence) if all(mode in modes for mode in sequence) else None
        data["switches"] = number(offline.get("mode_switches"))
        data["body_gap_m"] = number(tracking.get("min_vehicle_footprint_gap_m"))
        data["spacing_m"] = number(tracking.get("max_pairwise_spacing_error_m"))
        if planned_path:
            completed = tracking.get("status") in ("passed", "success") or tracking.get("passed") is True
            data.update(plan_s=number(first(tracking.get("planned_duration_s"), data["plan_s"])),
                        execution_s=number(tracking.get("transport_duration_s")) if completed else None,
                        mount_m=number(tracking.get("maximum_mount_error_m")),
                        clearance_m=number(tracking.get("minimum_observed_clearance_m")),
                        terminal_m=extremum(tracking.get("final_error_m") or [], max))
            if raw and not raw.get("status"):
                # The Gazebo receipt may also contain an independent tracking-certificate failure.
                certificate = mapping(raw.get("certificate") or raw.get("tracking_certificate"))
                passed = first(raw.get("passed"), certificate.get("passed"))
                status = "failed" if passed is False else tracking.get("status")
                raw = dict(raw, status=status, reason=first(certificate.get("reason"), tracking.get("reason")))
        notes = self.load(folder, NOTE_FILE, warnings)
        run = self.base(folder, planned_path or folder.parent, root, manifest, raw, {}, notes,
                        "closed_loop" if planned_path else "offline", data, warnings)
        if not run.record["started_at"]:
            run.record["started_at"], run.record["time_source"] = stamp(None, (planned_path or folder).parent.name)
        run.record["joint_gui"] = bool(raw.get("gazebo_gui_requested") and raw.get("rviz_requested"))
        return run

    def batches(self):
        grouped = {}
        paper = {case["id"]: case for case in self.cases}
        for run in self.runs.values():
            row = run.record
            if row.get("paper_section"):
                continue
            case = paper.get(row["case_id"], {})
            task = case.get("task")
            suite = case.get("suite", "legacy")
            if task is None or task == "double" and row["task"] != "double":
                continue
            explicit = bool(row["batch_id"])
            if task == "double" and not explicit:
                continue
            version = first(row["build_sha256"], row["commit"], row["id"])
            planner = row["planner"] if task == "multi" else task
            if suite == "v41":
                planner = run.config.get("planner_backend") or planner
            key = (row["root"], row["kind"], row["batch_id"], version, row["speed_profile"], planner)
            if suite != "legacy":
                key += (suite,)
            if row["transport_control"]:
                key += (row["transport_control"],)
            if not explicit and row["git_dirty"] in (True, "true") and not row["build_sha256"]:
                key += (row["id"],)
            batch_id = blake2s(repr(key).encode(), digest_size=10).hexdigest()
            batch = grouped.setdefault(batch_id, dict(id=batch_id, explicit=explicit, task=task,
                                                      kind=row["kind"], suite=suite, members={}))
            members = batch["members"]
            previous = self.runs.get(members.get(row["case_id"]))
            if previous is None or (row["started_at"] or "", row["id"]) > (
                    previous.record["started_at"] or "", previous.record["id"]):
                members[row["case_id"]] = row["id"]
        for batch in grouped.values():
            records = [self.runs[key].record for key in batch["members"].values()]
            newest = max(records, key=lambda row: row["started_at"] or "")
            batch.update({key: newest[key] for key in
                          ("branch", "commit", "build_sha256", "started_at", "title", "summary", "speed_profile",
                           "comparison_id", "comparison_role", "transport_control")})
            batch.update(total=len(records), archive_batch_id=newest["batch_id"],
                         label=(newest["batch_id"] or "版本内最近记录").split("/")[-1])
        return sorted(grouped.values(), key=lambda row: row["started_at"] or "", reverse=True)

    def payload(self):
        return dict(roots=[str(p) for p in self.roots], cases=self.cases,
                    runs=sorted((r.record for r in self.runs.values()),
                                key=lambda row: (row["started_at"] or "", row["experiment_id"]), reverse=True),
                    warnings=self.warnings, batches=self.batches())

    def annotate(self, run, title, summary):
        folder = run.batch_folder if run.record["kind"] == "offline" and run.record["task"] == "multi" else run.folder
        content = json.dumps(dict(optimization_title=title, optimization_summary=summary),
                             ensure_ascii=False, indent=2) + "\n"
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=folder, delete=False) as stream:
            stream.write(content)
            temp = Path(stream.name)
        try:
            temp.replace(folder / NOTE_FILE)
        finally:
            temp.unlink(missing_ok=True)
        for item in self.runs.values():
            same_folder = item.folder == folder or (item.record["kind"] == "offline" and item.batch_folder == folder)
            if same_folder:
                item.record.update(title=title or None, summary=summary or None)

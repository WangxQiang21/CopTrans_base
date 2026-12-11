#!/usr/bin/env python3
"""Serve the CopTrans history workspace on this computer."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from math import cos, sin
import os
import re
from pathlib import Path
from secrets import compare_digest, token_urlsafe
from threading import RLock
from urllib.parse import parse_qs, urlsplit

from archive import ArchiveIndex, PROJECT, mapping, number
from evaluation import QUADRATURE, bernstein, cargo_length, phase_counts
from replay import endpoints, map_payload, maps, motion, plan, run_detail, trace, transport_clock


STATIC = Path(__file__).resolve().with_name("static")
ASSETS = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
          "/mtcg": ("mtcg.html", "text/html"), "/mtcg.js": ("mtcg.js", "text/javascript"),
          "/replay.js": ("replay.js", "text/javascript"), "/styles.css": ("styles.css", "text/css")}


def thesis_rows(protocol, stage, cells):
    rows = []
    for case, variant in cells:
        if not all(isinstance(x, str) and re.fullmatch(r"[A-Za-z0-9_-]+", x) for x in (case, variant)):
            raise ValueError("无效的论文用例标识")
        file = protocol.parent / stage / case / variant / "result.json"
        rows.append(json.loads(file.read_text()) if file.is_file() else
                    dict(case=case, variant=variant, status="pending"))
    return rows


def thesis_offline_baseline(settings, protocols):
    spec = mapping(settings.get("offline_baseline"))
    source = next((path for path in protocols if path.parent.name == spec.get("batch")), None)
    if source is None:
        return {}
    pairs = mapping(spec.get("cases"))
    return dict(batch=source.parent.name, build=json.loads(source.read_text())["build"],
                sections={stage: thesis_rows(source, stage, pairs.get(stage, []))
                          for stage in ("assembly", "planning")})


def single_plan_summary(model):
    if model is None or len(model["ids"]) != 1:
        return {}
    phases = model["phases"]
    reverse = [phase for phase in phases if phase["kind"] == "motion" and phase["mode"] == "A" and phase["gear"][0] < 0]
    motion_labels = []
    last_motion, prepare = None, 0.
    ackermann_stops, ackermann_prepare = 0, 0.
    for phase in phases:
        if phase["kind"] == "prepare":
            prepare += phase["duration"]
            continue
        if phase["kind"] != "motion":
            last_motion, prepare = None, 0.
            continue
        if (last_motion is not None and phase["mode"] == last_motion["mode"] == "A"
                and phase["gear"][0] == last_motion["gear"][0]):
            ackermann_stops += 1
            ackermann_prepare += prepare
        last_motion, prepare = phase, 0.
        label = "A 倒" if phase["mode"] == "A" and phase["gear"][0] < 0 else phase["mode"]
        if not motion_labels or motion_labels[-1] != label:
            motion_labels.append(label)
    def metres(selected):
        return cargo_length({"phases": selected}, (0., 0.))

    total = metres(phases)
    forward = metres([p for p in phases if p["kind"] == "motion" and p["mode"] == "A" and p["gear"][0] > 0])
    oblique = metres([p for p in phases if p["kind"] == "motion" and p["mode"] == "O"])
    reverse_m = metres(reverse)
    longitudinal_reverse = reverse_m
    # O fixes chassis yaw independently of its translation. Include any motion
    # toward the rear even when it carries the O label rather than reverse gear A.
    for ph in phases:
        if ph["kind"] != "motion" or ph["mode"] != "O":
            continue
        yaw = ph["heading0"][0]
        for xs, ys, _ in ph["pieces"]:
            derivative = [5.*((b-a)*cos(yaw)+(d-c)*sin(yaw))
                          for a,b,c,d in zip(xs, xs[1:], ys, ys[1:])]
            longitudinal_reverse += sum(weight*max(0., -bernstein(derivative,u)) for u,weight in QUADRATURE)
    return dict(phase_counts(phases), motion_labels=motion_labels, path_m=total,
                same_gear_a_stops=ackermann_stops, same_gear_a_prepare_s=ackermann_prepare,
                longitudinal_reverse_m=longitudinal_reverse,
                forward_ackermann_m=forward, forward_share_pct=100. * forward / total if total else None,
                oblique_m=oblique, reverse_ackermann_s=sum(p["duration"] for p in reverse),
                reverse_ackermann_m=reverse_m)


def single_observed_reverse(run, vehicle):
    """Integrate negative body longitudinal speed during execution of the accepted plan."""
    warnings = []
    events, _ = trace(run, warnings)
    start, elapsed = transport_clock(events)
    if start is None or elapsed is None or elapsed <= 0:
        return {}
    frames, _ = motion(run, warnings)
    end = start + elapsed
    hz = number(run.config.get("replay_hz")) or 10.
    max_gap = max(.25, 3. / hz)
    covered, seconds, distance, longitudinal_reverse = 0., 0., 0., 0.
    for a, b in zip(frames, frames[1:]):
        dt = min(b["t"], end) - max(a["t"], start)
        if dt <= 0:
            continue
        velocity = mapping(a.get("odom")).get(vehicle)
        mode = mapping(a.get("modes")).get(vehicle)
        if velocity is None or mode is None or b["t"] - a["t"] > max_gap:
            continue
        covered += dt
        if mode in ("A", "O") and velocity[0] < -.02:
            longitudinal_reverse -= dt * velocity[0]
            if mode == "A":
                seconds += dt
                distance -= dt * velocity[0]
    if covered + 1e-6 < elapsed:
        return {}
    return dict(actual_reverse_ackermann_s=seconds, actual_reverse_ackermann_m=distance,
                actual_longitudinal_reverse_m=longitudinal_reverse)


def single_conditions(run, request):
    cfg = run.config
    _, _, layout = maps(run)
    return dict(grid_resolution_m=layout.get("resolution"), grid_origin=layout.get("origin"),
                kind="single_planning", scenario=[run.record["scenario"], run.record["variant"]],
                map_sha256=run.record["map_sha256"], **endpoints(run, request),
                geometry=request.get("vehicles"), limits=request.get("limits"),
                speed_profile=run.record["speed_profile"],
                budget_s=mapping(cfg.get("planner_overrides")).get("solve_budget_s"),
                metric_basis="single/native_reference",
                request_settings={k: request.get(k) for k in
                                  ("allow_reverse", "task_duration_cap", "start", "goal", "occupancy")})


def single_rows(protocol, settings, protocols, rows, index):
    available = {path.parent.name: path for path in protocols}
    labels = mapping(settings.get("single_labels"))
    baselines = []
    for variant, source in mapping(settings.get("single_baselines")).items():
        if not re.fullmatch(r"[A-Za-z0-9_-]+", variant):
            continue
        source = mapping(source)
        baseline = available.get(source.get("batch"))
        if baseline is None or baseline == protocol:
            continue
        labels[variant] = source.get("label") or variant
        cells = json.loads(baseline.read_text())["cases"].get("single", [])
        baselines.extend(dict(row, variant=variant, baseline=True, source_batch=baseline.parent.name)
                         for row in thesis_rows(baseline, "single", cells)
                         if row["variant"] == source.get("variant"))

    archives = {run.record["experiment_id"]: run for run in index.runs.values() if run.record["task"] == "single"}
    plans = {}
    def archived_plan(run):
        key = run.record["id"]
        if key not in plans:
            model, _, request, _ = plan(run, [], with_frames=False)
            plans[key] = model, single_conditions(run, request)
        return plans[key]

    for row in rows + baselines:
        run = archives.get(row.get("archive"))
        if run is not None:
            model, row["conditions"] = archived_plan(run)
            for key, value in single_plan_summary(model).items():
                if row.get(key) is None:
                    row[key] = value
            if row["status"] == "passed" and row.get("gui") and run.record.get("joint_gui"):
                row["measurement"] = "closed_loop"
                row["execution_conditions"] = {
                    key: run.config.get(key) for key in
                    ("controller_backend", "controller_algorithm", "controller_limit_overrides", "plant_overrides",
                     "transport_control", "tracking_implementation", "acceptance", "gazebo_gui", "rviz_gui")}
                if model is not None and len(model["ids"]) == 1:
                    row.update(single_observed_reverse(run, model["ids"][0]))
        elif (input_run := archives.get(row.get("conditions_archive"))) is not None:
            _, row["conditions"] = archived_plan(input_run)
        if not row.get("measurement") and row["status"] != "pending":
            row["measurement"] = "archived" if row.get("archive") else "offline"
    return rows + baselines, labels


class HistoryServer(ThreadingHTTPServer):
    def __init__(self, port, roots):
        self.index = ArchiveIndex(roots)
        self.lock = RLock()
        self.loaded = False
        self.token = token_urlsafe(24)
        super().__init__(("127.0.0.1", port), HistoryHandler)

    def catalog(self, refresh=False):
        with self.lock:
            if not self.loaded or refresh:
                self.index.scan()
                self.loaded = True
            return self.index

    @property
    def allowed_hosts(self):
        return (f"127.0.0.1:{self.server_port}", f"localhost:{self.server_port}")


class HistoryHandler(BaseHTTPRequestHandler):
    def log_request(self, code="-", size="-"):
        if str(code) not in ("200", "204"):
            super().log_request(code, size)

    def send(self, content, mime, status=200):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
                         "img-src 'self' data:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(content)

    def json(self, content, status=200):
        self.send(json.dumps(content, ensure_ascii=False, allow_nan=False, default=str).encode(),
                  "application/json; charset=utf-8", status)

    def host_ok(self):
        return self.headers.get("Host") in self.server.allowed_hosts

    def do_GET(self):
        if not self.host_ok():
            self.json({"error": "请从本机地址打开工具"}, 403)
            return
        route = urlsplit(self.path)
        try:
            self.get(route)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (OSError, EOFError, ValueError, TypeError) as error:
            self.json({"error": str(error)}, 422)

    def get(self, route):
        if route.path in ASSETS:
            name, mime = ASSETS[route.path]
            self.send((STATIC / name).read_bytes(), mime + "; charset=utf-8")
            return
        if route.path == "/api/thesis":
            protocols = sorted({path for root in self.server.index.roots
                                for path in root.glob("*/protocol.json")},
                               key=lambda path: path.stat().st_mtime, reverse=True)
            batches = [p.parent.name for p in protocols]
            choice = parse_qs(route.query).get("batch", [None])[0]
            chosen = next((p for p in protocols if choice is None or p.parent.name == choice), None)
            if not chosen:
                self.json(dict(batches=batches, sections={}))
                return
            protocol = json.loads(chosen.read_text())
            sections = {}
            for stage, cells in protocol["cases"].items():
                if stage not in ("single", "assembly", "planning", "control"):
                    continue
                sections[stage] = thesis_rows(chosen, stage, cells)
            selected = chosen.parent/"selection.json"
            field_runs = []
            definitions = protocol.get("field_cases", {})
            labels = {}
            if sections.get("single"):
                sections["single"], labels = single_rows(chosen, protocol, protocols, sections["single"],
                                                        self.server.catalog())
            for run in self.server.catalog().runs.values() if definitions else ():
                record, cfg = run.record, run.config
                fixture = definitions.get(record.get("case_id"))
                timings = run.raw.get("assembly_vehicle_timing_s")
                if (not fixture or not timings or record["kind"] != "closed_loop" or not record.get("joint_gui")
                        or record["build_sha256"] != protocol["build"] or record["map_sha256"] != fixture["map_sha256"]
                        or cfg.get("interactive") or not cfg.get("assembly")
                        or any(cfg.get(k) != v for k, v in fixture["inputs"].items())):
                    continue
                field_runs.append(dict(case=record["case_id"], archive=record["experiment_id"],
                                       source_run=fixture["source_run"], strategy=cfg.get("assembly_strategy"),
                                       status=record["status"], timings=timings))
            self.json(dict(batches=batches, batch=chosen.parent.name, build=protocol["build"],
                           sections=sections, started_at=protocol["started_at"],
                           offline_baseline=thesis_offline_baseline(protocol, protocols),
                           single_labels=labels,
                           field_runs=sorted(field_runs, key=lambda row:(row["case"],row["archive"])),
                           selection=json.loads(selected.read_text()) if selected.exists() else None))
            return
        if route.path == "/api/mtcg":
            archives = sorted({path for root in self.server.index.roots
                               for path in (root.parent / "experiments").glob("*/mtcg-p[0-9]*.json")})
            chosen = parse_qs(route.query).get("report", [None])[0]
            if chosen:
                archives = [p for p in archives if p.parent.name+"/"+p.stem==chosen]
            if not archives:
                self.json({"error": "所选归档目录没有 MTCG 区段实验"}, 404)
            else:
                self.json(json.loads(archives[-1].read_text()))
            return
        if route.path == "/api/index":
            refresh = parse_qs(route.query).get("refresh") == ["1"]
            index = self.server.catalog(refresh)
            self.json(dict(index.payload(), token=self.server.token))
            return
        pieces = route.path.strip("/").split("/")
        if len(pieces) == 3 and pieces[0] == "api":
            _, category, identifier = pieces
            index = self.server.catalog()
            if category in ("run", "map", "metrics"):
                run = index.runs.get(identifier)
                if run is not None:
                    if category in ("run", "metrics"):
                        self.json(run_detail(run, full=category == "run"))
                    else:
                        _, image = map_payload(run)
                        if image:
                            self.send(image, "image/png")
                        else:
                            self.json({"error": "没有归档地图"}, 404)
                    return
            if category == "batch":
                batch = next((one for one in index.batches() if one["id"] == identifier), None)
                if batch is not None:
                    self.json(dict(batch, rows={case: run_detail(index.runs[key], full=False)
                                              for case, key in batch["members"].items()}))
                    return
        self.json({"error": "未找到该记录"}, 404)

    def do_POST(self):
        if not self.host_ok() or self.headers.get("Origin") != f"http://{self.headers['Host']}" or not compare_digest(
            self.headers.get("X-CopTrans-Token", "").encode(), self.server.token.encode()
        ):
            self.json({"error": "请在本地页面内提交备注"}, 403)
            return
        parts = urlsplit(self.path).path.strip("/").split("/")
        if len(parts) != 3 or parts[:2] != ["api", "notes"]:
            self.json({"error": "未找到该记录"}, 404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 32000:
                raise ValueError("备注内容大小无效")
            note = json.loads(self.rfile.read(length))
            title, summary = note.get("title", ""), note.get("summary", "")
            if not isinstance(title, str) or not isinstance(summary, str) or len(title) > 180 or len(summary) > 4000:
                raise ValueError("优化项目最多 180 字，改动摘要最多 4000 字")
            with self.server.lock:
                index = self.server.catalog()
                run = index.runs.get(parts[2])
                if run is None:
                    self.json({"error": "该记录已移出当前目录"}, 404)
                    return
                index.annotate(run, title.strip(), summary.strip())
                self.json({"saved": True})
        except (OSError, AttributeError, ValueError) as error:
            self.json({"error": str(error)}, 422)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, action="append", metavar="DIRECTORY",
                     help="实验根目录，可重复使用以加载多个目录")
    cli.add_argument("--port", type=int, default=8765, help="本地端口，默认 8765")
    args = cli.parse_args()
    roots = args.root or [Path(os.environ.get("COPTRANS_RUN_ROOT") or PROJECT / "reports/runs")]
    if any(not folder.expanduser().is_dir() for folder in roots):
        cli.error("请指定存在的实验归档目录")
    try:
        with HistoryServer(args.port, roots) as server:
            print(f"CopTrans 测试历史  http://127.0.0.1:{server.server_port}", flush=True)
            for directory in server.index.roots:
                print(directory, flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return
    except OSError as error:
        cli.error(str(error))


if __name__ == "__main__":
    main()

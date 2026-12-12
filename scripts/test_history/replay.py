"""Read the archived reference, measured motion and maps on demand."""
from functools import lru_cache
import gzip
import json
from math import ceil
from pathlib import Path
import re
from statistics import median
import struct
from xml.etree import ElementTree
import zlib

import yaml

from archive import PROJECT, extremum, first, mapping, number, read_object, within
from evaluation import KIND, MODE, assembly_evaluation, cargo_length, token, transport_evaluation


DETAIL_LIMIT = 64 * 1024 * 1024


def vector(value, length):
    if isinstance(value, (list, tuple)) and len(value) >= length and all(number(n) is not None for n in value[:length]):
        return list(value[:length])
    return None


def packed(path, limit=DETAIL_LIMIT):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError(f"{path.name} 解压后超出读取上限")
    return data


def read_data(path):
    return json.loads(packed(path))


def source(path):
    return str(path) if path else None


def phase_model(raw):
    request = mapping(raw.get("request"))
    result = mapping(raw.get("result"))
    phases = first(raw.get("phases"), result.get("plan"), raw.get("plan"))
    if not isinstance(phases, list) or not phases or not isinstance(request.get("vehicles"), list):
        return None
    if raw.get("schema") not in (None, "HybridTimedPlan/v2", "HybridTimedPlan/v1"):
        return None
    mounts = [vector(body, 4) for body in request["vehicles"]]
    ids = request.get("vehicle_ids") or list(range(1, len(mounts) + 1))
    if len(ids) != len(mounts) or not mounts or len(set(ids)) != len(ids) or not all(mounts):
        raise ValueError("轨迹模型的车辆或挂点无效")
    normalized = []
    for row in phases:
        duration = number(row.get("duration"))
        mode, kind = token(row.get("mode"), MODE), token(row.get("kind"), KIND)
        gear = vector(row.get("gear"), len(mounts))
        heading0, heading1 = (vector(row.get(key), len(mounts)) for key in ("heading0", "heading1"))
        pieces = [[p.get(k) for k in ("x", "y", "yaw")] if isinstance(p, dict) else p for p in row.get("pieces", [])]
        ramp = row.get("cruise_ramp_fraction", 0)
        if (duration is None or duration <= 0 or not mode or not kind or not pieces or not gear
            or heading0 is None or heading1 is None or ramp not in (0, 1/64, 1/32, 1/16, 1/8)
            or any(not isinstance(p, list) or len(p) != 3 or not all(vector(c, 6) for c in p) for p in pieces)):
            raise ValueError("归档轨迹相位格式无效")
        normalized.append(dict(duration=duration, mode=mode, kind=kind, gear=gear,
                               heading0=heading0, heading1=heading1, pieces=pieces, ramp=ramp))
    return dict(phases=normalized, ids=list(map(str, ids)), mounts=mounts,
                duration=sum(p["duration"] for p in normalized), epoch_ns=raw.get("epoch_ns"))


def cdr_frames(path, multi):
    from fwis_v3_msgs.msg import FormationPlaybackPlan, TimedTrajectory
    from rclpy.serialization import deserialize_message

    message = deserialize_message(packed(path), FormationPlaybackPlan if multi else TimedTrajectory)
    envelope = message.trajectory if multi else None
    tracks = {str(track.vehicle_id): track.points for track in envelope.trajectories} if multi else {"1": message.points}
    if not tracks or not all(tracks.values()):
        raise ValueError("CDR 中没有参考轨迹")

    def time(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def pose(p):
        return [p.x, p.y, p.theta]

    frames = []
    for index, point in enumerate(next(iter(tracks.values()))):
        t = time(point.time_from_start)
        frame = dict(t=t, poses={}, modes={})
        for vehicle, points in tracks.items():
            if index >= len(points) or abs(time(points[index].time_from_start) - t) > 1e-7:
                raise ValueError("CDR 各车参考轨迹没有共同时间轴")
            frame["poses"][vehicle] = pose(points[index].center_pose)
            frame["modes"][vehicle] = token(points[index].mode, MODE)
        if envelope and index < len(envelope.formation_poses):
            frame["cargo"] = pose(envelope.formation_poses[index])
        if not frames or t > frames[-1]["t"]:
            frames.append(frame)
    model = json.loads(message.model_json) if multi and message.model_json else {}
    return frames, model


def plan(run, warnings, *, with_frames=True):
    model_path = run.file(run.manifest.get("model_artifact"), "trajectories/model.json.gz", "trajectories/model.json",
                          "transport.json.gz", "transport.json", "native_model.json")
    if run.record["task"] == "double" and model_path is None:
        model_path = run.file("native_model.json", batch=True)
    raw = {}
    if model_path:
        try:
            raw = read_data(model_path)
            if model := phase_model(raw):
                return model, [], mapping(raw.get("request")), model_path
        except (OSError, ValueError, EOFError, TypeError, AttributeError) as error:
            warnings.append(f"{model_path.name} 无法解析（{type(error).__name__}）")
    if not with_frames:
        return None, [], mapping(raw.get("request")), model_path
    cdr = run.file(run.manifest.get("plan_artifact"), "trajectories/planner.cdr.gz", "trajectories/planner.cdr")
    if cdr and ".cdr" in cdr.suffixes:
        try:
            frames, embedded = cdr_frames(cdr, run.record["task"] == "multi")
            return phase_model(embedded), frames, mapping(embedded.get("request")), cdr
        except ImportError:
            warnings.append("CDR 轨迹需要已安装的 ROS 2 消息类型，请用 bash test --history 启动")
        except (OSError, RuntimeError, ValueError, EOFError, TypeError, AttributeError) as error:
            warnings.append(f"规划消息无法解码（{type(error).__name__}）")
    if run.record["task"] == "double":
        npz = run.file("plan.npz") or run.file("plan.npz", batch=True)
        if npz:
            try:
                return None, npz_frames(npz, planned=True), mapping(raw.get("request")), npz
            except (ImportError, OSError, ValueError, KeyError) as error:
                warnings.append(f"双车计划样本无法读取（{type(error).__name__}）")
    if model_path and not raw.get("result"):
        warnings.append("此版本的解析轨迹不可用")
    return None, [], mapping(raw.get("request")), None


def npz_frames(path, *, planned=False):
    import numpy as np

    if path.stat().st_size > DETAIL_LIMIT:
        raise ValueError("NPZ 文件过大")
    frames = []
    with np.load(path, allow_pickle=False) as data:
        times, poses, cargo = (data[k] for k in ("time", "vehicles", "cargo"))
        modes = data["motion_mode"] if planned and "motion_mode" in data else None
        measured = data["motion_mode"] if not planned and "motion_mode" in data else None
        commands = data["command"] if not planned and "command" in data else None
        if poses.ndim != 3 or poses.shape[0] != len(times) or poses.shape[1] != 2 or len(times) > 400000:
            raise ValueError("双车数据形状不正确")
        for i, t in enumerate(times):
            pose_map = {str(car + 1): vector(pose.tolist(), 3) for car, pose in enumerate(poses[i])}
            if number(float(t)) is None or not any(pose_map.values()) or (frames and t <= frames[-1]["t"]):
                continue
            frame = dict(t=float(t), poses=pose_map, cargo=vector(cargo[i].tolist(), 3))
            if modes is not None:
                frame["modes"] = {car: token(int(modes[i]), MODE) for car in pose_map}
            if measured is not None and measured.ndim == 2 and measured.shape[1] == 2:
                frame["modes"] = {car: token(int(measured[i, int(car) - 1]), MODE) for car in pose_map}
            if commands is not None and commands.ndim == 3 and commands.shape[1] == 2:
                frame["cmd"] = {car: vector(commands[i, int(car) - 1].tolist(), 3) for car in pose_map}
            frames.append(frame)
    return frames


def motion(run, warnings):
    assembly_only = run.config.get("assembly_only")
    file = (run.file("metrics/assembly_motion.jsonl.gz", "metrics/assembly_motion.jsonl") if assembly_only else
            run.file("metrics/motion.jsonl.gz", "metrics/motion.jsonl", "motion.jsonl.gz", "motion.jsonl"))
    if not file:
        npz = run.file("tracking.npz") if run.record["kind"] == "closed_loop" else None
        if npz:
            try:
                return npz_frames(npz), npz
            except (ImportError, OSError, ValueError, KeyError) as error:
                warnings.append(f"双车实测样本无法读取（{type(error).__name__}）")
        return [], None
    frames, skipped = [], 0
    try:
        for line in packed(file).splitlines():
            try:
                row = json.loads(line)
                t = number(row.get("time_s" if assembly_only else "stamp_s"))
                poses = {str(key): pose for key, value in mapping(row.get("poses")).items()
                         if (pose := vector(value, 3))}
                if t is None or not poses or (frames and t <= frames[-1]["t"]):
                    skipped += 1
                    continue
                frames.append(dict(t=t, poses=poses, cargo=vector(row.get("cargo_reference"), 3),
                                   modes={key: token(mode, MODE) for key, mode in mapping(row.get("mode_feedback")).items()},
                                   odom={key: vector(v, 3) for key, v in mapping(row.get("odom_twist")).items()},
                                   cmd={key: vector(v, 3) for key, v in mapping(row.get("cmd_vel")).items()},
                                   mount=number(row.get("mount_error_m")),
                                   clearance=extremum(mapping(row.get("clearance")).values(), min)))
            except (ValueError, AttributeError):
                skipped += 1
    except (OSError, ValueError, EOFError) as error:
        warnings.append(f"实测日志无法读取（{type(error).__name__}）")
    if skipped:
        warnings.append(f"已跳过 {skipped} 条损坏、重复或时间倒退的实测样本")
    return frames, file


def trace(run, warnings):
    frames = []
    path = run.file("timing_trace.jsonl", "timing_trace.jsonl.gz")
    if path:
        try:
            for line in packed(path, 8 * 1024 * 1024).splitlines():
                try:
                    row = json.loads(line)
                    if isinstance(row, dict):
                        frames.append(row)
                except ValueError:
                    if "存在损坏的时序记录" not in warnings:
                        warnings.append("存在损坏的时序记录")
        except (OSError, ValueError, EOFError):
            warnings.append("时序日志不可读")
    return frames, path


def transport_clock(frames):
    end = next((row for row in reversed(frames) if row.get("event") == "finish"), {})
    permit = next((row for row in reversed(frames) if row.get("event") == "permit_enabled" and
                   (end.get("plan_id") is None or row.get("plan_id") == end.get("plan_id"))), {})
    epoch = number(permit.get("start_ns"))
    end_ns = number(end.get("ros_time_ns"))
    # The controller completes before the run logger finishes. Match the
    # admitted plan and its epoch so a previous replan cannot end this run.
    if epoch is not None and end_ns is not None:
        end_ns = next((stamp for row in reversed(frames)
                       if row.get("phase") == "COMPLETE" and row.get("plan_id") == permit.get("plan_id")
                       and number(row.get("start_ns")) == epoch
                       and (stamp := number(row.get("ros_time_ns"))) is not None
                       and epoch <= stamp <= end_ns), end_ns)
    actual = (end_ns - epoch) * 1e-9 if epoch is not None and end_ns is not None and end_ns >= epoch else None
    return epoch * 1e-9 if epoch is not None else None, actual


def archived_assembly(run, warnings):
    path = run.file("assembly.json.gz", "assembly.json")
    if path is None:
        numbered = [(int(match[1]), candidate) for candidate in run.folder.glob("trajectories/assembly_*.json*")
                    if (match := re.fullmatch(r"assembly_(\d+)\.json(?:\.gz)?", candidate.name))]
        if numbered:
            path = run.file("trajectories/" + max(numbered)[1].name)
    if path:
        try:
            result = mapping(read_data(path))
            for track in mapping(result.get("tracks")).values():
                if isinstance(track, dict) and number(track.get("length_m")) is None:
                    track["length_m"] = cargo_length(phase_model(track), (0., 0.))
            return result, path
        except (OSError, ValueError, EOFError, TypeError, AttributeError):
            warnings.append("集结轨迹归档不可读")
    return {}, path


def shortest_display(rows, gaps):
    if len(rows) <= 12000:
        return rows
    stride = ceil(len(rows) / 12000)
    gap_ends = {value for pair in gaps for value in pair}
    return [row for i, row in enumerate(rows) if i % stride == 0 or i == len(rows) - 1
            or row["t"] in gap_ends or (i > 0 and row.get("modes") != rows[i-1].get("modes"))]


def temporal_info(rows):
    intervals = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
    period = median(intervals) if intervals else None
    gaps = [(a["t"], b["t"]) for a, b, dt in zip(rows, rows[1:], intervals)
            if dt > max(.35, 3 * period)]
    return period, gaps


@lru_cache(maxsize=1)
def ranger():
    path = PROJECT / "ros2_ws/src/ranger_mini_description/urdf/ranger_mini.urdf.xacro"
    root = ElementTree.parse(path).getroot()
    element = root.find("./link/collision/geometry/box")
    body = [float(v) for v in element.attrib["size"].split()][:2]
    wheels = [[float(wheel.attrib["x"]), float(wheel.attrib["y"])]
              for wheel in root.findall("{http://ros.org/wiki/xacro}wheel")]
    wheel_model = root.find("{http://ros.org/wiki/xacro}macro[@name='wheel']")
    cylinder = wheel_model.find("link/collision/geometry/cylinder")
    size = [2 * float(cylinder.attrib["radius"]), float(cylinder.attrib["length"])]
    return dict(body=body, wheels=wheels, wheel_size=size, source=str(path))


def maps(run):
    scenario, variant = run.record["scenario"], run.record["variant"]
    candidates = ((None, False),)
    if isinstance(scenario, str) and isinstance(variant, str):
        candidates += ((f"maps/{scenario}/{variant}/", True),)
    if run.record.get("paper_section") and isinstance(scenario, str):
        candidates += ((f"maps/{scenario}/", True),)
    candidates += (("", True),)
    for prefix, batch in candidates:
        names = ("scene/map.yaml", "map.yaml") if not prefix else (prefix + "map.yaml",)
        layout = run.file(*names, batch=batch)
        if not layout:
            continue
        try:
            settings = read_object(layout)
            pgm = within_map(layout.parent, settings.get("image", "map.pgm"))
            if pgm:
                return layout, pgm, settings
        except (OSError, ValueError, yaml.YAMLError):
            continue
    return None, None, {}


def within_map(directory, image):
    from archive import within
    if not isinstance(image, str):
        return None
    return within(directory, image) or within(directory, image + ".gz")


MAX_MAP_CELLS = 40_000_000


def pgm_data(data):
    pos = 0

    def take():
        nonlocal pos
        while pos < len(data):
            if data[pos:pos+1] == b"#":
                pos = data.find(b"\n", pos) + 1
                if pos == 0:
                    raise ValueError("PGM 注释未结束")
            elif data[pos:pos+1].isspace():
                pos += 1
            else:
                break
        begin = pos
        while pos < len(data) and not data[pos:pos+1].isspace():
            pos += 1
        return data[begin:pos]

    magic, width, height, scale = take(), int(take()), int(take()), int(take())
    if not 0 < width * height <= MAX_MAP_CELLS or width < 1 or height < 1 or not 0 < scale <= 255:
        raise ValueError("不支持的 PGM 尺寸")
    if magic == b"P2":
        values = bytes(int(take()) for _ in range(width * height))
    elif magic == b"P5":
        if data[pos:pos+2] == b"\r\n":
            pos += 1
        values = data[pos+1:pos+1+width*height]
    else:
        raise ValueError("仅支持 P5 / P2 PGM 地图")
    if len(values) != width * height:
        raise ValueError("地图像素数据不完整")
    return width, height, scale, values


@lru_cache(maxsize=8)
def map_image(path, mtime, occupied, free, negate):
    del mtime  # file revision is part of the cache key
    width, height, scale, grayscale = pgm_data(packed(Path(path), MAX_MAP_CELLS + 1024 * 1024))

    def chunk(name, data):
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))

    def tint(gray):
        probability = (gray if negate else scale - gray) / scale
        if probability > occupied:
            return bytes((38, 56, 70))
        if probability < free:
            return bytes((242, 245, 244))
        return bytes((177, 190, 192))

    palette = b"".join(tint(i) for i in range(256))
    stride = width + 1
    scanlines = bytearray(stride * height)
    for row in range(height):
        scanlines[row * stride + 1:(row + 1) * stride] = grayscale[row * width:(row + 1) * width]
    return width, height, (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 3, 0, 0, 0))
                           + chunk(b"PLTE", palette)
                           + chunk(b"IDAT", zlib.compress(scanlines)) + chunk(b"IEND", b""))


def map_payload(run):
    layout, pgm, settings = maps(run)
    if not pgm:
        return None, None
    offset, resolution = vector(settings.get("origin"), 3), number(settings.get("resolution"))
    if offset is None or resolution is None or resolution <= 0:
        raise ValueError("地图缺少有效的原点或分辨率")
    width, height, png = map_image(str(pgm), pgm.stat().st_mtime_ns,
                                   first(number(settings.get("occupied_thresh")), .65),
                                   first(number(settings.get("free_thresh")), .196), bool(settings.get("negate")))
    return dict(width=width, height=height, origin=offset, resolution=resolution, source=str(pgm),
                settings=str(layout)), png


def scene_data(run, warnings):
    path = (run.file("scene/scene_meta.yaml", "scene_meta.yaml") or
            run.file("scene/scene_meta.yaml", "scene_meta.yaml", batch=True))
    if path:
        try:
            return read_object(path), path
        except (OSError, ValueError, yaml.YAMLError):
            warnings.append("场景元数据不可读")
    return {}, path


def endpoints(run, request):
    output = {}
    for label in ("start", "goal"):
        requested = vector(mapping(request.get(label)).get("reference"), 3)
        archived = vector(first(run.raw.get(label), run.manifest.get(label), run.config.get(label),
                                mapping(run.manifest.get("experiment")).get(label)), 3)
        offline = vector(run.raw.get(f"cargo_{label}_xy_deg"), 3)
        output[label] = requested or archived
        if output[label] is None and offline:
            from math import radians
            output[label] = [*offline[:2], radians(offline[2])]
    return output


def measured_mode_changes(frames):
    changes, previous = [], {}
    for row in frames:
        for car, mode in row.get("modes", {}).items():
            if mode is not None and car in previous and previous[car] != mode and row["poses"].get(car):
                changes.append(dict(t=row["t"], vehicle=car, mode=mode, pose=row["poses"][car]))
            if mode is not None:
                previous[car] = mode
    return changes


def recorded_completion_clock(result):
    routes = mapping(result.get("routed_plan_keys"))
    completed = result.get("complete")
    if (result.get("status") != "passed" or not routes or not isinstance(completed, list)
            or set(map(str, completed)) != set(map(str, routes))):
        return None, None
    keys = list(routes.values())
    plan = keys[0]
    if not isinstance(plan, list) or len(plan) != 2 or any(key != plan for key in keys):
        return None, None
    start_ns = number(plan[1])
    snapshot = mapping(mapping(result.get("termination_observation")).get("decision"))
    stop = number(snapshot.get("captured_ros_s"))
    if start_ns is None or start_ns <= 0. or stop is None or stop < start_ns * 1e-9:
        return None, None
    start = start_ns * 1e-9
    return start, stop - start


def single_events(run, warnings):
    """Only attach events from the matched simulation, never from an earlier retry."""
    batch = run.record.get("batch_id")
    case = run.record.get("scenario")
    method = mapping(run.config.get("planner_overrides")).get("single_method")
    if not (run.record.get("kind")=="closed_loop" and run.record.get("task")=="single"
            and isinstance(batch,str) and re.fullmatch(r"[A-Za-z0-9_-]+",batch)
            and isinstance(case,str) and re.fullmatch(r"single_map[0-9]+",case)
            and method in ("aos","hybrid_astar_a")):
        return []
    root = run.folder.parent
    events = within(root,f"{batch}/summary/events/{case}/{method}.json")
    progress = within(root,f"{batch}/progress.json")
    if not events or not progress:
        return []
    try:
        slot = read_object(progress)["slots"][f"single-exe/{case}/{method}/01"]
        receipt = within(root,f"{batch}/{slot['attempts'][-1]}")
        if receipt and read_object(receipt).get("archive")==run.folder.name:
            return [item for item in read_data(events) if item.get("event") in ("stop","gear_reversal")
                    and number(item.get("begin_s")) is not None]
    except (OSError,ValueError,KeyError,TypeError,AttributeError,IndexError):
        warnings.append("实测停车与换向记录不可读")
    return []


def run_detail(run, *, full=True):
    warnings = list(run.warnings)
    model, plan_rows, request, plan_path = plan(run, warnings, with_frames=full)
    scene, scene_path = scene_data(run, warnings)
    events, time_path = trace(run, warnings) if run.record["kind"] == "closed_loop" else ([], None)
    released, executed = transport_clock(events)
    if released is None and run.record["task"] != "double" and run.record["kind"] == "closed_loop":
        released, executed = recorded_completion_clock(run.raw)
    row = dict(run.record)
    metrics = dict(row["metrics"])
    if executed is not None:
        metrics["execution_s"] = executed
    if model and metrics["mode_sequence"] is None:
        metrics["mode_sequence"] = "".join(p["mode"] for p in model["phases"] if p["kind"] == "motion")
    if isinstance(metrics["mode_sequence"], str) and metrics["switches"] is None:
        modes = metrics["mode_sequence"]
        metrics["switches"] = sum(a != b for a, b in zip(modes, modes[1:]))
    if metrics["plan_s"] is None and model:
        metrics["plan_s"] = model["duration"]
    if metrics["prepare_s"] is None and model:
        metrics["prepare_s"] = sum(p["duration"] for p in model["phases"] if p["kind"] == "prepare")
    row["metrics"], row["warnings"] = metrics, warnings
    assembly, assembly_path = archived_assembly(run, warnings) if row["task"] in ("multi", "formation") else ({}, None)
    if model:
        row["vehicle_count"] = len(model["ids"])
    elif assembly.get("tracks"):
        row["vehicle_count"] = len(assembly["tracks"])
    row["evaluation"] = dict(assembly=assembly_evaluation(run, assembly, events),
                             transport=transport_evaluation(run, metrics, model, request, scene, events))
    limits = first(request.get("limits"), run.config.get("planner_overrides"),
                   run.raw.get("limits"), run.manifest.get("limits"))
    geometry_request = (dict(vehicles=request["vehicles"], cargo=request.get("cargo"),
                             polygon=request.get("cargo_polygon") or [], ids=request.get("vehicle_ids"))
                        if request.get("vehicles") else None)
    row["conditions"] = dict(kind=row["kind"], scenario=[row["scenario"], row["variant"]],
                             map_sha256=row["map_sha256"], **endpoints(run, request),
                             geometry=geometry_request or run.manifest.get("scene_sha256"),
                             limits=limits, speed_profile=row["speed_profile"],
                             request_settings=({k: request[k] for k in ("allow_reverse", "task_duration_cap",
                                                 "align_terminal_chassis") if k in request} or None),
                             budget_s=first(mapping(run.config.get("planner_overrides")).get("solve_budget_s"),
                                            run.raw.get("solve_budget_s")),
                             metric_basis=("run_metrics/ground_truth" if row["kind"] == "closed_loop" else "native/transport"),
                             assembly=first(run.config.get("assembly_strategy"), run.manifest.get("transport_only")))
    if row["task"] == "double":
        evidence = mapping(run.manifest.get("comparison_inputs"))
        if row["kind"] == "closed_loop":
            row["conditions"]["plan_sha256"] = run.raw.get("plan_sha256")
        if evidence and evidence.get("map_sha256") == row["map_sha256"]:
            settings = {key: evidence.get(key) for key in ("solve_input_sha256", "map_yaml_sha256")}
            if row["kind"] == "closed_loop":
                settings.update(real_time_factor=run.raw.get("requested_real_time_factor"),
                                joint_gui=row.get("joint_gui"), plant_sha256=run.raw.get("plant_sha256"))
            row["conditions"].update({key: evidence.get(key) for key in
                                      ("geometry", "limits", "speed_profile", "budget_s")})
            row["conditions"].update(request_settings=settings,
                                     metric_basis="blade/gazebo_tracking" if row["kind"] == "closed_loop" else "blade/plan")
        else:
            row["conditions"].update(
                limits=dict(native=limits, blade=run.manifest.get("limits")) if limits else None,
                budget_s=number(mapping(run.manifest.get("native_solver")).get("budget_s")),
                metric_basis="blade/gazebo_tracking" if row["kind"] == "closed_loop" else "blade/plan",
                request_settings=dict(map_yaml_sha256=run.manifest.get("map_yaml_sha256"),
                                      requested_real_time_factor=run.raw.get("requested_real_time_factor"),
                                      plant_sha256=run.raw.get("plant_sha256")))
    elif row["evaluation"]["assembly"]["applicable"]:
        assembly_limits = mapping(run.config.get("assembly_planner_overrides"))
        any_track = mapping(next(iter(mapping(assembly.get("tracks")).values()), {}))
        chassis = mapping(any_track.get("request")).get("vehicles")
        starts = scene.get("assembly_starts")
        row["assembly_conditions"] = dict(
            kind=row["kind"], scenario=row["conditions"]["scenario"], map_sha256=row["map_sha256"],
            start=starts, goal=vector(first(run.config.get("start"), run.raw.get("start")), 3),
            geometry=dict(cargo=scene.get("cargo"), offsets=scene.get("formation_offsets_m"), chassis=chassis)
            if starts and scene.get("cargo") and chassis else None,
            limits=assembly_limits or None, speed_profile=row["speed_profile"],
            budget_s=number(assembly_limits.get("solve_budget_s")), metric_basis="assembly/vehicle_centers",
            request_settings=dict(dock_assignment=run.config.get("dock_assignment"),
                                  coordination=run.config.get("coordination"), plant=run.config.get("plant_overrides"),
                                  controller=run.config.get("controller_limit_overrides"),
                                  joint_gui=row.get("joint_gui")))
    if not full:
        return row
    if run.config.get("assembly_only") and assembly:
        row["assembly_reference"] = vector(assembly.get("reference"), 3)
        row["assembly_models"] = [
            dict(id=str(car), delay=track.get("delay_s", 0.), model=track_model)
            for car, track in mapping(assembly.get("tracks")).items()
            if (track_model := phase_model(track)) is not None
        ]
    actual, motion_path = motion(run, warnings) if run.record["kind"] == "closed_loop" else ([], None)
    period, gaps = temporal_info(actual)
    if gaps:
        warnings.append(f"实测时间轴有 {len(gaps)} 处中断，缺口内不插值")
    map_meta = None
    try:
        map_meta, _ = map_payload(run)
    except (OSError, ValueError, EOFError):
        warnings.append("归档地图损坏或格式不兼容")
    if map_meta is None:
        warnings.append("没有可用的归档地图")
    cargo = mapping(scene.get("cargo") or run.raw.get("cargo_geometry"))
    request_cargo = vector(request.get("cargo"), 4)
    if not cargo and request_cargo:
        cargo = dict(size_m=request_cargo[2:], offset_m=request_cargo[:2],
                     outline_xy_m=request.get("cargo_polygon"), source="规划包络")
    if not actual and run.record["kind"] == "closed_loop":
        warnings.append("未归档可用的闭环运动样本")
    if not plan_rows and model is None and not (run.config.get("assembly_only") and assembly):
        warnings.append("待扩展节点耗尽，未生成可回放的几何路径。" if
                        row.get("reason")=="HYBRID_ASTAR_OPEN_EMPTY" else "未归档可用的规划轨迹")
    if not cargo and row["task"] in ("multi", "double"):
        warnings.append("缺少归档货物轮廓")
    facts = {}
    for key, names in {
        "manifest": ("experiment.json",), "result": ("result.yaml", "result.json", "offline.json"),
        "config": ("resolved_config.yaml",), "environment": ("environment.txt",), "command": ("command.txt",),
    }.items():
        facts[key] = source(run.file(*names))
    if facts["result"] is None:
        facts["result"] = source(run.file("summary.json", batch=True))
    facts.update(plan=source(plan_path), assembly=source(assembly_path), motion=source(motion_path), timing=source(time_path),
                 scene=source(scene_path), map=map_meta["source"] if map_meta else None)
    if row["task"] == "double":
        facts["joint_v3_certificate"] = source(run.file("joint_v3_certificate.json") or
                                                run.file("joint_v3_certificate.json", batch=True))
    row.update(vehicles=mapping(mapping(run.raw.get("metrics")).get("vehicles")), map=map_meta,
               scene_size=vector(scene.get("size_m"), 2), ranger=ranger(), cargo=cargo,
               offsets=(model["mounts"] if model and cargo else scene.get("formation_offsets_m")),
               release_s=released if run.record["task"] != "double" else (0 if actual and plan_rows else None),
               plan_model=model, plan_frames=shortest_display(plan_rows, []),
               actual_frames=shortest_display(actual, gaps), actual_count=len(actual),
               actual_period_s=period, gaps=gaps, actual_switches=measured_mode_changes(actual),
               actual_single_events=single_events(run,warnings),
               sources={key: value for key, value in facts.items() if value},
               omitted=run.manifest.get("omitted_by_budget", []))
    return row

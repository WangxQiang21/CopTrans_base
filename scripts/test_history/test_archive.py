import gzip
import json
from math import pi

import pytest

from archive import ArchiveIndex, NOTE_FILE, PROJECT, within
from replay import map_payload, recorded_completion_clock, run_detail, single_events, transport_clock


def write(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")


def test_execution_clock_uses_controller_completion_for_the_admitted_plan():
    permit = dict(event="permit_enabled", plan_id=2, start_ns=10**9)
    done = dict(phase="COMPLETE", plan_id=2, start_ns=10**9, ros_time_ns=3*10**9)
    finish = dict(event="finish", plan_id=2, ros_time_ns=3_028_000_000)
    other = [dict(done, plan_id=1), dict(done, start_ns=0), dict(done, ros_time_ns=4*10**9)]
    assert transport_clock([permit, done, *other, finish]) == (1., 2.)
    assert transport_clock([permit, *other, finish]) == pytest.approx((1., 2.028))


def test_single_replay_separates_budgets_and_ignores_stale_simulation_events(tmp_path):
    batch = tmp_path / "single_upgrade"
    case, method = "single_map05", "aos"
    for root, study in ((batch, "single_planner_upgrade"), (batch/"sensitivity", "single_budget_sensitivity")):
        write(root / "protocol.json", dict(schema="thesis-v2.1/1", study=study,
              cases=dict(single=[[case, method]]), single_labels={method: "AOS Planner"}))
        write(root / "single" / case / method / "result.json", dict(status="passed", case=case))
    key = f"single-exe/{case}/{method}/01"
    attempts = [f"{key}/{run}/result.json" for run in ("old", "latest")]
    write(batch / "progress.json", dict(slots={key:dict(attempts=attempts)}))
    stop = dict(event="stop", begin_s=1., end_s=1.5)
    write(batch / "summary" / "events" / case / "aos.json", [dict(event="initial_rest",begin_s=0.), stop])
    for name, receipt in zip(("old", "latest"), attempts):
        write(batch / receipt, dict(archive=name))
        write(tmp_path / name / "experiment.json", dict(batch_id=batch.name, test_type="closed_loop"))
        write(tmp_path / name / "resolved_config.yaml", dict(task="single", scenario=case,
              planner_overrides=dict(single_method=method)))
        write(tmp_path / name / "result.yaml", dict(status="passed"))
    index = ArchiveIndex([tmp_path])
    index.scan()
    assert {run.record["paper_batch"] for run in index.runs.values() if run.record["kind"]=="offline"} == {
        "single_upgrade", "single_upgrade/sensitivity"}
    assert {run.folder.name:single_events(run, []) for run in index.runs.values()
            if run.record["kind"]=="closed_loop"} == {"old":[], "latest":[stop]}


def test_completed_plan_keeps_simulation_time_when_timing_trace_is_missing():
    result = dict(status="passed", complete=[1, 2], routed_plan_keys={1: [3, 10**9], 2: [3, 10**9]},
                  termination_observation={"decision": {"captured_ros_s": 5.25}})
    assert recorded_completion_clock(result) == (1., 4.25)
    result["routed_plan_keys"][2][0] = 4
    assert recorded_completion_clock(result) == (None, None)
    result["routed_plan_keys"][2][0] = 3
    result["complete"] = [1]
    assert recorded_completion_clock(result) == (None, None)


def test_index_defers_payload_and_distinguishes_offline(tmp_path):
    batch = tmp_path / "20261203_001000_native"
    case = batch / "INDOOR_S2_E"
    case.mkdir(parents=True)
    write(batch / "summary.json", {
        "code": "123456", "branch": "integration", "transport_only": True,
        "optimization_title": "旧备注",
        "results": [{"case": "INDOOR_S2_E", "status": "passed", "transport_s": 0.49,
                     "transport_duration_s": 52.0, "mode_sequence": "AS"}],
    })
    (case / "transport.json.gz").write_bytes(b"not gzip")
    index = ArchiveIndex([tmp_path, batch])
    index.scan()
    assert sum(case["task"] == "multi" and case.get("suite", "legacy") == "legacy"
               for case in index.cases) == 12
    assert sum(case["task"] == "multi" and case.get("suite") == "v41"
               for case in index.cases) == 12
    assert [case["id"] for case in index.cases if case["task"] == "double"] == [
        "blade_mountain_hard", "blade_right_angle_hard", "blade_roundabout_hard",
    ]
    assert len(index.runs) == 1
    run = next(iter(index.runs.values()))
    assert run.record["branch"] == "integration"
    assert not run.warnings
    detail = run_detail(run)
    assert any("无法解析" in warning for warning in detail["warnings"])
    assert detail["metrics"]["planner_s"] == .49
    assert detail["metrics"]["execution_s"] is None
    assert detail["metrics"]["spacing_m"] is None
    assert detail["actual_count"] == 0
    assert index.batches()[0]["total"] == 1
    index.annotate(run, "", "仅修改摘要")
    assert (batch / NOTE_FILE).is_file()
    index.scan()
    assert len(index.runs) == 1
    assert next(iter(index.runs.values())).record["title"] is None


def test_historical_blade_case_can_link_to_closed_loop_replay(tmp_path):
    case = tmp_path / "20261201_123025_blade_report" / "blade_mountain_hard"
    trial = case / "gazebo_trial"
    write(case / "offline.json", {"scene": case.name, "status": "passed", "source_sha256": "geometry"})
    write(trial / "result.json", {"scene": case.name, "passed": True,
                                  "gazebo_gui_requested": True, "rviz_requested": True,
                                  "batch_id": "paper", "build_sha256": "runtime",
                                  "tracking": {"status": "passed", "transport_duration_s": 492.96}})
    index = ArchiveIndex([tmp_path])
    index.scan()
    record = next(run.record for run in index.runs.values() if run.folder == trial)
    assert record["case_id"] == case.name
    assert record["kind"] == "closed_loop" and record["joint_gui"]
    assert record["batch_id"] == "paper" and record["build_sha256"] == "runtime"
    assert record["time_source"] == "directory" and record["started_at"].startswith("2026-12-01")
    assert record["status"] == "passed" and record["metrics"]["execution_s"] == 492.96
    write(trial / "result.json", {"scene": case.name, "passed": False,
                                  "tracking": {"status": "failed", "transport_duration_s": .96}})
    index.scan()
    partial = next(run.record for run in index.runs.values() if run.folder == trial)
    assert partial["status"] == "failed" and partial["metrics"]["execution_s"] is None
    (trial / "result.json").unlink()
    index.scan()
    abandoned = next(run.record for run in index.runs.values() if run.folder == trial)
    assert abandoned["status"] == "incomplete"


def test_blade_comparison_groups_keep_their_own_stages_and_inputs(tmp_path):
    case = tmp_path / "paired" / "latest" / "blade_mountain_hard"
    trial = case / "gazebo_trial"
    inputs = dict(map_sha256="grid", map_yaml_sha256="yaml", geometry={"vehicles": [[-7, 0], [7, 0]]},
                  limits={"maximum_speed": 1.2}, speed_profile="blade_default", budget_s={"solve": 8},
                  solve_input_sha256="request")
    identity = dict(scene=case.name, comparison_id="paired", comparison_role="latest", build_sha256="v4",
                    speed_profile="blade_default")
    write(case / "offline.json", dict(identity, status="passed", map_sha256="grid", duration_s=492.40,
                                      batch_id="paired_latest_plan", comparison_inputs=inputs))
    write(trial / "result.json", dict(identity, passed=True, batch_id="paired_latest_loop", plant_sha256="plant",
                                     gazebo_gui_requested=True, rviz_requested=True, requested_real_time_factor=2.,
                                     tracking={"status":"passed", "transport_duration_s":492.96}))
    index = ArchiveIndex([tmp_path])
    index.scan()
    batches = index.batches()
    assert {batch["kind"] for batch in batches} == {"offline", "closed_loop"}
    for batch in batches:
        assert batch["task"] == "double" and batch["comparison_id"] == "paired"
        row = run_detail(index.runs[batch["members"][case.name]], full=False)
        conditions = row["conditions"]
        assert conditions["budget_s"] == {"solve": 8}
        assert conditions["request_settings"]["solve_input_sha256"] == "request"
        if batch["kind"] == "closed_loop":
            assert conditions["request_settings"]["real_time_factor"] == 2.
            assert conditions["request_settings"]["plant_sha256"] == "plant"
            assert row["metrics"]["execution_s"] == 492.96


def test_closed_loop_simulation_clock_and_missing_values(tmp_path):
    run = tmp_path / "20261203_003000_test"
    write(run / "experiment.json", {"schema": 1, "test_type": "closed_loop",
                                   "branch": "history", "batch_id": "paper_test"})
    write(run / "resolved_config.yaml", {"mode": "sim", "cts_case": "YARD_E_S2", "task": "multi"})
    write(run / "result.yaml", {"status": "failed", "reason": "example",
                               "metrics": {"actual_samples": 0, "max_pairwise_spacing_error_m": 0.}})
    trace = [
        {"event": "permit_enabled", "plan_id": 2, "start_ns": 10_000_000_000},
        {"event": "permit_enabled", "plan_id": 3, "start_ns": 14_000_000_000},
        {"event": "finish", "plan_id": 2, "ros_time_ns": 15_000_000_000},
    ]
    (run / "timing_trace.jsonl").write_text("\n".join(map(json.dumps,trace)))
    state = dict(poses={"1":[1.,2.,0.]},mode_feedback={"1":1})
    motion = run / "metrics/motion.jsonl.gz"
    motion.parent.mkdir()
    with gzip.open(motion,"wt") as stream:
        for t in [10.,10.1,10.2,10.15,13.8,13.9]:
            stream.write(json.dumps(dict(state,stamp_s=t))+"\n")
    index = ArchiveIndex([tmp_path])
    index.scan()
    detail = run_detail(next(iter(index.runs.values())))
    assert detail["status"] == "failed"
    assert detail["release_s"] == 10.
    assert detail["metrics"]["execution_s"] == 5.
    assert detail["evaluation"]["transport"]["execution_s"] is None
    assert detail["metrics"]["spacing_m"] is None
    assert detail["actual_count"] == 5
    assert detail["gaps"] == [(10.2,13.8)]
    assert detail["actual_frames"][1]["modes"] == {"1":"O"}


def test_assembly_evaluation_survives_later_transport_failure(tmp_path):
    run = tmp_path / "20261204_013000_test"
    write(run / "experiment.json", {"test_type": "closed_loop", "request_submitted": True})
    write(run / "resolved_config.yaml", {"mode": "sim", "task": "multi", "cts_case": "INDOOR_E_S2"})
    write(run / "result.yaml", {
        "status": "failed", "plan_received": False, "assembly_status": "passed", "docked": 3,
        "assembly_elapsed_s": 1.5, "assembly_duration_s": 5.1,
        "assembly_vehicle_timing_s": {str(car): {"docked_s": 2.2*car} for car in (1, 2, 3)},
        "assembly_min_measured_pair_gap_m": .12,
    })
    phases = [dict(kind=kind, mode=mode, duration=duration) for kind, mode, duration in
              [("motion", "A", 1.), ("hold", "A", 1.), ("prepare", "S", .6), ("motion", "S", 1.)]]
    write(run / "trajectories/assembly_1.json", {"status": "passed", "tracks": {
        str(car): {"length_m": car*.5, "plan": phases, "delay_s": car*.5, "duration_s": 3.6}
        for car in (1, 2, 3)
    }})
    index = ArchiveIndex([tmp_path])
    index.scan()
    data = run_detail(next(iter(index.runs.values())), full=False)["evaluation"]
    assembly, transport = data["assembly"], data["transport"]
    assert [assembly[key] for key in ("plan_status", "execution_status", "planner_s", "plan_s")] == [
        "passed", "passed", 1.5, 5.1,
    ]
    assert assembly["execution_s"] == pytest.approx(6.6)
    assert assembly["path_m"] == 3. and assembly["switches"] == 3
    assert assembly["body_gap_m"] == .12 and assembly["body_gap_basis"] == "SAT 下界"
    assert assembly["vehicles"]["2"]["plan_s"] == 4.6
    assert transport["plan_status"] == "failed"
    assert transport["execution_status"] is None


def test_transport_length_follows_offset_cargo_center(tmp_path):
    batch = tmp_path / "native"
    write(batch / "summary.json", {"transport_only": True, "results": [
        dict(case="INDOOR_E_S2", status="passed", transport_s=.72, transport_duration_s=5.),
    ]})
    write(batch / "INDOOR_E_S2/transport.json", {
        "request": {"vehicles": [[0., 0., .7, .5]], "cargo": [2., 0., 3., 4.]},
        "result": {"plan": [{
            "mode": "A", "kind": "motion", "duration": 5., "gear": [1], "heading0": [0.], "heading1": [pi/2],
            "pieces": [[[0.]*6, [0.]*6, [pi*i/10 for i in range(6)]]],
        }]},
    })
    index = ArchiveIndex([tmp_path])
    index.scan()
    data = run_detail(next(iter(index.runs.values())), full=False)["evaluation"]
    assert data["transport"]["path_m"] == pytest.approx(pi)
    assert data["transport"]["switches"] == 0
    assert data["transport"]["prepare_s"] == 0.
    assert data["transport"]["execution_s"] is None
    assert data["transport"]["body_gap_m"] is None
    assert data["assembly"]["plan_status"] is None


def test_legacy_blade_uses_measured_poses_and_unpadded_footprints(tmp_path, monkeypatch):
    np = pytest.importorskip("numpy")
    sg = pytest.importorskip("shapely")
    if not hasattr(sg, "polygons"):
        pytest.skip("requires the Gazebo blade geometry dependency")
    monkeypatch.syspath_prepend(str(PROJECT / "ros2_ws/src/ranger_mini_gz"))
    case = tmp_path / "paired" / "blade_roundabout_hard"
    trial = case / "gazebo_test"
    write(case / "offline.json", {"scene": case.name, "status": "passed",
                                  "shared_core_used": True, "limits": {"clearance": .1}})
    write(case / "native_model.json", {"request": {"vehicles": [[-2,0,1.2,.8],[2,0,1.2,.8]]}})
    write(trial / "result.json", {"passed": True, "tracking": {"status": "passed", "transport_duration_s": 6.}})
    np.savez_compressed(trial / "tracking.npz", vehicles=[[[0,0,0],[4,0,0]], [[0,0,0],[5,0,0]]])
    index = ArchiveIndex([tmp_path])
    index.scan()
    run = next(run for run in index.runs.values() if run.folder == trial)
    data = run_detail(run, full=False)["evaluation"]
    assert not data["assembly"]["applicable"]
    assert data["transport"]["execution_s"] == 6.
    assert data["transport"]["body_gap_m"] == pytest.approx(3.)
    assert data["transport"]["spacing_m"] == pytest.approx(1.)


def test_map_origin_and_directory_confinement(tmp_path):
    run = tmp_path / "20261203_004000_map"
    write(run / "experiment.json", {"scenario": "fixture"})
    write(run / "scene/map.yaml", {"image": "map.pgm", "resolution": .1, "origin": [-2.,3.,.2]})
    with gzip.open(run / "scene/map.pgm.gz","wb") as stream:
        stream.write(b"P5\n# dimensions\n2 2\n255\n"+bytes([10,255,127,0]))
    outside = tmp_path / "other.json"
    outside.write_text("{}")
    (run/"unsafe.json").symlink_to(outside)
    index = ArchiveIndex([tmp_path])
    index.scan()
    record = next(iter(index.runs.values()))
    assert within(run,"unsafe.json") is None
    assert record.file("../other.json") is None
    info, image = map_payload(record)
    assert info["origin"] == [-2.,3.,.2]
    assert (info["width"],info["height"]) == (2,2)
    assert image.startswith(b"\x89PNG\r\n\x1a\n")


def test_single_distance_shares_keep_reverse_and_stationary_turns_separate():
    from server import single_plan_summary

    def phase(mode, gear, x0, x1, y0, y1):
        return dict(kind="motion", mode=mode, gear=[gear], heading0=[0.], duration=1.,
                    pieces=[[[x0 + i*(x1-x0)/5 for i in range(6)],
                             [y0 + i*(y1-y0)/5 for i in range(6)], [0.]*6]])

    model = {"ids": ["1"], "phases": [phase("A", 1, 0, 3, 0, 0), phase("A", -1, 3, 2, 0, 0),
                                      phase("S", 1, 2, 2, 0, 0), phase("O", 1, 2, 2, 0, 2)]}
    stats = single_plan_summary(model)
    assert stats["path_m"] == pytest.approx(6)
    assert stats["forward_ackermann_m"] == pytest.approx(3)
    assert stats["forward_share_pct"] == pytest.approx(50)
    assert stats["reverse_ackermann_m"] == pytest.approx(1)
    assert stats["oblique_m"] == pytest.approx(2)
    assert stats["switches"] == 2
    assert stats["same_gear_a_stops"] == 0
    assert stats["longitudinal_reverse_m"] == pytest.approx(1)
    first = phase("A", 1, 0, 1, 0, 0)
    second = phase("A", 1, 1, 2, 0, 0)
    prep = dict(phase("A", 1, 1, 1, 0, 0), kind="prepare", duration=1.3)
    stats = single_plan_summary({"ids": ["1"], "phases": [first, prep, second]})
    assert stats["same_gear_a_stops"] == 1
    assert stats["same_gear_a_prepare_s"] == pytest.approx(1.3)
    assert stats["switches"] == 0
    stats = single_plan_summary({"ids": ["1"], "phases": [phase("O", -1, 1, 0, 0, .2)]})
    assert stats["reverse_ackermann_m"] == 0
    assert stats["longitudinal_reverse_m"] == pytest.approx(1)


def test_offline_budget_study_keeps_exhaustion_and_omits_execution(tmp_path):
    from server import thesis_v21_rows
    batch = tmp_path / "thesis_budget"
    case, method = "single_map05", "hybrid_astar_a"
    path = f"single/{case}/{method}/result.json"
    write(batch / "protocol.json", {"schema": "thesis-v2.1/1", "cases": {"single": [[case, method]]}})
    write(batch / path, dict(case=case, variant=method, status="no_solution",
                             reason="HYBRID_ASTAR_OPEN_EMPTY", planning_s=.012, solve_wall_s=.006))
    write(batch / "summary/cases.json", {"single": {case: {method: {
        "passed_n": 0, "planned_n": 3, "status_counts": {"no_solution": 3}}}}})
    write(batch / "summary/progress.json", {"slots": [dict(section="single", case=case, method=method,
                                                           source_batch=batch.name, result_path=path)]})
    index = ArchiveIndex([tmp_path])
    index.scan()
    record = next(iter(index.runs.values())).record
    assert record["status"] == "failed" and record["metrics"]["planner_s"] == .006
    row = thesis_v21_rows(batch)["single"][0]
    assert row["status"] == "no_solution" and row["reason"] == "HYBRID_ASTAR_OPEN_EMPTY"
    assert row["measurement"] == "offline" and row["actual_s"] is None

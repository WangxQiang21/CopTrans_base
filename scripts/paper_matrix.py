#!/usr/bin/env python3
"""Run or resume the four thesis experiments on the current Release."""
import argparse
from collections import Counter
from contextlib import contextmanager
from datetime import datetime
import fcntl
import gzip
from hashlib import sha256
import json
from math import radians, dist
import os
import re
from pathlib import Path
import subprocess
from statistics import median
from time import perf_counter
import shutil
import traceback

import yaml
import numpy as np

from fwis_bringup.assembly_plan import encode_grid, native_call, native_executable, plan_assembly
from fwis_bringup.cts_cases import load_cases
from fwis_bringup.cts_offline import formation_request, run_case, save
from fwis_bringup.test_config import planner_limits
from ranger_mini_gz.scene_generator import load_experiment_scene, read_map, write_map
from ranger_mini_gz.scene_geometry import local_pose
from paper_control_special import special_fixture, prepare_special
from paper_diagnostics import add_clearance, assembly_metrics, plan_metrics, single_samples, transport_samples

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'ros2_ws/src/fwis_bringup/config'
RUNS = Path(os.environ.get('COPTRANS_RUN_ROOT', ROOT/'reports/runs')).resolve()
CASES = load_cases(CONFIG)
STAGING = yaml.safe_load((CONFIG/'cts_paper_assembly.yaml').read_text())
SINGLES = sorted(path.stem for path in (ROOT/'ros2_ws/src/ranger_mini_gz/scenarios/single_history').glob('*.yaml'))
VERSIONS = ('v3','v4','v5')
CONTROLS = ('baseline','sec','sccc')
ASSEMBLY_METHODS = ("full","lazy","spatial_st")
SINGLE_LABELS = {"hybrid_astar_a": "Hybrid A*", "aos": "AOS Planner"}
SINGLE_METHODS = tuple(SINGLE_LABELS)
ROUTES = ("INDOOR_S1_E","INDOOR_E_S2","INDOOR_S3_E",
          "V51_F_01","V51_F_FIELD","V51_F_RETURN",
          "V41_A_01","V41_A_02","V41_A_FIELD",
          "V41_D_01","V41_D_02","V41_D_03",
          "V41_C_01","V41_C_FIELD_1","V41_C_FIELD_2")
BASE_CASES = tuple(f"C-B{i:02d}_{state}" for i in range(1,5) for state in ("N","D"))
GATE_CASES = tuple(f"C-G{i:02d}" for i in range(1,4))
DIST_CASES = tuple(f"C-D{i:02d}" for i in range(1,6))


def matrix():
    return {section:[(case,method) for case in cases for method in methods]
            for section,cases,methods in (
                ("single",SINGLES,SINGLE_METHODS),("assembly",STAGING,ASSEMBLY_METHODS),
                ("planning",ROUTES,VERSIONS),("single-exe",SINGLES,SINGLE_METHODS),
                ("control-b",BASE_CASES,("baseline",)),("control-g",GATE_CASES,CONTROLS),
                ("control-d",DIST_CASES,CONTROLS),("control",ROUTES,CONTROLS))}


def slots():
    for section,items in matrix().items():
        for case_number,case in enumerate(dict.fromkeys(c for c,_ in items)):
            methods=[m for c,m in items if c==case]
            if section in ("single","single-exe") and case_number % 2:
                methods.reverse()
            for index in range(1 if section in ("single-exe","control") else 3):
                offset=index%len(methods)
                for method in methods[offset:]+methods[:offset]:
                    yield section,case,method,index+1


def now():
    return datetime.now().astimezone().isoformat()


def file_sha(path):
    digest=sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""):
            digest.update(block)
    return digest.hexdigest()


def content_sha(data):
    return sha256(json.dumps(data,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()


def read_yaml(path):
    return yaml.safe_load(path.read_text())


def read_json(path):
    if path.suffix==".gz":
        with gzip.open(path,"rt") as stream:
            return json.load(stream)
    return json.loads(path.read_text())


def boundary(pose):
    return dict(reference=pose,heading=[pose[2]],constrain_reference_yaw=True,constrain_heading=[True])


def classify(status, reason):
    if status=="passed":
        return "passed"
    r=str(reason or "").lower()
    if "contact" in r or "collision_detected" in r:
        return "collision"
    if "terminal_error" in r or "goal_error" in r:
        return "terminal_error"
    if status=="stopped":
        return "safety_stop"
    if status in ("timed_out","timeout","watchdog_timeout") or any(
            s in r for s in ("deadline","timed out","_budget")):
        return "timeout"
    if status in ("launch_failed","cancelled","process_failed","input_or_runtime_error","mtcg_error",
                  "native_unavailable","native_assembly_error",None):
        return "infra_error"
    if status=="rejected" or "certification_failed" in r:
        return "certification_failed"
    if r in ("internal_polynomial_join","body_continuity_at_join","goal_endpoint",
             "missing_wheel_preparation","unnecessary_internal_a_stop","task_time_constraint"):
        return "certification_failed"
    return "no_solution"


def command(args, **options):
    return subprocess.check_output(args, cwd=ROOT, text=True, **options).strip()


def config_for(case, *, single=False, assembly=False):
    args=(["single",case,"--experiment","full_route"] if single else
          ["--case",case,*([] if assembly else ["--stage","transport"])])
    return yaml.safe_load(command(["bash","test","--version","v5",*args,"--dry-run"]))


@contextmanager
def backend(version):
    keys = ('COPTRANS_TEST_VERSION','COPTRANS_BASELINE_PREFIX','COPTRANS_BASELINE_SOLVER',
            'COPTRANS_FOUR_PREFIX', 'COPTRANS_FOUR_SOLVER')
    previous = {k: os.environ.get(k) for k in keys}
    os.environ['COPTRANS_TEST_VERSION'] = version
    if version!='v5':
        cache = ROOT/'ros2_ws/build/coptrans-test-versions'
        receipt = cache/(version+'.path')
        worktree = Path(receipt.read_text().strip()) if receipt.exists() else cache/version
        os.environ['COPTRANS_BASELINE_PREFIX'] = str(worktree/'ros2_ws/install')
        os.environ['COPTRANS_BASELINE_SOLVER'] = str(ROOT/'scripts/coptrans_baseline_solver')
        patch = sha256((ROOT/'scripts/baseline_four_mounts.patch').read_bytes()).hexdigest()[:16]
        commit = command(['git','-C',str(worktree),'rev-parse','HEAD'])
        os.environ['COPTRANS_FOUR_PREFIX'] = str(cache/f'four-{commit}-{patch}'/'install')
        os.environ['COPTRANS_FOUR_SOLVER'] = str(ROOT/'scripts/coptrans_four_solver')
    try:
        yield
    finally:
        for k,v in previous.items():
            if v is None: os.environ.pop(k,None)
            else: os.environ[k]=v


class Experiments:
    def __init__(self, folder, reference_batch=None, *, single_budget_s=None, single_only=False):
        self.single_only = single_only or single_budget_s is not None
        self.single_budget_s = single_budget_s
        self.folder = folder
        self.folder.mkdir(parents=True, exist_ok=True)
        self.executable = native_executable()
        self.maps = {}
        self.configs = {}
        self.build = command(["python3", "scripts/source_fingerprint.py", str(ROOT)])
        self.protocol_file = folder/"protocol.json"
        self.progress_file = folder/"progress.json"
        self.reference_batch = reference_batch or folder
        self.offline_inventory = None
        self.inventory = {}
        for stage, case, method, repeat in slots():
            if self.single_only and stage not in ("single", "single-exe"):
                continue
            if single_budget_s is not None and stage != "single":
                continue
            if reference_batch and stage in ("single","assembly","planning"):
                continue
            key = f"{stage}/{case}/{method}/{repeat:02}"
            self.inventory[key] = dict(section=stage, case=case, method=method, repeat=repeat,
                                       seed=repeat, status="pending", attempts=[])
        versions = ("v5",) if self.single_only else VERSIONS
        refs = dict(v3="3bb5823c8",v4="c79a0518d",v5="HEAD")
        pinned = {v: command(["git","rev-parse",refs[v]]) for v in versions}
        provenance = {v: self.solver_artifacts(v) for v in versions}
        body = dict(schema="thesis-v2.1/1", batch=folder.name, build=self.build, cases=matrix(),
                    slots=self.inventory, commit=command(["git","rev-parse","HEAD"]),
                    baselines=pinned, public_branches={b:command(["git","rev-parse",b])
                                for b in (() if self.single_only else ("v3-PPS","v4-JMPS","v5_MTCG"))},
                    four_mount_patch_sha256=file_sha(ROOT/"scripts/baseline_four_mounts.patch"),
                    release=provenance, controllers=CONTROLS,
                    reference_order=dict(single=["first certified repeat in the same method"],
                                         control=["v5","v4","v3"], repeat_order=[1,2,3]),
                    timing=dict(solver_workers="one algorithm process at a time",
                                threads={"OMP_NUM_THREADS":1,"OPENBLAS_NUM_THREADS":1},
                                cpu_affinity=sorted(os.sched_getaffinity(0)),
                                planning_start="cold solver invocation",
                                audit="independent full trajectory audit outside solver clock",
                                closed_loop="one Gazebo Sim 8 server, sim-time start to completion",
                                sample_period_s=.1, nominal_control_hz=25, nominal_plant_feedback_hz=50),
                    single_labels=SINGLE_LABELS,
                    hybrid_astar_a=dict(xy_m=.028, yaw_bins=96, primitive_m=[.32,.16,.08],
                                      curvature_fractions=[-1.,-.5,0.,.5,1.], radius_reserve=1.001,
                                      gears=[1,-1], reverse_multiplier=1.1, gear_change_cost_m=.42,
                                      steering_change_cost_m=.18, heuristic_weight=5.,
                                      heuristic="bidirectional obstacle and heading guidance",
                                      goal_connection="signed analytic curves and continuous swept footprint",
                                      clock="common geometry retiming and certification"),
                    single_selection="certified time window max(0.10 s, 1% of minimum)",
                    configuration_hashes=self.freeze_inputs(),
                    code_sha256={name:file_sha(ROOT/name) for name in
                                 ("test","scripts/paper_matrix.py","scripts/paper_control_special.py",
                                  "scripts/paper_diagnostics.py")},
                    limits_policy="frozen case configuration; no geometry or acceptance changes",
                    complete_run_count=405)
        if self.single_only:
            stages={r["section"] for r in self.inventory.values()}
            body.update(study="single_planner_upgrade",single_budget_s=8.,
                        cases={s:pairs for s,pairs in matrix().items() if s in stages},
                        complete_run_count=len(self.inventory),controllers=["baseline"],
                        branch=command(["git","branch","--show-current"]),
                        order=list(self.inventory),randomness="deterministic, seed is the repeat index only")
            body["timing"].update(planning_start="native request conversion through certified search return",
                                  cold_start=True,process_clock="external cold process including JSON IPC and diagnostics",
                                  postprocessing="excluded independent verification and analysis")
        if single_budget_s is not None:
            body.update(study="single_budget_sensitivity", single_budget_s=single_budget_s,
                        cases={"single":matrix()["single"]}, complete_run_count=len(self.inventory))
        if reference_batch:
            source = read_json(reference_batch/"protocol.json")
            previous = read_json(reference_batch/"progress.json")
            if source["protocol_sha256"] != previous["protocol_sha256"]:
                raise ValueError("offline reference batch protocol mismatch")
            sections=("single",) if self.single_only else ("single","assembly","planning")
            if self.single_only and (source.get("study")=="single_budget_sensitivity" or
                    source.get("single_labels")!=SINGLE_LABELS or source["build"]!=self.build):
                raise ValueError("single-exe requires 8 s references from the same single-planner build")
            if any(r["status"] in ("pending","running") and r["section"] in sections
                   for r in previous["slots"].values()):
                raise ValueError("offline reference batch has unfinished inputs")
            if {k:v for k,v in source["configuration_hashes"].items() if k.split("/")[0] in sections} != {
                    k:v for k,v in body["configuration_hashes"].items() if k.split("/")[0] in sections}:
                raise ValueError("offline reference fixtures differ from the closed-loop fixtures")
            body["offline_reference"] = dict(batch=str(reference_batch),protocol_sha256=source["protocol_sha256"],
                                            source_build=source["build"])
            self.offline_inventory=previous["slots"]
        digest=content_sha(body)
        self.protocol = body | dict(protocol_sha256=digest,started_at=now())
        if self.protocol_file.exists():
            old=read_json(self.protocol_file)
            if old["protocol_sha256"]!=digest:
                raise ValueError("frozen experimental inputs or build differ; use a separate batch")
            self.protocol=old
        else:
            save(self.protocol_file,self.protocol)
            self.archive_provenance()
        self.progress=read_json(self.progress_file) if self.progress_file.exists() else dict(
            protocol_sha256=digest,slots=self.inventory)
        self.inventory=self.progress["slots"]
        if self.progress["protocol_sha256"]!=digest:
            raise ValueError("progress protocol differs")
        self.record()

    def solver_artifacts(self, version):
        paths={"hybrid_joint_case":self.executable,"native_library":self.executable.parents[1]/"libfwis_hybrid_joint.so",
               "mtcg_plan":self.executable.with_name("mtcg_plan")}
        if version!="v5":
            with backend(version):
                prefix=Path(os.environ["COPTRANS_BASELINE_PREFIX"])
                four=Path(os.environ["COPTRANS_FOUR_PREFIX"])
                paths={"hybrid_joint_case":prefix/"fwis_hybrid_joint/lib/fwis_hybrid_joint/hybrid_joint_case",
                       "native_library":prefix/"fwis_hybrid_joint/lib/libfwis_hybrid_joint.so",
                       "four_case":four/"lib/fwis_hybrid_joint/hybrid_joint_case",
                       "four_library":four/"lib/libfwis_hybrid_joint.so"}
        return {name: dict(path=str(p),sha256=file_sha(p) if p.is_file() else None) for name,p in paths.items()}

    def archive_provenance(self):
        folder=self.folder/"provenance"
        folder.mkdir(exist_ok=True)
        with (folder/"environment.txt").open("w") as f:
            for args in (["uname","-a"],["lscpu"],["c++","--version"],["gz","sim","--versions"],
                         ["git","status","--short","--branch"]):
                subprocess.run(args,cwd=ROOT,stdout=f,stderr=f,check=False)
            f.write(f"\nROS_DISTRO={os.environ.get('ROS_DISTRO')}\n")
        (folder/"source.patch").write_text(command(["git","diff","--binary"]))
        shutil.copyfile(ROOT/"scripts/baseline_four_mounts.patch",folder/"baseline_four_mounts.patch")
        (self.folder/"scripts").mkdir(exist_ok=True)
        for name in ("paper_matrix","paper_control_special","paper_diagnostics","paper_model_figures"):
            shutil.copyfile(ROOT/f"scripts/{name}.py",self.folder/f"scripts/{name}.py")

    def freeze_inputs(self):
        checksums={}
        for case in SINGLES:
            cfg,scene,grid=self.inputs(case,single=True)
            req=self.single_request(cfg,scene,grid)
            checksums["single/"+case]=self.save_fixture("single",case,cfg,request=req)
        if self.single_only:
            return checksums
        for case in ROUTES:
            cfg,scene,grid=self.inputs(case)
            req=self.formation_input(cfg,scene,grid)
            checksums["planning/"+case]=self.save_fixture("planning",case,cfg,request=req,
                    transport_task=scene.transport_task.snapshot(),vehicle_count=len(scene.vehicle_ids))
        for case in STAGING:
            cfg,scene,grid,starts,ref=self.assembly_input(case)
            overrides=cfg["assembly_planner_overrides"]
            one=overrides["solve_budget_s"]
            checksums["assembly/"+case]=self.save_fixture("assembly",case,cfg,
                    starts=starts,reference=ref,pair_budget_s=one,budget_s=min(3600.,max(16,len(starts)**2)*one+20.),
                    transport_task=scene.transport_task.snapshot(), allowed_pairs=len(starts)**2)
        for case in (*BASE_CASES,*GATE_CASES,*DIST_CASES):
            for repeat in (1,2,3):
                fixture, geometry=special_fixture(case,repeat)
                checksums[f"special/{case}/{repeat}"]=self.save_fixture("special",f"{case}_{repeat}",fixture,
                                                                         motion=geometry)
        return checksums

    def save_fixture(self, stage, case, cfg, **inputs):
        data=dict(config=cfg,**inputs)
        digest=content_sha(data)
        dest=self.folder/"fixtures"/stage
        dest.mkdir(parents=True,exist_ok=True)
        path=dest/(case+".json")
        if path.exists() and read_json(path)["sha256"]!=digest:
            raise ValueError(f"different frozen fixture: {stage}/{case}")
        if not path.exists():
            save(path,data | dict(sha256=digest))
        return digest

    def inputs(self, case, *, single=False):
        key=("single" if single else "planning",case)
        if key not in self.configs:
            self.configs[key]=config_for(case,single=single)
            if single:
                # Freeze the physical request once per map. Dispatch is per slot.
                common=self.configs[key]["planner_overrides"]
                common.pop("single_method",None)
                if self.single_budget_s is not None:
                    common["solve_budget_s"]=self.single_budget_s
        cfg=self.configs[key]
        scene=load_experiment_scene(cfg)
        map_key=(scene.name,scene.variant)
        if map_key not in self.maps:
            path=self.folder/"maps"/scene.name
            path.mkdir(parents=True,exist_ok=True)
            if not (path/"map.yaml").exists():
                write_map(scene,path,"map",scene.resolution)
                write_map(scene,path,"physical",scene.resolution,physical=True)
            digest=file_sha(path/"map.pgm")
            self.maps[map_key]=read_map(path/"map.yaml")
            meta, cells=self.maps[map_key]
            if single:
                source, source_cells=read_map(scene.source_map)
                expected=file_sha(scene.source_map.parent/source["image"])
                scale=source.get("runtime_scale",1.)
                source_yaml=path/"source.yaml"
                if not source_yaml.exists():
                    shutil.copyfile(scene.source_map,source_yaml)
                if file_sha(source_yaml)!=file_sha(scene.source_map):
                    raise ValueError(f"source map metadata changed for {scene.name}")
                if not np.array_equal(cells,source_cells) or abs(meta["resolution"]-source["resolution"]*scale)>1e-10:
                    raise ValueError(f"frozen single-car occupancy or scale differs for {scene.name}")
            else:
                expected=CASES[case]["map_sha256"]
                scale=1.
                if digest!=expected:
                    raise ValueError(f"frozen occupancy does not match for {scene.name}: {digest}")
            save(path/"map-proof.json",dict(pgm_sha256=digest,source_pgm_sha256=expected,
                        yaml_sha256=file_sha(path/"map.yaml"),physical_pgm_sha256=file_sha(path/"physical.pgm"),
                        size_m=scene.size, resolution=meta["resolution"],origin=meta["origin"],
                        runtime_scale=scale,buffer_m=scene.design_margin,
                        source_geometry_sha256=scene.frozen_geometry_sha256))
        return cfg,scene,self.maps[map_key]

    @staticmethod
    def single_request(cfg,scene,grid):
        overrides=cfg["planner_overrides"]
        margin=overrides["vehicle"].get("safety_margin",.04)
        return dict(grid=encode_grid(grid), limits=planner_limits(overrides,formation=False), allow_reverse=True,
                    task_duration_cap=overrides["task_duration_cap_s"],
                    start=boundary(cfg["start"]),goal=boundary(cfg["goal"]),
                    vehicles=[[0.,0.,scene.vehicle_size[0]+2*margin,scene.vehicle_size[1]+2*margin]],cargo=None)

    @staticmethod
    def formation_input(cfg,scene,grid):
        offsets=dict(zip(scene.vehicle_ids,scene.offsets,strict=True))
        return formation_request(cfg,scene,grid,dict(reference=cfg["start"],offsets=offsets,
                    docks={i:local_pose(cfg["start"],o) for i,o in offsets.items()}))

    def assembly_input(self, case):
        fixture=STAGING[case]
        base,scene,grid=self.inputs(fixture["route"])
        if fixture["route"] not in self.configs:
            self.configs[fixture["route"]]=config_for(fixture["route"],assembly=True)
        cfg=self.configs[fixture["route"]]
        def rad(p):
            return (*p[:2],radians(p[2]))
        starts=[rad(p) for p in fixture["vehicle_starts"]] if "vehicle_starts" in fixture else cfg.get(
            "assembly_starts",scene.assembly_starts)
        ref=rad(fixture["reference"]) if "reference" in fixture else base["start"]
        return cfg,scene,grid,starts,ref

    def call(self, operation, request, budget, folder, **fields):
        payload=dict(operation=operation,request=request,budget_s=budget,**fields)
        save(folder/"native-input.json.gz",payload,compress=True)
        start=perf_counter()
        try:
            process=subprocess.run([self.executable],input=json.dumps(payload,allow_nan=False)+"\n", text=True,
                                   capture_output=True,timeout=None if budget is None else budget+8,check=False)
            wall=perf_counter()-start
            (folder/"native.stdout").write_text(process.stdout)
            (folder/"native.stderr").write_text(process.stderr)
            if process.returncode:
                return dict(status="process_failed",reason=str(process.returncode)),wall
            return json.loads(process.stdout.splitlines()[-1]),wall
        except subprocess.TimeoutExpired as e:
            (folder/"native.stdout").write_bytes(e.stdout or b"")
            (folder/"native.stderr").write_bytes(e.stderr or b"")
            return dict(status="watchdog_timeout",reason="native_process_deadline"),perf_counter()-start

    def single(self, case, method, repeat, folder):
        cfg,scene,grid=self.inputs(case,single=True)
        request=self.single_request(cfg,scene,grid)
        budget=cfg["planner_overrides"]["solve_budget_s"]
        row=self.evaluate_single(method,request,budget,folder,scene=scene)
        return row | dict(map=scene.name,map_sha256=file_sha(self.folder/"maps"/scene.name/"map.pgm"),
                          vehicle_count=1,start=cfg["start"],goal=cfg["goal"])

    def evaluate_single(self, method, request, budget, folder, *, scene=None):
        result,elapsed=self.call("hybrid_astar_a" if method=="hybrid_astar_a" else "solve",request,budget,folder)
        plan=result.get("plan") or []
        save(folder/"native-output.json.gz",result,compress=True)
        trace=result.get("candidate_trace") or result.get("trace") or []
        with (folder/"candidate_trace.jsonl").open("w") as stream:
            for event in trace:
                stream.write(json.dumps(event,allow_nan=False)+"\n")
        start=perf_counter()
        audit=native_call(self.executable,"certify",request,8.,plan=plan) if plan else {}
        audit_wall=perf_counter()-start if plan else None
        save(folder/"single.json.gz",dict(request=request,result=result,certificate=audit),compress=True)
        save(folder/"certificate.json",audit or dict(executable=False,reason="no_returned_plan"))
        stages=result.get("stage_times",{})
        row=dict(raw_status=result.get("status"),reason=result.get("reason"),
                 actual_backend=result.get("actual_backend"),planning_s=elapsed,
                 solve_wall_s=result.get("wall_s",elapsed),audit_wall_s=audit_wall,
                 search_wall_s=stages.get("search_s",stages.get("seed_s")),
                 geometry_wall_s=stages.get("geometry_s"),retime_wall_s=stages.get("retime_s"),
                 first_certified_s=result.get("first_certified_s") or None,
                 budget_s=budget,request_sha256=content_sha(request),certificate=audit.get("reason"),
                 independently_certified=audit.get("executable"),artifact=str(folder.relative_to(self.folder)))
        row["status"]=classify(result.get("status"),row["reason"])
        row.update(planning_wall_s=result.get("wall_s"),process_wall_s=elapsed,
                   deadline_overrun_s=result.get("deadline_overrun_s"),
                   internal_certify_s=stages.get("internal_certify_s"),
                   expansions=result.get("expansions"))
        if plan:
            expected="hybrid_astar_a" if method=="hybrid_astar_a" else "single_hybrid_joint_cpp"
            if row["actual_backend"]!=expected:
                row.update(status="infra_error",reason="unexpected_single_backend")
            elif method=="hybrid_astar_a" and any(p["mode"]!="A" for p in plan if p["kind"]=="motion"):
                row.update(status="certification_failed",reason="non_ackermann_motion")
            elif not audit.get("executable"):
                row.update(status="certification_failed",reason=audit.get("reason","missing_audit"))
            elif result.get("audit",{}).get("executable") is False:
                row.update(status="certification_failed",reason="internal_certificate_rejected")
            elif budget is not None and row["solve_wall_s"]>budget:
                row.update(status="timeout",reason="return_exceeded_planning_budget")
            else:
                row.update(status="passed",phase_sha256=phase_hash(plan,1),**plan_metrics(plan))
                if scene is not None:
                    samples=single_samples(plan)
                    row.update(add_clearance(scene,"single",samples))
                    save(folder/"samples.json.gz",samples,compress=True)
        return row

    def assembly(self, case, method, repeat, folder):
        cfg,scene,grid,starts,ref=self.assembly_input(case)
        overrides=cfg["assembly_planner_overrides"]
        result=plan_assembly(scene,grid,local_pose(ref,scene.cargo.offset),
                             starts=dict(zip(scene.vehicle_ids,starts,strict=True)),strategy=method,
                             profile=cfg["speed_profile"],overrides=overrides)
        save(folder/"assembly.json.gz",result,compress=True)
        row=dict(status=classify(result.get("status"),result.get("reason")),raw_status=result.get("status"),
                 actual_backend=result.get("assembly_strategy"),reason=result.get("reason"), map=scene.name,
                 map_sha256=CASES[STAGING[case]["route"]]["map_sha256"],vehicle_starts=starts,reference=ref,
                 cargo_geometry=dict(size_m=scene.cargo.size,offset_m=scene.cargo.offset,outline_xy_m=scene.cargo.outline),
                 request_sha256=self.protocol["configuration_hashes"]["assembly/"+case],
                 budget_s=min(3600.,max(16,len(starts)**2)*overrides["solve_budget_s"]+20.))
        row.update(assembly_metrics(self.executable,scene,result,overrides,folder))
        if row["status"]=="passed" and (row["actual_backend"]!=method or not row["independently_certified"]):
            row.update(status="certification_failed",reason="independent_assembly_check_failed")
        elif row["status"]=="passed" and row["native_search_wall_s"]>row["budget_s"]:
            row.update(status="timeout",reason="return_exceeded_assembly_budget")
        return row

    def planning(self, case, version, repeat, folder):
        cfg,scene,grid=self.inputs(case)
        four=version!="v5" and len(scene.vehicle_ids)==4
        artifacts=self.protocol["release"][version]
        required=("four_case","four_library") if four else ("hybrid_joint_case","native_library")
        if any(not artifacts[name]["sha256"] for name in required):
            return dict(status="unsupported",reason="missing_verified_four_mount_solver" if four else "missing_release",
                        map=scene.name,vehicle_count=len(scene.vehicle_ids),four_mount_port=four)
        trial=folder/"plan"
        with backend(version):
            raw=run_case(cfg,scene,grid,self.executable,trial,transport_only=True,paper_protocol=True)
        source=read_json(trial/"transport.json.gz")
        result,request,audit=source["result"],source["request"],source["certificate"]
        expected={"v3":"formation_pps_v3","v4":"formation_jmps_v4","v5":"formation_mtcg_v5"}[version]
        plan=result.get("plan") or []
        budget=cfg["planner_overrides"]["solve_budget_s"]
        solver_time=result.get("wall_s",raw["transport_s"])
        row=dict(status=classify(result.get("status"),result.get("reason")),raw_status=result.get("status"),
                 reason=result.get("reason"),certificate=audit.get("reason"),planning_s=raw["transport_s"],
                 solve_wall_s=solver_time,audit_wall_s=raw.get("audit_wall_s"),
                 actual_backend=result.get("actual_backend"),first_certified_s=result.get("first_certified_s") or None,
                 budget_s=budget,request_sha256=content_sha(request),map_sha256=CASES[case]["map_sha256"],
                 map=scene.name,artifact=str(trial.relative_to(self.folder)),four_mount_port=four,
                 vehicle_count=len(scene.vehicle_ids),start=cfg["start"],goal=cfg["goal"],
                 independently_certified=audit.get("executable"))
        if row["request_sha256"]!=content_sha(self.formation_input(cfg,scene,grid)):
            row.update(status="infra_error",reason="offline_request_differs_from_frozen_fixture")
        elif plan:
            if row["actual_backend"]!=expected:
                row.update(status="infra_error",reason="unexpected_transport_backend")
            elif not str(row["raw_status"]).startswith("CERTIFIED") or not audit.get("executable"):
                row.update(status="certification_failed",reason=audit.get("reason") or "uncertified_candidate")
            elif solver_time>budget:
                row.update(status="timeout",reason="return_exceeded_planning_budget")
            else:
                count=len(scene.vehicle_ids)
                row.update(status="passed",phase_sha256=phase_hash(plan,count),**plan_metrics(plan))
                points,sample_audit=transport_samples(self.executable,request,plan)
                if points:
                    row.update(add_clearance(scene,"formation",points))
                    row["vehicle_lengths_m"]=[sum(dist(a["vehicles"][i][:2],b["vehicles"][i][:2])
                                                 for a,b in zip(points,points[1:])) for i in range(count)]
                    cargo_points=[local_pose(p["reference"],scene.cargo.offset) for p in points]
                    row["cargo_center_length_m"]=sum(dist(a[:2],b[:2]) for a,b in zip(cargo_points,cargo_points[1:]))
                    save(trial/"samples.json.gz",points,compress=True)
                else:
                    row["sample_error"]=sample_audit
        return row

    def receipt(self, row, root=None):
        for attempt in reversed(row["attempts"]):
            path=(root or self.folder)/attempt
            if path.exists():
                return read_json(path)
        return None

    def reference(self, section, case, method):
        stage="single" if section=="single-exe" else "planning"
        methods=(method,) if stage=="single" else ("v5","v4","v3")
        inventory=self.offline_inventory or self.inventory
        for solver in methods:
            for repeat in (1,2,3):
                key=f"{stage}/{case}/{solver}/{repeat:02}"
                row=self.receipt(inventory[key],self.reference_batch)
                if not row or row["status"]!="passed":
                    continue
                artifact=self.reference_batch/row["artifact"]/("single.json.gz" if stage=="single" else "transport.json.gz")
                model=read_json(artifact)
                if stage=="single" and (
                        model["request"]!=read_json(self.folder/"fixtures"/stage/(case+".json"))["request"] or
                        content_sha(model["request"])!=row["request_sha256"] or
                        phase_hash(model["result"]["plan"],1)!=row["phase_sha256"] or
                        not model["certificate"].get("executable")):
                    raise ValueError("source reference differs from the independently certified slot")
                reference=self.folder/"references"/case/(solver if stage=="single" else "transport")/"reference.json"
                reference.parent.mkdir(parents=True,exist_ok=True)
                candidate=dict(status="CERTIFIED_POLICY_COMPLIANT",reason="PAPER_FIXED_REFERENCE",
                            plan=model["result"]["plan"],request=model["request"], audit=model["certificate"],
                            source=key,source_batch=self.reference_batch.name,phase_sha256=row["phase_sha256"],
                            source_sha256=file_sha(artifact))
                if reference.exists():
                    if read_json(reference)!=candidate:
                        raise ValueError("a frozen reference changed")
                else:
                    save(reference,candidate)
                return reference
        return None

    def simulator(self, stage, case, variant, repeat, folder):
        fixture=None
        if stage in ("single-exe","control"):
            reference=self.reference(stage,case,variant)
            if not reference:
                return dict(status="not_run",reason="no_certified_reference_in_frozen_repeat_order")
            args=(["single",case,"--method",variant,"--experiment","full_route"] if stage=="single-exe" else
                  ["--case",case,"--stage","transport","--transport-control",variant])
        else:
            try:
                fixture,reference=prepare_special(self.folder,case,repeat,self.inputs("INDOOR_S1_E")[0],
                                                  self.executable)
            except (ValueError,RuntimeError) as error:
                return dict(status="not_run",reason=str(error))
            args=["--case","INDOOR_S1_E","--stage","transport","--transport-control",variant]
        data=read_json(reference)
        expected=phase_hash(data["plan"],len(data["request"]["vehicles"]))
        total=sum(p["duration"] for p in data["plan"])
        timeout=max(75.,total*1.5+45.)
        env=dict(os.environ,COPTRANS_PAPER_BATCH="1",COPTRANS_BATCH_ID=self.folder.name,
                 COPTRANS_CONTROL_REFERENCE=str(reference),COPTRANS_OPTIMIZATION_TITLE=f"论文 V2.1 · {stage}",
                 COPTRANS_OPTIMIZATION_SUMMARY=f"{case} / {variant} / {repeat:02d}")
        if stage=="single-exe":
            env["COPTRANS_OPTIMIZATION_TITLE"]="单车规划 · "+SINGLE_LABELS.get(variant, variant)
        if fixture:
            fixture_path=folder/"fixture.json"
            save(fixture_path,fixture)
            env["COPTRANS_PAPER_FIXTURE"]=str(fixture_path)
        order=["bash","test","--version","v5",*args,"--headless","--no-build","--replay-hz","25",
               "--timeout",str(timeout)]
        save(folder/"launch.json",dict(command=order,reference=str(reference),phase_sha256=expected,
                                       controller="baseline" if stage=="single-exe" else variant))
        log=folder/"launch.log"
        with log.open("w") as stream:
            process=subprocess.Popen(order,cwd=ROOT,env=env,stdout=stream,stderr=subprocess.STDOUT)
            try:
                process.wait(timeout=timeout+50.)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=20.)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        launch=log.read_text(errors="replace")
        archives=re.findall(r"^Run directory (.+)$",launch,re.M)
        if not archives or not (Path(archives[-1])/"result.yaml").is_file():
            return dict(status="infra_error",reason=launch[-700:],exit_code=process.returncode,planned_s=total)
        archive=Path(archives[-1])
        raw=read_yaml(archive/"result.yaml")
        row=control_evidence(stage,variant,raw,launch,archive,expected,total)
        return row | dict(archive=archive.name,archive_path=str(archive),launch_exit_code=process.returncode,
                          reference_source=data.get("source"),reference_sha256=file_sha(reference))

    def record(self):
        self.progress.update(updated_at=now(), counts=dict(Counter(r["status"] for r in self.inventory.values())))
        save(self.progress_file,self.progress)

    def run(self, selected):
        for key,r in self.inventory.items():
            stage,case,method,repeat=r["section"],r["case"],r["method"],r["repeat"]
            if not selected(stage,case,method):
                continue
            if r["status"] not in ("pending","running","infra_error"):
                continue
            last=self.receipt(r)
            if last and last["status"]!="infra_error":
                r["status"]=last["status"]
                self.record()
                continue
            if r["status"]=="running" and r["attempts"] and last is None:
                path=self.folder/r["attempts"][-1]
                save(path,dict(status="infra_error",reason="interrupted_attempt",case=case,variant=method,
                               section=stage,repeat=repeat,attempt_id=len(r["attempts"]),finished_at=now()))
            first=len(r["attempts"])+1
            for attempt in range(first,4):
                folder=self.folder/key/f"attempt_{attempt:03d}"
                folder.mkdir(parents=True,exist_ok=True)
                result=folder/"result.json"
                r["status"]="running"
                r["attempts"].append(str(result.relative_to(self.folder)))
                self.record()
                print(stage,case,method,repeat,attempt,flush=True)
                started=now()
                try:
                    dispatch={"single":self.single,"assembly":self.assembly,"planning":self.planning}
                    row=(dispatch[stage](case,method,repeat,folder) if stage in dispatch else
                         self.simulator(stage,case,method,repeat,folder))
                except Exception as error:
                    (folder/"error.log").write_text(traceback.format_exc())
                    row=dict(status="infra_error",reason=f"{type(error).__name__}: {error}")
                row.update(case=case,variant=method,section=stage,repeat=repeat,attempt_id=attempt,
                           started_at=started,finished_at=now(),build=self.build,protocol_sha256=self.protocol["protocol_sha256"])
                save(result,row)
                r["status"]=row["status"]
                self.record()
                print(row["status"],row.get("reason"),flush=True)
                if row["status"]!="infra_error":
                    break
            if r["status"]=="running":
                r["status"]="infra_error"
                self.record()
            self.history_summary(stage,case,method)

    def history_summary(self, stage,case,method):
        if stage not in ("assembly","planning","single"):
            return
        folder=self.folder/stage/case/method
        rows=[self.receipt(self.inventory[f"{stage}/{case}/{method}/{i:02}"]) for i in (1,2,3)]
        rows=[r for r in rows if r]
        if not rows:
            return
        passed=[r for r in rows if r["status"]=="passed"]
        row=dict((passed or rows)[0])
        row.update(repeats=len(rows),passed_repeats=len(passed))
        for field in ("planning_s","solve_wall_s","planned_s","switches","length_m","min_clearance_m"):
            source=rows if stage=="single" and field=="solve_wall_s" else passed
            vals=[r[field] for r in source if r.get(field) is not None]
            if vals:
                row[field]=median(vals)
        save(folder/"result.json",row)
        if stage=="assembly":
            source=folder/f"{row['repeat']:02d}"/f"attempt_{row['attempt_id']:03d}"/"assembly.json.gz"
            if source.exists():
                shutil.copyfile(source,folder/"assembly.json.gz")

    def preflight(self, mode):
        parent=self.folder/"preflight"
        parent.mkdir(exist_ok=True)
        cfg,scene,grid=self.inputs(SINGLES[0],single=True)
        real=self.single_request(cfg,scene,grid)
        base_cfg=None if self.single_only else self.inputs("INDOOR_S1_E")[0]
        for case in ("C-G01","C-D03"):
            if mode in ("offline","all"):
                try:
                    prepare_special(self.folder,case,1,base_cfg,self.executable)
                except (ValueError,RuntimeError) as error:
                    save(parent/f"{case}-reference-error.json",dict(reason=str(error)))
        if mode=="closed-loop":
            for case in ("C-G01","C-D03"):
                folder=parent/(case+"-closed-loop")
                folder.mkdir(exist_ok=True)
                if not (folder/"result.json").exists():
                    result=self.simulator("control-"+case[2].lower(),case,"sccc",1,folder)
                    save(folder/"result.json",result)
            return
        grids=dict(width=100,height=100,resolution=.10,origin=[0.,0.],occupied_runs=[])
        cases={
            "H01":dict(start=boundary([3.,3.,0.]),goal=boundary([5.,3.,0.])),
            "H02":dict(start=boundary([3.,3.,0.]),goal=boundary([1.,3.,0.])),
            "H03":dict(start=boundary([4.,4.,0.]),goal=boundary([4.,4.,1.571])),
            "H04":dict(start=boundary([4.,4.,0.]),goal=boundary(
                [4.+1.001*real["limits"]["radius"],4.+1.001*real["limits"]["radius"],np.pi/2])),
            "H05":dict(start=boundary([4.,4.,0.]),goal=boundary([-1.,4.,0.])),
        }
        for name,update in cases.items():
            folder=parent/name
            folder.mkdir(exist_ok=True)
            if not (folder/"result.json").exists():
                result=self.evaluate_single("hybrid_astar_a",real | dict(grid=grids) | update,8.,folder)
                save(folder/"result.json",result)
        for stage,case,method in (("single",SINGLES[0],"hybrid_astar_a"),("single",SINGLES[0],"aos"),
            ("assembly","AS02_01","full"),("planning","INDOOR_S1_E","v5"),
            ("planning","V41_C_01","v3"),("planning","V41_C_01","v4")):
            if self.single_only and stage!="single":
                continue
            folder=parent/stage/case/method
            folder.mkdir(parents=True,exist_ok=True)
            if not (folder/"result.json").exists():
                row=getattr(self,stage)(case,method,1,folder)
                save(folder/"result.json",row)


def phase_hash(phases, count):
    """Compare the phase clocks and geometry independently of publication epoch."""
    normalized=[]
    for p in phases:
        mode=p["mode"] if isinstance(p["mode"],str) else "AOS"[p["mode"]]
        kind=p["kind"] if isinstance(p["kind"],str) else ("motion","prepare","hold")[p["kind"]]
        def numbers(values):
            return [float(v) if v else 0. for v in values]
        pieces=[list(map(numbers,[s[k] for k in ("x","y","yaw")] if isinstance(s,dict) else s))
                for s in p["pieces"]]
        normalized.append([kind,mode,float(p["duration"]),float(p.get("cruise_ramp_fraction",0.)),
                           p["gear"][:count],numbers(p["heading0"][:count]),numbers(p["heading1"][:count]),pieces])
    return content_sha(normalized)


def control_evidence(stage, variant, raw, launch, archive, expected, total):
    from test_history.archive import loop_metrics
    measured=loop_metrics(raw)
    trace=archive/"timing_trace.jsonl"
    events=[json.loads(line) for line in trace.read_text().splitlines() if line] if trace.exists() else []
    completed=next((e for e in reversed(events) if e.get("phase")=="COMPLETE" and e.get("start_ns")),None)
    start=next((e for e in events if e.get("event")=="permit_enabled" and e.get("start_ns")),None)
    finished=next((e for e in reversed(events) if e.get("event")=="finish"),None)
    began_ns=start["start_ns"] if start else None
    end_ns=completed["ros_time_ns"] if completed else finished["ros_time_ns"] if finished else None
    if began_ns and end_ns and end_ns>=began_ns:
        measured["execution_s"]=(end_ns-began_ns)*1e-9
    observed=next((e["transport_control"] for e in reversed(events)
                   if e.get("event")=="native_group_admission" and e.get("transport_control")),None)
    model=archive/"trajectories/model.json.gz"
    actual=None
    if model.exists():
        retained=read_json(model)
        actual=phase_hash(retained["phases"],len(retained["request"]["vehicles"]))
    simulation_ready=(bool(re.search(r"\[gz-\d+\]: process started",launch)) and
                      "COPTRANS_SIMULATION_READY" in launch)
    reason=raw.get("reason")
    status=classify(raw["status"],reason)
    if not simulation_ready:
        status="infra_error"
    if status=="passed" and (actual!=expected or observed!=("baseline" if stage=="single-exe" else variant)):
        status,reason="infra_error","actual reference or controller differs"
    if status=="passed" and measured["execution_s"] is None:
        status,reason="infra_error","execution clock is missing"
    return dict(status=status,raw_status=raw["status"],reason=reason,
                simulation_ready=simulation_ready,observed_controller=observed, map=raw.get("scenario"),
                expected_phase_sha256=expected,phase_sha256=actual,actual_s=measured["execution_s"],
                planned_s=total,plan_start_ns=began_ns,end_ns=end_ns,metrics=measured,
                max_mount_error_m=measured.get("mount_m"),max_pairwise_spacing_error_m=measured.get("spacing_m"))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("section",choices=("all","list","preflight","offline","closed-loop",*matrix()))
    cli.add_argument("--output",type=Path)
    cli.add_argument("--case",action="append")
    cli.add_argument("--method",action="append")
    cli.add_argument("--single-budget-s",type=float,
                     help="separate six-map sensitivity study, same solver time limit for both methods")
    cli.add_argument("--preflight-mode",choices=("all","offline","closed-loop","single"),default="offline")
    cli.add_argument("--offline-reference",type=Path,
                     help="import certified references from a completed compatible offline batch")
    args=cli.parse_args()
    if args.single_budget_s is not None and (
            args.section!="single" or args.case or args.method or not 0 < args.single_budget_s <= 3600):
        cli.error("--single-budget-s requires single, both methods, all maps, and a budget in (0, 3600]")
    if args.section in ("single","single-exe"):
        if set(args.method or [])-set(SINGLE_METHODS):
            cli.error("--method requires aos or hybrid_astar_a")
        if set(args.case or [])-set(SINGLES):
            cli.error("unknown single-vehicle case")
    if args.section=="list":
        print("Single methods:", " / ".join(f"{label} (--method {name})" for name,label in SINGLE_LABELS.items()))
        counts=Counter(stage for stage,*_ in slots())
        for k,items in matrix().items():
            print(k,counts[k]," ".join(dict.fromkeys(c for c,_ in items)))
        return
    folder=(args.output or RUNS/("thesis_"+datetime.now().strftime("%Y%m%d_%H%M%S"))).resolve()
    folder.mkdir(parents=True,exist_ok=True)
    def selected(stage,case,method):
        requested=(args.section=="all" or args.section==stage or
                   args.section=="offline" and stage in ("single","assembly","planning") or
                   args.section=="closed-loop" and stage not in ("single","assembly","planning"))
        return requested and (not args.case or case in args.case) and (not args.method or method in args.method)
    with (folder/".paper.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.offline_reference and args.section not in (
                "closed-loop","single-exe","control-b","control-g","control-d","control","preflight"):
            cli.error("--offline-reference is for closed-loop experiments")
        single_only=args.section in ("single","single-exe") or (
            args.section=="preflight" and args.preflight_mode=="single")
        frozen=folder/"protocol.json"
        if single_only and frozen.exists() and "planning" in read_json(frozen).get("cases",{}):
            single_only=False  # allow selecting single slots in a full-matrix batch
        suite=Experiments(folder,args.offline_reference.resolve() if args.offline_reference else None,
                          single_budget_s=args.single_budget_s,single_only=single_only)
        print("Paper results",folder,flush=True)
        if args.section in ("all","preflight"):
            suite.preflight(args.preflight_mode)
            if args.section=="preflight":
                return
        if args.section=="single-exe":
            pending=[r for r in (suite.offline_inventory or suite.inventory).values()
                     if r["section"]=="single" and selected("single-exe",r["case"],r["method"])
                     and r["status"] in ("pending","running")]
            if pending:
                cli.error("complete the selected 8 s single slots before single-exe")
        suite.run(selected)
        if suite.single_only:
            from paper_report import Archive
            summary=Archive(folder,history_only=True)
            for error in summary.errors:
                print("History warning",error,flush=True)


if __name__=="__main__":
    main()

"""Validate MTCG section reachability on frozen paper requests (offline)."""
import argparse
from datetime import datetime
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
from statistics import median
import subprocess
import time
import sys

import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
RUNS = PROJECT / "reports/runs"
sys.path.insert(0, str(PROJECT / "ros2_ws/src/fwis_hybrid_joint"))
from mtcg_planner import native, solve


def read(path):
    with (gzip.open(path, "rt") if path.suffix==".gz" else path.open()) as stream:
        return json.load(stream)




# Gauss-Legendre quadrature of the reference-speed norm on each Bezier span.
_nodes, _weights = np.polynomial.legendre.leggauss(12)
_u = (_nodes+1.)/2.
_derivative_basis = np.array([math.comb(4,k)*_u**k*(1.-_u)**(4-k) for k in range(5)])


def phase_metrics(plan):
    moving = [p for p in plan if p["kind"]=="motion"]
    drive = [p for p in moving if p["mode"] in ("A","O")]
    length = 0.
    for phase in drive:
        pieces = np.asarray(phase["pieces"])[:, :2, :]
        velocity = 5.*np.diff(pieces,axis=2)@_derivative_basis
        length += float(np.sum(np.linalg.norm(velocity,axis=1)@(_weights/2.)))
    drive_s = sum(p["duration"] for p in drive)
    spin_s = sum(p["duration"] for p in moving if p["mode"]=="S")
    return dict(reference_length_m=length, drive_s=drive_s, spin_s=spin_s, motion_s=drive_s+spin_s,
                prepare_s=sum(p["duration"] for p in plan if p["kind"]=="prepare"),
                hold_s=sum(p["duration"] for p in plan if p["kind"]=="hold"),
                mean_drive_speed_mps=length/drive_s if drive_s else None)


def inspect_previous(folder, inputs, previous, verifier):
    """Replay the archived planner blind. The 1% speed probe is diagnostic only."""
    binary = folder/"build/hybrid_joint_case"
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (str(binary.parent),env.get("LD_LIBRARY_PATH"))))
    p = subprocess.run([sys.executable,str(folder/"mtcg_planner.py"),"--binary",str(binary)],
                       input=json.dumps(inputs), text=True, capture_output=True, check=True,
                       timeout=inputs["budget_s"]+30, env=env)
    witness = json.loads(p.stdout).get("witness", {})
    plan = witness.get("plan", [])
    proof = native(verifier, dict(inputs, operation="certify", plan=plan)) if plan else {}
    if not proof.get("executable") or abs(witness["duration_s"]-previous["duration_s"])>1.e-5:
        raise ValueError("previous witness did not reproduce its archived, certified duration")
    i, phase = max(((i,p) for i,p in enumerate(plan) if p["kind"]=="motion" and p["mode"] in ("A","O")),
                   key=lambda v:v[1]["duration"])
    probe = list(plan)
    probe[i] = dict(phase,duration=.99*phase["duration"])
    audit = native(verifier,dict(inputs,operation="certify",plan=probe))
    challenge = dict(duration_factor=.99, phase_index=i, spans=len(phase["pieces"]), audit=audit)
    if not audit["executable"] and audit["phase"]==i:
        z = .5*(audit["u0"]+audit["u1"])*len(phase["pieces"])
        j = min(int(z),len(phase["pieces"])-1)
        x = z-j
        weights = [math.comb(5,k)*x**k*(1.-x)**(5-k) for k in range(6)]
        xy = np.asarray(phase["pieces"][j])[:2]@weights
        challenge.update(span=j+1, reference_xy=xy.tolist())
    return dict(phase_metrics(plan), independent_audit=proof, speed_probe=challenge)


def measure(version, binary, audit_binary, inputs, baseline_auditor):
    start = time.perf_counter()
    if version=="v4":
        data = native(binary, dict(inputs, operation="solve"))
        summary = data
    else:
        data = solve(binary, **inputs)
        summary = data.get("witness", {})
    wall = time.perf_counter()-start
    plan = summary.get("plan", [])
    proof = native(audit_binary, dict(inputs, operation="certify", plan=plan)) if plan else {}
    baseline_proof = native(baseline_auditor, dict(inputs, operation="certify", plan=plan)) if plan and baseline_auditor else {}
    success = bool(proof.get("executable") and wall<=inputs["budget_s"] and
                   (not baseline_auditor or baseline_proof.get("executable")))
    modes = [phase["mode"] for phase in plan if phase["kind"]=="motion"]
    result = dict(wall_s=wall, duration_s=summary.get("duration_s"), success=success,
                  mode_sequence="".join(modes), switches=sum(a!=b for a,b in zip(modes,modes[1:])) if modes else None,
                  terminal_alignment=summary.get("terminal_alignment"), independent_audit=proof,
                  reason=summary.get("reason", data.get("reason", data["status"])), v4_audit=baseline_proof)
    if plan:
        result.update(phase_metrics(plan))
    if wall>inputs["budget_s"]:
        result["reason"]="WALL_BUDGET"
    return result, data


def evaluate(case, folder, blade, binary, repeats, baseline_binary, prior, prior_folder):
    if blade:
        model, archive = read(folder/"native_model.json"), read(folder/"offline.json")
        request, options = model["request"], model.get("solve_options", {})
        budget = archive["native_solver"]["budget_s"]
    else:
        request = read(folder/"transport.json.gz")["request"]
        payload = read(folder/"repeats.json.gz")["payload"]
        options, budget = payload.get("options", {}), payload["budget_s"]
    inputs = dict(request=request, options=options, budget_s=budget)
    digest = hashlib.sha256(json.dumps(inputs, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    runs = {"v4": [], "v5": []}
    row = dict(case=case, vehicles=len(request["vehicles"]), input_sha256=digest, budget_s=budget,
               repeats=runs, lost=0, added=0)
    timing = {"exhaustive": [], "filtered": []}
    for rep in range(repeats):
        order = ("v4","v5") if rep%2==0 else ("v5","v4")
        for version in order:
            if version=="v4" and not baseline_binary:
                continue
            item, data = measure(version, baseline_binary if version=="v4" else binary, binary, inputs, baseline_binary)
            runs[version].append(item)
            if version!="v5":
                continue
            timing["filtered"].append(data.get("assessment_s", 0.))
            filtered_ids = set(data.get("certified_ids", []))
            if rep==0:
                sections = data.get("sections", [])
                row.update(status=data["status"], guide_s=data["guide_s"], intervals=max(0,len(sections)-1),
                           trials=data.get("trials",0), screened_out=data.get("screened_out",0),
                           certified=len(filtered_ids), swept=data.get("swept",0), per_section=sections,
                           covered=sum(bool(k["A"] or k["O"]) for k in sections[:-1]),
                           boundary_connected=data.get("connected",False), furthest=data.get("furthest"),
                           earliest=data.get("earliest"), meeting=data.get("meeting"),
                           connection_s=data.get("connection_s"), construction_s=data.get("construction_s"),
                           assessment_s=data.get("assessment_s"), inconclusive=data.get("inconclusive",0))
        # An untimed control measures proof screening and verifies that exactly
        # the same directed relations survive. It cannot supply a mission plan.
        control = solve(binary, **inputs, prefilter=False, probe=False)
        exhaustive_ids = set(control.get("certified_ids", []))
        row["lost"] = max(row["lost"], len(exhaustive_ids-filtered_ids))
        row["added"] = max(row["added"], len(filtered_ids-exhaustive_ids))
        if control["status"]!="ANALYZED" or row["lost"] or row["added"]:
            row["status"]="MISMATCH"
        timing["exhaustive"].append(control.get("assessment_s", 0.))
    row.update(timing=timing, exhaustive_s=median(timing["exhaustive"]), filtered_s=median(timing["filtered"]))
    for version, samples in runs.items():
        if not samples:
            continue
        mid = median(v["wall_s"] for v in samples)
        selected = min(samples,key=lambda v:abs(v["wall_s"]-mid))
        row[version+"_wall_s"]=mid
        row[version+"_passed_repeats"]=sum(v["success"] for v in samples)
        complete=all(v["success"] for v in samples)
        if version=="v4":
            row.update(v4_breakdown={k:selected.get(k) for k in ("reference_length_m","drive_s","spin_s","motion_s","prepare_s","hold_s","mean_drive_speed_mps")},
                       v4_solver_audit=dict(executable=complete), v4_transport_s=selected["duration_s"],
                       v4_switches=selected["switches"],v4_terminal_alignment=selected["terminal_alignment"])
        else:
            row["witness"]=dict(selected,status="CERTIFIED_WITNESS" if complete and row["status"]=="ANALYZED"
                                else "UNCERTIFIED_WITNESS")
    if prior:
        if prior["input_sha256"]!=digest or prior["witness"]["status"]!="CERTIFIED_WITNESS":
            raise ValueError(f"{case} does not match the certified previous run")
        old=prior["witness"]
        previous=dict(duration_s=old["duration_s"],switches=old["switches"],mode_sequence=old["mode_sequence"],
                      v4_transport_s=prior.get("v4_transport_s"),wall_s=prior["v5_wall_s"])
        previous["regressed_vs_v4"]=previous["v4_transport_s"] is not None and old["duration_s"]>previous["v4_transport_s"]
        if prior_folder and previous["regressed_vs_v4"]:
            previous.update(inspect_previous(prior_folder,inputs,previous,baseline_binary or binary))
        row["previous"]=previous
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cts", type=Path, default=RUNS/"20261203_133308_cts_shared_aos/optimized")
    parser.add_argument("--blade", type=Path, default=RUNS/"20261203_142459_blade_paper_pair/latest")
    parser.add_argument("--binary", type=Path, default=PROJECT/"ros2_ws/build/fwis_hybrid_joint/hybrid_joint_case")
    parser.add_argument("--v4-binary", type=Path, help="native case runner built from the v4 revision being compared")
    parser.add_argument("--v4-revision", help="source revision used for --v4-binary")
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--case", action="append")
    parser.add_argument("--previous-report",type=Path,help="same-input archived v5 report for regression attribution")
    parser.add_argument("--inspect-previous",type=Path,help="previous package source with its Release runner in build/")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    prior = read(args.previous_report) if args.previous_report else {}
    prior_cases = {r["case"]:r for r in prior.get("cases",[])}
    if args.inspect_previous and not prior:
        parser.error("--inspect-previous requires --previous-report")
    if prior and args.v4_revision and prior.get("v4_revision")!=args.v4_revision:
        parser.error("previous report uses a different v4 baseline")
    if args.inspect_previous:
        guide=args.inspect_previous/"mtcg_planner.py"
        if hashlib.sha256(guide.read_bytes()).hexdigest()!=prior.get("guide_sha256"):
            parser.error("previous guide does not match the archive")
    if args.repeat<1:
        parser.error("--repeat must be positive")
    if bool(args.v4_binary)!=bool(args.v4_revision):
        parser.error("provide --v4-binary and --v4-revision together")
    cases = [(p.parent.name, p.parent, False) for p in sorted(args.cts.glob("*/transport.json.gz"))]
    cases += [(p.parent.name, p.parent, True) for p in sorted(args.blade.glob("*/native_model.json"))]
    if (not args.case and (sum(not c[2] for c in cases), sum(c[2] for c in cases))!=(12, 3)) or (
            args.case and set(args.case)-{c[0] for c in cases}):
        parser.error("cannot find all requested frozen paper cases in the archive inputs")
    report = dict(algorithm="MTCG P2 · 分段调速与必经区域联合选点", generated_at=datetime.now().astimezone().isoformat(),
                  code_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=PROJECT, text=True).strip(),
                  branch=subprocess.check_output(["git", "branch", "--show-current"], cwd=PROJECT, text=True).strip(),
                  repeats=args.repeat, baseline_sources=[str(args.cts), str(args.blade)],
                  binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest(),
                  planner_library_sha256=hashlib.sha256((args.binary.parent/"libfwis_hybrid_joint.so").read_bytes()).hexdigest(),
                  guide_sha256=hashlib.sha256((PROJECT/"ros2_ws/src/fwis_hybrid_joint/mtcg_planner.py").read_bytes()).hexdigest(),
                  cases=[])
    if prior:
        report.update(previous_algorithm=prior["algorithm"],previous_revision=prior["code_revision"])
    if args.inspect_previous:
        old_bin=args.inspect_previous/"build/hybrid_joint_case"
        report["previous_replay_build"]={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                                         for p in (old_bin,old_bin.parent/"libfwis_hybrid_joint.so")}
    if args.v4_binary:
        report.update(v4_revision=args.v4_revision,
                      v4_binary_sha256=hashlib.sha256(args.v4_binary.read_bytes()).hexdigest(),
                      v4_library_sha256=hashlib.sha256((args.v4_binary.parent/"libfwis_hybrid_joint.so").read_bytes()).hexdigest())
    args.output.parent.mkdir(exist_ok=True, parents=True)
    for case, folder, blade in cases:
        if args.case and case not in args.case:
            continue
        row = evaluate(case, folder, blade, args.binary, args.repeat, args.v4_binary,
                       prior_cases[case] if prior else None, args.inspect_previous)
        report["cases"].append(row)
        temp = args.output.with_name(args.output.name+".tmp")
        temp.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
        temp.replace(args.output)
        print(case, row["witness"]["status"], row["v5_passed_repeats"], "/", args.repeat, flush=True)


if __name__=="__main__":
    main()

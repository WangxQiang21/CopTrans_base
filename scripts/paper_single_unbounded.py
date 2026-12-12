#!/usr/bin/env python3
"""Isolated Hybrid A* experiment without a planning deadline, on frozen requests."""
import argparse
from difflib import unified_diff
import fcntl
from pathlib import Path
import shutil
import subprocess

from paper_matrix import (ROOT, SINGLES, content_sha, file_sha, load_experiment_scene,
                          native_executable, now, read_json, save)
from paper_single_resolution import ResolutionStudy, build_driver


def prepare(dest, improved):
    # Only the isolated study driver accepts a null planning budget. No production defaults change.
    bench=ROOT/"ros2_ws/src/fwis_hybrid_joint/benchmark"
    base=(bench/"run_case.cpp").read_text()
    hook="if (operation==\"hybrid_astar_a\") ackermann=hj::benchmark::hybrid_astar_a(r,deadline);"
    if base.count(hook)!=1:
        raise ValueError("unexpected driver")
    body=base.replace(hook,'''if (operation=="hybrid_astar_a") {
    if (!input.isMember("budget_s") || !input["budget_s"].isNull()) throw std::invalid_argument("expected null budget");
    ackermann=hj::benchmark::hybrid_astar_a(r,hj::Clock::time_point::max());
  }''').replace('out["deadline_overrun_s"]=std::max(0.,wall-budget);','out["deadline_overrun_s"]=Value();')
    shutil.copy2(bench/"ackermann_hybrid_astar.hpp",dest)
    if improved:
        shutil.copy2(Path(__file__).with_name("bidirectional_ackermann.hpp"),dest)
        body=body.replace('#include "ackermann_hybrid_astar.hpp"', '#include "bidirectional_ackermann.hpp"')
        body=body.replace('ackermann=hj::benchmark::hybrid_astar_a(', 'ackermann=hj::benchmark::bidirectional_a(')
    (dest/"run_case.cpp").write_text(body)
    (dest/"driver.diff").write_text("".join(unified_diff(base.splitlines(True),body.splitlines(True),
                                                       "release/run_case.cpp","study/run_case.cpp")))
    return build_driver(dest)


class Study(ResolutionStudy):
    def __init__(self,source,out,improved):
        self.batch=source
        self.folder=out
        self.protocol_file=out/"protocol.json"
        self.progress_file=out/"progress.json"
        parent=read_json(source/"protocol.json")
        if parent["study"]!="single_budget_sensitivity":
            raise ValueError("expected original sensitivity archive")
        self.build=parent["build"]
        self.inventory={k:v for k,v in parent["slots"].items() if v["method"]=="hybrid_astar_a"}
        if set(self.inventory)!={f"single/{c}/hybrid_astar_a/{n:02d}" for c in SINGLES for n in (1,2,3)}:
            raise ValueError("expected all six maps and three repeats")
        self.executable=native_executable()
        release=parent["release"]["v5"]
        if (file_sha(self.executable)!=release["hybrid_joint_case"]["sha256"] or
            file_sha(self.executable.parents[1]/"libfwis_hybrid_joint.so")!=release["native_library"]["sha256"]):
            raise ValueError("use the original audit library and release")
        dest=out/"build"
        dest.mkdir(exist_ok=True)
        sources=[Path(__file__),ROOT/"scripts/paper_matrix.py",ROOT/"scripts/paper_single_resolution.py",
                 ROOT/"ros2_ws/src/fwis_hybrid_joint/benchmark/run_case.cpp",
                 ROOT/"ros2_ws/src/fwis_hybrid_joint/benchmark/ackermann_hybrid_astar.hpp"]
        if improved:
            sources.append(Path(__file__).with_name("bidirectional_ackermann.hpp"))
        hashes={p.name:file_sha(p) for p in sources}
        if self.protocol_file.exists():
            self.protocol=read_json(self.protocol_file)
            if (self.protocol['sources']!=hashes or self.protocol['parent']!=parent["protocol_sha256"] or
                    any(file_sha(dest/k)!=v for k,v in self.protocol["files"].items())):
                raise ValueError("changed inputs or binary. Start a new folder")
            self.driver=dest/"hybrid_joint_case"
        else:
            self.driver,cmd=prepare(dest,improved)
            (out/"scripts").mkdir(exist_ok=True)
            for p in sources:
                shutil.copy2(p,out/"scripts")
            for name in ("maps","fixtures"):
                shutil.copytree(source/name,out/name,dirs_exist_ok=True)
            body=dict(study="single_unbounded",batch=out.name,profile="bidirectional" if improved else "original",
                      parent=parent["protocol_sha256"],source_batch=source.name,build=self.build,release=release,
                      sources=hashes,files={f.name:file_sha(f) for f in dest.iterdir()},compile=cmd,
                      single_budget_s=None,task_duration_cap_s=300,independent_check_s=8,slots=self.inventory,
                      commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                      branch=subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip())
            self.protocol=body | dict(protocol_sha256=content_sha(body),started_at=now())
            save(self.protocol_file,self.protocol)
        self.progress=read_json(self.progress_file) if self.progress_file.exists() else dict(
            protocol_sha256=self.protocol["protocol_sha256"],slots=self.inventory)
        if self.progress["protocol_sha256"]!=self.protocol["protocol_sha256"]:
            raise ValueError("cannot mix records")
        self.inventory=self.progress["slots"]
        self.record()

    def single(self,case,method,repeat,folder):
        fixture=read_json(self.folder/"fixtures/single"/(case+".json"))
        req=fixture["request"]
        src=self.batch/"single"/case/method/f"{repeat:02d}"/"attempt_001"
        if req!=read_json(src/"native-input.json.gz")["request"] or req["task_duration_cap"]!=300.:
            raise ValueError("mismatched input")
        scene=load_experiment_scene(fixture["config"])
        row=self.evaluate_single(method,req,None,folder,scene=scene)
        grid_hash=file_sha(self.folder/"maps"/case/"map.pgm")
        if grid_hash!=read_json(src/"result.json")["map_sha256"]:
            raise ValueError("mismatched map")
        return row | dict(map=scene.name,map_sha256=grid_hash,vehicle_count=1,profile=self.protocol["profile"],
                          start=req["start"]["reference"],goal=req["goal"]["reference"],
                          driver_sha256=self.protocol["files"][self.driver.name])


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--original",action="store_true")
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    with (args.output/".paper.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        Study(args.source.resolve(),args.output.resolve(),not args.original).run(lambda *_:True)

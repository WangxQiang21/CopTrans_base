#!/usr/bin/env python3
"""Control for search discretization, in an isolated copy of the single-car benchmark."""
import argparse
from difflib import unified_diff
import fcntl
from pathlib import Path
import shutil
import subprocess

from paper_matrix import (Experiments, ROOT, SINGLES, content_sha, file_sha, load_experiment_scene,
                          native_executable, now, read_json, save)


def compile_benchmark(dest):
    """Compile only the benchmark driver. Link the installed, unchanged solver and certifier."""
    package=ROOT/"ros2_ws/src/fwis_hybrid_joint"
    src=package/"benchmark"
    header="ackermann_hybrid_astar.hpp"
    original=(src/header).read_text()
    modified=original
    for old,new in (("position_bin = .10;", "position_bin = .05;"),
                    ("heading_bins = 36;", "heading_bins = 72;"),
                    ("primitive_length = .20;", "primitive_length = .10;")):
        if modified.count(old)!=1:
            raise ValueError("benchmark discretization changed")
        modified=modified.replace(old,new)
    (dest/"resolution.diff").write_text("".join(unified_diff(original.splitlines(True),
        modified.splitlines(True),"original/"+header,"fine/"+header)))
    (dest/header).write_text(modified)
    shutil.copy2(src/"run_case.cpp",dest)
    return build_driver(dest)


def build_driver(dest):
    package=ROOT/"ros2_ws/src/fwis_hybrid_joint"
    install=ROOT/"ros2_ws/install"
    src=package/"benchmark"
    # Relative ../src includes from the archived driver resolve via -I<original benchmark>.
    exe=dest/"hybrid_joint_case"
    args=["c++","-std=c++17","-O3","-DNDEBUG","-I"+str(src),"-I"+str(package/"include"),
          "-I"+str(install/"fwis_common/include"),"-I/opt/ros/humble/include/nav_msgs",
          "-isystem",str(install/"fwis_planning_core/include"),"-isystem","/usr/include/jsoncpp",
          "run_case.cpp","-o",exe.name,"-L"+str(install/"fwis_hybrid_joint/lib"),"-lfwis_hybrid_joint",
          str(install/"fwis_planning_core/lib/libfwis_planning_core.a"),"-ljsoncpp"]
    subprocess.run(args,cwd=dest,check=True)
    return exe,args


class ResolutionStudy(Experiments):
    """Reuse the native input, independent validation and slot/attempt recorder unchanged."""
    def __init__(self, batch):
        parent=read_json(batch/"protocol.json")
        if parent.get("study")!="single_budget_sensitivity":
            raise ValueError("use the output of --paper single --single-budget-s")
        self.folder=batch/"resolution"
        self.folder.mkdir(exist_ok=True)
        self.progress_file=self.folder/"progress.json"
        self.protocol_file=self.folder/"protocol.json"
        self.batch=batch
        self.inventory={k:v for k,v in parent["slots"].items() if v["method"]=="hybrid_astar_a"}
        if len(self.inventory)!=3*len(SINGLES):
            raise ValueError("expected three offline repeats on every single map")
        release=parent["release"]["v5"]
        self.executable=native_executable()
        if (file_sha(self.executable)!=release["hybrid_joint_case"]["sha256"] or
            file_sha(self.executable.parents[1]/"libfwis_hybrid_joint.so")!=release["native_library"]["sha256"]):
            raise ValueError("use the original Release and audit library")
        self.build=parent["build"]
        dest=self.folder/"build"
        dest.mkdir(exist_ok=True)
        self.driver,command=compile_benchmark(dest)
        body=dict(study="single_resolution_sensitivity",parent=parent["protocol_sha256"],
                  single_budget_s=parent["single_budget_s"],build=self.build,release=release,
                  hybrid_astar_a=parent["hybrid_astar_a"] | dict(xy_m=.05,yaw_deg=5,primitive_m=.1),
                  timing=parent["timing"],compile=command,files={f.name:file_sha(f) for f in dest.iterdir()},
                  matrix_sha256=file_sha(ROOT/"scripts/paper_matrix.py"),script_sha256=file_sha(Path(__file__)),
                  slots=self.inventory)
        digest=content_sha(body)
        if self.protocol_file.exists():
            self.protocol=read_json(self.protocol_file)
            if self.protocol["protocol_sha256"]!=digest:
                raise ValueError("resolution study protocol mismatch")
        else:
            self.protocol=body | dict(protocol_sha256=digest,started_at=now())
            save(self.protocol_file,self.protocol)
            shutil.copy2(__file__,batch/"scripts")
        self.progress=read_json(self.progress_file) if self.progress_file.exists() else dict(
            protocol_sha256=digest,slots=self.inventory)
        if self.progress["protocol_sha256"]!=digest:
            raise ValueError("resolution study progress mismatch")
        self.inventory=self.progress["slots"]
        self.record()

    def call(self,*args,**kwargs):
        # Only the search process changes. evaluate_single rechecks with the original binary.
        audit_binary=self.executable
        try:
            self.executable=self.driver
            return super().call(*args,**kwargs)
        finally:
            self.executable=audit_binary

    def single(self,case,method,repeat,folder):
        source=self.batch/"single"/case/method/f"{repeat:02d}"/"attempt_001"
        payload=read_json(source/"native-input.json.gz")
        fixture=read_json(self.batch/"fixtures/single"/(case+".json"))
        req=fixture["request"]
        if payload!=dict(request=req,budget_s=self.protocol["single_budget_s"],operation=method):
            raise ValueError("input differs from corresponding budget study")
        scene=load_experiment_scene(fixture["config"])
        row=self.evaluate_single(method,req,payload["budget_s"],folder,scene=scene)
        return row | dict(map=scene.name,map_sha256=file_sha(self.batch/"maps"/scene.name/"map.pgm"),
                          vehicle_count=1,start=req["start"]["reference"],goal=req["goal"]["reference"],
                          driver_sha256=self.protocol["files"][self.driver.name])


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("batch",type=Path)
    args=cli.parse_args()
    with (args.batch/".paper.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        ResolutionStudy(args.batch.resolve()).run(lambda *_:True)

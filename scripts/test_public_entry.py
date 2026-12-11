"""Regression checks for public build identity and portable V3 evidence."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import sys

import pytest
import yaml

from source_fingerprint import HAS_MTCG, RUNTIME_ARTIFACTS, installed_fingerprint


ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = ["bash", str(ROOT / "test")]
VERSIONS = ("v3", "v4", "v5") if HAS_MTCG else ("v3", "v4")
SINGLE_MAPS = {f"single_map{i:02d}" for i in (4, 5, 7, 8, 9, 15)}
DOUBLE_MAPS = {"f_v5_1_trunk_transport", "v4_d_rocket_hard"}
MULTI_MAPS = {"factory_indoor_01/paper_cts", "v4_a_jacket_hard", "v4_c_launcher_hard"}


def test_numbered_menu_selects_double_map(tmp_path):
    archive = tmp_path / "runs"
    result = subprocess.run(
        LAUNCHER, cwd=ROOT, input="\n2\n1\n",
        env=dict(os.environ, COPTRANS_TEST_VERSION=VERSIONS[-1], COPTRANS_RUN_ROOT=str(archive),
                 DISPLAY="", WAYLAND_DISPLAY=""),
        capture_output=True, text=True,
    )
    assert result.returncode == 2
    assert all(label in result.stderr for label in ("1. v3", "2. v4", "1. 单车", "2. 双车",
                                                      "1. F-V5.1", "2. D"))
    assert ("3. v5" in result.stderr) == HAS_MTCG
    resolved, = archive.glob("*/resolved_config.yaml")
    config = yaml.safe_load(resolved.read_text())
    assert config["scenario"] == "f_v5_1_trunk_transport"
    assert config["interactive"] and config["assembly"]


@pytest.mark.parametrize("version", VERSIONS)
def test_map_list_contains_exactly_retained_maps_in_each_mode(version):
    result = subprocess.check_output([*LAUNCHER, "--version", version, "--list-maps"], cwd=ROOT, text=True)
    groups = []
    for line in result.splitlines():
        if line.startswith("  "):
            groups[-1].append(line.strip().split()[0])
        elif line.strip():
            groups.append([])
    multi = MULTI_MAPS
    assert [set(names) for names in groups] == [SINGLE_MAPS, DOUBLE_MAPS, multi]
    assert [len(names) for names in groups] == [len(SINGLE_MAPS), len(DOUBLE_MAPS), len(multi)]


@pytest.mark.parametrize(("arguments", "task", "scenario", "variant", "workbench"), [
    (("single", "single_map04"), "single", "single_map04", "default", True),
    (("single", "single_map09", "--manual"), "single", "single_map09", "default", True),
    (("double", "f_v5_1_trunk_transport", "--manual"), "multi", "f_v5_1_trunk_transport", "default", True),
    (("multi", "v4_a_jacket_hard", "--manual"), "multi", "v4_a_jacket_hard", "default", True),
    (("factory_indoor_01/paper_cts",), "multi", "factory_indoor_01", "paper_cts", True),
    (("multi", "factory_indoor_01/paper_cts", "--experiment", "full_route"),
     "multi", "factory_indoor_01", "paper_cts", False),
])
def test_short_map_commands_resolve_to_joint_simulation(arguments, task, scenario, variant, workbench):
    result = subprocess.run([*LAUNCHER, *arguments, "--dry-run"],
                            cwd=ROOT, check=True, capture_output=True, text=True)
    config = yaml.safe_load(result.stdout)
    assert (config["task"], config["scenario"], config["scene_variant"]) == (task, scenario, variant)
    assert config["interactive"] is workbench and config.get("workbench", False) is workbench
    assert bool(config.get("assembly")) == (task == "multi")
    assert config["gazebo_gui"] and config["rviz_gui"]


@pytest.mark.parametrize("arguments", [
    ("single", "port_01"),
    ("single", "v4_a_jacket_hard", "--manual"),
    ("multi", "single_map04", "--manual"),
    ("multi", "factory_indoor_01/cts_assembly", "--manual"),
    ("--case", "YARD_E_S1"),
    ("--case", "blade_roundabout_hard"),
    ("--case", "V41_A_03"),
])
def test_removed_maps_and_wrong_vehicle_task_cannot_start(arguments):
    result = subprocess.run([*LAUNCHER, *arguments, "--dry-run"], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode != 0 and not result.stdout


@pytest.mark.parametrize("version", VERSIONS)
def test_retained_paper_cases_match_version_capabilities(version):
    launcher = [*LAUNCHER, "--version", version]
    all_cases = subprocess.check_output([*launcher, "--list-cases"], cwd=ROOT, text=True).splitlines()
    v41_cases = subprocess.check_output([*launcher, "--list-v41-cases"], cwd=ROOT, text=True).splitlines()
    indoor = {"INDOOR_S1_E", "INDOOR_E_S2", "INDOOR_S3_E"}
    retained = {"V41_A_01", "V41_A_02", "V41_D_01", "V41_D_02", "V41_D_03", "V41_A_FIELD",
                "V51_F_01", "V51_F_FIELD", "V51_F_RETURN"}
    retained.update({"V41_C_01", "V41_C_FIELD_1", "V41_C_FIELD_2"})
    assert set(v41_cases) == retained and len(v41_cases) == len(retained)
    assert set(all_cases) == indoor | retained and len(all_cases) == len(indoor | retained)


@pytest.mark.parametrize(("switch", "catalog"), [("--all", "--list-cases"), ("--all-v41", "--list-v41-cases")])
def test_paper_batch_dispatches_only_retained_maps_to_joint_simulation(tmp_path, switch, catalog):
    launcher = [*LAUNCHER, "--version", VERSIONS[-1]]
    expected = subprocess.check_output([*launcher, catalog], cwd=ROOT, text=True).splitlines()
    archive = tmp_path / "runs"
    environment = dict(os.environ, COPTRANS_RUN_ROOT=str(archive), DISPLAY="", WAYLAND_DISPLAY="")
    result = subprocess.run([*launcher, switch, "--dry-run"], cwd=ROOT, env=environment,
                            check=True, capture_output=True, text=True)
    configs = list(yaml.safe_load_all(result.stdout))
    assert [config["cts_case"] for config in configs] == expected
    assert all(config["task"] == "multi" and config["assembly"] for config in configs)
    assert {config["scenario"] for config in configs} <= DOUBLE_MAPS | {
        name.partition("/")[0] for name in MULTI_MAPS
    }
    assert all(config["gazebo_gui"] and config["rviz_gui"] for config in configs)
    assert not archive.exists()


@pytest.mark.parametrize("merged", [False, True])
def test_installed_fingerprint_detects_replaced_or_missing_planner(tmp_path, merged):
    for package, names in RUNTIME_ARTIFACTS.items():
        prefix = tmp_path if merged else tmp_path / package
        for name in names:
            path = prefix / name
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(b"current")
    before = installed_fingerprint(tmp_path)
    prefix = tmp_path if merged else tmp_path / "fwis_hybrid_joint_ros"
    planner = prefix / "lib/fwis_hybrid_joint_ros/hybrid_joint_planner"
    original = planner.stat()
    planner.write_bytes(b"earlier")
    os.utime(planner, ns=(original.st_atime_ns, original.st_mtime_ns))
    assert installed_fingerprint(tmp_path) != before
    planner.unlink()
    with pytest.raises(FileNotFoundError):
        installed_fingerprint(tmp_path)


def test_missing_raw_inputs_preserve_published_measurements(tmp_path):
    script = Path(__file__).with_name("accept_hybrid_v3.py")
    published = tmp_path / "measurements.json"
    published.write_text('{"previous_measurement": true}\n')
    result = subprocess.run([sys.executable, script, "--batch", tmp_path / "absent",
                             "--report", tmp_path], capture_output=True, text=True)
    assert result.returncode != 0
    assert "--compact" in result.stderr
    assert published.read_text() == '{"previous_measurement": true}\n'


def test_failed_public_start_is_archived(tmp_path):
    root = Path(__file__).resolve().parents[1]
    entry = tmp_path / "test"
    shutil.copy2(root / "test", entry)
    (tmp_path / "ros2_ws").mkdir()
    (tmp_path / "ros2_ws/src").symlink_to(root / "ros2_ws/src", target_is_directory=True)
    env = dict(os.environ, DISPLAY="", WAYLAND_DISPLAY="")
    result = subprocess.run([entry, "--task", "single", "--scenario", "single_map04", "--no-build"], env=env,
                            capture_output=True, text=True)
    assert result.returncode == 2
    manifests = list((tmp_path / "reports/runs").glob("*/experiment.json"))
    assert len(manifests) == 1
    record = json.loads(manifests[0].read_text())
    assert record["status"] == "launch_failed"
    assert record["reason"] in ("display_missing", "ros_setup_missing")


def test_shared_log_root_enforces_the_real_quota(tmp_path):
    root=Path(__file__).resolve().parents[1]
    checkout=tmp_path/"checkout"
    src=checkout/"ros2_ws/src"
    src.mkdir(parents=True)
    shutil.copy2(root/"test", checkout/"test")
    for package in (root/"ros2_ws/src").iterdir():
        if package.name=="fwis_bringup":
            shutil.copytree(package,src/package.name)
        else:
            (src/package.name).symlink_to(package,target_is_directory=package.is_dir())
    recorder=src/"fwis_bringup/fwis_bringup/experiment_log.py"
    recorder.write_text(recorder.read_text().replace("5_000_000_000","70_000"))
    actual=tmp_path/"shared-archives"
    actual.mkdir()
    (actual/"existing.bin").write_bytes(b"x"*70_000)
    (checkout/"reports").mkdir()
    (checkout/"reports/runs").symlink_to(actual,target_is_directory=True)
    result=subprocess.run([checkout/"test","--task","single","--scenario","single_map04","--no-build"],
                          env=dict(os.environ,DISPLAY="",WAYLAND_DISPLAY=""),capture_output=True,text=True)
    assert result.returncode==2 and "local experiment quota" in result.stderr
    assert not list(actual.glob("*/experiment.json"))

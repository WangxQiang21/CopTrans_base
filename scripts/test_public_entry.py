"""Regression checks for public build identity and portable V3 evidence."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import sys

import pytest

from source_fingerprint import HAS_MTCG, RUNTIME_ARTIFACTS, installed_fingerprint


@pytest.mark.parametrize("arguments", [("blade_mountain_hard",), ("--blade-plan", "blade_mountain_hard"),
                                        ("double", "blade_mountain_hard")])
def test_blade_commands_require_a_graphical_session(arguments):
    root = Path(__file__).resolve().parents[1]
    result = subprocess.run(["bash", str(root / "test"), *arguments], cwd=root,
                            env=dict(os.environ, DISPLAY="", WAYLAND_DISPLAY=""),
                            capture_output=True, text=True)
    assert result.returncode == 2
    assert "Gazebo 和 RViz 需要显示环境" in result.stderr
    assert not result.stdout


def test_numbered_menu_selects_double_map():
    root = Path(__file__).resolve().parents[1]
    result = subprocess.run(["bash", str(root / "test")], cwd=root, input="\n2\n3\n",
                            env=dict(os.environ, DISPLAY="", WAYLAND_DISPLAY=""),
                            capture_output=True, text=True)
    assert result.returncode == 2
    assert all(name in result.stderr for name in ("1. v3", "2. v4", "1. 单车", "2. 双车", "3. 三车", "3. 环岛收窄"))
    assert ("3. v5" in result.stderr) == HAS_MTCG
    assert "Gazebo 和 RViz 需要显示环境" in result.stderr


@pytest.mark.parametrize("version", ("v3", "v4", "v5") if HAS_MTCG else ("v3", "v4"))
def test_version_selection_previews_blade_without_starting_gui(version):
    root = Path(__file__).resolve().parents[1]
    result = subprocess.run(
        ["bash", str(root / "test"), "--version", version, "--case", "blade_roundabout_hard", "--dry-run"],
        cwd=root, env=dict(os.environ, DISPLAY="", WAYLAND_DISPLAY=""),
        capture_output=True, text=True, check=True,
    )
    config = json.loads(result.stdout)
    assert config["scenario"] == "blade_roundabout_hard"
    assert config["gazebo_gui"] and config["rviz_gui"]


@pytest.mark.parametrize(("arguments", "task", "workbench"), [
    (("single", "port_01"), "single", True),
    (("multi", "port_01"), "multi", True),
    (("port_01",), "multi", True),
    (("multi", "port_01", "--experiment", "full_route"), "multi", False),
])
def test_short_map_commands_resolve_to_joint_simulation(arguments, task, workbench):
    import yaml

    root = Path(__file__).resolve().parents[1]
    result = subprocess.run(["bash", str(root / "test"), *arguments, "--dry-run"],
                            cwd=root, check=True, capture_output=True, text=True)
    config = yaml.safe_load(result.stdout)
    assert config["task"] == task and config["scenario"] == "port_01"
    assert config["interactive"] is workbench and config.get("workbench", False) is workbench
    if workbench and task == "multi":
        assert config["assembly"]
    assert config["gazebo_gui"] and config["rviz_gui"]


def test_dense_indoor_layout_can_be_run_from_the_map_list():
    import yaml

    root = Path(__file__).resolve().parents[1]
    launcher = ["bash", str(root / "test")]
    maps = subprocess.check_output([*launcher, "--list-maps"], cwd=root, text=True)
    selection = "factory_indoor_01/paper_cts"
    assert selection in maps
    config = yaml.safe_load(subprocess.check_output([*launcher, selection, "--dry-run"], cwd=root, text=True))
    assert config["scenario"] == "factory_indoor_01" and config["scene_variant"] == "paper_cts"
    assert config["task"] == "multi" and config["assembly"] and config["interactive"]
    assert config["gazebo_gui"] and config["rviz_gui"]


def test_paper_batch_dispatches_all_cases_to_joint_simulation(tmp_path):
    import yaml

    root = Path(__file__).resolve().parents[1]
    launcher = ["bash", str(root / "test")]
    expected = subprocess.check_output([*launcher, "--list-cases"], cwd=root, text=True).splitlines()
    blades = ["blade_mountain_hard", "blade_right_angle_hard", "blade_roundabout_hard"]
    assert len(expected) == len(set(expected)) == 15
    assert expected[-3:] == blades
    archive = tmp_path / "runs"
    environment = dict(os.environ, COPTRANS_RUN_ROOT=str(archive), DISPLAY="", WAYLAND_DISPLAY="")
    result = subprocess.run([*launcher, "--all", "--dry-run"], cwd=root, env=environment,
                            check=True, capture_output=True, text=True)
    configs = list(yaml.safe_load_all(result.stdout))
    assert [config.get("cts_case") or config["scenario"] for config in configs] == expected
    assert [config["task"] for config in configs] == ["multi"]*12 + ["double"]*3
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
    result = subprocess.run([entry, "--task", "single", "--no-build"], env=env,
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
    result=subprocess.run([checkout/"test","--task","single","--no-build"],
                          env=dict(os.environ,DISPLAY="",WAYLAND_DISPLAY=""),capture_output=True,text=True)
    assert result.returncode==2 and "local experiment quota" in result.stderr
    assert not list(actual.glob("*/experiment.json"))

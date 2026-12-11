#!/usr/bin/env python3
"""Render paper snapshots in Gazebo from the archived measured assembly poses."""

import argparse
from copy import deepcopy
import gzip
import json
from math import pi
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from shapely.affinity import rotate, translate
from shapely.geometry import box


SIZE = (.738, .500)
COLORS = ("white", "orange", "blue")


def rect(pose):
    x, y, yaw = pose
    return translate(rotate(box(-SIZE[0] / 2, -SIZE[1] / 2, SIZE[0] / 2, SIZE[1] / 2),
                            yaw, use_radians=True), x, y)


def clearance(row):
    a, b, c = [rect(row["poses"][str(i)]) for i in (1, 2, 3)]
    return min(a.distance(b), a.distance(c), b.distance(c))


def measured_frames(path):
    with gzip.open(path / "metrics/assembly_motion.jsonl.gz", "rt") as stream:
        rows = [json.loads(line) for line in stream]
    plan_id = rows[-1]["plan_id"]
    rows = [row for row in rows if row["plan_id"] == plan_id]
    first = min(rows, key=lambda row: abs(row["time_s"]))
    last = rows[-1]
    moving = [row for row in rows if 2. < row["time_s"] < .9 * last["time_s"]]
    return [("start", first), ("min_gap", min(moving, key=clearance)), ("docked", last)]


def model_templates(directory):
    description = Path(get_package_share_directory("ranger_mini_description"))
    urdf = description / "urdf/ranger_mini.urdf.xacro"
    models = []
    for color in COLORS:
        xml = xacro.process_file(str(urdf), mappings={
            "shell_color": color, "mesh_uri": (description / "meshes/painted").as_uri(),
        }).toxml()
        model_file = directory / (color + ".urdf")
        model_file.write_text(xml)
        sdf = subprocess.check_output(["gz", "sdf", "-p", str(model_file)])
        body = ET.fromstring(sdf).find("model")
        if body is None:
            raise ValueError(f"Robot visual could not be converted to SDF: {color}")
        for plugin in list(body.findall("plugin")):
            body.remove(plugin)
        ET.SubElement(body, "static").text = "true"
        models.append(body)
    return models


def set_pose(model, xyz_yaw):
    pose = model.find("pose")
    if pose is None:
        pose = ET.SubElement(model, "pose")
    x, y, z, roll, pitch, yaw = xyz_yaw
    pose.text = f"{x} {y} {z} {roll} {pitch} {yaw}"


def frame_world(source, row, models, folder):
    scene = ET.parse(source)
    world = scene.getroot().find("world")
    world.set("name", "whut_assembly_frame")
    world.append(ET.Element("plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors"))
    for model_name, model in enumerate(models, 1):
        model = deepcopy(model)
        model.set("name", f"robot{model_name}")
        x, y, yaw = row["poses"][str(model_name)]
        set_pose(model, (x, y, .322, 0, 0, yaw))
        world.append(model)

    # Use the same overhead camera for the three selected times.
    camera = ET.SubElement(world, "model", name="paper_camera")
    ET.SubElement(camera, "static").text = "true"
    ET.SubElement(camera, "pose").text = f"10.0 19.55 20.6 0 {pi / 2} {pi / 2}"
    link = ET.SubElement(camera, "link", name="paper_camera")
    sensor = ET.SubElement(link, "sensor", name="capture", type="camera")
    sensor.append(ET.fromstring(f"""
        <camera><horizontal_fov>1.03</horizontal_fov>
          <image><width>1320</width><height>640</height><format>R8G8B8</format></image>
          <clip><near>0.2</near><far>130</far></clip>
          <save enabled="true"><path>{folder}</path></save>
        </camera>"""))
    ET.SubElement(sensor, "topic").text = "/paper_frame"
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "1"
    path = folder / "view.sdf"
    scene.write(path)
    return path


def capture(world_path, output):
    env = dict(os.environ, GZ_PARTITION=f"whut_capture_{os.getpid()}_{world_path.parent.name}")
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    log_path = world_path.parent / "render.log"
    with log_path.open("w") as log:
        server = subprocess.Popen(["gz", "sim", "-s", "-r", "--headless-rendering", str(world_path)],
                                  env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        subscriber = None
        try:
            subscriber = subprocess.Popen(["gz", "topic", "-e", "-t", "/paper_frame"], env=env,
                                          stdout=subprocess.DEVNULL, stderr=log, start_new_session=True)
            deadline = monotonic() + 20
            while monotonic() < deadline:
                frames = sorted(world_path.parent.glob("*.png"))
                if frames and frames[0].stat().st_size > 500:
                    output.write_bytes(frames[0].read_bytes())
                    return
                if server.poll() is not None:
                    break
                sleep(.25)
            raise RuntimeError(f"Gazebo did not render a camera frame: {log_path.read_text()[-2000:]}")
        finally:
            for proc in (subscriber, server):
                if proc and proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
            for proc in (subscriber, server):
                if not proc:
                    continue
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    cli.add_argument("world_sdf", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    records = []
    with TemporaryDirectory(prefix="whut_assembly_camera_") as temporary:
        working = Path(temporary)
        models = model_templates(working)
        for name, row in measured_frames(args.run):
            directory = working / name
            directory.mkdir()
            world = frame_world(args.world_sdf, row, models, directory)
            filename = name + ".png"
            capture(world, args.output / filename)
            print(f'{filename}: Gazebo camera, observed time {row["time_s"]:.3f} s', flush=True)
            records.append(dict(row, image=filename, sampled_gap_m=clearance(row)))
    (args.output / "frames.json").write_text(json.dumps(
        dict(run=args.run.name, rendered_in="Gazebo Sim", data="sampled ground-truth body poses", frames=records),
        indent=2) + "\n")


if __name__ == "__main__":
    main()

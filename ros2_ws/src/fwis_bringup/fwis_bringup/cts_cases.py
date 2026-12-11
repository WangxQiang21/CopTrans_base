"""Geometry and case inputs shared by the CTS offline and simulation entrances."""

from math import radians

from fwis_bringup.experiment_log import read_config
from ranger_mini_gz.scenario_catalog import TRANSPORT_MAPS
from ranger_mini_gz.scene_geometry import local_pose


def load_cases(directory):
    history = read_config(directory / "cts_long_routes.yaml")
    map_fields = ("scenario", "scene_variant", "map_sha256")
    layout = {key: history[key] for key in map_fields}
    cases = {name: dict(case, **layout, suite="historical") for name, case in history["cases"].items()}
    for name, scene in read_config(directory / "cts_paper_routes.yaml").items():
        layout = {key: scene[key] for key in map_fields}
        for station, pose in scene["starts"].items():
            end = scene["end"]
            for suffix, start, goal in ((f"{station}_E", pose, end), (f"E_{station}", end, pose)):
                choices = scene.get("paper_cases")
                if choices is None or suffix in choices:
                    cases[f"{name}_{suffix}"] = dict(start=start, goal=goal, **layout, suite="paper",
                                                     **(choices[suffix] if choices else {}))
    v41 = directory / "cts_paper_v41_routes.yaml"
    if v41.is_file():
        for name, case in read_config(v41).items():
            if name in cases:
                raise ValueError(f"duplicate CTS case ID {name}")
            cases[name] = dict(case, scene_variant="default", suite="paper_v41")
    return {name: case for name, case in cases.items()
            if case["scenario"] in TRANSPORT_MAPS
            and case["scene_variant"] == TRANSPORT_MAPS[case["scenario"]][0]}


def case_poses(case):
    """Convert the registered planar poses to radians, preserving their reference frame."""
    poses = {}
    for key in ("start", "goal"):
        x, y, yaw = case[key]
        poses[key] = (x, y, radians(yaw))
    return poses


def cargo_reference(center, offset):
    return local_pose(center, (-offset[0], -offset[1]))


def dock_assignment(raw):
    if raw == "auto":
        return None
    error = "dock assignment must be auto or a permutation of one-based mount indices"
    try:
        assignment = [int(value) for value in raw.split(",")]
    except ValueError as cause:
        raise ValueError(error) from cause
    if len(assignment) < 2 or sorted(assignment) != list(range(1, len(assignment) + 1)):
        raise ValueError(error)
    return assignment

"""Put the archived single-vehicle occupancy maps into the shared simulator."""

from math import isclose, isfinite

import numpy as np

from ranger_mini_gz.scene_geometry import Obstacle, clearance, rectangle, transform, vector
from ranger_mini_gz.transport_task import read_yaml


def occupied_rectangles(cells):
    """Coalesce raster cells with the same horizontal run on adjacent rows."""
    active = {}
    for y, row in enumerate(cells):
        edges = np.flatnonzero(np.diff(np.r_[False, row, False]))
        runs = [(int(lo), int(hi)) for lo, hi in zip(edges[::2], edges[1::2], strict=True)]
        next_row = {run: active.pop(run, y) for run in runs}
        for (left, right), bottom in active.items():
            yield left, bottom, right, y
        active = next_row
    for (left, right), bottom in active.items():
        yield left, bottom, right, cells.shape[0]


def load(path, paths, variant, resolution, transport):
    from ranger_mini_gz.scene_generator import Scene, read_map

    if variant not in (None, "auto", "default") or transport is not None:
        raise ValueError(f"{path.stem} is a fixed single-vehicle map")
    spec, cells = read_map(path)
    x0, y0, yaw = vector(spec["origin"], 3, "map origin")
    if yaw != 0.:
        raise ValueError("the archived single-vehicle map must have axis-aligned cells")
    step = float(spec["resolution"])
    scale = float(spec.get("runtime_scale", 1.))
    source_scale = float(spec.get("pose_source_scale", 1.))
    if not all(isfinite(value) and value > 0. for value in (scale, source_scale)):
        raise ValueError(f"{path.stem}: invalid map or recorded pose scale")
    actual = step * scale
    if resolution is not None and not isclose(resolution, actual, abs_tol=1e-12):
        raise ValueError(f"{path.stem} requires its original runtime resolution {actual}")
    height, width = cells.shape
    w, h = width * actual, height * actual
    cx, cy = x0 + width * step / 2., y0 + height * step / 2.
    ox, oy = cx - w / 2., cy - h / 2.
    dimensions = read_yaml(paths[1] / "config/ranger_mini_2.yaml")["vehicle"]
    body = tuple(float(dimensions[key]) for key in ("length", "width", "height"))
    obstacles = tuple(Obstacle.load({
        "id": f"map_obstacle_{index}", "type": "box", "style": "plain",
        "pose": [ox + (x1 + x2) * actual / 2., oy + (y1 + y2) * actual / 2., .22, 0.],
        "size": [(x2 - x1) * actual, (y2 - y1) * actual, .44],
        "color": [.34, .41, .45],
    }) for index, (x1, y1, x2, y2) in enumerate(occupied_rectangles(cells != 0), 1))
    experiment = {"waypoints": ()}
    for key in ("start", "goal"):
        x, y, heading = vector(spec[key], 3, key)
        # The recorded RViz pick and the new world refer to the same raster cell.
        ratio = scale / source_scale
        pose = (cx + (x - cx) * ratio, cy + (y - cy) * ratio, heading)
        gap, witness = clearance(transform(rectangle(*body[:2]), pose), obstacles, (w, h), (ox, oy))
        if gap <= 0.:
            raise ValueError(f"{path.stem} {key}: chassis overlaps {witness}")
        experiment[key] = pose
    return Scene(name=path.stem, variant="default", size=(w, h), resolution=actual,
                 comparison_resolution=None, ground_color=(.60, .64, .65),
                 camera_eye=(cx, cy - .01, max(w, h) * 1.15), camera_target=(cx, cy, 0.),
                 obstacles=obstacles, experiments={"single": experiment},
                 vehicle_size=body, vehicle_ids=(1,), offsets=((0., 0.),), formation_id="single",
                 cargo=None, pinch_width=None, initial_body_yaw_offsets=(0.,),
                 source_map=path, map_origin=(ox, oy, 0.))

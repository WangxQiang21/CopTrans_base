"""Resolve transport geometry and bind the vehicles used in a planning request."""

from dataclasses import asdict, dataclass
import math
import re

import numpy as np
import yaml

from ranger_mini_gz.scene_geometry import local_pose, positive, vector


@dataclass(frozen=True)
class Cargo:
    name: str
    size: tuple
    offset: tuple
    bottom: float
    mount_height: float
    mount_diameter: float
    opacity: float
    outline: tuple = ()


@dataclass(frozen=True)
class TransportTask:
    name: str
    map_name: str
    formation_id: str
    vehicle_ids: tuple
    offsets: tuple
    vehicle_size: tuple
    cargo: Cargo
    allow_reverse: bool
    goal_heading_free: bool
    pad_cargo_box: bool = True
    map_variant: str | None = None
    map_resolution: float | None = None

    def __post_init__(self):
        if not isinstance(self.map_name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", self.map_name):
            raise ValueError("invalid map name in transport task")
        if (len(self.vehicle_ids) < 2 or any(type(i) is not int or not 0 < i < 2**31 for i in self.vehicle_ids)
                or len(set(self.vehicle_ids)) != len(self.vehicle_ids)):
            raise ValueError("a transport task needs unique positive vehicle IDs")
        if len(set(self.offsets)) != len(self.vehicle_ids) or len(self.offsets) != len(self.vehicle_ids):
            raise ValueError("a transport task needs one distinct mount per vehicle")
        if not all(isinstance(flag, bool) for flag in (self.allow_reverse, self.goal_heading_free, self.pad_cargo_box)):
            raise ValueError("transport policy flags must be boolean")
        if not self.pad_cargo_box and not self.cargo.outline:
            raise ValueError("a rectangular cargo needs a padded collision box")
        positive(vector(self.vehicle_size, 3, "vehicle size"), "vehicle size")
        positive(vector(self.cargo.size, 3, "cargo size"), "cargo size")
        positive((self.cargo.bottom, self.cargo.mount_height, self.cargo.mount_diameter), "cargo mount dimensions")
        if not 0 < self.cargo.opacity <= 1:
            raise ValueError("cargo opacity must be in (0, 1]")
        if self.map_resolution is not None:
            positive((self.map_resolution,), "map resolution")
        check_mounts(self.cargo, self.offsets)

    def snapshot(self):
        return asdict(self)


def read_yaml(path):
    return yaml.safe_load(path.read_text())


def check_mounts(cargo, offsets):
    if cargo.outline:
        from shapely import Point, Polygon

        polygon = Polygon(cargo.outline)
        if not polygon.is_valid or polygon.area <= 0 or len(cargo.outline) > 256:
            raise ValueError("cargo outline must be a simple polygon of at most 256 vertices")
        supported = all(polygon.covers(Point(*mount)) and
                        polygon.boundary.distance(Point(*mount)) >= cargo.mount_diameter / 2 for mount in offsets)
    else:
        supported = np.all(np.abs(np.asarray(offsets) - cargo.offset) + cargo.mount_diameter / 2 <=
                           np.asarray(cargo.size[:2]) / 2)
    if not supported:
        raise ValueError("cargo does not overlap the full diameter of each centre mount")


def blade_cargo(payload, vehicle_height):
    stations = np.asarray(payload["stations_from_root"], dtype=float)
    spacing = payload["support_distance"]
    if (not np.all(np.diff(stations[:, 0]) > 0) or stations[0, 0] != 0 or stations[-1, 0] != payload["length"] or
            not math.isclose(max(stations[:, 1] - stations[:, 2]), payload["max_chord"]) or
            not math.isclose(payload["root_overhang"] + spacing + payload["tip_overhang"], payload["length"])):
        raise ValueError("inconsistent blade stations or overhangs")
    stations[:, 0] -= payload["root_overhang"] + spacing / 2
    outline = np.vstack((stations[:, :2], stations[::-1, (0, 2)]))
    lo, hi = outline.min(axis=0), outline.max(axis=0)
    return Cargo(payload["name"], (*map(float, hi - lo), payload["thickness"]),
                 tuple(map(float, (lo + hi) / 2)), payload["bottom"], payload["bottom"] - vehicle_height,
                 payload["mount_diameter"], 1., tuple(map(tuple, outline.tolist())))


def load_transport_task(name, paths):
    simulation, common, backends = paths
    registry = read_yaml(simulation / "config/transport_tasks.yaml")
    if name not in registry:
        raise ValueError(f"unknown transport task {name!r}")
    entry = registry[name]
    dimensions = read_yaml(common / "config/ranger_mini_2.yaml")["vehicle"]
    body = tuple(float(dimensions[k]) for k in ("length", "width", "height"))
    payload = entry["cargo"]
    if isinstance(payload, str):
        payload = read_yaml(simulation / "config" / payload)
    if "stations_from_root" in payload:
        cargo = blade_cargo(payload, body[2])
    else:
        payload = payload.get("cargo", payload)
        size = vector(payload["size"], 3, "cargo size")
        offset = vector(payload.get("center_offset", (0., 0.)), 2, "cargo centre")
        outline = tuple(vector(row, 2, "cargo vertex") for row in payload.get("outline_xy_m", ()))
        mount_height = float(payload["mount_height"])
        cargo = Cargo(payload["id"], size, offset, body[2] + mount_height, mount_height,
                      float(payload["mount_diameter"]), float(payload.get("opacity", 1.)), outline)
    formation = entry.get("formation", payload)
    if isinstance(formation, str):
        installed = backends / "config/multi_4wis" / formation
        formation = read_yaml(installed if installed.is_file() else backends / "multi_4wis/config" / formation)
    if "body_length_m" in formation and not np.allclose(body[:2], [formation["body_length_m"], formation["body_width_m"]]):
        raise ValueError("formation and vehicle footprint configurations disagree")
    if formation.get("initial_heading_policy", "cargo_heading") != "cargo_heading":
        raise ValueError("task starts require cargo-heading initialization")
    if "rectangle_spacing_m" in formation:
        if "offsets" in formation:
            raise ValueError("choose offsets or rectangle spacing for a formation")
        x, y = positive(vector(formation["rectangle_spacing_m"], 2, "rectangle spacing"), "rectangle spacing")
        offsets = ((x / 2, y / 2), (x / 2, -y / 2), (-x / 2, y / 2), (-x / 2, -y / 2))
    else:
        offsets = tuple(vector(row, 2, "mount offset") for row in formation["offsets"])
    return TransportTask(name, entry["map"], entry.get("formation_id", formation.get("formation_id", name)),
                         tuple(formation["vehicle_ids"]), offsets, body, cargo,
                         entry.get("allow_reverse", formation.get("allow_reverse", True)),
                         entry.get("goal_heading_free", formation.get("goal_heading_free", True)),
                         entry.get("pad_cargo_box", True), entry.get("variant"), entry.get("resolution"))


def restore_transport_task(data):
    cargo = dict(data["cargo"])
    cargo.update(size=vector(cargo["size"], 3, "cargo size"), offset=vector(cargo["offset"], 2, "cargo centre"),
                 outline=tuple(vector(row, 2, "cargo vertex") for row in cargo["outline"]))
    return TransportTask(**dict(data, cargo=Cargo(**cargo), vehicle_ids=tuple(data["vehicle_ids"]),
                                vehicle_size=vector(data["vehicle_size"], 3, "vehicle size"),
                                offsets=tuple(vector(row, 2, "mount offset") for row in data["offsets"])))


def collision_outline(cargo, clearance):
    if not math.isfinite(clearance) or clearance < 0:
        raise ValueError("collision clearance must be finite and non-negative")
    if not cargo.outline or clearance == 0.:
        return cargo.outline
    from shapely import Polygon

    quadrants = 8
    padding = clearance / math.cos(math.pi / (4 * quadrants))
    outline = tuple(Polygon(cargo.outline).buffer(padding, quad_segs=quadrants).exterior.coords[:-1])
    if len(outline) > 256:
        raise ValueError("padded cargo outline exceeds the native 256-vertex limit")
    return outline


def encode_grid(grid):
    metadata, array = grid
    cells = np.asarray(array)
    resolution, origin = metadata["resolution"], metadata["origin"]
    if (cells.ndim != 2 or not cells.size or not math.isfinite(resolution) or resolution <= 0 or len(origin) < 2 or
            not all(map(math.isfinite, origin)) or (len(origin) > 2 and abs(origin[2]) > 1e-7)):
        raise ValueError("invalid planar occupancy grid")
    edges = np.flatnonzero(np.diff(np.r_[False, cells.ravel() != 0, False]))
    height, width = cells.shape
    return dict(width=width, height=height, resolution=float(np.float32(resolution)), origin=origin[:2],
                occupied_runs=np.c_[edges[::2], edges[1::2] - edges[::2]].tolist())


@dataclass(frozen=True)
class TransportRequest:
    task: TransportTask
    start: tuple
    goal: tuple
    offsets: tuple
    starts: tuple
    goals: tuple

    def native(self, grid, limits, clearance, duration_cap, *, align_terminal_chassis=None, gates=None):
        """Encode for the current solver ABI, which has three heading slots."""
        count = len(self.task.vehicle_ids)
        if count > 3:
            raise ValueError(f"the current native transport solver supports at most 3 vehicles, got {count}")

        def boundary(reference, poses, constrained):
            return dict(reference=reference, heading=[p[2] for p in poses] + [0.] * (3 - count),
                        constrain_reference_yaw=True, constrain_heading=[constrained] * count + [False] * (3 - count))

        cargo = self.task.cargo
        outline = collision_outline(cargo, clearance)
        length, width = (s + 2 * clearance for s in self.task.vehicle_size[:2])
        box_margin = clearance if self.task.pad_cargo_box else 0.
        request = dict(grid=encode_grid(grid),
                       vehicles=[(*offset, length, width) for offset in self.offsets],
                       cargo=(*cargo.offset, *(s + 2 * box_margin for s in cargo.size[:2])),
                       start=boundary(self.start, self.starts, True),
                       goal=boundary(self.goal, self.goals, not self.task.goal_heading_free),
                       allow_reverse=self.task.allow_reverse, task_duration_cap=duration_cap, limits=limits)
        if outline:
            request["cargo_polygon"] = outline
        if align_terminal_chassis is not None:
            request["align_terminal_chassis"] = align_terminal_chassis
        if gates is not None:
            request["ordered_reference_gates"] = list(gates)
        return request


def transport_request(task, start, goal, *, offsets=None, starts=None):
    """Bind measured or configured starts by ID in the declared vehicle order."""
    ids = task.vehicle_ids
    if offsets is None:
        mounts = task.offsets
    else:
        if set(offsets) != set(ids):
            raise ValueError("mount binding must cover all task vehicles")
        mounts = tuple(vector(offsets[i], 2, "assigned mount") for i in ids)
        if set(mounts) != set(task.offsets):
            raise ValueError("mount binding must use each task mount exactly once")
    start = vector(start, 3, "transport start")
    goal = vector(goal, 3, "transport goal")
    if starts is None:
        bound_starts = tuple(local_pose(start, mount) for mount in mounts)
    else:
        if set(starts) != set(ids):
            raise ValueError("start poses must cover all task vehicles")
        bound_starts = tuple(vector(starts[i], 3, "vehicle start") for i in ids)
    return TransportRequest(task, start, goal, mounts, bound_starts, tuple(local_pose(goal, m) for m in mounts))

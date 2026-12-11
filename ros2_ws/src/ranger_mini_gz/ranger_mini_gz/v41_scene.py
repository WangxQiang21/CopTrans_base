"""Generate the reviewed transport worlds from their frozen geometry."""

import csv
from dataclasses import replace
from functools import lru_cache
import hashlib
import json
import math

import numpy as np
import shapely as sg
from shapely.geometry import shape as geo_shape

from ranger_mini_gz.scene_geometry import Obstacle, rasterize


F_V51 = "f_v5_1_trunk_transport"
FROZEN_SCENES = {F_V51: "F", "v4_a_jacket_hard": "A", "v4_c_launcher_hard": "C", "v4_d_rocket_hard": "D"}
V41_SCENARIOS = tuple(FROZEN_SCENES)
FROZEN_RESOLUTION = .02  # Closed cells at .025 m can consume the remaining slack of an .85 m gate.
# Fit the 220 × 124 m map without cutting the reviewed Crab and Spin openings
# with closed cells. The transport and assembly both use the same raster.
F_V51_RESOLUTION = 4. / 104
F_V51_GEOMETRY_SHA256 = "5236db097c2d73b96922d207475d5506c4a1613dadef02918a3a9213425442be"
CARGO_HEIGHT = {"A": 3., "D": 4.2, "F": .18, "C": 6.5}


@lru_cache(maxsize=4)
def frozen_inputs(simulation):
    directory = simulation / "scenarios" / "v41"
    source = json.loads((directory / "v4_scenes.json").read_text())
    with (directory / "obstacle_semantics.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    semantics = {row["id"]: row for row in rows}
    box_ids = {row["id"] for scene in source["scenes"].values() for row in scene["obstacles"]}
    box_ids.update(row["id"] for row in _f_v51_geometry(simulation)["obstacles"] if "rectangle_lwh_xy_m" in row)
    if (source["schema"] != "coptrans_v4_frozen_geometry/1" or len(semantics) != len(rows)
            or source["scenes"].keys() != set(FROZEN_SCENES.values()) - {"F"}
            or semantics.keys() != box_ids):
        raise ValueError("invalid V4.1 frozen scene registry or obstacle IDs")
    return source, semantics


def geometry_digest(geometry):
    encoded = json.dumps(geometry, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


@lru_cache(maxsize=4)
def _f_v51_geometry(simulation):
    data = (simulation / "scenarios" / "v41" / "F_V5_1_geometry.json").read_bytes()
    raw = json.loads(data)
    if (hashlib.sha256(data).hexdigest() != F_V51_GEOMETRY_SHA256
            or raw["schema"] != "coptrans_f_v5_1_geometry/1"):
        raise ValueError("F V5.1 geometry differs from the reviewed file")
    return dict(raw, geometry_sha256=F_V51_GEOMETRY_SHA256)


def frozen_scene(name, simulation):
    if name == F_V51:
        return _f_v51_geometry(simulation)
    source, _ = frozen_inputs(simulation)
    raw = source["scenes"][FROZEN_SCENES[name]]
    geometry = {key: value for key, value in raw.items() if key != "geometry_sha256"}
    if geometry_digest(geometry) != raw["geometry_sha256"]:
        raise ValueError(f"{name}: V4.1 frozen geometry hash differs")
    return raw


def radians_pose(pose):
    x, y, degrees = pose
    return x, y, math.radians(degrees)


def frozen_description(name, simulation):
    raw = frozen_scene(name, simulation)
    vehicles = raw["vehicle_tasks"]
    first = vehicles[0]
    return {"name": name, "size": raw["map_size_m"],
            "resolution": F_V51_RESOLUTION if name == F_V51 else FROZEN_RESOLUTION, "default_variant": "default",
            "experiments": {
                "single": dict(start=radians_pose(first["initial_xy_yaw_deg"]),
                               goal=radians_pose(first["gather_xy_yaw_deg"]), waypoints=()),
                "formation": dict(start=radians_pose(raw["cts_start_xy_yaw_deg"]),
                                  goal=radians_pose(raw["cts_goal_xy_yaw_deg"]), waypoints=()),
            }, "obstacle_variants": {"default": {"assembly_starts": tuple(
                radians_pose(car["initial_xy_yaw_deg"]) for car in vehicles)}}}


def load_transport_task(name, paths):
    from ranger_mini_gz.transport_task import Cargo, TransportTask, read_yaml

    simulation, common, _ = paths
    source, _ = frozen_inputs(simulation)
    raw = frozen_scene(name, simulation)
    dimensions = read_yaml(common / "config/ranger_mini_2.yaml")["vehicle"]
    body = tuple(float(dimensions[key]) for key in ("length", "width", "height"))
    if tuple(source["vehicle_body_m"]) != body[:2]:
        raise ValueError("installed Ranger body differs from frozen V4.1")
    footprint = geo_shape(raw["payload_polygon_cts_local"])
    x0, y0, x1, y1 = footprint.bounds
    key = FROZEN_SCENES[name]
    # Rectangular payloads retain the native box interface. The blade uses its exact asymmetric outline.
    outline = tuple(footprint.exterior.coords[:-1]) if key == "F" else ()
    if not outline and not footprint.equals(sg.box(x0, y0, x1, y1)):
        raise ValueError("the declared V4.1 box payload has a non-box footprint")
    cargo = Cargo(f"{name}_cargo", (x1 - x0, y1 - y0, CARGO_HEIGHT[key]), ((x0 + x1) / 2., (y0 + y1) / 2.),
                  body[2] + .15, .15, .12, 1., outline)
    return TransportTask(name, name, name, tuple(car["vehicle_id"] for car in raw["vehicle_tasks"]),
                         tuple(map(tuple, raw["vehicle_supports_cts_local_xy_m"])), body, cargo,
                         allow_reverse=True, goal_heading_free=name == F_V51, pad_cargo_box=not bool(outline),
                         map_variant="default", map_resolution=F_V51_RESOLUTION if name == F_V51 else FROZEN_RESOLUTION)


def load(name, variant, resolution, paths, transport):
    from ranger_mini_gz.scene_generator import Scene, map_resolution

    if variant not in (None, "auto", "default"):
        raise ValueError(f"{name}: frozen scene only supports the default layout")
    simulation = paths[0]
    raw = frozen_scene(name, simulation)
    description = frozen_description(name, simulation)
    default = load_transport_task(name, paths)
    if transport is not None and transport.name == name:
        # Case-specific gear constraints and raster resolution do not alter the frozen geometry.
        default = replace(default, allow_reverse=transport.allow_reverse)
        if replace(transport, map_resolution=default.map_resolution) != default:
            raise ValueError(f"{name}: archived transport task differs from frozen V4.1")
        if resolution is None:
            resolution = transport.map_resolution
    size = tuple(raw["map_size_m"])
    if tuple(raw["map_origin_xy_m"]) != (0, 0) or raw["physical_perimeter_wall"]:
        raise ValueError(f"{name}: unsupported frozen map origin or perimeter wall")
    resolution = map_resolution(size, default.map_resolution if resolution is None else resolution)
    if any(round(side / resolution) > 8192 for side in size):
        raise ValueError(f"{name}: selected resolution exceeds the native grid dimension limit")
    default = replace(default, map_resolution=resolution)
    key = FROZEN_SCENES[name]
    _, semantics = frozen_inputs(simulation)
    obstacles = []
    visual_rows = []
    for row in raw["obstacles"]:
        label = row["id"]
        footprint = geo_shape(row["polygon"])
        if name == F_V51 and label not in semantics:
            x0, y0, x1, y1 = footprint.bounds
            x, y, yaw = ((x0 + x1) / 2., (y0 + y1) / 2., 0.)
            length, width = x1 - x0, y1 - y0
            semantic = dict(scene=key, asset_family="hall", semantic=row["semantic"],
                            height_m=row["height_m"], material="混凝土")
        else:
            semantic = semantics[label]
            x, y = row["center_xy_m"]
            length, width = row["rectangle_lwh_xy_m"]
            yaw = row["rectangle_yaw_deg"]
        if semantic["scene"] != key or semantic["asset_family"] not in ("hall", "container", "cabinet", "pipes", "rack"):
            raise ValueError(f"{label}: invalid V4.1 obstacle classification")
        height = float(semantic["height_m"])
        # Construct the same box that Gazebo consumes, with the ID and yaw from JSON.
        obstacle = Obstacle(label, "box", (x, y, height / 2, math.radians(yaw)),
                            (length, width, height), height, 0., (), True, True, "plain", None)
        if sg.hausdorff_distance(sg.Polygon(obstacle.footprint), footprint) > 1e-6:
            raise ValueError(f"{label}: collision box does not match the frozen polygon")
        obstacles.append(obstacle)
        visual_rows.append((semantic["asset_family"], semantic["semantic"], semantic["material"]))
    domain = geo_shape(raw["allowed_domain"])
    if not domain.is_valid or not sg.box(0., 0., *size).covers(domain):
        raise ValueError(f"{name}: invalid frozen allowed domain")
    w, h = size
    return Scene(name=name, variant="default", size=size, resolution=resolution, comparison_resolution=None,
                 ground_color=(.48, .49, .49) if key != "F" else (.42, .42, .39),
                 camera_eye=(w * .44, -h * .53, max(size) * .80), camera_target=(w * .52, h * .48, 0.),
                 obstacles=tuple(obstacles), experiments=description["experiments"], vehicle_size=default.vehicle_size,
                 vehicle_ids=default.vehicle_ids, offsets=default.offsets, formation_id=default.formation_id,
                 cargo=default.cargo, pinch_width=None, initial_body_yaw_offsets=(0.,) * len(default.vehicle_ids),
                 assembly_starts=description["obstacle_variants"]["default"]["assembly_starts"],
                 transport_task=default, frozen_key=key, frozen_geometry_sha256=raw["geometry_sha256"],
                 frozen_visuals=tuple(visual_rows), allowed_domain=domain if key == "F" else None,
                 design_margin=raw.get("design_margin_m", frozen_inputs(simulation)[0]["design_margin_m"]),
                 frozen_work_pads=tuple(geo_shape(raw[pad]) for pad in ("loading_pad", "terminal_pad"))
                 if name == F_V51 else ())


def occupy_domain(grid, domain, resolution):
    """Mark the complement of the frozen road and every cell touching its boundary."""
    height, width = grid.shape
    x = (np.arange(width) + .5) * resolution
    y = (np.arange(height) + .5) * resolution
    sg.prepare(domain)
    grid |= ~sg.contains_xy(domain, x[None, :], y[:, None])
    half = resolution / 2
    rings = (ring for polygon in sg.get_parts(domain) for ring in (polygon.exterior, *polygon.interiors))
    for ring in rings:
        points = np.asarray(ring.coords)
        for a, b in zip(points, points[1:]):
            start = np.maximum(0, np.floor(np.minimum(a, b) / resolution - 1e-9).astype(int))
            end = np.minimum((width, height), np.floor(np.maximum(a, b) / resolution + 1e-9).astype(int) + 1)
            ix, iy = start
            ex, ey = end
            if ex <= ix or ey <= iy:
                continue
            vx, vy = b - a
            # The opposing cell axes are handled by the bounding slices.
            cross = vx * (y[iy:ey, None] - a[1]) - vy * (x[None, ix:ex] - a[0])
            grid[iy:ey, ix:ex] |= np.abs(cross) <= half * (abs(vx) + abs(vy)) + 1e-12


def planning_grid(scene, resolution):
    # A circumscribed buffer avoids losing clearance at the chords used to
    # discretize the circular margin, including the domain's non-right angles.
    quadrants = 16
    padding = scene.design_margin / math.cos(math.pi / (2 * quadrants))
    obstacles = []
    for obstacle in scene.obstacles:
        polygon = sg.Polygon(obstacle.footprint).buffer(padding, quad_segs=quadrants)
        obstacles.append(replace(obstacle, kind="polygon", pose=(0., 0., 0., 0.),
                                 vertices=tuple(polygon.exterior.coords[:-1])))
    grid = rasterize(obstacles, scene.size, resolution)
    domain = scene.allowed_domain if scene.allowed_domain is not None else sg.box(0., 0., *scene.size)
    occupy_domain(grid, domain.buffer(-padding, quad_segs=quadrants), resolution)
    return grid


@lru_cache(maxsize=8)
def _environment_polygons(obstacles):
    return tuple(sg.Polygon(obstacle.footprint) for obstacle in obstacles)


def environment_clearance(scene, vertices):
    body = sg.Polygon(vertices)
    boundary = scene.allowed_domain if scene.allowed_domain is not None else sg.box(0., 0., *scene.size)
    distance = boundary.boundary.distance(body) if boundary.covers(body) else 0.
    witness = "allowed_domain_boundary" if scene.allowed_domain is not None else "map_bounds"
    for obstacle, polygon in zip(scene.obstacles, _environment_polygons(scene.obstacles), strict=True):
        gap = body.distance(polygon)
        if gap < distance:
            distance, witness = gap, obstacle.name
    return distance, witness


def camera_views(scene):
    width, height = scene.size
    x, y, _ = scene.experiments["formation"]["start"]
    if scene.frozen_key == "A":
        mark, peer = scene.obstacles[:2]
        detail = ((mark.pose[0] + peer.pose[0]) / 2, (mark.pose[1] + peer.pose[1]) / 2)
    elif scene.frozen_key == "C":
        mark, peer = scene.obstacles[14:16]
        detail = ((mark.pose[0] + peer.pose[0]) / 2, (mark.pose[1] + peer.pose[1]) / 2)
    elif scene.frozen_key == "F":
        detail = (scene.allowed_domain.bounds[2] - 9., scene.allowed_domain.centroid.y)
    else:
        detail = scene.experiments["formation"]["goal"][:2]
    dx, dy = detail
    views = {
        "overview": {"eye": scene.camera_eye, "target": scene.camera_target},
        "top": {"eye": (width / 2, height / 2, max(width, height) * .89), "target": (width / 2, height / 2, 0.)},
        "detail": {"eye": (dx + 13., dy - 20., 24.), "target": (dx, dy, .75)},
        "supports": {"eye": (x + 9., y - 9., 7.), "target": (x, y, .80)},
    }
    if scene.name == F_V51:
        island = sg.Polygon(scene.allowed_domain.interiors[0]).centroid
        road_tip = scene.allowed_domain.bounds[2]
        terminal = scene.frozen_work_pads[-1].centroid
        views.update({
            "street": {"eye": (71., 23., 39.), "target": (55., 34., 0.)},
            "roundabout": {"eye": (island.x + 12., island.y - 30., 37.), "target": (island.x, island.y, 0.)},
            "hairpin": {"eye": (road_tip - 6., 36., 47.), "target": (road_tip - 16., 77., 0.)},
            "terminal": {"eye": (terminal.x + 20., terminal.y - 16., 20.),
                         "target": (terminal.x, terminal.y, 0.)},
        })
    return views


def _obstacle_model(world, obstacle, key, visual):
    from ranger_mini_gz.scene_world import DARK, METAL, SAFETY, pose, shape, static_link

    x, y, z, yaw = obstacle.pose
    link = static_link(world, obstacle.name, pose(x, y, z, yaw))
    shape(link, "footprint", "box", obstacle.size)
    length, depth, height = obstacle.size
    family, _, material = visual
    colors = {"A": (.38, .50, .57), "D": (.66, .71, .74), "F": (.53, .54, .49), "C": (.60, .63, .65)}
    color = colors[key] if family == "hall" else (.39, .49, .54)
    if "黄色" in material and family == "rack":
        color = SAFETY
    elif "白" in material:
        color = (.72, .76, .77)
    roof = tuple(min(1., c + .13) for c in color)
    trim = min(.022, length / 20, depth / 20, height / 20)
    bottom = -height / 2

    def box(name, size, x=0., y=0., z=0., color=color):
        shape(link, name, "box", size, pose(x, y, z), color)

    if family in ("pipes", "rack"):
        base = min(.17, height * .24)
        box("plinth", (length, depth, base), z=bottom + base / 2, color=METAL)
        if family == "pipes":
            radius = min(depth / 6.5, (height - base) / 3.2)
            for i in (-1, 0, 1):
                placement = (0., i * radius * 2.1, bottom + height - radius, 0., math.pi / 2, 0.)
                shape(link, f"pipe_{i}", "cylinder", (radius, length), placement, color)
            box("lower_support", (length * .75, depth * .81, height - base - 2 * radius),
                z=bottom + base + (height - base - 2 * radius) / 2, color=DARK)
        else:
            leg = min(.13, depth / 6, length / 6)
            for i in (-1, 1):
                for j in (-1, 1):
                    box(f"upright_{i}_{j}", (leg, leg, height), i * (length - leg) / 2,
                        j * (depth - leg) / 2, color=METAL)
            for i in range(1, 4):
                box(f"crossbeam_{i}", (length, depth, leg), z=bottom + i * (height - leg) / 3 + leg / 2,
                    color=color)
        return

    # The roof and fitted facade panels define the outer silhouette. All relief remains inside that box.
    box("shell", (length - 2 * trim, depth - 2 * trim, height), color=color)
    box("roof", (length, depth, 2 * trim), z=height / 2 - trim, color=roof)
    box("skirting", (length, depth, min(.16, height * .13)),
        z=bottom + min(.16, height * .13) / 2, color=METAL)
    for side in (-1, 1):
        y = side * (depth - trim) / 2
        count = min(18, max(2, math.ceil(length / (.59 if family == "container" else 1.3))))
        for i in range(count):
            x = length * ((i + .5) / count - .5)
            box(f"rib_{side}_{i}", (min(.065, length / count * .24), trim, height * .72),
                x, y, .01 * height, METAL)
    door_width, door_height = (length * .41, height * .63) if family == "hall" else (length * .50, height * .55)
    box("access", (door_width, trim, door_height), y=-(depth - trim) / 2., z=bottom + .53 * door_height, color=DARK)
    if family == "cabinet":
        box("hazard_panel", (length * .14, trim, height * .16), x=length * .33,
            y=-(depth - trim) / 2., z=.19 * height, color=SAFETY)


def _terrain(world, scene, output):
    from ranger_mini_gz.blade_mesh import Mesh, materials, polygons
    from ranger_mini_gz.blade_world import mesh_entity, tiles
    from ranger_mini_gz.scene_world import pose, static_link

    assets = output / "assets"
    assets.mkdir(exist_ok=True)
    materials(assets)
    road = scene.allowed_domain
    land = sg.box(0., 0., *scene.size).difference(road)
    industrial_edge = max((obstacle.bounds[1][0] for obstacle in scene.obstacles if obstacle.name.startswith("B")),
                          default=0.)
    urban = scene.name == F_V51
    island = sg.Polygon(road.interiors[0]) if urban else None

    @lru_cache(maxsize=None)
    def elevation(x, y):
        farther = min(1., road.distance(sg.Point(x, y)) / 14.)
        noise = .5 + .5 * math.sin(.16 * x + .12 * y) * math.cos(.09 * x - .17 * y)
        blend = max(0., min(1., (x - industrial_edge) / 12.)) if urban else 1.
        return .65 + farther * blend * (6. + 10. * noise)

    rock = Mesh()
    for tile in tiles(land.bounds, 4., 4.):
        for polygon in polygons(land.intersection(tile)):
            center = polygon.centroid
            x, y = center.coords[0]
            shade = min(3, int(2. * (1. + math.sin(.28 * x + .2 * y))))
            material = f"rock{shade}"
            if urban and x < industrial_edge:
                material = "grass" if island.covers(center) else "kerb"
            rock.surface(polygon, elevation, material)
    points = np.asarray(list(rock.vertices))
    top = np.concatenate(list(rock.faces.values())) - 1
    edges = top[:, ((0, 1), (1, 2), (2, 0))].reshape(-1, 2)
    _, first, count = np.unique(np.sort(edges, axis=1), axis=0, return_index=True, return_counts=True)
    rim = points[edges[first[count == 1]]]
    rim_length = np.linalg.norm(rim[:, 1, :2] - rim[:, 0, :2], axis=1).sum()
    if abs(rim_length - land.length) > .001:
        raise ValueError("frozen terrain mesh has an internal seam")
    triangles = sg.polygons(points[top, :2])
    collision_xy = sg.coverage_union_all(triangles)
    boundary_error = sg.hausdorff_distance(collision_xy, land)
    xor_area = collision_xy.symmetric_difference(land).area
    if boundary_error > 1e-6 or xor_area > .0001:
        raise ValueError("frozen terrain mesh footprint changed")
    for a, b in rim:
        rock.face([(*a[:2], -.10), (*b[:2], -.10), b, a], "rock_cut")
    paved = Mesh()
    pads = sg.union_all(scene.frozen_work_pads) if scene.frozen_work_pads else None
    floor_surfaces = ((road, "asphalt"),) if pads is None else (
        (road.difference(pads), "asphalt"), (road.intersection(pads), "paving"))
    for surface, material in floor_surfaces:
        for polygon in polygons(surface):
            paved.surface(polygon, lambda _x, _y: .004, material)
    link = static_link(world, "allowed_domain_terrain", pose())
    filename = f"assets/{rock.write(assets, 'v41_rock')}"
    mesh_entity(link, "land", filename, collision=True)
    mesh_entity(link, "land", filename, collision=False)
    lane = static_link(world, "road_surface", pose())
    mesh_entity(lane, "pavement", f"assets/{paved.write(assets, 'v41_pavement')}", collision=False)
    if urban:
        # The scenery follows the outside of the existing domain; the collision mesh above stays authoritative.
        rail = Mesh()
        for a, b in rim:
            middle = (a[:2] + b[:2]) / 2.
            if (middle[0] > industrial_edge + 7. and .01 < middle[0] < scene.size[0] - .01
                    and .01 < middle[1] < scene.size[1] - .01):
                rail.face([(a[0], a[1], a[2] + .10), (b[0], b[1], b[2] + .10),
                           (b[0], b[1], b[2] + .32), (a[0], a[1], a[2] + .32)], "steel")
        fixture = static_link(world, "mountain_roadside_rail", pose())
        mesh_entity(fixture, "steel_rail", f"assets/{rail.write(assets, 'v51_rail')}", collision=False)
    return {"domain_collision_hausdorff_m": float(boundary_error), "domain_collision_xor_area_m2": float(xor_area)}


def _wind_turbine(world, terminal):
    from ranger_mini_gz.scene_world import pose, shape, static_link

    center = terminal.centroid
    link = static_link(world, "wind_turbine_background", pose(center.x - 25., terminal.bounds[3] + 5., .65))
    white = (.75, .80, .82)
    shape(link, "mast", "cylinder", (.34, 15.), pose(z=7.5), white)
    shape(link, "nacelle", "box", (.8, 1.2, .7), pose(z=15.), white)
    for blade in range(3):
        angle = math.tau * blade / 3.
        # Rotate the long axis of each blade into the rotor plane.
        shape(link, f"blade_{blade}", "box", (.32, .11, 5.5),
              (2.9 * math.sin(angle), -.67, 15. + 2.9 * math.cos(angle), 0., angle, 0.), white)


def write_frozen_world_content(world, scene, output, task, payload_pose, show_payload):
    from ranger_mini_gz.scene_world import pose, shape, static_link

    report = {"physical_perimeter_wall": False, "obstacle_ids": []}
    ground = static_link(world, "ground", pose(scene.size[0] / 2, scene.size[1] / 2, -.075))
    shape(ground, "surface_collision", "box", (*scene.size, .15))
    shape(ground, "surface_visual", "box", (*scene.size, .15), color=scene.ground_color)
    if scene.allowed_domain is not None:
        report.update(_terrain(world, scene, output))
    if scene.name == F_V51:
        _wind_turbine(world, scene.frozen_work_pads[-1])
    for obstacle, visual in zip(scene.obstacles, scene.frozen_visuals, strict=True):
        _obstacle_model(world, obstacle, scene.frozen_key, visual)
        report["obstacle_ids"].append(obstacle.name)
    if task == "formation":
        from ranger_mini_gz.v41_payload import add_payload_visuals

        x, y, yaw = payload_pose
        link = static_link(world, scene.cargo.name, pose(x, y, 0. if show_payload else -20., yaw))
        cargo = scene.cargo
        match_xy = cargo.outline or tuple(sg.box(cargo.offset[0] - cargo.size[0] / 2,
                                               cargo.offset[1] - cargo.size[1] / 2,
                                               cargo.offset[0] + cargo.size[0] / 2,
                                               cargo.offset[1] + cargo.size[1] / 2).exterior.coords[:-1])
        add_payload_visuals(link, scene.frozen_key, match_xy, scene.offsets, output)
    return report

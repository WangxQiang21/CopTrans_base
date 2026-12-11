from hashlib import sha256
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ranger_mini_gz.scene_generator import (
    clearance_summary, generate_scene, installed_paths, load_scene, read_map, write_map,
)
from ranger_mini_gz.scene_geometry import Obstacle, interpolate, rasterize


def paths():
    return (Path(__file__).resolve().parents[1], *installed_paths()[1:])


def test_transport_task_resolves_four_mounts_and_binds_by_id(tmp_path):
    from ranger_mini_gz.transport_task import load_transport_task, restore_transport_task, transport_request

    config = tmp_path / "config"
    config.mkdir()
    (config / "transport_tasks.yaml").write_text("""
custom:
  map: factory_indoor_01
  variant: paper_cts
  formation:
    vehicle_ids: [8, 3, 12, 2]
    rectangle_spacing_m: [2.4, 1.2]
  cargo:
    id: test_load
    size: [3.4, 2.4, 0.4]
    outline_xy_m: [[-1.7, -1.2], [1.7, -1.2], [1.7, 1.2], [0.4, 1.2], [0.4, 0.9], [-1.7, 0.9]]
    mount_height: 0.1
    mount_diameter: 0.14
""")
    task = load_transport_task("custom", (tmp_path, *paths()[1:]))
    assert task == restore_transport_task(task.snapshot())
    assert task.offsets == ((1.2, .6), (1.2, -.6), (-1.2, .6), (-1.2, -.6))
    mounts = dict(zip(task.vehicle_ids, reversed(task.offsets), strict=True))
    request = transport_request(task, (5., 5., 0.), (10., 5., 0.), offsets=mounts)
    assert request.offsets == tuple(reversed(task.offsets))
    assert request.starts[0] == (3.8, 4.4, 0.)
    grid = (dict(resolution=.1, origin=(0., 0., 0.)), np.zeros((12, 16), dtype=np.int8))
    native = request.native(grid, {}, .05, 300.)
    assert [row[:2] for row in native["vehicles"]] == list(request.offsets)
    assert native["start"]["heading"] == [pose[2] for pose in request.starts]
    assert native["goal"]["constrain_heading"] == [not task.goal_heading_free] * 4
    mounts[2] = mounts[8]
    with pytest.raises(ValueError, match="each task mount exactly once"):
        transport_request(task, request.start, request.goal, offsets=mounts)


def parse_collision(model):
    entity = model.find("link/collision")
    x, y, z, _roll, _pitch, yaw = map(float, model.findtext("pose").split())
    row = {"id": model.attrib["name"], "pose": [x, y, z, yaw]}
    geom = entity.find("geometry")[0]
    if geom.tag == "box":
        row["size"] = list(map(float, geom.findtext("size").split()))
    elif geom.tag == "cylinder":
        row.update(type="cylinder", radius=float(geom.findtext("radius")),
                   height=float(geom.findtext("length")))
    else:
        assert geom.tag == "polyline"
        row.update(type="polygon", height=float(geom.findtext("height")),
                   vertices=[list(map(float, p.text.split())) for p in geom.findall("point")])
        assert float(entity.findtext("pose").split()[2]) == pytest.approx(-row["height"] / 2)
    return Obstacle.load(row)


def test_factory_sdf_collision_raster_and_visual_only_objects(tmp_path):
    locations = paths()
    scene = load_scene("factory_indoor_01", "paper_cts", paths=locations)
    manifest = generate_scene(scene, tmp_path, "formation", locations[0] / "config/ranger.gui.config",
                              audit=False)
    world = ET.parse(tmp_path / "world.sdf")
    entities = {entity.attrib["name"]: entity for entity in world.findall("world/model")}
    assert len(entities) == len(world.findall("world/model"))
    obstacles = []
    for obstacle in scene.obstacles:
        entity = entities[obstacle.name]
        assert (entity.find("link/collision") is not None) is obstacle.collision
        if obstacle.map_obstacle:
            footprint = parse_collision(entity)
            assert np.allclose(footprint.pose, obstacle.pose, atol=1e-10)
            obstacles.append(footprint)
    for stem, grid_metadata in manifest["maps"].items():
        map_yaml, actual = read_map(tmp_path / f"{stem}.yaml")
        reconstructed = rasterize(obstacles, scene.size, map_yaml["resolution"])
        assert np.array_equal(actual, np.where(reconstructed, 100, 0))
        assert actual.shape == (grid_metadata["height"], grid_metadata["width"])
        assert set(np.unique(actual)) == {0, 100}
        assert (actual[0, :] == 100).all() and (actual[:, -1] == 100).all()
    payload = entities[scene.cargo.name]
    assert tuple(map(float, payload.findtext("link/collision/geometry/box/size").split())) == scene.cargo.size
    assert len(payload.findall("link/visual/geometry/cylinder")) == 3
    assert scene.cargo.name not in manifest["environment_obstacles"]
    assert not ET.parse(tmp_path / "world_single.sdf").findall(
        f"world/model[@name='{scene.cargo.name}']")


def test_grid_origin_and_pgm_row_order(tmp_path):
    locations = paths()
    scene = load_scene("factory_indoor_01", "paper_cts", paths=locations)
    generate_scene(scene, tmp_path, "formation", locations[0] / "config/ranger.gui.config", audit=False)
    metadata, grid = read_map(tmp_path / "map.yaml")
    row, column = int(8.85 / .05), int(8.55 / .05)  # CNC 01, in the north row.
    assert metadata["origin"] == [0, 0, 0]
    assert grid[row, column] == 100 and grid[grid.shape[0] - 1 - row, column] == 0
    pixels = (tmp_path / "map.pgm").read_bytes().split(b"\n", 3)[-1]
    assert pixels[(grid.shape[0] - 1 - row) * grid.shape[1] + column] == 0
    assert pixels[row * grid.shape[1] + column] == 254


def test_dense_factory_preserves_the_west_passage_clearance():
    locations = paths()
    scene = load_scene("factory_indoor_01", "paper_cts", paths=locations)
    assert scene.variant == "paper_cts"
    obstacles = {obstacle.name: obstacle for obstacle in scene.obstacles}
    barrier = obstacles["west_single_lane_barrier"]
    opening = barrier.bounds[0][0] - obstacles["boundary_west"].bounds[1][0]
    assert opening == pytest.approx(1.10)
    assert barrier.bounds[1][0] > obstacles["storage_west"].bounds[0][0]
    assert opening < min(scene.cargo.size[:2])
    straight = ((.70, 14.75, np.pi / 2), (.70, 17.25, np.pi / 2))
    route = clearance_summary(scene, "single", ((pose, None) for pose in interpolate(straight)))
    assert route["robot1"]["distance_m"] == pytest.approx(.30)

@pytest.mark.parametrize(("name", "geometry", "planning", "physical"), [
    ("f_v5_1_trunk_transport",
     "5236db097c2d73b96922d207475d5506c4a1613dadef02918a3a9213425442be",
     "ffa3daa35202eb18d4069abea32dbacfa5b377ac5cfc61285478f0c64e4bae5b",
     "f7b10012c28ef096d42e28d687709c9c54c3b62c14706c219802d3131c4a752f"),
    ("v4_a_jacket_hard",
     "02ac989814898c5d0e504a0e7db5f523415319ef4f6db57f7b5e27954a182776",
     "22733b24848e902b75541a5f21ca833e006deaf8eb6772ff2eb6cf38ff0f4154",
     "432586be4c70fdc0397dfb819ddb86b808c5528d4f76f83c2da57d36c086cbb5"),
    ("v4_d_rocket_hard",
     "92da9aac3dc235dcb55cc6e0fdc8cdb08be75898297e30095e4bc8e83dff1c17",
     "f6133c0c09c6ecfe0942448067460d3b49218e73565a009f813368f548d03de6",
     "7b903918509b62f96551babd9ffc38163679a91d453c055e58edfd1c5144fde7"),
    ("v4_c_launcher_hard",
     "04152b03567b6b4fec11946e695358902e6aaaf898fd163649c80553897f4655",
     "1861d0e3f973c8a2574bd79f66bca31250b0d5afd69c231f6106262b1a644e9f",
     "0b31e7338c8032066b2ab5f0cf499fe3f8ad40e26cdc9a2261a28ab7b7f57a50"),
])
def test_retained_frozen_geometry_and_grids_remain_identical(name, geometry, planning, physical, tmp_path):
    scene = load_scene(name, paths=paths())
    assert scene.frozen_geometry_sha256 == geometry
    for stem, expected, raw in (("map", planning, False), ("map_physical", physical, True)):
        write_map(scene, tmp_path, stem, scene.resolution, physical=raw)
        assert sha256((tmp_path / f"{stem}.pgm").read_bytes()).hexdigest() == expected


@pytest.mark.parametrize(("name", "digest"), [
    ("single_map04", "2fea924069231f0a1b3b826ce660b8b213c04e2665922f4e47ed26fe4f08dba8"),
    ("single_map05", "0856ad0af795b09e17e01e41bbf7c0f819170f53c93c6df718ed8342749ba718"),
    ("single_map07", "c9c424ec15670ee3fbb61d3efdb2f7106493f64276378a827c96caf44e5a8021"),
    ("single_map08", "e4d8551f6ae9eb7a06c561cbf2334aaa5fe06dfddefad4f9bd8b4e3e10aa5565"),
    ("single_map09", "49092b2eaabdf9abed44a2159e41ad4cfa78adcf7d5c84e3966c79728eec0d06"),
    ("single_map15", "6624c67f7f64db2f636fecf0aaeba8d8e61e773f411116c7bd02afe9cf547d0f"),
])
def test_restored_single_car_rasters_match_history_and_simulator_collision(name, digest, tmp_path):
    locations = paths()
    raw = locations[0] / "scenarios" / "single_history" / f"{name}.pgm"
    assert sha256(raw.read_bytes()).hexdigest() == digest
    scene = load_scene(name, paths=locations)
    assert list(scene.spawn_poses("single")) == [1]
    assert set(scene.experiments) == {"single"}
    generate_scene(scene, tmp_path, "single", locations[0] / "config/ranger.gui.config", audit=False)
    spec, source = read_map(raw.with_suffix(".yaml"))
    scales = {"04": .5, "05": .7, "07": .8, "08": 1.3, "09": 1., "15": .8}
    scale = scales[name[-2:]]
    previous = 1.2 if name.endswith("08") else 1.
    assert scene.resolution == pytest.approx(spec["resolution"] * scale)
    original_center = np.asarray(spec["origin"][:2]) + np.asarray(source.shape[::-1]) * spec["resolution"] / 2
    for key in ("start", "goal"):
        pose = scene.experiments["single"][key]
        pick = spec[key]
        assert np.allclose((np.asarray(pose[:2])-original_center)/scale,
                           (np.asarray(pick[:2])-original_center)/previous)
        assert pose[2] == pick[2]
    metadata, published = read_map(tmp_path / "map.yaml")
    assert np.array_equal(published, source)
    assert metadata["resolution"] == scene.resolution
    assert tuple(metadata["origin"]) == scene.map_origin

    models = ET.parse(tmp_path / "world.sdf").findall("world/model")
    collisions = [parse_collision(model) for model in models if model.get("name") != "ground"]
    assert {item.name for item in collisions} == {item.name for item in scene.obstacles}
    reconstructed = np.zeros(source.shape, dtype=bool)
    for obstacle in collisions:
        indices = (np.array(obstacle.bounds) - scene.map_origin[:2]) / scene.resolution
        corners = np.rint(indices).astype(int)
        assert np.allclose(indices, corners, rtol=0., atol=1e-5)
        (x0, y0), (x1, y1) = corners
        reconstructed[y0:y1, x0:x1] = True
    assert np.array_equal(reconstructed, source > 0)


def test_f_v51_hidden_payload_keeps_the_shared_road_and_two_vehicle_rviz_layout(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    from ranger_mini_gz.rviz_layout import rviz_config
    from ranger_mini_gz.scene_generator import read_yaml

    locations = paths()
    scene = load_scene("f_v5_1_trunk_transport", paths=locations)
    metadata = generate_scene(scene, tmp_path, "formation", locations[0] / "config/ranger.gui.config",
                              audit=False, show_payload=False)
    assert set(metadata["spawn_poses"]) == {"robot1", "robot2"}
    assert not metadata["cargo"]["initially_visible"]
    assert metadata["cargo"]["outline_xy_m"] == list(map(list, scene.cargo.outline))

    formation = ET.parse(tmp_path / "world.sdf")
    single = ET.parse(tmp_path / "world_single.sdf")
    formation_models, single_models = ({model.attrib["name"]: model for model in world.findall("world/model")}
                                       for world in (formation, single))
    assert set(formation_models) - set(single_models) == {scene.cargo.name}
    assert all(obstacle.name in single_models for obstacle in scene.obstacles)
    assert not any(name.startswith("robot") for name in formation_models)
    cargo = formation_models[scene.cargo.name]
    assert float(cargo.findtext("pose").split()[2]) < 0
    assert cargo.find("link/visual/geometry/mesh/uri") is not None

    description = Path(get_package_share_directory("ranger_mini_description"))
    filename = rviz_config(description, tmp_path, scene, "formation", tracking_dashboard=True,
                           interactive=True, experiment_id="test", workbench=True)
    layout = read_yaml(filename)
    assert any(panel["Class"] == "fwis_rviz_plugins/PlanningPanel" for panel in layout["Panels"])
    displays = layout["Visualization Manager"]["Displays"]
    models = [d["TF Prefix"] for d in displays if d["Class"] == "rviz_default_plugins/RobotModel"]
    assert models == ["robot1", "robot2"]
    dashboard, = (d for d in displays if d["Class"] == "fwis_rviz_plugins/TrackingHUD")
    assert dashboard["Vehicle Count"] == 2
    assert dashboard["Experiment ID"] == "test"

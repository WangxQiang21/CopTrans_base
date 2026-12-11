"""Procedural V4.1 payload visuals in the frozen CTS-local frame."""

import math

import numpy as np
import shapely as sg

from ranger_mini_gz.blade_mesh import Mesh
from ranger_mini_gz.scene_world import item


_RANGER_TOP = .338
_COLORS = {
    "grey": (.39, .48, .53), "silver": (.66, .70, .72), "dark": (.17, .22, .24),
    "white": (.89, .90, .87), "blue": (.14, .42, .60), "yellow": (.83, .62, .17),
    "orange": (.77, .37, .13),
}


def _box(mesh, x, y, base, length, width, height, color):
    vertices = [(x + dx * length / 2, y + dy * width / 2, z)
                for z in (base, base + height) for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    for face in ((3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)):
        mesh.face([vertices[i] for i in face], color)


def _loft(mesh, rings, color):
    mesh.face(rings[0][::-1], color)
    for left, right in zip(rings, rings[1:]):
        for j in range(len(left)):
            k = (j + 1) % len(left)
            mesh.face([left[j], left[k], right[k], right[j]], color)
    mesh.face(rings[-1], color)


def _beam(mesh, a, b, radius, color):
    a, b = np.asarray(a), np.asarray(b)
    axis = b - a
    axis /= np.linalg.norm(axis)
    cross = np.cross(axis, (0., 0., 1.) if abs(axis[2]) < .9 else (0., 1., 0.))
    cross /= np.linalg.norm(cross)
    normal = np.cross(axis, cross)
    directions = radius * np.asarray([math.cos(t) * cross + math.sin(t) * normal
                                     for t in np.arange(12) * math.tau / 12])
    _loft(mesh, [a + directions, b + directions], color)


def _stack(mesh, x, y, sections, color):
    angles = np.arange(32) * math.tau / 32
    _loft(mesh, [[(x + radius * math.cos(t), y + radius * math.sin(t), z) for t in angles]
                 for z, radius in sections], color)


def _jacket(mesh, offsets):
    lower = [(x, y, .49) for x, y in offsets]
    upper = [(.60 * x, .64 * y, 3.10) for x, y in offsets]
    middle = [tuple((a + b) / 2 for a, b in zip(p, q)) for p, q in zip(lower, upper)]
    for (x, y), p, q in zip(offsets, lower, upper):
        _box(mesh, x, y, _RANGER_TOP, .54, .37, .15, "yellow")
        _beam(mesh, p, q, .093, "yellow")
        _beam(mesh, (q[0], q[1], q[2] - .08), (q[0], q[1], q[2] + .12), .111, "grey")
    for i in range(len(offsets)):
        j = (i + 1) % len(offsets)
        for ring in (lower, middle, upper):
            _beam(mesh, ring[i], ring[j], .065, "blue")
        for a, b in ((lower, middle), (middle, upper)):
            _beam(mesh, a[i], b[j], .049, "blue")
            _beam(mesh, a[j], b[i], .049, "blue")


def _deck(mesh, bounds, offsets, color):
    xmin, ymin, xmax, ymax = bounds
    x, y = (xmin + xmax) / 2, (ymin + ymax) / 2
    length, width = xmax - xmin, ymax - ymin
    for u, v in offsets:
        _box(mesh, u, v, _RANGER_TOP, .43, .32, .25, "grey")
    _box(mesh, x, y, .58, length, width, .16, color)
    _box(mesh, x, y, .74, length - .13, width - .13, .05, "silver")


def _white_rocket(mesh, bounds, offsets):
    _deck(mesh, bounds, offsets, "grey")
    _stack(mesh, 0., 0., [(.79, .66), (2.72, .66), (3.07, .45), (4.34, .45),
                        (4.59, .36), (4.82, .20), (4.99, .015)], "white")
    for y in (-.77, .77):
        _stack(mesh, 0., y, [(.79, .36), (2.16, .36), (2.42, .29), (2.66, .025)], "white")
        _stack(mesh, 0., y, [(1.01, .366), (1.07, .366)], "grey")
    for z, radius in ((1.03, .666), (2.54, .666), (3.16, .456), (4.22, .456)):
        _stack(mesh, 0., 0., [(z, radius), (z + .045, radius)], "silver")


def _launch_platform(mesh, bounds, offsets):
    _deck(mesh, bounds, offsets, "dark")
    _stack(mesh, -.72, 0., [(.79, .45), (4.67, .45), (4.91, .36)], "orange")
    _stack(mesh, -.72, 0., [(4.91, .36), (5.68, .36), (5.96, .22), (6.29, .026)], "white")
    for y in (-.69, .69):
        _stack(mesh, -.72, y, [(.79, .245), (4.12, .245), (4.46, .14), (4.67, .026)], "white")
        _stack(mesh, -.72, y, [(1.14, .251), (1.19, .251)], "grey")
    corners = ((.67, -.49), (1.78, -.49), (1.78, .49), (.67, .49))
    for x, y in corners:
        _beam(mesh, (x, y, .79), (x, y, 6.66), .044, "grey")
    for z in np.linspace(.86, 5.90, 8):
        for (x, y), (u, v) in zip(corners, (*corners[1:], corners[0])):
            _beam(mesh, (x, y, z), (u, v, z), .032, "grey")
            _beam(mesh, (x, y, z), (u, v, z + .73), .025, "silver")
    for z in (1.49, 3.09, 4.69, 6.55):
        _box(mesh, 1.225, 0., z, 1.22, 1.10, .085, "grey")
    for z in (2.24, 3.83, 5.42):
        _beam(mesh, (.68, 0., z), (-.24, 0., z), .055, "grey")


def _blade(mesh, outline, offsets):
    stations = sorted(set(x for x, _ in outline))
    sides = [[y for u, y in outline if u == x] for x in stations]
    angles = np.arange(32) * math.tau / 32
    rings = []
    for x, ys in zip(stations, sides):
        low, high = min(ys), max(ys)
        radius = (high - low) / 2
        thickness = radius * (.74 if x - stations[0] < .55 else .27)
        rings.append([(x, (low + high) / 2 + radius * math.cos(t), .80 + thickness * math.sin(t))
                      for t in angles])
    _loft(mesh, rings, "white")
    for x, y in offsets:
        _box(mesh, x, y, _RANGER_TOP, .43, .30, .32, "yellow")
        _box(mesh, x, y, .65, .37, .29, .105, "grey")


def add_payload_visuals(link, scene_id, polygon, offsets, output_dir):
    """Emit a visual-only mesh with supports aligned to the exact frozen offsets."""
    outline = tuple(tuple(point) for point in polygon)
    footprint = sg.Polygon(outline)
    mesh = Mesh()
    if scene_id == "A":
        _jacket(mesh, offsets)
    elif scene_id == "D":
        _white_rocket(mesh, footprint.bounds, offsets)
    elif scene_id == "F":
        _blade(mesh, outline, offsets)
    elif scene_id == "C":
        _launch_platform(mesh, footprint.bounds, offsets)
    else:
        raise ValueError(f"unknown V4.1 payload {scene_id!r}")

    # Check faces as well as vertices. A triangle across the concave blade hull
    # can project outside even though each of its corners is inside.
    ids = np.asarray([triangle for faces in mesh.faces.values() for triangle in faces]) - 1
    projections = sg.convex_hull(sg.polygons(np.asarray(list(mesh.vertices))[ids, :2]))
    if not sg.covers(footprint.buffer(1e-7), projections).all():
        raise ValueError(f"{scene_id} payload visuals exceed the frozen footprint")

    directory = output_dir / "assets" / "v41_payload"
    directory.mkdir(parents=True, exist_ok=True)
    blocks = []
    for name, (r, g, b) in _COLORS.items():
        blocks.append(f"newmtl {name}\nKa {r} {g} {b}\nKd {r} {g} {b}\nKs .08 .08 .08\nNs 24")
    (directory / "site.mtl").write_text("\n\n".join(blocks) + "\n")
    filename = mesh.write(directory, f"v41_{scene_id.lower()}_payload")
    visual = item(link, "visual", name="loaded_payload_visual")
    geometry = item(item(visual, "geometry"), "mesh")
    item(geometry, "uri", f"assets/v41_payload/{filename}")

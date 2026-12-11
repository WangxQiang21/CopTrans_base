#!/usr/bin/env python3
"""Plan coupled transport from a frozen native request, using only the map and boundaries."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse.csgraph import dijkstra


def compact_portals(request, field, origin, pitch, center, normal, anchored, polygon, vehicle):
    """Search offset and absolute payload yaw together from both fixed boundaries."""

    nangle = 64
    angles = np.arange(nangle)*math.tau/nangle
    lateral_step = .15
    lanes = np.arange(-18, 19)*lateral_step
    pos = center[:, None, :]+lanes[None, :, None]*normal[:, None, :]
    gap = np.empty((len(center), len(lanes), nangle))
    contour = []
    for p, q in zip(polygon, np.roll(polygon, -1, axis=0)):
        n = max(1, math.ceil(np.linalg.norm(q-p)/.19))
        contour.extend(p+(q-p)*np.arange(n)[:, None]/n)
    body = np.vstack((contour, vehicle[:, :2]))
    radii = np.r_[np.zeros(len(contour)), np.linalg.norm(vehicle[:, 2:], axis=1)/2]
    base = (pos-origin)/pitch+.5
    for j, angle in enumerate(angles):
        c, sn = math.cos(angle), math.sin(angle)
        hull = body@np.array([[c, sn], [-sn, c]])/pitch
        col = base[:, :, 0, None]+hull[:, 0]
        row = base[:, :, 1, None]+hull[:, 1]
        samples = ndimage.map_coordinates(field, [row, col], order=1, mode="constant", cval=-10.)
        gap[:, :, j] = np.min(samples-radii, axis=2)
    # A clearance shortfall must outweigh preference for the centreline.
    penalty = (12*np.maximum(0., .045-gap)**2 + 2000*np.maximum(0., -.015-gap)**2
               + .014*np.abs(lanes)[None, :, None])
    for i in anchored:
        penalty[i, np.arange(len(lanes))!=len(lanes)//2, :] = np.inf
    for i, boundary in [(0, request["start"]), (-1, request["goal"])]:
        if boundary["constrain_reference_yaw"]:
            index = round(boundary["reference"][2]*nangle/math.tau)%nangle
            penalty[i, :, np.arange(nangle)!=index] = np.inf
    def reach_layers(order):
        parents = np.zeros(penalty.shape, np.int16)
        index = np.arange(len(lanes)*nangle, dtype=np.int16).reshape(len(lanes), nangle)
        cost = penalty[order[0]].copy()
        # The yaw and lateral penalties add and their move limits are
        # independent. Two sequential minima reproduce the full Cartesian
        # product, including the original strict tie order.
        shifts = [(da, np.roll(index, da, axis=1)) for da in range(-5, 6)]
        for i in order[1:]:
            yaw_cost = np.full_like(cost, np.inf)
            yaw_parent = np.zeros_like(index)
            for da, shifted in shifts:
                value = np.roll(cost, da, axis=1)+.04*abs(da)+.024*da**2
                take = value<yaw_cost
                np.copyto(yaw_cost, value, where=take)
                np.copyto(yaw_parent, shifted, where=take)
            best = np.full_like(cost, np.inf)
            for dl in range(-2, 3):
                src = slice(max(0, -dl), min(len(lanes), len(lanes)-dl))
                dst = slice(max(0, dl), min(len(lanes), len(lanes)+dl))
                value = yaw_cost[src]+.05*dl**2
                take = value<best[dst]
                np.copyto(best[dst], value, where=take)
                np.copyto(parents[i, dst], yaw_parent[src], where=take)
            cost = best+penalty[i]
        return cost, parents
    mid = len(center)//2
    left, before = reach_layers(range(mid+1))
    right, after = reach_layers(range(len(center)-1, mid-1, -1))
    total = left+right
    np.subtract(total, penalty[mid], out=total, where=np.isfinite(total))
    path = np.empty(len(center), dtype=int)
    path[mid] = np.argmin(total)
    if not np.isfinite(total.flat[path[mid]]):
        raise ValueError("disconnected coupled guide")
    for i in range(mid, 0, -1):
        path[i-1] = before[i].flat[path[i]]
    for i in range(mid, len(center)-1):
        path[i+1] = after[i].flat[path[i]]
    lane, yaw = np.unravel_index(path, (len(lanes), nangle))
    off = ndimage.gaussian_filter1d(lanes[lane], .9, mode="nearest")
    off[anchored] = 0.
    heading = ndimage.gaussian_filter1d(np.unwrap(angles[yaw]), 1.3, mode="nearest")
    for i, bound in [(0, request["start"]), (-1, request["goal"])]:
        heading[i] += math.remainder(bound["reference"][2]-heading[i], math.tau)
    return center+off[:, None]*normal, heading


def fit_portals(request, cells, xy, anchors, origin, res):
    """Choose cargo offset and yaw from map clearance along the actual outline."""
    cargo = request["cargo"]
    if request.get("cargo_polygon"):
        polygon = np.asarray(request["cargo_polygon"])
    else:
        polygon = np.array([[cargo[0]+u*cargo[2]/2, cargo[1]+v*cargo[3]/2]
                            for u, v in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
    # Clearance only ranks hypotheses. The spatial oracle still uses every
    # original occupied cell and the complete collision shapes and reserve.
    outline = []
    for p, q in zip(polygon, np.roll(polygon, -1, axis=0)):
        count = max(1, math.ceil(np.linalg.norm(q-p)/.4))
        outline.extend(p+np.arange(count)[:, None]/count*(q-p))
    vehicle = np.asarray(request["vehicles"])
    body = np.vstack((outline, vehicle[:, :2]))
    radii = np.r_[np.zeros(len(outline)), np.linalg.norm(vehicle[:, 2:], axis=1)/2]
    elongated = max(cargo[2:])/min(cargo[2:])>3.
    stride = max(1, round(.12/res)) if elongated else 1
    field_res = res*stride
    h, w = cells.shape
    padded = np.pad(cells, ((0, -h % stride), (0, -w % stride)), constant_values=True)
    blocked = np.pad(padded.reshape(padded.shape[0]//stride, stride, -1, stride).any(axis=(1, 3)), 1,
                     constant_values=True)
    field = ((ndimage.distance_transform_edt(~blocked)-ndimage.distance_transform_edt(blocked))
             *field_res).astype(np.float32)
    lever = max(np.linalg.norm(body, axis=1))
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    # Fit along the map at a resolution determined by the vehicle span. A
    # tangent over a physical baseline is robust to diagonals in the grid.
    sample = np.unique(np.r_[np.linspace(0., arc[-1], max(3, math.ceil(arc[-1]/.8)+1)),
                              arc[sorted(anchors)]])
    interpolate = lambda at: np.column_stack([np.interp(at, arc, col) for col in xy.T])
    center = interpolate(sample)
    reach = max(1., min(lever*.65, 4.5))
    chord = interpolate(sample+reach)-interpolate(sample-reach)
    guide_yaw = np.unwrap(np.arctan2(chord[:, 1], chord[:, 0]))
    normal = np.column_stack((-np.sin(guide_yaw), np.cos(guide_yaw)))
    # A long narrow shape needs finer angles: a tiny angular displacement
    # moves its ends by a full map cell. Body asymmetry matters at both ends.
    if not elongated:
        anchor_ids = [np.searchsorted(sample, arc[i]) for i in anchors]
        contour, heading = compact_portals(request, field, origin, field_res, center, normal,
                                            anchor_ids, polygon, vehicle)
        fitted = np.column_stack([np.interp(arc, sample, col) for col in contour.T])
        travel = np.column_stack([np.interp(arc+.65, arc, col)-np.interp(arc-.65, arc, col)
                                  for col in fitted.T])
        return fitted, np.unwrap(np.arctan2(travel[:, 1], travel[:, 0])), np.interp(arc, sample, heading)
    tilt = np.deg2rad(np.arange(-12, 12.1, 1.5))
    shift = np.linspace(-max(.9, 1.1*min(cargo[2:])), max(.9, 1.1*min(cargo[2:])), 15)
    margin = np.empty((len(sample), len(shift), len(tilt)))
    for i, (p, tangent) in enumerate(zip(center, guide_yaw)):
        angle = tangent+tilt
        c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
        hull_x = c*body[:, 0]-s*body[:, 1]
        hull_y = s*body[:, 0]+c*body[:, 1]
        pts = p+shift[:, None]*normal[i]
        col = (pts[:, 0, None, None]+hull_x-origin[0])/field_res+.5
        row = (pts[:, 1, None, None]+hull_y-origin[1])/field_res+.5
        gaps = ndimage.map_coordinates(field, [row, col], order=1, mode="constant", cval=-10.)-radii
        margin[i] = np.min(gaps, axis=2)
    # A banded dynamic program selects a coherent chart on adjacent slices.
    # Saturation keeps generous clearances from pulling the load off course.
    quality = np.minimum(.55, margin)-.055*np.abs(shift[None, :, None])-.06*np.abs(tilt)
    pin = len(shift)//2
    for at in anchors:
        i = int(np.searchsorted(sample, arc[at]))
        quality[i, :pin] = quality[i, pin+1:] = -np.inf
    previous = quality[0].copy()
    parents = np.zeros(quality.shape, np.int16)
    labels = np.arange(len(shift)*len(tilt), dtype=np.int16).reshape(previous.shape)
    for i in range(1, len(sample)):
        best = np.full(previous.shape, -np.inf)
        for ds in (-1, 0, 1):
            for da in (-1, 0, 1):
                dest = (slice(max(0, ds), min(len(shift), len(shift)+ds)),
                        slice(max(0, da), min(len(tilt), len(tilt)+da)))
                src = (slice(max(0, -ds), min(len(shift), len(shift)-ds)),
                       slice(max(0, -da), min(len(tilt), len(tilt)-da)))
                score = previous[src]-.09*abs(ds)-.08*abs(da)
                take = score>best[dest]
                np.copyto(best[dest], score, where=take)
                np.copyto(parents[i][dest], labels[src], where=take)
        previous = best+quality[i]
    path = [int(np.argmax(previous))]
    for layer in parents[:0:-1]:
        path.append(int(layer.flat[path[-1]]))
    lanes, yaws = np.unravel_index(path[::-1], previous.shape)
    smooth = lambda v: ndimage.gaussian_filter1d(v, 1.35, mode="nearest")
    displacement = smooth(shift[lanes])
    for at in anchors:
        displacement[np.searchsorted(sample, arc[at])] = 0.
    contour = center+displacement[:, None]*normal
    fitted = np.column_stack([np.interp(arc, sample, col) for col in contour.T])
    yaw = guide_yaw+smooth(tilt[yaws])
    cargo_yaw = np.interp(arc, sample, yaw)
    for i, boundary in [(0, request["start"]), (-1, request["goal"])]:
        if boundary["constrain_reference_yaw"]:
            cargo_yaw[i] += math.remainder(boundary["reference"][2]-cargo_yaw[i], math.tau)
    travel = np.column_stack([np.interp(arc+reach/2, arc, col)-np.interp(arc-reach/2, arc, col)
                              for col in fitted.T])
    tangent = np.unwrap(np.arctan2(travel[:, 1], travel[:, 0]))
    return fitted, tangent, cargo_yaw


def oriented_clearance(request, blocked, scale):
    """Coarse guidance margin over possible load headings in metres."""
    cx, cy, length, width = request["cargo"]
    polygon = np.asarray(request.get("cargo_polygon") or [
        [cx+u*length/2,cy+v*width/2] for u,v in [(-1,-1),(1,-1),(1,1),(-1,1)]])
    vehicles = np.asarray(request["vehicles"])
    radii = np.linalg.norm(vehicles[:,2:4],axis=1)/2
    arm = max(np.linalg.norm(polygon,axis=1).max(), (np.linalg.norm(vehicles[:,:2],axis=1)+radii).max())
    half = math.ceil(arm/scale)
    yy,xx = np.mgrid[-half:half+1,-half:half+1]*scale
    margin = np.zeros(blocked.shape)
    for yaw in np.arange(32)*math.tau/32:
        c,s = math.cos(yaw),math.sin(yaw)
        x,y = c*xx+s*yy,-s*xx+c*yy
        footprint = (np.abs(x-cx)<length/2) & (np.abs(y-cy)<width/2)
        if request.get("cargo_polygon"):
            footprint[:]=False
            for a,b in zip(polygon,np.roll(polygon,-1,axis=0)):
                if a[1]!=b[1]:
                    footprint ^= ((a[1]>y)!=(b[1]>y)) & (x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0])
        for body,radius in zip(vehicles,radii):
            footprint |= (x-body[0])**2+(y-body[1])**2<=radius**2
        footprint[half,half]=True
        free = ndimage.minimum_filter(~blocked,footprint=footprint,mode="constant",cval=False)
        np.maximum(margin,ndimage.distance_transform_edt(free)*scale,out=margin)
    return margin


def corridor(request, *, refine_envelope=False):
    """Map-only, clearance-biased guide. Gate visits are pinned before smoothing."""
    grid = request["grid"]
    res = grid["resolution"]
    origin = np.array(grid["origin"][:2])
    h, w = grid["height"], grid["width"]
    cells = np.zeros(h*w, bool)
    for start, size in grid["occupied_runs"]:
        cells[start:start+size] = True
    stride = max(1, round(.30/res))
    scale = res*stride
    bitmap = np.pad(cells.reshape(h, w), ((0, -h % stride), (0, -w % stride)),
                    constant_values=True)
    blocked = bitmap.reshape(bitmap.shape[0]//stride, stride, -1, stride).any(axis=(1, 3))
    rows, cols = blocked.shape
    clearance = ndimage.distance_transform_edt(np.pad(~blocked, 1))[1:-1, 1:-1]*scale
    margin = oriented_clearance(request,blocked,scale) if refine_envelope else None
    ids = np.arange(rows*cols).reshape(rows, cols)
    source, dest, costs = [], [], []
    span = min(request["cargo"][2:])/2
    for dy, dx in [(0, 1), (1, 0), (1, 1), (1, -1)]:
        iy, ix = np.mgrid[max(0, -dy):min(rows, rows-dy), max(0, -dx):min(cols, cols-dx)]
        jy, jx = iy+dy, ix+dx
        free = ~(blocked[iy, ix] | blocked[jy, jx])
        if dx and dy:
            free &= ~(blocked[iy, jx] | blocked[jy, ix])
        a, b = ids[iy[free], ix[free]], ids[jy[free], jx[free]]
        gap = np.minimum(clearance.ravel()[a], clearance.ravel()[b])
        weight = scale*math.hypot(dx, dy)*(1+(max(scale, span)/gap)**2)
        if margin is not None:
            slack = np.minimum(margin.ravel()[a],margin.ravel()[b])
            weight += scale*math.hypot(dx,dy)*75*np.maximum(0.,.8-slack)**2
        source.extend([a, b])
        dest.extend([b, a])
        costs.extend([weight, weight])
    graph = sparse.csr_matrix((np.concatenate(costs), (np.concatenate(source), np.concatenate(dest))),
                              shape=(rows*cols, rows*cols))

    def cell(xy):
        x, y = np.floor((xy-origin)/scale).astype(int)
        if not (0 <= x < cols and 0 <= y < rows) or blocked[y, x]:
            raise ValueError("endpoint has no free coarse guide cell")
        return y*cols+x

    def centers(nodes):
        return origin+(np.column_stack((nodes % cols, nodes//cols))+.5)*scale

    begin = np.array(request["start"]["reference"][:2])
    end = np.array(request["goal"]["reference"][:2])
    # A gate is a region. Carry the arrival cost of every reachable gate cell
    # into the next leg so the exit also accounts for the remaining route.
    source = cell(begin)
    virtual = graph.shape[0]
    gates = request.get("ordered_reference_gates", [])
    layers = []
    if gates:
        free = np.flatnonzero(~blocked)
        xy = centers(free)
        for x0, x1, y0, y1 in gates:
            interior = np.minimum.reduce([xy[:, 0]-x0, x1-xy[:, 0], xy[:, 1]-y0, y1-xy[:, 1]])
            # Prefer a small interior clearance to absorb smoothing. Exact
            # acceptance continues to use the original closed gate boxes.
            inset = min(1.25*scale, .2*(x1-x0), .2*(y1-y0))
            available = free[interior>=inset]
            if not len(available):
                available = free[interior>=0.]
            if not len(available):
                raise ValueError("gate has no free coarse guide cell")
            layers.append(available)
    predecessors = []
    costs, parent = dijkstra(graph, indices=source, return_predecessors=True)
    predecessors.append(parent)
    for layer in layers:
        reachable = layer[np.isfinite(costs[layer])]
        if not len(reachable):
            raise ValueError("no connected coarse corridor through the ordered gates")
        initial = sparse.csr_matrix((costs[reachable], (np.zeros(len(reachable), dtype=int), reachable)),
                                    shape=(1, virtual))
        augmented = sparse.bmat([[graph, None], [initial, sparse.csr_matrix((1, 1))]], format="csr")
        costs, parent = dijkstra(augmented, indices=virtual, return_predecessors=True)
        predecessors.append(parent)
    target = cell(end)
    if not np.isfinite(costs[target]):
        raise ValueError("no connected coarse corridor through the ordered gates")
    legs = []
    for i in reversed(range(len(predecessors))):
        parent = predecessors[i]
        nodes = [target]
        if i:
            while parent[nodes[-1]]!=virtual:
                nodes.append(parent[nodes[-1]])
        else:
            while nodes[-1]!=source:
                nodes.append(parent[nodes[-1]])
        target = nodes[-1]
        legs.append(np.asarray(nodes[::-1]))
    guide = []
    forced = set()
    for i, nodes in enumerate(reversed(legs)):
        a = begin if i==0 else centers(nodes[:1])[0]
        b = end if i==len(legs)-1 else centers(nodes[-1:])[0]
        leg = np.vstack((a, centers(nodes[1:-1]), b))
        leg = leg[np.r_[True, np.linalg.norm(np.diff(leg, axis=0), axis=1)>1e-8]]
        if len(leg)<2:
            continue
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(leg, axis=0), axis=1))]
        s = np.linspace(0, arc[-1], max(2, math.ceil(arc[-1]/scale)+1))
        xy = np.column_stack([np.interp(s, arc, col) for col in leg.T])
        xy = ndimage.gaussian_filter1d(xy, max(1., .65/scale), axis=0, mode="nearest")
        xy[0], xy[-1] = a, b
        guide.extend(xy[1:] if guide else xy)
        forced.add(len(guide)-1)
    if len(guide)<2:
        raise ValueError("no translating corridor")
    xy = np.array(guide)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    xy, tangent, yaw = fit_portals(request, cells.reshape(h,w), xy, forced|{0}, origin, res)
    for i, b in [(0, request["start"]), (-1, request["goal"])]:
        # A straight aligned entry/exit is an available boundary chart if
        # constrained chassis agree and the corridor approaches that way.
        active = [h for h, fixed in zip(b["heading"][:len(request["vehicles"])], b["constrain_heading"])
                  if fixed]
        if i==0 and active and all(abs(math.remainder(h-b["reference"][2], math.tau))<.06 for h in active):
            axis = b["reference"][2]
            travel = axis+(math.pi if request["allow_reverse"] and math.cos(axis-tangent[i])<0 else 0.)
            if abs(math.remainder(travel-tangent[i], math.tau))<math.pi/6:
                active = [axis]
        if not active and i==-1 and request.get("align_terminal_chassis"):
            axis = b["reference"][2]
            travel = axis+(math.pi if request["allow_reverse"] and math.cos(axis-tangent[i])<0 else 0.)
            if abs(math.remainder(travel-tangent[i], math.tau))<math.pi/6:
                active = [axis]
        if active and max(abs(math.remainder(h-active[0], math.tau)) for h in active)<1e-7:
            target = active[0]
            if request["allow_reverse"] and math.cos(target-tangent[i])<0:
                target += math.pi
            if abs(math.remainder(target-tangent[i], math.tau))<math.pi/3:
                tangent[i] += math.remainder(target-tangent[i], math.tau)
    ij = np.floor((xy-origin)/scale).astype(int)
    gap = clearance[np.clip(ij[:, 1], 0, rows-1), np.clip(ij[:, 0], 0, cols-1)]
    stations = [0]
    lever = .5*max(request["cargo"][2:])
    max_length = min(2.0, max(1., lever)) if lever<3. else max(5., 1.7*lever)
    for i in range(1, len(xy)):
        k = stations[-1]
        distance = arc[i]-arc[k]
        turn = abs(tangent[i]-tangent[k])
        width_change = abs(gap[i]-gap[k])
        turn_limit = np.clip(math.atan2(min(gap[k],gap[i]), lever), math.radians(9), math.radians(24))
        if i in forced or distance>=max_length or (distance>=1.2 and
                (turn>=turn_limit or width_change>=max(.75, .45*gap[k]))):
            stations.append(i)
    # Gates and endpoints are fixed. Elsewhere the small offset samples the
    # normal direction. The native full-resolution footprint decides viability.
    slopes = np.gradient(yaw[stations], arc[stations])
    slopes[0] = slopes[-1] = 0.
    return [[*xy[i], tangent[i], 0. if i in forced or i==0 else min(.65, gap[i]/3),
             yaw[i], slopes[j]] for j, i in enumerate(stations)]


def native(binary, payload):
    # A sourced ROS overlay may contain a different version of this library.
    # Bind each runner to its own build or install prefix for paired tests.
    binary = Path(binary).resolve()
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    for folder in (binary.parent, binary.parent.parent):
        if (folder/"libfwis_hybrid_joint.so").is_file():
            env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (str(folder), env.get("LD_LIBRARY_PATH"))))
            break
    proc = subprocess.run([str(binary)], input=json.dumps(payload)+"\n", text=True,
                          capture_output=True, check=True, timeout=payload["budget_s"]+30,
                          env=env)
    answer = json.loads(proc.stdout)
    if answer.get("status")=="input_or_runtime_error":
        raise ValueError(answer["reason"])
    return answer



def solve(binary, request, options, budget_s, *, prefilter=True, probe=True):
    start = time.perf_counter()
    guide_s = 0.
    # When the forward and backward frontiers disconnect, update the costs of
    # the same map graph with the load's oriented free space. A certified graph exits here.
    for refine in (False,True):
        before=time.perf_counter()
        stations = corridor(request,refine_envelope=refine)
        guide_s += time.perf_counter()-before
        remaining=budget_s-(time.perf_counter()-start)
        if remaining<=0.:
            return {"status":"INCOMPLETE","reason":"GUIDE_BUDGET","guide_s":guide_s}
        result = native(binary, dict(request=request, options=options, budget_s=remaining,
                                     operation="mtcg_sections", stations=stations, joint_portals=True,
                                     prefilter=prefilter, probe=probe))
        result.update(guide_s=guide_s,envelope_refined=refine)
        if result.get("connected") is not False or result.get("status")!="ANALYZED":
            break
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path,
                        default=Path(__file__).absolute().with_name("hybrid_joint_case"))
    args = parser.parse_args()
    msg = json.load(sys.stdin)
    answer = solve(args.binary, msg["request"], msg.get("options", {}), msg["budget_s"])
    json.dump(answer, sys.stdout, allow_nan=False)
    print()

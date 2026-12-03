"""Validate MTCG section reachability on frozen paper requests (offline)."""
import argparse
from collections import defaultdict
from datetime import datetime
import gzip
import hashlib
import heapq
import json
import math
import os
from pathlib import Path
from statistics import median
import subprocess
import time

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse.csgraph import dijkstra


PROJECT = Path(__file__).resolve().parents[1]
RUNS = PROJECT / "reports/runs"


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
    stride = max(1, round(.12/res))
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
    elongated = max(cargo[2:])/min(cargo[2:])>3.
    # A long narrow shape needs finer angles: a tiny angular displacement
    # moves its ends by a full map cell. Body asymmetry matters at both ends.
    tilt = np.deg2rad(np.arange(-12, 12.1, 1.5) if elongated else np.arange(-90, 91, 15))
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


def corridor(request):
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
    anchors = [begin]
    if request.get("ordered_reference_gates"):
        free = np.flatnonzero(~blocked)
        xy = centers(free)
        for x0, x1, y0, y1 in request["ordered_reference_gates"]:
            inside = (xy[:, 0]>=x0) & (xy[:, 0]<=x1) & (xy[:, 1]>=y0) & (xy[:, 1]<=y1)
            if not np.any(inside):
                raise ValueError("gate has no free coarse guide cell")
            box = xy[inside]
            anchors.append(box[np.argmin(np.linalg.norm(box-[(x0+x1)/2, (y0+y1)/2], axis=1))])
    anchors.append(end)
    guide = []
    forced = set()
    for a, b in zip(anchors, anchors[1:]):
        start, target = cell(a), cell(b)
        dist, parent = dijkstra(graph, indices=start, return_predecessors=True)
        if not np.isfinite(dist[target]):
            raise ValueError("no connected coarse corridor through the ordered gates")
        nodes = [target]
        while nodes[-1] != start:
            nodes.append(parent[nodes[-1]])
        leg = np.vstack((a, centers(np.array(nodes[::-1]))[1:-1], b))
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
    max_length = max(5., 1.7*lever)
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


def read(path):
    with (gzip.open(path, "rt") if path.suffix==".gz" else path.open()) as stream:
        return json.load(stream)


def native(binary, payload):
    proc = subprocess.run([str(binary)], input=json.dumps(payload)+"\n", text=True,
                          capture_output=True, check=True, timeout=payload["budget_s"]+30,
                          env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
    answer = json.loads(proc.stdout)
    if answer.get("status")=="input_or_runtime_error":
        raise ValueError(answer["reason"])
    return answer


def connected(edges, request, last):
    """Geometry-only connectivity. Every indexed match gets an exact tolerance check."""
    count = len(request["vehicles"])

    def state(b):
        return [*b["reference"], *b["heading"][:count]]

    def matches(a, b, yaw=True, mask=None):
        if math.hypot(a[0]-b[0], a[1]-b[1])>1e-8:
            return False
        constrained = [yaw, *(mask[:count] if mask is not None else [True]*count)]
        return all(not active or abs(math.remainder(x-y, math.tau))<1e-8
                   for x, y, active in zip(a[2:], b[2:], constrained))

    # Gear or wheel changes require a stop and Prepare. This reachability
    # probe permits that stop; independent full-plan certification decides
    # if its duration, dynamics and all joins actually satisfy the request.
    states, buckets, graph = [], defaultdict(list), defaultdict(list)

    def intern(k, s):
        ix, iy = math.floor(s[0]*1e6), math.floor(s[1]*1e6)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for idx in buckets[k, ix+dx, iy+dy]:
                    if matches(s, states[idx][1]):
                        return idx
        idx = len(states)
        states.append((k, s))
        buckets[k, ix, iy].append(idx)
        return idx

    for edge in edges:
        a, b = state(edge["entry"]), state(edge["exit"])
        left, right = intern(edge["from"], a), intern(edge["to"], b)
        distance = math.hypot(a[0]-b[0], a[1]-b[1])
        graph[left].append((right, edge["mode"], distance, edge["id"]))
    start, goal = request["start"], request["goal"]
    queue, best, parents = [], {}, {}
    for idx, (k, s) in enumerate(states):
        if k==0 and matches(s, state(start), start["constrain_reference_yaw"], start["constrain_heading"]):
            best[idx, ""] = (0, 0., 0)
            heapq.heappush(queue, ((0, 0., 0), idx, ""))
    furthest = 0
    while queue:
        cost, idx, prev = heapq.heappop(queue)
        if best[idx, prev]!=cost:
            continue
        k, s = states[idx]
        furthest = max(furthest, k)
        if k==last and matches(s, state(goal), goal["constrain_reference_yaw"], goal["constrain_heading"]):
            chain = []
            key = (idx, prev)
            while key in parents:
                key, edge_id = parents[key]
                chain.append(edge_id)
            return list(reversed(chain)), last
        for target, mode, distance, edge_id in graph[idx]:
            score = (cost[0]+int(bool(prev) and prev!=mode), cost[1]+(distance if mode=="O" else 0.),
                     cost[2]+1)
            key = (target, mode)
            if key not in best or score<best[key]:
                best[key] = score
                parents[key] = (idx, prev), edge_id
                heapq.heappush(queue, (score, target, mode))
    return [], furthest


def evaluate(case, folder, blade, binary, repeats, baseline_binary):
    if blade:
        model, archive = read(folder / "native_model.json"), read(folder / "offline.json")
        request, options = model["request"], model.get("solve_options", {})
        baseline_plan = model["phases"]
        budget = archive["native_solver"]["budget_s"]
        old_wall = archive["native_solver"]["wall_s"]
        old_duration = archive["duration_s"]
    else:
        data = read(folder / "transport.json.gz")
        repeat = read(folder / "repeats.json.gz")
        request, options = data["request"], repeat["payload"].get("options", {})
        baseline_plan = data["result"]["plan"]
        budget = repeat["payload"]["budget_s"]
        old_wall, old_duration = data["result"]["wall_s"], data["result"]["duration_s"]
    base = dict(request=request, options=options, budget_s=budget)
    digest = hashlib.sha256(json.dumps(base, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    row = dict(case=case, vehicles=len(request["vehicles"]), input_sha256=digest, budget_s=budget,
               v4_solve_s=old_wall, v4_transport_s=old_duration)
    # The old plan is supplied ONLY to the separate full-plan validation call.
    row["v4_audit"] = native(binary, dict(base, operation="certify", plan=baseline_plan))
    if baseline_binary:
        tick = time.perf_counter()
        old = native(baseline_binary, dict(base, operation="solve"))
        row["v4_wall_s"] = time.perf_counter()-tick
        row["v4_status"] = old["status"]
        row["v4_solve_s"] = old.get("wall_s")
        row["v4_transport_s"] = old.get("duration_s")
        row["v4_solver_audit"] = old.get("audit", {})
        seq = [p["mode"] for p in old.get("plan", []) if p["kind"]=="motion"]
        row["v4_switches"] = sum(a!=b for a,b in zip(seq,seq[1:])) if seq else None
    start = time.perf_counter()
    try:
        stations = corridor(request)
    except ValueError as exc:
        return dict(row, status="NO_GUIDE", reason=str(exc))
    row["guide_s"] = time.perf_counter()-start
    row["intervals"] = len(stations)-1
    task = dict(base, operation="mtcg_sections", stations=stations)
    timing = {"exhaustive": [], "filtered": []}
    for rep in range(repeats):
        arms = ["exhaustive", "filtered"] if rep % 2==0 else ["filtered", "exhaustive"]
        sets = {}
        for arm in arms:
            witness = rep==0 and arm=="filtered"
            tick = time.perf_counter()
            out = native(binary, dict(task, prefilter=arm=="filtered", boundaries=witness,
                                      budget_s=max(.001, budget-row["guide_s"])))
            if out["status"]!="ANALYZED":
                return dict(row, status="INCOMPLETE", arm=arm, swept=out["swept"], trials=out["trials"])
            timing[arm].append(out["assessment_s"])
            sets[arm] = set(out["certified_ids"])
            if witness:
                by_section = out["sections"]
                edges = out.get("relations", [])
                chain, furthest = connected(edges, request, row["intervals"])
                row["v5_wall_s"] = row["guide_s"]+time.perf_counter()-tick
                row.update(trials=out["trials"], screened_out=out["screened_out"], swept=out["swept"],
                           certified=len(edges), inconclusive=out["inconclusive"], per_section=by_section,
                           covered=sum(bool(s["A"] or s["O"]) for s in by_section[:-1]),
                           boundary_connected=bool(chain), furthest=furthest, construction_s=out["construction_s"])
        if rep==0:
            row["lost"]=len(sets["exhaustive"]-sets["filtered"])
            row["added"]=len(sets["filtered"]-sets["exhaustive"])
        if sets["exhaustive"]!=sets["filtered"]:
            row["status"]="MISMATCH"
    row.update(timing=timing, exhaustive_s=median(timing["exhaustive"]), filtered_s=median(timing["filtered"]))
    remaining = budget-row["v5_wall_s"]
    if chain and remaining>0:
        tick = time.perf_counter()
        witness = native(binary, dict(task, witness_ids=chain, budget_s=remaining))
        row["v5_wall_s"] += time.perf_counter()-tick
        plan = witness.pop("plan", None)
        if plan:
            seq = [p["mode"] for p in plan if p["kind"]=="motion"]
            witness["switches"] = sum(a!=b for a,b in zip(seq,seq[1:]))
            witness["prepare_s"] = sum(p["duration"] for p in plan if p["kind"]=="prepare")
            witness["independent_audit"] = native(binary, dict(base, operation="certify", plan=plan))
            if not witness["independent_audit"]["executable"]:
                witness["status"] = "UNCERTIFIED_WITNESS"
            elif row["v5_wall_s"]>budget:
                witness["status"] = "WITNESS_AFTER_BUDGET"
        row["witness"] = witness
    elif chain:
        row["witness"] = dict(status="BUDGET_EXHAUSTED")
    row.setdefault("status", "ANALYZED")
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cts", type=Path, default=RUNS/"20261203_133308_cts_shared_aos/optimized")
    parser.add_argument("--blade", type=Path, default=RUNS/"20261203_142459_blade_paper_pair/latest")
    parser.add_argument("--binary", type=Path, default=PROJECT/"ros2_ws/build/fwis_hybrid_joint/hybrid_joint_case")
    parser.add_argument("--v4-binary", type=Path, help="native case runner built from the v4 revision being compared")
    parser.add_argument("--v4-revision", help="source revision used for --v4-binary")
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--case", action="append")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.repeat<1:
        parser.error("--repeat must be positive")
    if bool(args.v4_binary)!=bool(args.v4_revision):
        parser.error("provide --v4-binary and --v4-revision together")
    cases = [(p.parent.name, p.parent, False) for p in sorted(args.cts.glob("*/transport.json.gz"))]
    cases += [(p.parent.name, p.parent, True) for p in sorted(args.blade.glob("*/native_model.json"))]
    if (not args.case and (sum(not c[2] for c in cases), sum(c[2] for c in cases))!=(12, 3)) or (
            args.case and set(args.case)-{c[0] for c in cases}):
        parser.error("cannot find all requested frozen paper cases in the archive inputs")
    report = dict(algorithm="MTCG P0", generated_at=datetime.now().astimezone().isoformat(),
                  code_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=PROJECT, text=True).strip(),
                  branch=subprocess.check_output(["git", "branch", "--show-current"], cwd=PROJECT, text=True).strip(),
                  repeats=args.repeat, baseline_sources=[str(args.cts), str(args.blade)],
                  binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest(), cases=[])
    if args.v4_binary:
        report.update(v4_revision=args.v4_revision,
                      v4_binary_sha256=hashlib.sha256(args.v4_binary.read_bytes()).hexdigest())
    args.output.parent.mkdir(exist_ok=True, parents=True)
    for case, folder, blade in cases:
        if args.case and case not in args.case:
            continue
        row = evaluate(case, folder, blade, args.binary, args.repeat, args.v4_binary)
        report["cases"].append(row)
        temp = args.output.with_name(args.output.name+".tmp")
        temp.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
        temp.replace(args.output)
        print(case, row["status"], row.get("covered"), row.get("intervals"), flush=True)


if __name__=="__main__":
    main()

"""Evaluation shared by the thesis matrix and its derived tables."""
from itertools import combinations
from math import ceil, cos, dist, hypot, sin
from time import perf_counter

import numpy as np
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union
from fwis_bringup.assembly_plan import (_sample_phase, native_call, pair_clearance,
                                        track_length)
from fwis_bringup.cts_offline import cruise_metrics, save
from ranger_mini_gz.scene_generator import model_footprints


def single_samples(plan, step=.10):
    rows=[]
    elapsed=0.
    for phase in plan:
        n=max(1,ceil(phase["duration"]/step))
        for k in range(n):
            sample=_sample_phase(phase,phase["duration"]*k/n)
            rows.append(dict(t_s=elapsed+phase["duration"]*k/n,**sample))
        elapsed+=phase["duration"]
    if plan:
        rows.append(dict(t_s=elapsed,**_sample_phase(plan[-1],plan[-1]["duration"])))
    return rows


def plan_metrics(plan):
    metrics=cruise_metrics(plan)
    durations={key:0. for key in ("a_s","o_s","s_s","prepare_s","hold_s")}
    lengths={key:0. for key in ("a_forward_m","a_reverse_m","o_m","path_length_m")}
    clock=[]
    time=0.
    previous=None
    changes=0
    for p in plan:
        d=p["duration"]
        kind=p["kind"]
        mode=p["mode"]
        durations[(mode.lower() if kind=="motion" else kind)+"_s"]+=d
        mode_key=mode if kind=="motion" else kind
        clock.append(dict(t_s=time,duration_s=d,kind=kind,mode=mode_key,gear=p["gear"]))
        time+=d
        if kind!="motion":
            continue
        length=track_length([p])
        lengths["path_length_m"]+=length
        if mode=="O":
            lengths["o_m"]+=length
        elif mode=="A":
            lengths["a_reverse_m" if any(g<0 for g in p["gear"]) else "a_forward_m"]+=length
        current=mode,tuple(p["gear"])
        changes+=int(previous is not None and previous[0]==mode=="A" and previous[1]!=current[1])
        previous=current
    if abs(time-sum(durations.values()))>1e-8:
        raise ValueError("phase times do not sum to the total")
    return metrics | durations | lengths | dict(planned_s=time, phases=clock, gear_changes=changes,
        prepare_count=sum(p["kind"]=="prepare" for p in plan),
        same_mode_stops=sum(a["mode"]==b["mode"] and a["gear"]==b["gear"]
                            for a,b in zip([p for p in clock if p["kind"]=="motion"],
                                           [p for p in clock if p["kind"]=="motion"][1:])))


class Clearance:
    def __init__(self, scene):
        self.scene=scene
        self.obstacles=unary_union([Polygon(o.footprint) if o.footprint is not None else
                                    Point(*o.pose[:2]).buffer(o.radius)
                                    for o in scene.obstacles if o.collision])
        ox,oy,_=scene.map_origin
        self.domain=box(ox,oy,ox+scene.size[0],oy+scene.size[1])
        if scene.blade_site is not None:
            self.domain=scene.blade_site.road
        if scene.allowed_domain is not None:
            self.domain=self.domain.intersection(scene.allowed_domain)
        self.border=self.domain.boundary

    def gap(self, body):
        return min(body.distance(self.obstacles),body.distance(self.border)) if self.domain.covers(body) else 0.

    def sample(self, task, reference, poses):
        parts={name:Polygon(polygon) for name,polygon in model_footprints(self.scene,task,reference,poses)}
        gaps={name:self.gap(p) for name,p in parts.items()}
        vehicles=[p for k,p in parts.items() if k!="cargo"]
        gaps["pair_m"]=min((a.distance(b) for a,b in combinations(vehicles,2)),default=None)
        return gaps


def add_clearance(scene, task, samples):
    clearance=Clearance(scene)
    min_gap, min_cargo, min_pair, witness=float("inf"),float("inf"),float("inf"),None
    for s in samples:
        reference=s.get("reference",s.get("pose"))
        poses=s.get("vehicles") or [reference]
        gaps=clearance.sample(task,reference,poses)
        s["physical_gap_m"]=gaps
        gap,body=min((v,k) for k,v in gaps.items() if k!="pair_m")
        if gap<min_gap:
            min_gap,witness=gap,dict(body=body,t_s=s["t_s"],pose=reference)
        if "cargo" in gaps: min_cargo=min(min_cargo,gaps["cargo"])
        if gaps["pair_m"] is not None: min_pair=min(min_pair,gaps["pair_m"])
    finite=lambda v: float(v) if np.isfinite(v) else None
    return dict(min_clearance_m=finite(min_gap),min_cargo_clearance_m=finite(min_cargo),
                min_pair_clearance_m=finite(min_pair), clearance_witness=witness,
                clearance_type="physical geometry at samples; continuous certificate stored separately")


def transport_samples(executable, request, plan):
    result=native_call(executable,"sample",request,8.,plan=plan,period_s=.10)
    if not result.get("trajectory"):
        return [],result.get("audit",result)
    data=result["trajectory"]
    samples=[dict(t_s=t,reference=ref,vehicles=poses,feedforward=vel,mode=mode)
             for t,ref,poses,vel,mode in zip(data["time"],data["cargo"],data["vehicles"],
                                             data["feedforward"],data["motion_mode"],strict=True)]
    return samples,result["audit"]


def spatial_boxes(track, shape):
    """Same conservatively padded midpoint boxes as C++ SpatialST."""
    r=.5*hypot(*shape)
    l=track["request"]["limits"]
    def rectangle(pose,pad):
        c,s=abs(cos(pose[2])),abs(sin(pose[2]))
        x,y=pose[:2]
        dx,dy=.5*(c*shape[0]+s*shape[1])+pad,.5*(s*shape[0]+c*shape[1])+pad
        return (x-dx,y-dy,x+dx,y+dy)
    boxes=[rectangle(track["start"],0.)]
    for p in track["plan"]:
        rate=0.
        if p["kind"]=="motion":
            rate=r*l["spin_speed"] if p["mode"]=="S" else l["speed"]+(r*l["yaw_rate"] if p["mode"]=="A" else 0.)
        n=max(1,ceil(p["duration"]*rate/(.25*shape[1])))
        dt=p["duration"]/n
        boxes.extend(rectangle(_sample_phase(p,(i+.5)*dt)["pose"],.5*dt*rate) for i in range(n))
    return np.asarray(boxes)


def assembly_metrics(executable, scene, result, overrides, folder):
    tracks=result.get("tracks",{})
    output={k:result.get(k) for k in ("native_search_wall_s","dock_pair_queries","route_search_calls",
                "schedule_calls","distinct_assignments_evaluated","planning_stages_s","assignment","pair_checks")}
    output.update(vehicle_count=len(scene.vehicle_ids), allowed_pair_count=len(scene.vehicle_ids)**2,
                  planned_s=result.get("duration_s"), planning_s=result.get("wall_s"),
                  docks=result.get("docks"), assignment_policy=result.get("assignment_policy"))
    n=len(scene.vehicle_ids)
    output["query_ratio"]=output["dock_pair_queries"]/(n*n) if output["dock_pair_queries"] is not None else None
    if not tracks:
        return output
    audit_start=perf_counter()
    margin=max(.08,overrides["vehicle"].get("safety_margin",.04),
               overrides["vehicle"].get("assembly_pair_margin",.08))
    shape=tuple(v+2*margin for v in scene.vehicle_size[:2])
    audits={i:native_call(executable,"certify",track["request"],8.,plan=track["plan"])
            for i,track in tracks.items()}
    pairs=[dict(vehicles=[i,j],**pair_clearance(tracks[i],tracks[j],shape)) for i,j in combinations(tracks,2)]
    output["audit_wall_s"]=perf_counter()-audit_start
    output["independently_certified"]=all(a.get("executable") is True for a in audits.values()) and all(
        a.get("passed") is True for a in pairs)
    save(folder/"audit.json",dict(environment=audits,pairs=pairs,shape_m=shape))
    sweeps={i:spatial_boxes(track,shape) for i,track in tracks.items()}
    overlap=[]
    for i,j in combinations(sweeps,2):
        a,b=sweeps[i][:,None],sweeps[j][None,:]
        if ((a[...,0]<=b[...,2]) & (b[...,0]<=a[...,2]) &
                (a[...,1]<=b[...,3]) & (b[...,1]<=a[...,3])).any():
            overlap.append([i,j])
    clearance=Clearance(scene)
    gap=float("inf")
    by_vehicle={}
    sampled={}
    for i,track in tracks.items():
        extension=result.get("motion_extensions_s",{}).get(i,0.)
        wait=track["delay_s"]
        by_vehicle[i]=dict(nominal_s=track["duration_s"]-extension,motion_extension_s=extension,
                           release_delay_s=wait,finish_s=wait+track["duration_s"], length_m=track["length_m"])
        sampled[i]=single_samples(track["plan"])
        for s in sampled[i]:
            gap=min(gap,clearance.sample("single",s["pose"],[s["pose"]])["robot1"])
    save(folder/"sampled_tracks.json.gz",sampled,compress=True)
    output.update(spatial_conflict_pairs=len(overlap),spatial_overlap_vehicle_pairs=overlap,
                  total_wait_s=sum(v["release_delay_s"] for v in by_vehicle.values()),
                  max_wait_s=max(v["release_delay_s"] for v in by_vehicle.values()),
                  length_m=sum(v["length_m"] for v in by_vehicle.values()),
                  per_vehicle=by_vehicle,min_environment_sample_m=gap,
                  min_pair_gap_certified_m=min((a["min_separating_gap_m"] for a in pairs
                                                if a.get("min_separating_gap_m") is not None),
                                               default=None))
    return output

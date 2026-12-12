"""Extract control metrics from actual ROS/Gazebo observations, keeping phase and sim time separate."""
from collections import defaultdict
from itertools import combinations
import gzip
import json
from math import atan2, cos, hypot, sin
from pathlib import Path
import numpy as np
import yaml

EVALUATION_SCHEMA = 6


def lines(base):
    path=base.with_suffix(base.suffix+".gz")
    if path.exists():
        with gzip.open(path,"rt") as stream:
            return [json.loads(line) for line in stream if line.strip()]
    if base.exists():
        return [json.loads(line) for line in base.read_text().splitlines() if line.strip()]
    return []


def wrapped(a):
    return np.arctan2(np.sin(a),np.cos(a))


def rigid_fit(pos, offsets):
    a=offsets-offsets.mean(axis=0)
    b=pos-pos.mean(axis=0)
    yaw=atan2(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0]),np.sum(a*b))
    rotate=np.array([[cos(yaw),-sin(yaw)],[sin(yaw),cos(yaw)]])
    offset_world=offsets@rotate.T
    translation=(pos-offset_world).mean(axis=0)
    return translation,yaw,np.linalg.norm(pos-translation-offset_world,axis=1)


def interpolate_observation(stamps, rows, vehicle, when):
    i=int(np.searchsorted(stamps,when,side="right"))-1
    if i<0 or i>=len(rows):
        return None
    before=rows[i]
    p=np.array(before["poses"][vehicle])
    v=np.array(before["odom_twist"][vehicle])
    if i+1==len(rows):
        return (p,v,before) if when-stamps[i]<=.06 else None
    span=stamps[i+1]-stamps[i]
    if not 0.<span<=.12:
        return None
    after=rows[i+1]
    fraction=(when-stamps[i])/span
    displacement=np.asarray(after["poses"][vehicle])-p
    displacement[2]=wrapped(displacement[2])
    return p+fraction*displacement,v+fraction*(np.asarray(after["odom_twist"][vehicle])-v),before


def interpolate_reference(before, after, when):
    pose=np.asarray(before["reference_pose"],dtype=float)
    if after is None or after.get("reference_pose") is None or before["planned_mode"]!=after["planned_mode"]:
        return pose
    span=after["stamp"]-before["stamp"]
    if not 0.<span<=.12:
        return pose
    change=np.asarray(after["reference_pose"])-pose
    change[2]=wrapped(change[2])
    return pose+(when-before["stamp"])/span*change


def vehicle_observations(records, vehicle):
    by_stamp={}
    for row in records:
        source=row.get("sccc_state")
        if str(row.get("vehicle_id"))!=vehicle or not source or source.get("state_stamp") is None:
            continue
        stamp=source["state_stamp"]
        by_stamp[stamp]=dict(stamp_s=stamp,poses={vehicle:source["pose"]},odom_twist={vehicle:source["twist"]},
                             mode_feedback={vehicle:source["mode"]})
    return [by_stamp[k] for k in sorted(by_stamp)]


def derive(row, attempt, read_json, write):
    archive=Path(row.get("archive_path",""))
    reference_info=(attempt/"launch.json")
    if not row.get("archive_path") or not reference_info.exists():
        return {}
    spec=read_json(reference_info)
    path=Path(spec["reference"])
    if not path.exists():
        return {}
    model=read_json(path)
    tracks=lines(archive/"controller.log")
    motion=lines(archive/"metrics/motion.jsonl")
    if not tracks or not motion or not row.get("plan_start_ns"):
        return {}
    instance=yaml.safe_load((archive/"result.yaml").read_text())
    offsets=np.asarray(instance.get("formation_offsets_m") or [[0.,0.]],dtype=float)
    vehicle_ids=sorted(motion[-1]["poses"],key=int)
    count=len(vehicle_ids)
    begin=row["plan_start_ns"]*1e-9
    stop=row.get("end_ns")
    stop=stop*1e-9 if stop else motion[-1]["stamp_s"]
    event_trace=lines(archive/"timing_trace.jsonl")
    all_control=tracks
    tracks=[r for r in all_control if r.get("reference_time") is not None and
            r.get("body_error") is not None and r.get("stamp") is not None and r.get("stamp",0.)>=begin]
    vehicle_tracks={v:sorted((r for r in tracks if str(r["vehicle_id"])==v and r["stamp"]<=stop+.05),
                            key=lambda r:r["stamp"]) for v in vehicle_ids}
    if any(len(ts)<2 for ts in vehicle_tracks.values()):
        return {}
    t0=max(begin,*(ts[0]["stamp"] for ts in vehicle_tracks.values()),motion[0]["stamp_s"])
    tf=min(stop,*(ts[-1]["stamp"] for ts in vehicle_tracks.values()),motion[-1]["stamp_s"])
    if tf<t0+.04:
        return {}
    times=np.arange(t0,tf+1e-9,.04)
    filtered={v:vehicle_observations(all_control,v) for v in vehicle_ids}
    odometry=all(len(r)>=2 for r in filtered.values())
    if not odometry:
        filtered={v:[r for r in motion if v in r.get("poses",{}) and v in r.get("odom_twist",{})] for v in vehicle_ids}
    if any(len(ts)<2 for ts in filtered.values()):
        return {}
    source_label="gazebo_odometry" if odometry else "gazebo_snapshot"
    clocks={v:np.asarray([r["stamp"] for r in ts]) for v,ts in vehicle_tracks.items()}
    feedback_times={v:np.asarray([r["stamp_s"] for r in ts]) for v,ts in filtered.items()}
    motion_times=np.asarray([r["stamp_s"] for r in motion])
    phase_ends=np.cumsum([p["duration"] for p in model["plan"]])
    first_motion=np.r_[0.,phase_ends[:-1]][next(i for i,p in enumerate(model["plan"]) if p["kind"]=="motion")]
    translated=[]
    summary=[]
    for when in times:
        snapshots={}
        actual,refs,velocity,errors=[],[],[],[]
        measured_samples={v:interpolate_observation(feedback_times[v],filtered[v],v,when) for v in vehicle_ids}
        if any(x is None for x in measured_samples.values()):
            continue
        for v in vehicle_ids:
            rows=vehicle_tracks[v]
            # Keep the original samples as raw data. Only choose the latest at
            # each report timestamp, with the age recorded as a diagnostic.
            index=max(0,int(np.searchsorted(clocks[v],when,side="right"))-1)
            r=rows[index]
            p,measured,observation=measured_samples[v]
            state=r.get("sccc_state",{})
            if r.get("reference_pose") is not None:
                ref=interpolate_reference(r,rows[index+1] if index+1<len(rows) else None,when)
            else:
                observed_when_commanded=interpolate_observation(feedback_times[v],filtered[v],v,r["stamp"])
                q=np.asarray(state.get("pose",observed_when_commanded[0] if observed_when_commanded else p))
                dx,dy,yaw=r["body_error"]
                c,s=cos(q[2]),sin(q[2])
                ref=q+np.array([c*dx-s*dy,s*dx+c*dy,yaw])
            actual.append(p)
            refs.append(ref)
            errors.append(np.asarray([*(ref[:2]-p[:2]),float(wrapped(ref[2]-p[2]))]))
            velocity.append(measured)
            snapshots[v]=dict(x_m=p[0],y_m=p[1],yaw_rad=p[2],x_ref_m=ref[0],y_ref_m=ref[1],yaw_ref_rad=ref[2],
                              reference_s=r["reference_time"],measurement_stamp_s=observation["stamp_s"],
                              controller_stamp_s=r["stamp"],pose_source=source_label,
                              velocity=measured.tolist(),cmd=r.get("command"),mode_ref=r.get("planned_mode"),
                              feedforward=r.get("reference_feedforward"),
                              mode_observed=observation.get("mode_feedback",{}).get(v),
                              mode_request=r.get("requested_mode"),control_phase=r.get("phase"),
                              gate=r.get("sccc_gate"),alpha=r.get("sccc_alpha"),
                              correction=r.get("sccc_requested_correction"),
                              correction_world=r.get("sccc_correction_world"),
                              mode_feedback_stamp_s=state.get("mode_stamp"),mode_request_stamp_s=state.get("acknowledged_at"),
                              acknowledged_mode=state.get("acknowledged_mode"),
                              switching=state.get("switching"),limits=r.get("reasons"))
        actual,refs,errors,velocity=map(np.asarray,(actual,refs,errors,velocity))
        reference_s=float(np.median([r["reference_s"] for r in snapshots.values()]))
        k=min(len(model["plan"])-1,int(np.searchsorted(phase_ends,reference_s,side="right")))
        phase=model["plan"][k]
        distances=[]
        relative=[]
        max_fit=None
        cargo_pos=None
        cargo_yaw=None
        cargo_pose=None
        cargo_ref=None
        velocity_residual=None
        common_error=(refs[:,:2]-actual[:,:2]).mean(axis=0)
        differential=np.linalg.norm(refs[:,:2]-actual[:,:2]-common_error,axis=1)
        if count>1:
            center,yaw,fit=rigid_fit(actual[:,:2],offsets)
            reference_center,reference_yaw,_=rigid_fit(refs[:,:2],offsets)
            delta=model["request"].get("cargo")
            offset=np.asarray(delta[:2] if delta else [0.,0.])
            R=lambda a: np.array([[cos(a),-sin(a)],[sin(a),cos(a)]])
            cargo_center=center+R(yaw)@offset
            cargo_reference=reference_center+R(reference_yaw)@offset
            cargo_pose=[*cargo_center,yaw]
            cargo_ref=[*cargo_reference,reference_yaw]
            cargo_pos=float(np.linalg.norm(cargo_center-cargo_reference))
            cargo_yaw=abs(float(wrapped(yaw-reference_yaw)))
            max_fit=float(np.max(fit))
            for i,j in combinations(range(count),2):
                refdiff=offsets[i]-offsets[j]
                actualdiff=actual[i,:2]-actual[j,:2]
                distances.append(float(abs(np.linalg.norm(refdiff)-np.linalg.norm(actualdiff))))
                relative.append(float(np.linalg.norm(refdiff-R(-reference_yaw)@actualdiff)))
            if all(v["cmd"] is not None for v in snapshots.values()):
                commands=np.array([R(p[2])@snapshots[v]["cmd"][:2] for p,v in zip(actual,vehicle_ids,strict=True)])
                arms=actual[:,:2]-actual[:,:2].mean(axis=0)
                normal=np.c_[-arms[:,1],arms[:,0]]
                spread=np.sum(normal*normal)
                if spread>1e-10:
                    centered=commands-commands.mean(axis=0)
                    omega=np.sum(normal*centered)/spread
                    velocity_residual=float(np.linalg.norm(centered-omega*normal,axis=1).max())
        if len(velocity)==1:
            translated.append((when,velocity[0,0],phase["mode"],phase["kind"]))
        latest=motion[max(0,int(np.searchsorted(motion_times,when,side="right"))-1)]
        summary.append(dict(t_s=round(float(when-begin),9),sim_t_s=float(when),phase_index=k,phase_s=reference_s,
                            mode=phase["mode"],kind=phase["kind"],robots=snapshots,position_error_m=np.linalg.norm(errors[:,:2],axis=1).tolist(),
                            heading_error_rad=errors[:,2].tolist(),dist_errors_m=distances,relative_errors_m=relative,
                            cargo_center_error_m=cargo_pos,cargo_heading_error_rad=cargo_yaw,fit_max_m=max_fit,
                            cargo_pose=cargo_pose,cargo_reference=cargo_ref,
                            common_error_m=float(np.linalg.norm(common_error)),differential_error_m=differential.tolist(),
                            physical_gap_m=latest.get("clearance"),pair_gap_m=latest.get("min_vehicle_gap_m"),
                            command_rigid_velocity_residual_mps=velocity_residual))
    write(attempt/"aligned_control.json.gz",summary,compress=True)
    core=[s for s in summary if s["kind"]=="motion"] if row["section"]=="control-b" and row["case"][:5]!="C-B04" else summary
    if not core:
        return dict(aligned_samples=len(summary),motion_samples=0)
    def rms(values):
        return float(np.sqrt(np.mean(np.square(values)))) if values else None
    def peak(values):
        return max(values,default=None)
    def scalar(key):
        return [s[key] for s in core if s[key] is not None]
    pos=[v for s in core for v in s["position_error_m"]]
    yaw=[v for s in core for v in s["heading_error_rad"]]
    diff=[v for s in core for v in s["dist_errors_m"]]
    rel=[v for s in core for v in s["relative_errors_m"]]
    alphas=[v["alpha"] for s in core for v in s["robots"].values() if v.get("alpha") is not None]
    correction=[hypot(*v["correction"][:2]) for s in core for v in s["robots"].values()
                if v.get("correction") is not None]
    projected=[(hypot(*v["correction_world"][:2]),hypot(*v["correction"][:2]))
               for s in core if s["mode"]=="O" and s["kind"]=="motion" for v in s["robots"].values()
               if v.get("correction_world") is not None and v.get("correction") is not None]
    command_rows=[v for s in core for v in s["robots"].values() if v.get("cmd") is not None]
    clear=[min(s["physical_gap_m"].values()) for s in core if s.get("physical_gap_m")]
    report=dict(aligned_samples=len(summary),metrics_samples=len(core),plant_observations=len(motion),
                aligned_begin_s=float(t0-begin),aligned_end_s=float(tf-begin), tracking_position_rmse_m=rms(pos),
                tracking_heading_rmse_rad=rms(yaw),spacing_rmse_m=rms(diff),spacing_peak_m=peak(diff),
                relative_rmse_m=rms(rel),relative_peak_m=peak(rel),mount_fit_peak_m=peak(scalar("fit_max_m")),
                cargo_position_rmse_m=rms(scalar("cargo_center_error_m")),cargo_heading_rmse_rad=rms(scalar("cargo_heading_error_rad")),
                physical_gap_sample_m=min(clear,default=None),min_pair_gap_sample_m=min(scalar("pair_gap_m"),default=None),
                alpha_median=float(np.median(alphas)) if alphas else None,correction_peak_mps=peak(correction),
                correction_cap_fraction=(sum(raw>bounded+1e-9 for raw,bounded in projected)/len(projected)
                                         if projected else None),
                command_rigid_velocity_residual_peak_mps=peak(scalar("command_rigid_velocity_residual_mps")),
                limit_fraction=(sum(bool(r["limits"]) for r in command_rows)/len(command_rows)
                                if command_rows else None),
                aligned_grid_times=len(times), skipped_alignment_times=len(times)-len(summary),
                observation_pose_source=source_label,
                reference_pose_source="controller_reference" if all(r.get("reference_pose") is not None for r in tracks)
                                      else "body_error_reconstruction",
                measured_control_period_wall_s=float(np.median([t["callback_interval_s"] for t in tracks
                    if t.get("callback_interval_s")])) if any(t.get("callback_interval_s") for t in tracks) else None,
                measured_motion_sample_period_s=float(np.median(np.diff([r["stamp_s"] for r in motion]))))
    rates=[(s["t_s"],s["phase_index"],s["robots"][vehicle_ids[0]]["alpha"]) for s in summary
           if s["kind"]=="motion" and s["robots"][vehicle_ids[0]]["alpha"] is not None
           and s["robots"][vehicle_ids[0]]["control_phase"]=="TRACKING"]
    if len(rates)>1:
        report["phase_slowdown_s"]=sum((b[0]-a[0])*(1.-.5*(a[2]+b[2])) for a,b in zip(rates,rates[1:])
                                        if 0.<b[0]-a[0]<=.081 and a[1]==b[1])
    if translated:
        reverse_s, reverse_a, reverse_all=0.,0.,0.
        for a,b in zip(translated,translated[1:]):
            interval=b[0]-a[0]
            if interval>.081 or a[2:]!=b[2:] or a[2] not in ("A","O") or a[3]!="motion":
                continue
            v=-.5*(a[1]+b[1])
            reverse_all+=interval*max(0.,v)
            if a[2]=="A":
                reverse_a+=interval*max(0.,v)
                reverse_s+=interval if v>.02 else 0.
        report.update(actual_reverse_m=reverse_a,actual_reverse_ackermann_s=reverse_s,
                      actual_longitudinal_reverse_m=reverse_all)
    if row["section"]=="control-b":
        by_phase=defaultdict(list)
        for s in summary:
            by_phase[s["phase_index"]].append(s)
        report["phase_statistics"]=[dict(phase=i,kind=states[0]["kind"],mode=states[0]["mode"],samples=len(states),
            position_rmse_m=rms([e for s in states for e in s["position_error_m"]]),
            heading_rmse_rad=rms([e for s in states for e in s["heading_error_rad"]]),
            spacing_peak_m=peak([e for s in states for e in s["dist_errors_m"]])) for i,states in by_phase.items()]
    if row["section"]=="control-g":
        gate=next(i for i,p in enumerate(model["plan"]) if p["mode"]=="O" and p["kind"]=="motion")
        gate_rows=[s for s in summary if s["phase_index"]==gate]
        previous=[s for s in summary if s["phase_index"]==gate-1]
        lower=previous[0]["t_s"] if previous else (gate_rows[0]["t_s"] if gate_rows else None)
        upper=(gate_rows[0]["t_s"]+1.) if gate_rows else stop-begin
        local_events=[e for e in event_trace if e.get("event")=="transport_control_phase"
                      and lower is not None and upper is not None
                      and lower-.2<=e["ros_time_ns"]*1e-9-begin<=upper
                      and e["segment"] in (gate,gate-1)]
        events={}
        local=previous+gate_rows
        for v in vehicle_ids:
            def first(test):
                return next((s["t_s"] for s in gate_rows if test(s["robots"][v])),None)
            actual_request=next((r["stamp"]-begin for r in all_control if str(r.get("vehicle_id"))==v
                           and r.get("requested_mode")==1 and r.get("stamp") is not None and lower is not None
                           and upper is not None and lower-.1<=r["stamp"]-begin<=upper),None)
            confirmation=next((s["t_s"] for s in local if s["robots"][v]["mode_observed"]==1
                               and s["robots"][v]["switching"] is not True),None)
            feedback_requests=[s["robots"][v]["mode_request_stamp_s"]-begin for s in local
                if s["robots"][v]["acknowledged_mode"]==1 and s["robots"][v]["mode_request_stamp_s"] is not None
                and s["robots"][v]["mode_request_stamp_s"]>=begin]
            ready=next((e["ros_time_ns"]*1e-9-begin for e in local_events if int(v) in e.get("ready",[])),None)
            release=next((e["release_s"]-begin for e in local_events if e.get("release_s",0.)>0.),None)
            events[v]=dict(first_command_s=first(lambda r:r["cmd"] is not None and hypot(*r["cmd"][:2])>.012),
                first_observed_motion_s=first(lambda r:r["mode_observed"]==1 and hypot(*r["velocity"][:2])>.012),
                request_s=actual_request,plant_request_s=min(feedback_requests,default=None),
                feedback_mode_change_s=confirmation,ready_s=ready,release_s=release)
            idle=[]
            for sample in local:
                velocity=sample["robots"][v]["velocity"]
                if hypot(*velocity[:2])<=.012 and abs(velocity[2])<=.020:
                    idle.append(sample["t_s"])
                    if idle[-1]-idle[0]>=.08-1.e-8:
                        events[v]["stopped_s"]=idle[-1]
                        break
                else:
                    idle=[]
        observed=[event["first_observed_motion_s"] for event in events.values()]
        report["motion_start_skew_s"]=max(observed)-min(observed) if observed and all(v is not None for v in observed) else None
        commanded=[event["first_command_s"] for event in events.values()]
        report["command_start_skew_s"]=max(commanded)-min(commanded) if commanded and all(v is not None for v in commanded) else None
        report["gate_extra_wait_s"]=(max(0.,gate_rows[0]["t_s"]-previous[0]["t_s"]-model["plan"][gate-1]["duration"])
                                     if previous and gate_rows else None)
        report["gate_spacing_peak_m"]=max((max(s["dist_errors_m"],default=0.) for s in local),default=None)
        requested=next((e["request_s"] for e in local_events if e.get("request_s",0.)>0.),None)
        report["group_mode_request_s"]=requested-begin if requested is not None else None
        if requested is not None and row.get("reason")=="sccc_mode_confirmation_timeout":
            report["group_mode_request_to_stop_s"]=stop-requested
            report["group_stop_s"]=stop-begin
        for v in vehicle_ids:
            e=events[v]
            if e["plant_request_s"] is not None and e["feedback_mode_change_s"] is not None:
                e["confirmation_delay_s"]=e["feedback_mode_change_s"]-e["plant_request_s"]
        report["robot2_confirmation_delay_s"]=events["2"].get("confirmation_delay_s")
        report["gate_motion_events"]=events
    if row["section"]=="control-d":
        active=[s for s in summary if s["phase_s"]>=first_motion]
        recovering=None
        for i,s in enumerate(active):
            if not s["dist_errors_m"] or max(s["dist_errors_m"])>.005:
                continue
            stop_index=min(i+5,len(active)-1)
            if active[stop_index]["t_s"]-s["t_s"]>=.20-1e-8 and all(
                max(p["dist_errors_m"])<=.005 for p in active[i:stop_index+1]):
                recovering=s["t_s"]-active[0]["t_s"]
                break
        report["recovery_s"]=recovering
        report["recovered"]=recovering is not None
        report["initial_spacing_peak_m"]=max(active[0]["dist_errors_m"],default=None) if active else None
        report["initial_common_error_m"]=active[0]["common_error_m"] if active else None
        report["initial_fit_peak_m"]=active[0]["fit_max_m"] if active else None
        report["spacing_integral_m_s"]=sum((b["t_s"]-a["t_s"])*.5*(max(a["dist_errors_m"])+max(b["dist_errors_m"]))
                                         for a,b in zip(active,active[1:]) if b["t_s"]-a["t_s"]<=.081)
    return report

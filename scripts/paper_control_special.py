"""Certified low-speed references and preassigned perturbations for Chapter 4."""
from copy import deepcopy
from math import cos, radians, sin

from fwis_bringup.assembly_plan import native_call
from fwis_bringup.cts_offline import formation_request, save
from ranger_mini_gz.scene_generator import load_experiment_scene, read_map, write_map
from ranger_mini_gz.scene_geometry import local_pose


MOTION = {
    "C-B01": (("A", 2.4, 0.),),
    "C-B02": (("O", 1.8, 36.),),
    "C-B03": (("S", 0., 60.),),
    "C-B04": (("A", 2.4, 0.), ("S", 0., 60.), ("O", 1.8, 36.), ("A", 1.7, 0.)),
}
LIMITS = dict(v_max=.20, high_steer_speed=.20, cargo_center_speed=.20, yaw_rate_max=.20)
MOUNTS = ((0.,1.),(1.,0.),(0.,-1.))
DISTURBANCES = ((.030,-.025,4,-3,2), (-.025,.030,-4,3,-2), (.020,.025,3,4,-4))


def template(case):
    if case.startswith("C-B"):
        return case[:5]
    return "C-B04" if case.startswith("C-G") else "C-B02"


def special_fixture(case, repeat):
    start = (9., 8., 0.)
    x, y, payload_yaw = start
    heading = 0.
    phases = []
    for mode, distance, angle in MOTION[template(case)]:
        a = (x,y,payload_yaw)
        h0 = heading
        if mode == "S":
            heading += radians(angle)
            advance = abs(heading-h0)
        else:
            direction = heading+radians(angle)
            x += distance*cos(direction)
            y += distance*sin(direction)
            advance = distance
        b=(x,y,payload_yaw)
        phases.append(dict(kind="motion", mode=mode, gear=[1]*3,
                           heading0=[h0]*3, heading1=[heading]*3,
                           duration=max(.30,1.875*advance/.18),
                           pieces=[[[p+(q-p)*i/5. for i in range(6)] for p,q in zip(a,b,strict=True)]]))
    offsets=[[0.,0.,0.] for _ in range(3)]
    robot2={}
    if case.startswith("C-B") and case.endswith("_D"):
        dx,dy,*yaw=DISTURBANCES[repeat-1]
        offsets=[[dx,dy,radians(a)] for a in yaw]
    if case.startswith("C-G"):
        robot2["spin_to_oblique_delay"]={"C-G01":0.,"C-G02":.06,"C-G03":.12}[case]
    if case=="C-D02":
        offsets=[[.020,-.015,0.] for _ in range(3)]
    if case=="C-D03":
        offsets[1]=[-.020*cos(radians(36.)),-.020*sin(radians(36.)),0.]
    if case=="C-D04":
        robot2["linear_tau"]=.10875
    if case=="C-D05":
        robot2["command_delay_s"]=.04
    return dict(case=case, repeat=repeat, start=start,goal=(x,y,payload_yaw), spawn_offsets=offsets,
                robot2=robot2,limits=LIMITS,support_offsets=MOUNTS), phases


def prepare_special(batch, case, repeat, factory_config, executable):
    fixture, geometry=special_fixture(case,repeat)
    name=template(case)+("-sync" if case.startswith("C-G") else "")
    folder=batch/"references"/name
    folder.mkdir(parents=True,exist_ok=True)
    reference=folder/"reference.json"
    if reference.is_file():
        return fixture, reference
    config=deepcopy(factory_config)
    config.update(paper_special=fixture, start=fixture["start"], goal=fixture["goal"], waypoints=[])
    config["transport_task"]["goal_heading_free"]=True
    config["transport_task"]["offsets"]=fixture["support_offsets"]
    config["planner_overrides"]["timing_limits"].update(LIMITS)
    config["planner_overrides"].pop("align_terminal_chassis",None)
    scene=load_experiment_scene(config)
    if tuple(scene.offsets)!=MOUNTS:
        raise ValueError(f"special fixture support point order differs: {scene.offsets}")
    write_map(scene,folder,"map",scene.resolution)
    start=fixture["start"]
    offsets=dict(zip(scene.vehicle_ids,scene.offsets,strict=True))
    request=formation_request(config,scene,read_map(folder/"map.yaml"),
                              dict(reference=start,offsets=offsets,docks={i:local_pose(start,o) for i,o in offsets.items()}))
    result=native_call(executable,"retime_geometry",request,12.,motion=geometry)
    plan=result.get("plan")
    if plan and name=="C-B04":
        for p in plan:
            if p["kind"]=="prepare":
                p["duration"]=max(3.20,p["duration"])
    audit=native_call(executable,"certify",request,8.,plan=plan) if plan else {}
    save(folder/"certification.json.gz",dict(request=request,result=result,audit=audit),compress=True)
    if not audit.get("executable"):
        raise ValueError(f"special reference {name}: {audit.get('reason',result.get('reason'))}")
    save(reference,dict(status="CERTIFIED_POLICY_COMPLIANT",reason="PAPER_FIXED_REFERENCE",
                        plan=plan,request=request, audit=audit))
    return fixture,reference

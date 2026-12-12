"""Render the five frozen thesis scenes using a static Gazebo Harmonic camera."""
import argparse
from dataclasses import replace
import fcntl
from hashlib import sha256
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
from threading import Event
from time import monotonic
from uuid import uuid4
import xml.etree.ElementTree as ET

from matplotlib import image as mpl_image
import matplotlib.pyplot as plt
from PIL import Image as RasterImage
from gz.msgs10.image_pb2 import Image, RGB_INT8, BGR_INT8, RGBA_INT8, BGRA_INT8
from gz.transport13 import Node, NodeOptions
from paper_model_figures import export
from paper_report import MAPS, read, write
from ranger_mini_gz.scene_generator import generate_scene, installed_paths, load_experiment_scene
from ranger_mini_gz.scene_world import item, pose, shape, static_link

CASES=("INDOOR_S1_E","V51_F_01","V41_A_01","V41_D_03","V41_C_01")
IDS=("P01","P04","P07","P12","P13")


def camera_frame(command,folder,env,log):
    found=Event()
    frames=[]
    formats={RGB_INT8:("RGB","RGB"),BGR_INT8:("RGB","BGR"),RGBA_INT8:("RGBA","RGBA"),BGRA_INT8:("RGBA","BGRA")}
    def receive(msg):
        if msg.pixel_format_type in formats and len(frames)<3 and msg.width>0 and msg.height>0:
            mode,raw=formats[msg.pixel_format_type]
            frames.append(RasterImage.frombytes(mode,(msg.width,msg.height),msg.data,"raw",raw,msg.step,1))
            if len(frames)==3:
                found.set()
    options=NodeOptions()
    options.partition=env["GZ_PARTITION"]
    subscriber=Node(options)
    subscriber.subscribe(Image,"/thesis_overview",receive)
    with log.open("w") as stream:
        with subprocess.Popen(command,cwd=folder,env=env,stdout=stream,stderr=subprocess.STDOUT) as process:
            deadline=monotonic()+24.
            while monotonic()<deadline and process.poll() is None and not found.wait(.2):
                continue
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
    return process.returncode,frames[-1] if frames else None


def rendering(batch,case):
    fixture=read(batch/"fixtures"/"planning"/(case+".json"))
    cfg=fixture["config"]
    scene=load_experiment_scene(cfg)
    scene=replace(scene,experiments=scene.experiments | {"formation":
                                {k:cfg[k] for k in ("start","goal","waypoints")}})
    folder=batch/"scene_renders"/case
    folder.mkdir(parents=True,exist_ok=True)
    receipt=folder/"capture.json"
    if receipt.exists() and (folder/"gazebo.png").is_file():
        return read(receipt)
    prior=sorted(folder.glob("attempt_*/capture.json"))
    if receipt.is_file() and not prior:
        first=folder/"attempt_001"
        first.mkdir(exist_ok=True)
        for name in ("capture.json","capture.sdf","gazebo.log"):
            if (folder/name).is_file():
                shutil.copyfile(folder/name,first/name)
        prior=[first/"capture.json"]
    attempt=folder/f"attempt_{len(prior)+1:03d}"
    attempt.mkdir(exist_ok=True)
    generate_scene(scene,folder,"formation",installed_paths()[0]/"config/ranger.gui.config",audit=False)
    expected=read(batch/"maps"/scene.name/"map-proof.json")["pgm_sha256"]
    actual=sha256((folder/"map.pgm").read_bytes()).hexdigest()
    if expected!=actual:
        raise ValueError(f"Gazebo render map differs for {case}")
    tree=ET.parse(folder/"world.sdf")
    world=tree.find("world")
    plugin=item(world,"plugin",name="gz::sim::systems::Sensors",filename="gz-sim-sensors-system")
    item(plugin,"render_engine","ogre2")
    w,h=scene.size
    x,y=scene.map_origin[:2]
    fov=1.05
    z=max(w,h*1.43)/(2*math.tan(fov/2))*1.14+1.5
    marker=max(.20,.004*max(w,h))
    for name,color in (("start",(.08,.64,.42)),("goal",(.83,.23,.16))):
        px,py,pyaw=cfg[name]
        link=static_link(world,"thesis_"+name,pose(px,py,.065,pyaw))
        shape(link,"point","cylinder",(marker,.13),color=color)
        shape(link,"heading","box",(2.8*marker,.28*marker,.03),placement=pose(1.2*marker,0.,.12),color=color)
    cam=static_link(world,"thesis_camera",pose(x+w/2,y+h/2,z))
    sensor=item(cam,"sensor",name="thesis_overview",type="camera")
    item(sensor,"always_on","true")
    item(sensor,"topic","/thesis_overview")
    item(sensor,"update_rate","10")
    item(sensor,"pose",(0,0,0,0,math.pi/2,math.pi/2))
    camera=item(sensor,"camera")
    item(camera,"horizontal_fov",str(fov))
    image=item(camera,"image")
    item(image,"width","1120")
    item(image,"height","782")
    item(image,"format","R8G8B8")
    clip=item(camera,"clip")
    item(clip,"near",".1")
    item(clip,"far",str(z+100))
    world_path=folder/"capture.sdf"
    tree.write(world_path,encoding="utf-8",xml_declaration=True)
    shutil.copyfile(world_path,attempt/"capture.sdf")
    command=["gz","sim","-s","-r","--headless-rendering","--iterations","6500","-v","3",str(world_path)]
    env=dict(os.environ,GZ_PARTITION="coptrans_paper_render_"+uuid4().hex,GZ_IP="127.0.0.1",
             LIBGL_ALWAYS_SOFTWARE="1")
    exit_code,frame=camera_frame(command,folder,env,attempt/"gazebo.log")
    result=dict(case=case,map=scene.name,sha256=actual,renderer="Gazebo Harmonic OGRE2",
                start=cfg["start"],goal=cfg["goal"],purpose="static scene projection",
                command=command,exit_code=exit_code,status="passed" if frame is not None else "infra_error",
                topic="/thesis_overview",attempt=attempt.name)
    if frame is not None:
        frame.save(folder/"gazebo.png")
        result["image_sha256"]=sha256((folder/"gazebo.png").read_bytes()).hexdigest()
    write(attempt/"capture.json",result)
    write(receipt,result)
    return result


def mark_task(ax,folder,result,fixture,pixels):
    tree=ET.parse(folder/"capture.sdf")
    model=tree.find("world/model[@name='thesis_camera']")
    cx,cy,cz,*_=map(float,model.findtext("pose").split())
    fov=float(model.findtext("link/sensor/camera/horizontal_fov"))
    height,width=pixels.shape[:2]
    focal=width/(2*math.tan(fov/2))
    def point(x,y,z):
        return width/2+(x-cx)*focal/(cz-z),height/2-(y-cy)*focal/(cz-z)
    for name,color in (("start","#26986a"),("goal","#c74938")):
        x,y,_=result[name]
        ax.scatter(*point(x,y,.065),c=color,s=15,edgecolor="white",linewidth=.55,zorder=5)
    x,y,yaw=result["start"]
    cargo=fixture["transport_task"]["cargo"]
    dx,dy=cargo["offset"][:2]
    c,s=math.cos(yaw),math.sin(yaw)
    center=point(x+c*dx-s*dy,y+s*dx+c*dy,cargo.get("bottom",0.))
    ax.annotate("货物",xy=center,xytext=(13,-11),textcoords="offset points",color=".18",fontsize=6.8,
                bbox=dict(facecolor="white",edgecolor="none",alpha=.87,pad=1.2),
                arrowprops=dict(arrowstyle="-",color=".18",linewidth=.65),zorder=6)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("batch",type=Path)
    args=cli.parse_args()
    batch=args.batch.resolve()
    data=[]
    with (batch.parent/".test.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for case in CASES:
            try:
                data.append(rendering(batch,case))
            except (OSError,ValueError,TypeError) as error:
                data.append(dict(case=case,status="infra_error",reason=str(error)))
            print(data[-1],flush=True)
    write(batch/"scene_renders"/"index.json",data)
    fig,axs=plt.subplots(3,2,figsize=(7.1,6.7),layout="constrained")
    for ax,case,name,result in zip(axs.flat,CASES,IDS,data):
        p=batch/"scene_renders"/case/"gazebo.png"
        if p.exists():
            pixels=mpl_image.imread(p)
            ax.imshow(pixels)
            mark_task(ax,p.parent,result,read(batch/"fixtures/planning"/(case+".json")),pixels)
            ax.set_title(f"{name} · {MAPS.get(result['map'],result['map'])}")
        else:
            ax.text(.5,.5,f"{name} 现场渲染缺失",ha="center",va="center")
        ax.axis("off")
    axs.flat[-1].axis("off")
    axs.flat[-1].scatter(.25,.60,c="#26986a",s=38)
    axs.flat[-1].scatter(.25,.40,c="#c74938",s=38)
    axs.flat[-1].text(.32,.60,"起始参考位置",va="center")
    axs.flat[-1].text(.32,.40,"目标参考位置",va="center")
    axs.flat[-1].set(xlim=(0,1),ylim=(0,1))
    export(fig,batch/"figures"/"transport-scenes")
    return 0


if __name__=="__main__":
    raise SystemExit(main())

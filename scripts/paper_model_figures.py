#!/usr/bin/env python3
"""Generate the analytical Chapter 2 examples and Chapter 5 system diagram."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon, Rectangle
from matplotlib.ticker import AutoMinorLocator

def chinese_family():
    for family in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Droid Sans Fallback", "AR PL UKai CN"):
        try:
            font_manager.findfont(family, fallback_to_default=False)
            return family
        except ValueError:
            continue
    raise RuntimeError("A CJK font is required to render Chinese figure labels")


plt.rcParams.update({"font.family": chinese_family(), "font.size": 9,
                     "pdf.fonttype": 3, "svg.fonttype": "path", "axes.unicode_minus": False})
MOUNTS = np.array(((0., 1.), (1., 0.), (0., -1.)))
OUTLINE = np.array(((-.45, -1.40), (1.40, -.45), (1.40, .45), (-.45, 1.40)))
CHASSIS = np.array(((.369, .25), (-.369, .25), (-.369, -.25), (.369, -.25)))
COLORS = ("#176987", "#9b4917", "#3b7150")


def rot(a):
    return np.array(((np.cos(a), -np.sin(a)), (np.sin(a), np.cos(a))))


def export(fig, stem):
    stem.parent.mkdir(parents=True, exist_ok=True)
    for suffix in (".pdf", ".svg", ".png"):
        fig.savefig(stem.with_suffix(suffix), dpi=220, bbox_inches="tight", pad_inches=.08)
    plt.close(fig)


def evaluate(case, t, duration):
    progress = t / duration
    if case == "K03":
        v = rot(np.pi/4) @ [.16, 0.]
        return v*t, 0., v, 0., np.radians([-15., 0., 15.])
    if case == "K04":
        yaw = .04*t
        v = rot(yaw) @ [.16, 0.]
        return 4.*np.array([np.sin(yaw), 1.-np.cos(yaw)]), yaw, v, .04, None
    if case == "K05":
        return np.zeros(2), .16*t, np.zeros(2), .16, None
    return np.zeros(2), 0., np.zeros(2), 0., progress*np.radians([60., -90., 90.])


def model(batch):
    folder = batch / "model_figures"
    folder.mkdir(parents=True, exist_ok=True)
    parameters = [
        ("length", .738, "m", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("width", .500, "m", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("height", .338, "m", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("wheelbase", .494, "m", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("track", .364, "m", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("min_turn_radius", .810, "m", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("min_turn_radius", .900, "m", "planning", "test_defaults.yaml / actual fixtures"),
        ("oblique_command_limit", 90, "deg", "manual", "ranger_mini_2.yaml / AGILE-X manual parameters"),
        ("nominal_control_frequency", 25, "Hz", "control", "ranger_tracking.yaml / timing"),
        ("nominal_feedback_frequency", 50, "Hz", "simulation", "body_twist.yaml / plant.frequency"),
        ("linear_tau", .075, "s", "simulation", "body_twist.yaml"),
        ("angular_tau", .095, "s", "simulation", "body_twist.yaml"),
        ("switch_delay", .10, "s", "simulation", "body_twist.yaml"),
    ]
    with (folder/"vehicle_parameters.csv").open("w", newline="") as f:
        writer=csv.writer(f)
        writer.writerow(("parameter","value","unit","parameter_kind","source"))
        writer.writerows(parameters)
    fig, axs = plt.subplots(2, 2, figsize=(7.3, 6.1), layout="constrained")
    speed_fig, speed_ax = plt.subplots(figsize=(6.8, 2.25), layout="constrained")
    cases = (("K03", "(a) 定向平移", 16.), ("K04", "(b) 恒曲率左转", np.pi/(2*.04)),
             ("K05", "(c) 货物整体转动", np.pi/(2*.16)), ("K06", "(d) 车辆原地转向", 10.))
    for ax, (case, title, duration) in zip(axs.flat, cases, strict=True):
        path = folder/case
        path.mkdir(exist_ok=True)
        (path/"input.json").write_text(json.dumps(dict(case=case, mounts_m=MOUNTS.tolist(),
            outline_m=OUTLINE.tolist(), vehicle_size_m=[.738,.500], duration_s=duration,
            equations="p_i=p_F+R(psi)o_i; v_i=v_F+Omega*J*R(psi)o_i; b_i=R(-theta_i)v_i",
            nominal_A_min_radius_m=.9), ensure_ascii=False, indent=2))
        samples = []
        for t in np.linspace(0., duration, 101):
            p, yaw, v, omega, heading = evaluate(case, t, duration)
            arms = MOUNTS @ rot(yaw).T
            centers = p+arms
            velocities = v+omega*np.c_[-arms[:,1], arms[:,0]]
            if heading is None:
                heading=np.arctan2(velocities[:,1], velocities[:,0])
            bodies = np.array([rot(-a)@u for a,u in zip(heading, velocities, strict=True)])
            errors = [np.linalg.norm(centers[i]-centers[j])-np.linalg.norm(MOUNTS[i]-MOUNTS[j])
                      for i,j in ((0,1),(0,2),(1,2))]
            assert max(map(abs,errors)) < 1e-12
            samples.append(np.r_[t, p, yaw, v, omega, np.c_[centers,heading,velocities,bodies].ravel(), errors])
        rows=np.array(samples)
        fields=["t_s","reference_x_m","reference_y_m","cargo_yaw_rad","reference_vx_mps","reference_vy_mps","omega_radps"]
        fields += [f"v{i}_{x}" for i in (1,2,3) for x in
                   ("x_m","y_m","yaw_rad","vx_mps","vy_mps","vx_body_mps","vy_body_mps")]
        fields += ["spacing_residual_12_m","spacing_residual_13_m","spacing_residual_23_m"]
        np.savetxt(path/"samples.csv", rows, delimiter=",", header=",".join(fields), comments="")
        ax.plot(rows[:,1],rows[:,2],":",color=".25",lw=1.,label="参考原点")
        for j,color in enumerate(COLORS):
            pts=rows[:,7+7*j:10+7*j]
            ax.plot(pts[:,0],pts[:,1],color=color,lw=1.15)
            ax.scatter(*pts[0,:2],s=10,color=color,zorder=6)
            for frame in ([0,50,100] if case != "K06" else [0,100]):
                x,y,a = pts[frame]
                poly = CHASSIS@rot(a).T + [x,y]
                ax.add_patch(Polygon(poly,fill=frame==100,facecolor=color if frame==100 else "none",
                                     edgecolor=color,alpha=.30 if frame!=100 else .70,lw=.7,
                                     linestyle="--" if frame==0 else "-"))
                direction=rot(a)@[.30,0.]
                ax.annotate("",xy=(x+direction[0],y+direction[1]),xytext=(x,y),
                            arrowprops=dict(arrowstyle="->",lw=.6,color=color),zorder=7)
            if case=="K04":
                speed_ax.plot(rows[:,0],np.linalg.norm(rows[:,10+7*j:12+7*j],axis=1),
                              color=color,linestyle=("-","--","-.")[j],label=f"支承点 {j+1}")
        for frame in ([0,50,100] if case != "K06" else [0]):
            p=rows[frame]
            ax.add_patch(Polygon(OUTLINE@rot(p[3]).T+p[1:3],facecolor="#9ca7ad",alpha=.16,
                                 edgecolor="#182c40",linewidth=.8))
        ax.set(xlabel="$x$ / m",ylabel="$y$ / m",aspect="equal",title=title)
        ax.autoscale()
        ax.margins(.12)
        ax.grid(alpha=.20)
    export(fig, folder/"coupled-motion")
    speed_ax.axhline(.16, color=".3", lw=.8, ls=":", label="参考原点")
    speed_ax.set(xlabel="时间 / s", ylabel="速度 / (m/s)", ylim=(.10,.22))
    speed_ax.yaxis.set_minor_locator(AutoMinorLocator(2))
    speed_ax.grid(axis="y", alpha=.24)
    speed_ax.legend(loc="lower right", ncol=2, frameon=False, fontsize=8)
    export(speed_fig, folder/"support-speed")
    platform, ax = plt.subplots(figsize=(6.4, 2.4), layout="constrained")
    ax.add_patch(Rectangle((-.369,-.25),.738,.50,facecolor="#dee9ef",edgecolor="#233a4b", linewidth=1.1))
    xw,yw=np.meshgrid([-.247,.247],[-.182,.182])
    for x,y in zip(xw.ravel(),yw.ravel()):
        ax.add_patch(Rectangle((x-.075,y-.041),.15,.082,facecolor="#334c5a"))
        ax.plot(x,y,".",color="white",ms=3)
    ax.annotate("", xy=(.718,0.),xytext=(.40,0.),arrowprops=dict(arrowstyle="->",lw=1))
    ax.text(.56,.055,"车头",ha="center")
    for x1,x2,y,label in ((-.369,.369,-.36,"长 0.738 m"),(-.247,.247,.36,"轴距 0.494 m")):
        ax.annotate("", xy=(x1,y),xytext=(x2,y),arrowprops=dict(arrowstyle="<->",lw=.8))
        ax.text((x1+x2)/2,y+.025,label,ha="center",va="bottom")
    for y1,y2,x,label in ((-.25,.25,-.52,"宽 0.500 m"),(-.182,.182,-.41,"轮距 0.364 m")):
        ax.annotate("",xy=(x,y1),xytext=(x,y2),arrowprops=dict(arrowstyle="<->",lw=.8))
        ax.text(x-.025,(y1+y2)/2,label,ha="right",va="center",rotation=90)
    ax.set(xlim=(-.72,.78),ylim=(-.45,.48),aspect="equal")
    ax.axis("off")
    export(platform,folder/"ranger-platform")


def system(batch):
    fig, ax = plt.subplots(figsize=(7.4,3.6))
    ax.set(xlim=(0,10),ylim=(0,5))
    ax.axis("off")
    boxes=[(1.4,3.95,"输入\\n场地地图、车货参数\\n车辆及货物初终状态"),
           (5.0,3.95,"集结\\n单车进场、支承点分配\\n时序协调与到位检测"),
           (8.6,3.95,"承托确认\\n支承构型、停稳状态\\n连接条件与运输初态"),
           (8.6,1.98,"运输规划\\n车货轨迹、模式序列\\n配时与连续认证"),
           (5.0,1.98,"协同控制\\nB0 逐车跟踪\\nSEC / SCCC 组级协调"),
           (1.4,1.98,"执行与交付\\n底盘状态反馈\\n末端停稳与故障上报")]
    for x,y,label in boxes:
        ax.text(x,y,label.replace("\\n","\n"),ha="center",va="center",linespacing=1.4,
                bbox=dict(boxstyle="round,pad=.38",fc="#f0f4f6",ec="#456678",lw=.9))
    for a,b in (((2.65,3.95),(3.75,3.95)),((6.25,3.95),(7.35,3.95)),((8.6,3.31),(8.6,2.61)),
                ((7.35,1.98),(6.25,1.98)),((3.75,1.98),(2.65,1.98)),((1.4,1.32),(1.4,.63)),
                ((5,1.32),(5,.63)),((8.6,1.32),(8.6,.63))):
        ax.annotate("",xy=b,xytext=a,arrowprops=dict(arrowstyle="->",lw=.9,color="#456678"))
    ax.annotate("位姿、速度、模式",xy=(3.80,1.44),xytext=(2.72,1.44),fontsize=7.5,
                arrowprops=dict(arrowstyle="->",lw=.8, linestyle="--",color=".28"),ha="center",va="center")
    ax.add_patch(Rectangle((.40,.08),9.2,.54,edgecolor="#456678",facecolor="#eef3f6"))
    ax.text(5,.35,"记录参考、车身反馈、货物观测或重建、净空与故障事件",ha="center",va="center")
    export(fig,batch/"design"/"system-flow")


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("batch",type=Path)
    cli.add_argument("--latex",type=Path)
    args=cli.parse_args()
    model(args.batch)
    system(args.batch)
    if args.latex:
        args.latex.mkdir(parents=True,exist_ok=True)
        for group, names in (("model_figures", ("coupled-motion","support-speed","ranger-platform")),
                             ("design", ("system-flow",))):
            for name in names:
                shutil.copyfile(args.batch/group/(name+".pdf"),args.latex/(name+".pdf"))


if __name__=="__main__":
    main()

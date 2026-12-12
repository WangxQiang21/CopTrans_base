"""Render thesis figures from frozen occupancy and measured/analytical data."""
import argparse
import gzip
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon, Patch
import numpy as np

from paper_model_figures import export

METHODS={"hybrid_astar_a":"Hybrid A*","aos":"AOS","full":"Full","lazy":"Lazy","spatial_st":"SpatialST",
         "v3":"PPS","v4":"JMPS","v5":"MTCG","baseline":"B0","sec":"SEC","sccc":"SCCC"}
MODE_COLORS={"A":"#2570a5","O":"#b77913","S":"#874ca0","prepare":"#a5a9ac","hold":"#e3e5e6"}
MODE_LABELS={"A":"A","O":"O","S":"S","prepare":"准备","hold":"保持"}
TEAM=("#126878","#ae5729","#584280","#527837")
COLORS=("#334f86","#b45320","#246950")
LINES=("-","--","-.")
REPRESENTATIVE_TRANSPORT=("INDOOR_S1_E","V51_F_01","V41_A_01","V41_D_03","V41_C_01")


def load(path):
    with gzip.open(path,"rt") as stream:
        return json.load(stream)


def panels(rows,cols,x=7.2,y=2.3):
    return plt.subplots(rows,cols,figsize=(x,rows*y),squeeze=False,layout="constrained")


def blank(ax,label="本工况缺少有效数据"):
    ax.text(.5,.49,label,ha="center",va="center",transform=ax.transAxes,color="#555d62",fontsize=8)


def silhouette(ax,local,pose,color,alpha=.38):
    x,y,yaw=pose
    c,s=np.cos(yaw),np.sin(yaw)
    corners=np.asarray(local) @ [[c,s],[-s,c]]+[x,y]
    ax.add_patch(Polygon(corners,fill=False,edgecolor=color,lw=.52,alpha=alpha))


def rect(length,width):
    return np.asarray([[length,width],[-length,width],[-length,-width],[length,-width]])/2


def map_layer(ax, cfg, maps):
    data=maps.get(cfg.get("map"))
    if not data:
        blank(ax,"地图缺失")
        return
    grid=np.zeros(data["width"]*data["height"],dtype=np.uint8)
    for start,n in data["occupied_runs"]:
        grid[start:start+n]=1
    x,y=data["origin"]
    r=data["resolution"]
    ax.imshow(grid.reshape(data["height"],data["width"]),cmap="binary",vmin=-.15,vmax=1.24,origin="lower",
              extent=[x,x+r*data["width"],y,y+r*data["height"]],interpolation="nearest")
    for key,marker,color in (("start","o","#165567"),("goal","X","#a74732")):
        if cfg.get(key) is not None:
            ax.scatter(*cfg[key][:2],marker=marker,s=19,facecolor=color,edgecolor="white",linewidth=.35,zorder=7)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=7,length=2)
    ax.set_xlabel("$x$ / m",fontsize=7)
    ax.set_ylabel("$y$ / m",fontsize=7)


def trajectory(ax, points, color, *, poses_key, separate_vehicle=None, linewidth=1., style="-"):
    if not points:
        return
    poses=np.array([p[poses_key] if separate_vehicle is None else p[poses_key][separate_vehicle] for p in points])
    ax.plot(*poses[:,:2].T,color=color,lw=linewidth,ls=style,zorder=4)
    indices=np.unique(np.linspace(0,len(poses)-1,min(8,len(poses)),dtype=int))
    for j in indices:
        silhouette(ax,rect(.738,.50),poses[j],color)


def phase_bars(ax, plan, level, width=.58):
    for phase in plan:
        mode=phase["mode"]
        ax.barh(level,phase["duration_s"],left=phase["t_s"],height=width,color=MODE_COLORS[mode],
                edgecolor="white",linewidth=.23,hatch="///" if mode=="prepare" else None)


def legend_modes(ax):
    ax.legend(handles=[Patch(facecolor=c,label=MODE_LABELS[m],hatch="///" if m=="prepare" else None)
                       for m,c in MODE_COLORS.items()],loc="lower center",bbox_to_anchor=(.5,1.),borderaxespad=1.9,
              ncol=5,frameon=False,fontsize=8)


def series(ax,cases,groups,labels,metric, *, colors=COLORS, multiplier=1., rotate=0):
    x=np.arange(len(cases))
    for i,method in enumerate(groups):
        y=[labels.get(case,{}).get(method,{}).get(metric) for case in cases]
        y=[np.nan if v is None else multiplier*v for v in y]
        ax.plot(x,y,marker=("o","s","^")[i],ms=3.4,color=colors[i],lw=.85,ls=LINES[i],label=METHODS[method])
    ax.set(xticks=x,xticklabels=cases)
    ax.tick_params(axis="x",rotation=rotate,labelsize=7)
    ax.grid(axis="y",alpha=.23)
    if not any(labels.get(c,{}).get(m,{}).get(metric) is not None for c in cases for m in groups):
        blank(ax)


def single(data,out):
    cases=data["sections"]["single"]
    samples=data["single_samples"]
    methods=("hybrid_astar_a","aos")
    maps=data["maps"]
    fig,axs=panels(2,3,y=2.35)
    for i,(case,variants) in enumerate(cases.items()):
        title=f"S{i+1:02d}"
        ax=axs.flat[i]
        map_layer(ax,data["single_config"][case],maps)
        ax.set_title(title)
        for m,color,style in zip(methods,COLORS,LINES):
            pts=samples.get(case,{}).get(m,[])
            trajectory(ax,pts,color,poses_key="pose",style=style)
        missing=[METHODS[m] for m in methods if not samples.get(case,{}).get(m)]
        if missing:
            ax.text(.02,.98,"缺认证轨迹 "+"、".join(missing),fontsize=6.4,va="top",transform=ax.transAxes,
                    bbox=dict(fc="white",ec="none",alpha=.84))
    axs[0,1].legend(handles=[Line2D([0],[0],color=COLORS[j],ls=LINES[j],label=METHODS[m]) for j,m in enumerate(methods)],
                    loc="lower center",bbox_to_anchor=(.5,1.),borderaxespad=1.9,frameon=False,ncol=2,fontsize=8)
    export(fig,out/"single-routes")
    fig,axs=panels(3,2,y=1.65)
    for i,case in enumerate(("single_map05","single_map09","single_map15")):
        ax, ax2=axs[i]
        for j,m in enumerate(methods):
            rep=data["single_reps"].get(case,{}).get(m,{})
            phase_bars(ax,rep.get("phases",[]),j)
            points=samples.get(case,{}).get(m,[])
            if points:
                t=[p["t_s"] for p in points]
                v=[np.hypot(*p["twist"][:2]) for p in points]
                yaw=np.unwrap([p["pose"][2] for p in points])
                ax2.plot(t,v,color=COLORS[j],lw=.8,ls=LINES[j])
                ax2.plot(t,yaw/(2*np.pi),color=COLORS[j],lw=.7,ls=":")
        ax.set(yticks=[0,1],yticklabels=[METHODS[m] for m in methods],
               title=f"S{list(cases).index(case)+1:02d}",xlabel="计划时间 / s")
        ax2.set(xlabel="计划时间 / s",ylabel="速率 / (m/s) 与航向 / 圈")
        if i==0: legend_modes(ax)
        if not any(samples.get(case,{}).values()): blank(ax2)
    export(fig,out/"single-timing")
    names={f"S{i+1:02d}":v for i,v in enumerate(cases.values())}
    fig,axs=panels(2,2,y=1.55)
    for ax,m,l in zip(axs.flat,("planned_s","a_forward_m","a_reverse_m","o_m"),
                       ("计划时间 / s","前向 A / m","倒车 A / m","O / m")):
        series(ax,list(names),methods,names,m)
        ax.set_ylabel(l)
    axs[0,0].legend(loc="best",frameon=False,fontsize=7)
    export(fig,out/"single-distance")


def assembly(data,out):
    methods=("full","lazy","spatial_st")
    cases=data["sections"]["assembly"]
    cfg=data["assembly_config"]
    plan=data["assembly_samples"]
    reps=data["assembly_reps"]
    fig,axs=panels(1,3,y=2.5)
    for ax,case in zip(axs.flat,("AS02_01","AS02_04","AS02_05")):
        map_layer(ax,cfg[case],data["maps"])
        starts=cfg[case]["vehicle_starts"]
        docks=cfg[case]["support_positions"]
        for i,pose in enumerate(starts):
            silhouette(ax,rect(.738,.5),pose,TEAM[i],alpha=1.)
            ax.text(pose[0],pose[1],f"V{i+1}",fontsize=6.5,color=TEAM[i],va="bottom")
        for j,p in enumerate(docks):
            ax.plot(*p[:2],marker="+",color="#af370f",ms=5)
            ax.text(p[0],p[1],f" {j+1}",fontsize=6,color="#af370f")
        ax.set_title(f"A{list(cases).index(case)+1:02}")
    export(fig,out/"assembly-map")
    rep_cases=data["representative_assembly"]
    fig,axs=panels(len(rep_cases),3,y=1.85)
    for i,case in enumerate(rep_cases):
        for j,method in enumerate(methods):
            ax=axs[i,j]
            map_layer(ax,cfg[case],data["maps"])
            tracks=plan.get(case,{}).get(method,{})
            if not tracks:
                blank(ax,"未取得通过方案")
            for v,pts in tracks.items():
                trajectory(ax,pts,TEAM[int(v)-1],poses_key="pose",linewidth=.85)
            row=reps.get(case,{}).get(method,{})
            for v,p in (row.get("docks") or {}).items():
                n=(row.get("assignment") or {}).get(v)
                ax.text(*p[:2],f" V{v}→{n}",fontsize=6,color=TEAM[int(v)-1])
            ax.set_title(f"A{list(cases).index(case)+1:02d} · {METHODS[method]}",fontsize=8)
    export(fig,out/"assembly-geometry")

    selected=rep_cases[0]
    fig,axs=panels(3,2,y=1.65)
    for i,method in enumerate(methods):
        left,right=axs[i]
        row=reps.get(selected,{}).get(method,{})
        n=cfg[selected]["vehicle_count"]
        matrix=np.zeros((n,n))
        for q in row.get("queries",[]):
            if q.get("vehicle") and q.get("dock"):
                matrix[q["vehicle"]-1,q["dock"]-1]+=1
        left.imshow(matrix,vmin=0,cmap="Blues")
        for a in range(n):
            for b in range(n):
                if int(matrix[a,b]):
                    left.text(b,a,int(matrix[a,b]),ha="center",va="center",
                              color="white" if matrix[a,b]>matrix.max()*.6 else ".1",fontsize=8)
        for v,dock in (row.get("assignment") or {}).items():
            left.plot(dock-1,int(v)-1,"s",fillstyle="none",mec="#bd3925",mew=1.25,ms=16)
        left.set(xticks=range(n),xticklabels=range(1,n+1),yticks=range(n),yticklabels=range(1,n+1),
                 title=f"{METHODS[method]} · 配对调用",xlabel="支承点",ylabel="车辆")
        right.set(title=f"{METHODS[method]} · 集结时序",xlabel="计划时间 / s",
                  yticks=range(1,n+1),yticklabels=[f"V{x}" for x in range(1,n+1)])
        for v,item in (row.get("per_vehicle") or {}).items():
            v=int(v)
            w=item["release_delay_s"]
            h=item["motion_extension_s"]
            tau=item["nominal_s"]
            end=item["finish_s"]
            for start,d,c in ((0,w,"#b7c3cb"),(w,tau+h,TEAM[v-1]),(end,max(0.,row["planned_s"]-end),"#ecefed")):
                right.barh(v,d,left=start,color=c,height=.60)
            right.plot(end,v,"|",color=".1")
            if h>0.:
                right.text(end,v,f" +{h:.1f} s途中延时",fontsize=6)
        if row.get("planned_s"):
            right.axvline(row["planned_s"],color="black",lw=.6,ls=":")
        else:
            blank(right)
    export(fig,out/"assembly-evidence")
    names={f"A{i+1:02d}":v for i,v in enumerate(cases.values())}
    fig,axs=panels(2,2,y=1.55)
    for ax,m,l in zip(axs.flat,("planning_s","planned_s","dock_pair_queries","spatial_conflict_pairs"),
                       ("计算耗时 / s","计划集结时间 / s","查询数","空间重叠对数")):
        series(ax,list(names),methods,names,m)
        ax.set_ylabel(l)
    axs[0,0].legend(loc="best",frameon=False,fontsize=7)
    export(fig,out/"assembly-efficiency")


def transport(data,out):
    methods=("v3","v4","v5")
    cases=data["sections"]["planning"]
    configs=data["transport_config"]
    samples=data["transport_samples"]
    reps=data["transport_reps"]
    selected=REPRESENTATIVE_TRANSPORT
    fig,axs=panels(3,2,y=1.9)
    for i,case in enumerate(selected):
        ax=axs.flat[i]
        cfg=configs[case]
        map_layer(ax,cfg,data["maps"])
        ax.set_title(f"P{list(cases).index(case)+1:02d} · {cfg['label']}",fontsize=8.5)
        for j,m in enumerate(methods):
            pts=samples.get(case,{}).get(m,[])
            if not pts:
                continue
            p=np.array([x["reference"] for x in pts])
            ax.plot(*p[:,:2].T,color=COLORS[j],ls=LINES[j],lw=1.,label=METHODS[m])
            for i in np.unique(np.linspace(0,len(p)-1,5,dtype=int)):
                q=p[i].copy()
                outline=cfg.get("outline")
                if not outline:
                    outline=rect(*cfg["size_m"][:2])
                    c,s=np.cos(q[2]),np.sin(q[2])
                    q[:2]+=np.asarray(cfg["offset_m"])@[[c,s],[-s,c]]
                silhouette(ax,outline,q,COLORS[j],alpha=.50)
                if m=="v5":
                    for v in pts[i]["vehicles"]:
                        silhouette(ax,rect(.738,.50),v,COLORS[j])
        missing=[METHODS[m] for m in methods if not samples.get(case,{}).get(m)]
        if missing:
            ax.text(.02,.97,"缺认证轨迹 "+"、".join(missing),fontsize=6.5,transform=ax.transAxes,va="top",
                    bbox=dict(fc="white",ec="none",alpha=.86))
    axs.flat[5].axis("off")
    axs.flat[5].legend(handles=[Line2D([0],[0],color=COLORS[j],ls=LINES[j],label=METHODS[m])
                                for j,m in enumerate(methods)],loc="center",frameon=False)
    export(fig,out/"transport-routes")
    fig,axs=panels(1,3,y=2.45)
    narrow=data.get("clearance_case","V41_D_03")
    cfg=configs[narrow]
    witness=next((r["clearance_witness"]["pose"] for m in ("v5","v4","v3")
                  if (r:=reps.get(narrow,{}).get(m,{})).get("clearance_witness")),None)
    for j,(ax,m) in enumerate(zip(axs.flat,methods,strict=True)):
        map_layer(ax,cfg,data["maps"])
        ax.set_title(f"P{list(cases).index(narrow)+1:02d} · {METHODS[m]}",fontsize=8)
        pts=samples.get(narrow,{}).get(m,[])
        if witness is not None:
            x,y=witness[:2]
            half=max(2.5,.80*max(cfg["size_m"][:2]))
            ax.set(xlim=(x-half,x+half),ylim=(y-half,y+half))
        if not pts or witness is None:
            blank(ax,"缺少认证轨迹")
            continue
        ax.plot([p["reference"][0] for p in pts],[p["reference"][1] for p in pts],color=COLORS[j],ls=LINES[j],lw=1.)
        at=min(range(len(pts)),key=lambda i:np.hypot(pts[i]["reference"][0]-x,pts[i]["reference"][1]-y))
        for i in np.unique(np.clip(np.arange(-12,13,6)+at,0,len(pts)-1)):
            p=pts[i]
            outline=cfg["outline"] or rect(*cfg["size_m"][:2])
            px,py,yaw=p["reference"]
            if not cfg["outline"]:
                c,s=np.cos(yaw),np.sin(yaw)
                ox,oy=cfg["offset_m"][:2]
                px,py=px+c*ox-s*oy,py+s*ox+c*oy
            silhouette(ax,outline,[px,py,yaw],COLORS[j],alpha=.58)
            for body in p["vehicles"]:
                silhouette(ax,rect(.738,.50),body,COLORS[j],alpha=.43)
    export(fig,out/"transport-passage")
    fig,axs=panels(2,3,y=1.68)
    for i,c in enumerate(selected):
        ax=axs.flat[i]
        for j,m in enumerate(methods):
            phase_bars(ax,reps.get(c,{}).get(m,{}).get("phases",[]),j)
        ax.set(title=f"P{list(cases).index(c)+1:02d}",xlabel="计划时间 / s",
               yticks=range(3),yticklabels=[METHODS[m] for m in methods])
    common=[c for c,r in cases.items() if all(r[m]["passed_n"] for m in methods)]
    ax=axs.flat[5]
    keys=["a_s","o_s","s_s","prepare_s","hold_s"]
    prefix=np.zeros(3)
    for mode,key in zip(MODE_COLORS,keys,strict=True):
        heights=[sum(cases[c][m].get(key) or 0. for c in common) for m in methods]
        ax.bar(np.arange(3),heights,bottom=prefix,color=MODE_COLORS[mode],edgecolor="white",label=MODE_LABELS[mode])
        prefix+=heights
    ax.set(xticks=np.arange(3),xticklabels=[METHODS[m] for m in methods],
           ylabel="累计计划时间 / s",title=f"共同通过集合（{len(common)} 项）")
    ax.legend(loc="upper center",bbox_to_anchor=(.5,-.20),frameon=False,fontsize=7,ncol=3)
    export(fig,out/"transport-timing")
    fig,axs=panels(1,3,y=2.05)
    for ax,(old,new) in zip(axs.flat,(("v3","v4"),("v3","v5"),("v4","v5")),strict=True):
        points=[(i+1,rows[old]["planned_s"],rows[new]["planned_s"]) for i,rows in enumerate(cases.values())
                if rows[old].get("planned_s") is not None and rows[new].get("planned_s") is not None]
        if points:
            bound=max(max(x,y) for _,x,y in points)*1.19
            ax.plot([0,bound],[0,bound],ls=":",lw=.8,c=".38")
            for index,x,y in points:
                ax.plot(x,y,"o",ms=3.5,c=COLORS[methods.index(new)])
                ax.annotate(f"P{index:02d}",(x,y),xytext=(2,3),textcoords="offset points",fontsize=6)
            ax.set(xlim=(0,bound),ylim=(0,bound),aspect="equal")
        else:
            blank(ax,"无共同通过工况")
        ax.set(title=f"共同通过 {len(points)} 项",xlabel=METHODS[old]+" 计划时间 / s",ylabel=METHODS[new]+" 计划时间 / s")
        ax.tick_params(labelsize=7)
    export(fig,out/"transport-paired")
    fig,axs=panels(3,1,y=1.55)
    names={f"P{i+1:02d}":v for i,v in enumerate(cases.values())}
    series(axs[0,0],list(names),methods,names,"planning_s")
    axs[0,0].plot(np.arange(len(cases)),[configs[c]["budget_s"] for c in cases],":",color=".2",lw=.7,label="预算")
    axs[0,0].set_ylabel("求解耗时 / s")
    axs[0,0].legend(frameon=False,ncol=4,fontsize=7)
    representative=data.get("clearance_case","V41_D_03")
    for j,m in enumerate(methods):
        pts=samples.get(representative,{}).get(m,[])
        if not pts:
            continue
        axs[1,0].plot([x["t_s"] for x in pts],[min(value for key,value in x["physical_gap_m"].items()
                    if key!="pair_m") for x in pts],color=COLORS[j],ls=LINES[j],lw=.85,label=METHODS[m])
    axs[1,0].set(title=f"P{list(cases).index(representative)+1:02d}",xlabel="计划时间 / s",ylabel="采样净空 / m")
    axs[1,0].grid(alpha=.2)
    if not samples.get(representative,{}):
        blank(axs[1,0])
    reason_fields=("timeout","no_solution","certification_failed","infra_error","unsupported")
    reason_labels=("预算耗尽","未求得解","未通过认证","设施异常","不支持")
    prefix=np.zeros(3)
    for category,label in zip(reason_fields,reason_labels,strict=True):
        counts=[sum(r[m]["status_counts"].get(category,0) for r in cases.values()) for m in methods]
        if any(counts):
            axs[2,0].bar(range(3),counts,bottom=prefix,label=label,width=.54)
            prefix+=counts
    axs[2,0].set(xticks=range(3),xticklabels=[METHODS[m] for m in methods],ylabel="终止槽位数")
    if any(prefix):
        axs[2,0].legend(frameon=False,fontsize=7,ncol=3)
    export(fig,out/"transport-costs")


def gate_events(reps, methods, out):
    events=(("stopped_s","停稳","o"),("request_s","请求","P"),("feedback_mode_change_s","确认","s"),
            ("ready_s","就绪","D"),("release_s","放行","v"),("first_command_s","指令","+"),
            ("first_observed_motion_s","实测起步","X"))
    fig,axs=plt.subplots(4,1,figsize=(7.2,3.65),layout="constrained",
                         gridspec_kw={"height_ratios":(.18,1,1,1)})
    axs[0].axis("off")
    for ax,m in zip(axs[1:],methods,strict=True):
        entry=reps.get("C-G03",{}).get(m,{})
        stopped=entry.get("failure")
        rows=(stopped.get("gate_motion_events") if stopped else entry.get("gate_events")) or {}
        values=[r[key] for r in rows.values() for key,_,_ in events if r.get(key) is not None]
        ax.set(title=METHODS[m],yticks=[1,2,3],yticklabels=["V1","V2","V3"],ylim=(.65,3.35))
        if not values:
            blank(ax,"缺少目标交接事件")
            continue
        origin=min(values)
        for vehicle,r in rows.items():
            t=[r[k]-origin for k,_,_ in events if r.get(k) is not None]
            v=int(vehicle)
            if t:
                ax.plot([min(t),max(t)],[v,v],color=".8",lw=1.)
            for i,(key,_,shape) in enumerate(events):
                if r.get(key) is not None:
                    ax.scatter(r[key]-origin,v+(i-3)*.055,c=f"C{i}",marker=shape,s=24,zorder=5)
        ax.grid(axis="x",alpha=.20)
        if stopped:
            ax.axvline(stopped["group_stop_s"]-origin,ls=":",lw=.9,color="#ae5729")
            ax.text(.99,.84,"确认超时后停车",ha="right",fontsize=7,transform=ax.transAxes)
        elif entry["status"]!="passed":
            ax.text(.99,.84,"未完成运行的部分事件",ha="right",fontsize=7,transform=ax.transAxes)
    axs[-1].set_xlabel("距首个记录事件的仿真时间 / s")
    axs[0].legend(handles=[Line2D([],[],color=f"C{i}",marker=k,ls="",label=label,ms=4.5)
                          for i,(_,label,k) in enumerate(events)],loc="center",ncol=7,frameon=False,fontsize=7)
    export(fig,out/"control-gate-events")


def disturbance_diagnostics(curves, methods, out):
    fig,axs=panels(3,2,y=1.4)
    columns=("C-D02","C-D03")
    rows=(("common_error_m","共同位置误差 / mm",lambda x:x),
          ("differential_error_m","位置差异 RMS / mm",lambda x:np.sqrt(np.mean(np.square(x)))),
          ("dist_errors_m","最大间距误差 / mm",max))
    for j,case in enumerate(columns):
        for ax,(key,label,f) in zip(axs[:,j],rows,strict=True):
            for i,m in enumerate(methods):
                pts=[p for p in curves.get(case,{}).get(m,[]) if p.get(key) is not None]
                if pts:
                    ax.plot([p["t_s"] for p in pts],[1000.*f(p[key]) for p in pts],
                            color=COLORS[i],ls=LINES[i],label=METHODS[m],lw=.8)
            if not ax.lines:
                blank(ax)
            ax.set_ylabel(label)
            ax.grid(alpha=.2)
        axs[0,j].set_title(case)
        axs[-1,j].set_xlabel("仿真时间 / s")
    if axs[0,0].lines:
        axs[0,0].legend(frameon=False,fontsize=7,ncol=3)
    export(fig,out/"control-error-components")

    fig,axs=panels(3,2,y=1.42)
    for j,case in enumerate(("C-D03","C-D04")):
        a,b,c=axs[:,j]
        for i,m in enumerate(methods):
            pts=curves.get(case,{}).get(m,[])
            if not pts:
                continue
            t=[p["t_s"] for p in pts]
            robot=[p["robots"]["2"] for p in pts]
            speed_error=[np.nan if r.get("feedforward") is None else
                         1000.*(np.hypot(*r["velocity"][:2])-np.hypot(*r["feedforward"][:2])) for r in robot]
            a.plot(t,speed_error,color=COLORS[i],ls=LINES[i],label=METHODS[m],lw=.8)
            b.plot(t,[r["alpha"] if r["alpha"] is not None else np.nan for r in robot],
                   color=COLORS[i],ls=LINES[i],lw=.8)
            if m=="sccc":
                for key,style,label in (("correction_world",":","世界系"),("correction","-","投影后")):
                    c.plot(t,[np.nan if r.get(key) is None else 1000.*np.hypot(*r[key][:2]) for r in robot],
                           color=COLORS[i],ls=style,lw=.8,label=label)
        a.set(title=f"{case} · V2",ylabel="速率偏差 / (mm/s)")
        b.set_ylabel("公共相位速率")
        c.set(ylabel="差分补偿 / (mm/s)",xlabel="仿真时间 / s")
        for ax in (a,b,c):
            if not any(np.isfinite(line.get_ydata()).any() for line in ax.lines):
                blank(ax)
            ax.grid(alpha=.2)
        if a.lines and j==0:
            a.legend(frameon=False,fontsize=7,ncol=3)
        if c.lines and j==0:
            c.legend(frameon=False,fontsize=7,ncol=2)
    export(fig,out/"control-correction")


def engineering_paths(data,curves,methods,out):
    fig,axs=panels(5,2,y=1.48)
    cases=list(data["sections"]["control"])
    for i,case in enumerate(REPRESENTATIVE_TRANSPORT):
        a,b=axs[i]
        cfg=data["transport_config"][case]
        map_layer(a,cfg,data["maps"])
        a.set_title(f"P{cases.index(case)+1:02d} · {cfg['label']}",fontsize=8)
        b.set(ylabel="采样净空 / m",xlabel="仿真时间 / s")
        b.grid(alpha=.2)
        labels=[]
        plotted_reference=False
        for j,m in enumerate(methods):
            points=[p for p in curves.get(case,{}).get(m,[]) if p.get("cargo_pose") is not None]
            if not points:
                continue
            poses=np.array([p["cargo_pose"] for p in points])
            if not plotted_reference:
                planar_ref=np.array([p["cargo_reference"] for p in points])
                a.plot(*planar_ref[:,:2].T,ls=":",color=".25",lw=.8)
                plotted_reference=True
            observed=data["control_reps"][case][m]["status"]
            style=LINES[j] if observed=="passed" else ":"
            labels.append(m)
            a.plot(*poses[:,:2].T,color=COLORS[j],ls=style,lw=.9)
            for car in points[0]["robots"]:
                a.plot([p["robots"][car]["x_m"] for p in points],[p["robots"][car]["y_m"] for p in points],
                       color=COLORS[j],ls=style,alpha=.38,lw=.45)
            gaps=[p for p in points if p.get("physical_gap_m")]
            b.plot([p["t_s"] for p in gaps],[min(p["physical_gap_m"].values()) for p in gaps],
                   color=COLORS[j],ls=style,lw=.8)
        if labels:
            missing=[METHODS[m] for m in methods if m not in labels]
            if missing:
                b.text(.98,.96,"缺测 "+"、".join(missing),va="top",ha="right",fontsize=6,transform=b.transAxes)
        else:
            blank(a,"缺少工程闭环观测")
            blank(b)
    axs[0,1].legend(handles=[Line2D([],[],color=COLORS[j],ls=LINES[j],label=METHODS[m]) for j,m in enumerate(methods)],
                    fontsize=7,ncol=3,frameon=False,loc="upper center",bbox_to_anchor=(.5,1.35))
    export(fig,out/"control-engineering-paths")


def control(data,out):
    methods=("baseline","sec","sccc")
    curves=data["control_samples"]
    fig,axs=panels(2,2,y=1.65)
    for j,case in enumerate(("C-B01_D","C-B02_D","C-B03_D","C-B04_D")):
        ax=axs.flat[j]
        other=ax.twinx()
        for suffix,style in (("D","-"),("N",":")):
            points=curves.get(case[:-1]+suffix,{}).get("baseline",[])
            if points:
                t=[p["t_s"] for p in points]
                ax.plot(t,[np.mean(p["position_error_m"])*1000 for p in points],color=COLORS[0],ls=style,lw=.85)
                other.plot(t,[np.max(np.abs(p["heading_error_rad"]))*180/np.pi for p in points],
                           color=COLORS[1],ls=style,lw=.85)
        other.set_ylabel("最大航向误差 / °",color=COLORS[1],fontsize=7)
        if not ax.lines:
            blank(ax,"偏差组缺少有效观测")
        ax.set(title=case[:5],xlabel="仿真时间 / s",ylabel="平均位置误差 / mm")
    export(fig,out/"control-basic")

    fig,axs=panels(3,3,y=1.45)
    for j,m in enumerate(methods):
        pts=curves.get("C-G03",{}).get(m,[])
        a,b,c=axs[:,j]
        c.set_xlabel("仿真时间 / s")
        a.set(title=METHODS[m],ylabel="实测平移速率 / (m/s)")
        b.set(ylabel="公共相位速率")
        c.set(ylabel="最大间距误差 / mm")
        first=next((p["t_s"] for p in pts if p["mode"]=="O" and p["kind"]=="motion"),None)
        pts=[p for p in pts if first is not None and first-1.5<=p["t_s"]<=first+2.5]
        if not pts:
            for ax in (a,b,c):
                blank(ax,"缺少目标交接观测")
            continue
        t=[p["t_s"] for p in pts]
        for v in pts[0]["robots"]:
            a.plot(t,[np.hypot(*p["robots"][v]["velocity"][:2]) for p in pts],color=TEAM[int(v)-1],lw=.7,label=f"V{v}")
        b.plot(t,[p["robots"]["1"]["alpha"] if p["robots"]["1"]["alpha"] is not None else np.nan for p in pts],
               color=COLORS[j],lw=.8)
        c.plot(t,[1000.*max(p["dist_errors_m"],default=0.) for p in pts],color=COLORS[j],lw=.8)
        if m=="baseline":
            blank(b,"按固定参考时钟执行")
        if j==0:
            a.legend(frameon=False,fontsize=7,ncol=3,loc="upper left")
    export(fig,out/"control-gates")
    gate_events(data["control_reps"],methods,out)
    fig,axs=panels(2,2,y=1.65)
    for j,case in enumerate(("C-D02","C-D03","C-D04","C-D05")):
        ax=axs.flat[j]
        for i,m in enumerate(methods):
            points=curves.get(case,{}).get(m,[])
            if points:
                ax.plot([p["t_s"] for p in points],[1000.*max(p["dist_errors_m"],default=0.) for p in points],
                        color=COLORS[i],ls=LINES[i],lw=.8,label=METHODS[m])
        ax.set(title=case,xlabel="仿真时间 / s",ylabel="最大间距误差 / mm")
        if not curves.get(case,{}):
            blank(ax)
        if j==0 and ax.lines: ax.legend(frameon=False,fontsize=7)
    export(fig,out/"control-spacing")
    disturbance_diagnostics(curves,methods,out)
    fig,axs=panels(3,1,y=1.40)
    names={f"P{i+1:02d}":v for i,v in enumerate(data["sections"]["control"].values())}
    comparable={case:rows for case,rows in names.items() if all(rows[m]["passed_n"] for m in methods)}
    for ax,key,label,scale in zip(axs.flat,("actual_s","spacing_peak_m","physical_gap_sample_m"),
        ("实际时间 / s","间距峰值 / mm","采样净空 / m"),(1.,1000.,1.)):
        series(ax,list(names),methods,comparable,key,multiplier=scale)
        ax.set_ylabel(label)
    axs[0,0].legend(frameon=False,ncol=3,fontsize=7,loc="best")
    export(fig,out/"control-engineering")
    engineering_paths(data,curves,methods,out)


def draw(data,output):
    single(data,output)
    assembly(data,output)
    transport(data,output)
    control(data,output)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("data",type=Path)
    cli.add_argument("output",type=Path)
    args=cli.parse_args()
    draw(load(args.data),args.output)


if __name__=="__main__":
    main()

#!/usr/bin/env python3
"""Reproduce the single-vehicle 8/30 s comparison and local, search-independent bounds."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import acos, atan, cos, degrees, floor, pi, remainder, sin
from pathlib import Path
from statistics import median
import shutil

import numpy as np
from paper_report import Archive, digest, export_csv, read, table, tex, write

ASTAR="hybrid_astar_a"
AOS="aos"
ROOT=Path(__file__).resolve().parent


def check(condition,message):
    if not condition:
        raise ValueError(message)


def sha(data):
    return sha256(json.dumps(data,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()


def occupancy(grid):
    cells=np.zeros(grid["width"]*grid["height"],dtype=bool)
    for start,count in grid["occupied_runs"]:
        cells[start:start+count]=True
    return cells.reshape(grid["height"],grid["width"])


def end_bound(req,endpoint,s):
    """A continuous one-gear arc, even with variable curvature, must cross a wall."""
    x,y,theta=req[endpoint]["reference"]
    radius=req["limits"]["radius"]
    _,_,length,width=req["vehicles"][0]
    theta=abs(theta)
    ymax=theta+s/radius
    check(ymax<atan(width/length),"horizontal cross-section is not length-limited")
    min_dx=radius*(sin(ymax)-sin(theta))
    max_dy=radius*(cos(theta)-cos(ymax))
    grid=req["grid"]
    ox,oy=grid["origin"]
    r=grid["resolution"]
    u=floor((x-ox)/r)
    bottom,top=(floor((y+sign*max_dy-oy)/r) for sign in (-1,1))
    check(0<=bottom<=top<grid["height"],"outside grid")
    blocked=occupancy(grid)[bottom:top+1].all(axis=0)
    left=int(np.flatnonzero(blocked[:u])[-1])
    right=int(u+np.flatnonzero(blocked[u:])[0])
    free_left=x-(ox+r*(left+1))-length/2
    free_right=(ox+r*right)-x-length/2
    check(0<min(free_left,free_right) and min_dx>max(free_left,free_right),"no one-gear obstruction")
    return dict(endpoint=endpoint,s_m=s,radius_m=radius,heading_abs_rad=theta,max_yaw_rad=ymax,
                min_dx_m=min_dx,max_dy_m=max_dy,free_left_m=free_left,free_right_m=free_right,
                wall_cols=[left,right],rows=[bottom,top],half_length_m=length/2,half_width_m=width/2)


def motions(req,plan):
    """Compare identical local endpoints, allowing arbitrary gear changes and no obstacles."""
    radius=req["limits"]["radius"]
    for index,p in enumerate(plan):
        if p["kind"]!="motion" or p["mode"]=="A":
            continue
        x,y=[p["pieces"][0][i][0] for i in (0,1)]
        dx,dy=[p["pieces"][-1][i][-1]-v for i,v in enumerate((x,y))]
        h=p["heading0"][0]
        angle=abs(remainder(p["heading1"][0]-h,2*pi))
        lateral=abs(dy*cos(h)-dx*sin(h))
        if p["mode"]=="O":
            check(angle<1e-7 and lateral<=2*radius,"invalid equal-heading comparison")
            minimum=2*radius*acos(1-lateral/(2*radius))
        else:
            check(p["mode"]=="S" and abs(dx)+abs(dy)<1e-7,"invalid spin")
            minimum=radius*angle
        yield dict(phase=index,mode=p["mode"],lateral_m=lateral,rotation_deg=degrees(angle),
                   minimum_a_travel_m=minimum,pose0=[x,y,h],pose1=[x+dx,y+dy,p["heading1"][0]])


def collect(folder,profile,inventory,case,method,request_sha,pgm_sha,protocol_sha):
    for i in (1,2,3):
        key=f"single/{case}/{method}/{i:02}"
        slot=inventory[key]
        path=folder/slot["attempts"][-1]
        row=read(path)
        payload=read(path.parent/"native-input.json.gz")
        raw=read(path.parent/"native.stdout")
        packed=read(path.parent/"single.json.gz")
        check(row["status"]==slot["status"] and row["protocol_sha256"]==protocol_sha,key)
        check(sha(payload["request"])==row["request_sha256"]==request_sha and row["map_sha256"]==pgm_sha,key)
        check(payload["operation"]==(ASTAR if method==ASTAR else "solve") and
              payload["budget_s"]==row["budget_s"]==(8 if profile=="main" else 30),key)
        check(row["actual_backend"]==(ASTAR if method==ASTAR else "single_hybrid_joint_cpp"),key)
        check(packed["request"]==payload["request"] and packed["result"]==raw,key)
        if row["status"]=="passed":
            check(packed["certificate"]["executable"] and row["independently_certified"] and
                  row["solve_wall_s"]<=row["budget_s"] and raw["plan"],key)
            if method==ASTAR:
                check(all(p["mode"]=="A" for p in raw["plan"] if p["kind"]=="motion"),key)
        else:
            check(row["reason"]=="HYBRID_ASTAR_OPEN_EMPTY" and not raw["geometry"] and
                  not raw.get("plan") and row["solve_wall_s"]<row["budget_s"],key)
        fields=("status","reason","budget_s","solve_wall_s","search_wall_s","geometry_wall_s","retime_wall_s",
                "audit_wall_s","first_certified_s","planned_s","path_length_m","a_reverse_m","prepare_s",
                "prepare_count","gear_changes","phase_sha256","request_sha256","map_sha256","mode_sequence",
                "switches","min_clearance_m","independently_certified")
        yield dict(profile=profile,method=method,case=case,repeat=i,run_id=key,
                   **{k:row.get(k) for k in fields},expansions=raw.get("expansions"),
                   protocol_sha256=protocol_sha,source=str(path),source_sha256=digest(path),
                   raw_sha256=digest(path.parent/"native.stdout"),trajectory_sha256=digest(path.parent/"single.json.gz"))


def summarize(rows):
    result=dict(passed=sum(r["status"]=="passed" for r in rows),n=len(rows),
                exit_counts=dict(Counter(r["reason"] for r in rows)))
    for key in ("solve_wall_s","expansions","planned_s","a_reverse_m","prepare_s","gear_changes","prepare_count"):
        vals=[r[key] for r in rows if r[key] is not None]
        result[key]=median(vals) if vals else None
    return result


def evaluate(main,batch):
    a=Archive(batch)
    fine=batch/"resolution"
    sources={"main":main,"extended":batch,"fine":fine}
    protocols={k:read(p/"protocol.json") for k,p in sources.items()}
    slots={k:read(p/"progress.json")["slots"] for k,p in sources.items()}
    old,new,refined=protocols.values()
    check(not a.errors and new["single_budget_s"]==30 and refined["parent"]==new["protocol_sha256"],"protocol")
    for k in ("hybrid_joint_case","native_library"):
        check(old["release"]["v5"][k]["sha256"]==new["release"]["v5"][k]["sha256"]==
              refined["release"][k]["sha256"],k)
    check(old["hybrid_astar_a"]==new["hybrid_astar_a"] and
          refined["hybrid_astar_a"]==new["hybrid_astar_a"] | dict(xy_m=.05,yaw_deg=5,primitive_m=.1),"grid")
    check(digest(fine/"build/hybrid_joint_case")==refined["files"]["hybrid_joint_case"],"study driver")
    records=[]
    summary=[]
    endpoints=[]
    local=[]
    identical=0
    comparable=True
    examples=[]
    for i,case in enumerate(a.sections["single"],1):
        label=f"S{i:02d}"
        req=read(main/"fixtures/single"/(case+".json"))["request"]
        pgm=digest(main/"maps"/case/"map.pgm")
        check(req==read(batch/"fixtures/single"/(case+".json"))["request"] and
              pgm==digest(batch/"maps"/case/"map.pgm"),case)
        groups={}
        for profile,folder in sources.items():
            for method in ([ASTAR] if profile=="fine" else [ASTAR,AOS]):
                rows=list(collect(folder,profile,slots[profile],case,method,sha(req),pgm,
                                  protocols[profile]["protocol_sha256"]))
                groups[profile+"_"+method]=rows
                records.extend(rows)
        for m in (ASTAR,AOS):
            for r,t in zip(groups["main_"+m],groups["extended_"+m],strict=True):
                comparable &= all(r[x]==t[x] for x in ("status","reason","expansions","phase_sha256"))
                identical+=int(bool(r.get("phase_sha256")) and r["phase_sha256"]==t["phase_sha256"])
        summary.append(dict(label=label,case=case,**{k:summarize(v) for k,v in groups.items()}))
        first=Path(groups["extended_aos"][0]["source"]).parent
        plan=read(first/"native.stdout")["plan"]
        actions=list(motions(req,plan))
        local.extend(dict(label=label,case=case,**b) for b in actions)
        if case in ("single_map05","single_map07","single_map08"):
            end="start" if case=="single_map05" else "goal"
            bound=end_bound(req,end,.35 if case=="single_map08" else .2)
            motion=actions[0 if end=="start" else -1]
            endpoints.append(dict(label=label,case=case,**bound,**motion))
            examples.append(dict(label=label,case=case,grid=req["grid"],vehicle=req["vehicles"][0],
                                 motion=motion,endpoint=req[end]["reference"],bound=bound))
    check(len(records)==90 and len(summary)==6 and len(endpoints)==3,"coverage")
    out=batch/"summary"
    export_csv(out/"matched_runs.csv",records)
    export_csv(out/"endpoint_bounds.csv",endpoints)
    export_csv(out/"local_actions.csv",local)
    export_csv(out/"resolution_runs.csv",[r for r in records if r["profile"]=="fine"])
    totals={k:summarize([r for r in records if r["profile"]+"_"+r["method"]==k]) for k in groups}
    resolution_same=all(r["fine_"+ASTAR]["passed"]==r["main_"+ASTAR]["passed"] for r in summary)
    result=dict(baseline=main.name,study=batch.name,identical=identical,cases=summary,totals=totals,
                protocols={k:p["protocol_sha256"] for k,p in protocols.items()},
                release_sha256=new["release"]["v5"]["hybrid_joint_case"]["sha256"],
                library_sha256=new["release"]["v5"]["native_library"]["sha256"],
                input_differences=[],same_decisions=comparable,same_coverage=resolution_same,endpoints=endpoints)
    write(out/"budget_comparison.json",result)
    write(out/"endpoint_plot.json.gz",examples,compress=True)
    return result,examples


def plot_examples(examples,stem):
    from paper_model_figures import export,plt
    from matplotlib.patches import Polygon
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D
    fig,axes=plt.subplots(1,3,figsize=(6.6,2.55))
    fig.subplots_adjust(left=.068,right=.985,top=.87,bottom=.27,wspace=.26)
    for ax,ex in zip(axes,examples,strict=True):
        x,y,_=ex["endpoint"]
        m=ex["motion"]
        g=ex["grid"]
        ox,oy=g["origin"]
        r=g["resolution"]
        rows,cols=occupancy(g).shape
        extent=[ox-x,ox-x+cols*r,oy-y,oy-y+rows*r]
        ax.imshow(occupancy(g),extent=extent,interpolation="nearest",origin="lower",
                  cmap=ListedColormap(["#ffffff","#485463"]),rasterized=True)
        L,W=ex["vehicle"][2:]
        corners=np.array([[-L,-W],[L,-W],[L,W],[-L,W]])/2
        for j,(px,py,theta) in enumerate([m["pose0"],m["pose1"]]):
            pos=np.array([px-x,py-y])
            color=["#186f91","#b95217"][j]
            outline=corners@np.array([[cos(theta),sin(theta)],[-sin(theta),cos(theta)]])+pos
            ax.add_patch(Polygon(outline,facecolor=color+"12",edgecolor=color,
                                 linestyle="--" if not j else "-",lw=1.15))
            end=pos+.34*np.array([cos(theta),sin(theta)])
            ax.annotate("",xy=end,xytext=pos,arrowprops=dict(arrowstyle="-|>",lw=1.05,
                        color=color,shrinkA=0,shrinkB=0,mutation_scale=8))
        if m["mode"]=="O":
            offset=.36 if ex["bound"]["endpoint"]=="start" else -.33
            annotation=f"O  {m['lateral_m']:.3f} m"
            a,b=(np.array(p[:2])-[x,y] for p in [m["pose0"],m["pose1"]])
            ax.annotate("",xy=b,xytext=a,arrowprops=dict(arrowstyle="->",color="#935510",lw=1.3))
        else:
            offset=0.
            annotation=f"S  {m['rotation_deg']:.1f}°"
            ang=np.linspace(m["pose0"][2],m["pose1"][2],100)
            xx,yy=.23*np.cos(ang),.23*np.sin(ang)
            ax.plot(xx,yy,color="#7d3a83",lw=1.2)
            ax.annotate("",xy=(xx[-1],yy[-1]),xytext=(xx[-12],yy[-12]),
                        arrowprops=dict(arrowstyle="->",color="#7d3a83",lw=1.,shrinkB=0))
        ax.set(xlim=(-.86,.86),ylim=(offset-.86,offset+.86),aspect="equal")
        ax.set_xticks([-.5,0,.5])
        ax.set_yticks(np.arange(-1.,1.01,.5)[(np.arange(-1.,1.01,.5)>offset-.85)&(np.arange(-1.,1.01,.5)<offset+.85)])
        ax.tick_params(labelsize=7,length=2,pad=2)
        for text in (*ax.get_xticklabels(),*ax.get_yticklabels()):
            text.set_fontfamily("DejaVu Sans")
        ax.set_title(ex["label"]+("  出位" if offset>0 else "  到位")+"   "+annotation,fontsize=8,pad=4)
    fig.legend([Line2D([],[],color="#186f91",lw=1.1,ls="--"),Line2D([],[],color="#b95217",lw=1.1),
                Polygon([[0,0]],color="#485463")],["动作起始外廓","动作结束外廓","占用栅格"],
               loc="lower center",ncol=3,fontsize=8,frameon=False,bbox_to_anchor=(.53,.003))
    export(fig,stem)


def render(batch,summary):
    out=batch/"thesis_data"
    cases=summary["cases"]
    totals=summary["totals"]
    ratio=lambda r:f"{r['passed']}/{r['n']}"
    b,c,d=(totals[k] for k in ("extended_"+ASTAR,"extended_aos","fine_"+ASTAR))
    rows=[]
    for item in cases:
        m,t,f=(item[k+"_"+ASTAR] for k in ("main","extended","fine"))
        rows.append([item["label"],ratio(t),f"{m['solve_wall_s']:.3f}",f"{t['solve_wall_s']:.3f}",
                     str(t["expansions"]),ratio(f),f"{f['solve_wall_s']:.3f}",str(f["expansions"])])
    headers=["工况","原通过","原 8 s","原 30 s","原节点数","细通过","细 30 s","细节点数"]
    tab=table("前后阿克曼 Hybrid A* 的求解时限与离散分辨率对照",
              "tab:single-budget",headers,rows,"Xrrrrrrr")
    grouped=r""" & \multicolumn{4}{c}{原分辨率} & \multicolumn{3}{c}{细分辨率} \\
\cmidrule(lr){2-5}\cmidrule(lr){6-8}
工况 & 通过 & 8 s 耗时 & 30 s 耗时 & 扩展数 & 通过 & 30 s 耗时 & 扩展数"""
    tex(out/"budget-table.tex",tab.replace(" & ".join(headers),grouped).replace("tabularx","tabular*").replace("@{}Xrrrrrrr",r"@{\extracolsep{\fill}}lrrrrrrr"))
    export_csv(out/"budget-table.csv",[dict(zip(headers,row,strict=True)) for row in rows])
    desc=["# 单车求解预算与运动约束复核","",
          f"本次补跑 36 次等预算离线求解和 18 次细分辨率复核。原批次 {summary['baseline']} 的 405 项记录另存。",
          "原分辨率两组沿用相同的前后阿克曼和 AOS 求解程序、认证库、六张地图及完整请求。"
          "仓库源码总指纹跨批次有差异，实际运行的两个二进制摘要一致。",
          f"30 s 下 Hybrid A* 通过 {ratio(b)}，AOS 通过 {ratio(c)}。与 8 s 逐轮核对有 {summary['identical']} 条认证轨迹摘要相同。",
          f"细分组 Hybrid A* 通过 {ratio(d)}。位置、航向及步长从 0.10 m、10°、0.20 m 调整到 0.05 m、5°、0.10 m。",
          "下表耗时均为各组 3 次原生求解耗时中位数，单位为秒，计入失败，独立复核另计。","","| "+" | ".join(headers)+" |",
          "|"+"---|"*len(headers),*["| "+" | ".join(row)+" |" for row in rows],""]
    for row in cases:
        a,f=row["extended_"+ASTAR],row["fine_"+ASTAR]
        if a["passed"] and f["passed"]:
            desc.append(f"- {row['label']} 原分辨率与细分辨率的计划时长为 {a['planned_s']:.2f}、{f['planned_s']:.2f} s，"
                        f"倒车 {a['a_reverse_m']:.2f}、{f['a_reverse_m']:.2f} m，调轮准备 {a['prepare_s']:.2f}、{f['prepare_s']:.2f} s。")
    desc+=["","## 端点运动约束",""]
    for p in summary["endpoints"]:
        desc.append(f"- {p['label']} 在端点沿同一行驶方向走 {p['s_m']:.2f} m，水平位移至少 {p['min_dx_m']:.4f} m，"
                    f"两侧可用水平位移上限为 {p['free_left_m']:.4f} 和 {p['free_right_m']:.4f} m。")
    desc+=["","这些端点的纯 A 进出需要短距离换向。离散搜索耗尽无法排除其他进退组合。"
           "局部等端姿分析只约束所选动作，整条路径可另选中间位姿。","",
           "本轮未改碰撞或速度约束，未运行 Gazebo。原闭环结果及接收端认证限时均维持原记录。",
           "逐次输入、阶段耗时、轨迹和原始记录位置见 [matched_runs.csv](summary/matched_runs.csv)。"
           "局部计算见 [endpoint_bounds.csv](summary/endpoint_bounds.csv)。"]
    tex(batch/"report.md","\n".join(desc))
    check(summary["same_decisions"] and summary["same_coverage"],
          "coverage changed, see matched_runs.csv and revise the manuscript interpretation")
    s2,s3,s4=summary["endpoints"]
    fine=cases[4]["fine_"+ASTAR]
    original=cases[4]["extended_"+ASTAR]
    tex(out/"measurements.tex",r"""
\newcommand{\singleBudgetPass}{%s}
\newcommand{\singleBudgetAOS}{%s}
\newcommand{\singleBudgetSame}{%d}
\newcommand{\singleBudgetEmpty}{%d}
\newcommand{\singleFineClock}{%.2f}
\newcommand{\singleFineReverse}{%.2f}
\newcommand{\singleOldReverse}{%.2f}
\newcommand{\singleFineTime}{%.2f}
\newcommand{\singleOldTime}{%.2f}
\newcommand{\singleOldPrepare}{%.2f}
\newcommand{\singleFinePrepare}{%.2f}
\newcommand{\singleExcessX}{%.4f}
\newcommand{\singleLimitY}{%.4f}
\newcommand{\singleLeftX}{%.4f}
\newcommand{\singleRightX}{%.4f}
\newcommand{\singleDepart}{%.4f}
\newcommand{\singleArrive}{%.4f}
\newcommand{\singleRotate}{%.2f}
\newcommand{\singleRotateTravel}{%.3f}
\newcommand{\singleDepartTravel}{%.3f}
\newcommand{\singleArriveTravel}{%.3f}
"""%(ratio(b),ratio(c),summary["identical"],b["exit_counts"]["HYBRID_ASTAR_OPEN_EMPTY"],
     fine["solve_wall_s"],fine["a_reverse_m"],original["a_reverse_m"],fine["planned_s"],
     original["planned_s"],original["prepare_s"],fine["prepare_s"],s2["min_dx_m"],s2["max_dy_m"],
     s2["free_left_m"],s2["free_right_m"],s2["lateral_m"],s4["lateral_m"],s3["rotation_deg"],
     s3["minimum_a_travel_m"],s2["minimum_a_travel_m"],s4["minimum_a_travel_m"]))
    claims=[]
    for name,label,formula in (
        ("matched_runs.csv","tab:single-budget","Three repeats. Count passed and take medians of all native solve times and expansions. Compare trajectory SHA256 for each successful matched run."),
        ("endpoint_bounds.csv","eq:single-bay","Projection of a fixed-gear arc onto x, y. Intersect occupied columns across the whole y interval. Limits are in metres."),
        ("local_actions.csv","eq:single-replace","First certified AOS run, identical endpoint poses. R*abs(turn) or 2R*acos(1-lateral/(2R)) in metres."),
        ("endpoint_plot.json.gz","fig:single-endpoint","Original occupied cells and boundary poses of the certified local O/S phase, relative coordinates in metres.")):
        claims.append(dict(claim_id="sensitivity-"+label.split(":")[1],chapter=3,label=label,formula=formula,
                      source="summary/"+name,sha256=digest(batch/"summary"/name),script=Path(__file__).name,
                      source_runs="summary/matched_runs.csv",source_runs_sha256=digest(batch/"summary/matched_runs.csv")))
    write(batch/"evidence_index.json",claims)
    export_csv(batch/"evidence_index.csv",claims)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch",type=Path)
    parser.add_argument("--baseline",type=Path)
    parser.add_argument("--latex",type=Path)
    parser.add_argument("--redraw",action="store_true")
    args=parser.parse_args()
    batch=args.batch.resolve()
    if args.redraw:
        plot_examples(read(batch/"summary/endpoint_plot.json.gz"),batch/"figures/single-endpoints")
        return
    if not args.baseline:
        parser.error("--baseline is required to audit the budget study")
    summary,examples=evaluate(args.baseline.resolve(),batch)
    render(batch,summary)
    plot_examples(examples,batch/"figures/single-endpoints")
    out=batch/"thesis_data"
    for name in ("paper_single_evidence","paper_report","paper_control_metrics","paper_figures","paper_model_figures"):
        shutil.copyfile(ROOT/(name+".py"),batch/"scripts"/(name+".py"))
    for sub in ("scripts","summary"):
        shutil.copytree(batch/sub,out/sub,dirs_exist_ok=True)
    for f in ("report.md","evidence_index.csv","evidence_index.json","protocol.json"):
        shutil.copyfile(batch/f,out/f)
    shutil.copyfile(batch/"resolution/protocol.json",out/"resolution_protocol.json")
    if args.latex:
        target=args.latex/"figures"/batch.name
        target.mkdir(parents=True,exist_ok=True)
        shutil.copy2(batch/"figures/single-endpoints.pdf",target)
        shutil.copytree(out,args.latex/"experiment_data"/batch.name,dirs_exist_ok=True)


if __name__=="__main__":
    main()

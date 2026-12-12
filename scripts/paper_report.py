#!/usr/bin/env python3
"""Regenerate the thesis tables, figures and evidence index from the batch archive."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
from hashlib import sha256
import json
from math import cos, sin, degrees
from pathlib import Path
import shutil
from statistics import median

from paper_control_metrics import EVALUATION_SCHEMA, derive
from paper_figures import METHODS, draw

OFFLINE=("single","assembly","planning")
CONTROL=("control-b","control-g","control-d","control")
VALID={"passed","timeout","no_solution","certification_failed","safety_stop","collision","terminal_error"}
MAPS={"factory_indoor_01":"工厂调度","f_v5_1_trunk_transport":"叶片干线","v4_a_jacket_hard":"导管架",
      "v4_d_rocket_hard":"火箭转运","v4_c_launcher_hard":"四车转运"}
STAGES={"single":"单车离线","single-exe":"单车闭环","assembly":"集结离线","planning":"运输离线",
        "control-b":"基础跟踪","control-g":"同步换模","control-d":"构型专项","control":"工程闭环"}
GLOSSARY={"pending":"待运行","running":"进行中","not_run":"未执行","unsupported":"不支持",
          "timeout":"超时","no_solution":"未求得解","certification_failed":"认证未通过","safety_stop":"保护停止",
          "collision":"碰撞","terminal_error":"终态超差","infra_error":"设施异常","passed":"通过"}
METRICS=("""
planning_s solve_wall_s audit_wall_s first_certified_s stop_events planned_s actual_s a_s o_s s_s prepare_s hold_s
path_length_m a_forward_m a_reverse_m o_m switches enroute_spins gear_changes prepare_count same_mode_stops
min_clearance_m min_cargo_clearance_m min_pair_clearance_m cargo_center_length_m min_environment_sample_m
min_pair_gap_certified_m dock_pair_queries route_search_calls schedule_calls distinct_assignments_evaluated
total_wait_s max_wait_s length_m query_ratio spatial_conflict_pairs actual_reverse_m tracking_position_rmse_m
tracking_heading_rmse_rad spacing_rmse_m spacing_peak_m relative_rmse_m relative_peak_m mount_fit_peak_m
cargo_position_rmse_m cargo_heading_rmse_rad min_pair_gap_sample_m physical_gap_sample_m motion_start_skew_s
recovery_s correction_peak_mps alpha_median max_pairwise_spacing_error_m measured_control_period_wall_s
measured_motion_sample_period_s command_start_skew_s gate_extra_wait_s gate_spacing_peak_m initial_spacing_peak_m
initial_common_error_m initial_fit_peak_m spacing_integral_m_s correction_cap_fraction
first_certified_return_s a_reverse_s longest_a_s longest_a_m simultaneous_conflict_pairs phase_count
actual_reverse_ackermann_s actual_longitudinal_reverse_m robot2_confirmation_delay_s phase_slowdown_s""").split()


def read(path):
    if path.suffix==".gz":
        with gzip.open(path,"rt") as f:
            return json.load(f)
    return json.loads(path.read_text())


def write(path,value,compress=False):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name(path.name+".partial")
    if compress:
        with gzip.open(tmp,"wt",encoding="utf-8") as stream:
            json.dump(value,stream,ensure_ascii=False,allow_nan=False,separators=(",",":"))
    else:
        tmp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False,indent=2)+"\n")
    tmp.replace(path)


def digest(path):
    value=sha256()
    with path.open("rb") as source:
        for block in iter(lambda:source.read(1024*1024),b""):
            value.update(block)
    return value.hexdigest()


def result_status(row):
    status,reason=row["status"],str(row.get("reason") or "")
    if status=="no_solution" and ("_TIMEOUT" in reason or reason=="RETIME_DEADLINE"):
        return "timeout"
    if status in ("no_solution","safety_stop") and reason=="terminal_tracking_error_or_no_motion":
        return "terminal_error"
    return status


def export_csv(path,rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    columns=list(dict.fromkeys(k for row in rows for k in row))
    tmp=path.with_name(path.name+".partial")
    with tmp.open("w",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list,tuple)) else v
                             for k,v in row.items()})
    tmp.replace(path)


def esc(s):
    return str(s).replace("_",r"\_").replace("%",r"\%").replace("&",r"\&")


def num(value,digits=2,scale=1.):
    return r"\textemdash" if value is None else f"{scale*value:.{digits}f}"


def order(section,index):
    return f"{dict(single='S',assembly='A',planning='P',control='P')[section]}{index+1:02d}"


def tex(path,text):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(text.strip()+"\n")


class Archive:
    def __init__(self,batch,control_batch=None,*,history_only=False):
        self.batch=batch
        self.protocol=read(batch/"protocol.json")
        self.progress=read(batch/"progress.json")
        if self.progress["protocol_sha256"]!=self.protocol["protocol_sha256"]:
            raise ValueError("batch protocol mismatch")
        control_slots={}
        self.control_protocol=None
        if control_batch:
            self.control_protocol=read(control_batch/"protocol.json")
            control_progress=read(control_batch/"progress.json")
            if (self.control_protocol["offline_reference"]["protocol_sha256"]!=self.protocol["protocol_sha256"] or
                    self.control_protocol["protocol_sha256"]!=control_progress["protocol_sha256"]):
                raise ValueError("closed-loop batch does not refer to this offline protocol")
            control_slots=control_progress["slots"]
        self.slots=[]
        self.trials=[]
        self.failures=[]
        self.errors=[]
        self.raw_archives=[]
        self.claims=[]
        self.groups=defaultdict(list)
        for key,slot in (self.progress["slots"] | control_slots).items():
            root=control_batch if key in control_slots else batch
            stub=dict(run_id=key,section=slot["section"],case=slot["case"],method=slot["method"],
                      repeat=slot["repeat"],status=slot["status"],source_batch=root.name)
            pending=stub
            attempts=[]
            for name in slot["attempts"]:
                path=root/name
                if not path.exists():
                    continue
                attempt=stub | read(path) | dict(result_path=name if root==batch else str(path),
                                               result_sha256=digest(path))
                status=result_status(attempt)
                if status!=attempt["status"]:
                    attempt.update(recorded_status=attempt["status"],status=status)
                if attempt.get("phases"):
                    attempt["phase_count"]=len(attempt["phases"])
                    if attempt["section"]=="single":
                        attempt["stop_events"]=max(0,sum(p["kind"]=="motion" for p in attempt["phases"])-1)
                if attempt["section"]=="planning" and status=="passed":
                    attempt["first_certified_return_s"]=attempt["planning_s"]
                if attempt["section"]=="assembly" and status=="passed":
                    source=path.parent/"assembly.json.gz"
                    if source.exists():
                        raw=read(source)
                        attempt["simultaneous_conflict_pairs"]=len(raw.get("simultaneous_conflicts",[]))
                if attempt.get("archive_path"):
                    dest=path.parent/"control-evaluation.json"
                    try:
                        result=read(dest) if dest.exists() else {}
                        if result.get("evaluation_schema")!=EVALUATION_SCHEMA:
                            result=derive(attempt,path.parent,read,write)
                            write(dest,result | dict(evaluation_schema=EVALUATION_SCHEMA))
                        attempt.update(result,evaluation_sha256=digest(dest))
                    except (OSError,ValueError,KeyError,TypeError) as err:
                        self.errors.append(f"{key} · {err}")
                    root_archive=Path(attempt["archive_path"])
                    evidence={str(file.relative_to(root_archive)):digest(file) for file in (
                        root_archive/"result.yaml",root_archive/"timing_trace.jsonl",root_archive/"controller.log.gz",
                        root_archive/"trajectories/model.json.gz",root_archive/"metrics/motion.jsonl.gz") if file.exists()}
                    self.raw_archives.append(dict(run_id=key,attempt_id=attempt["attempt_id"],path=str(root_archive),
                                                  evidence_sha256=evidence))
                attempts.append(attempt)
                self.trials.append(attempt)
                if attempt["status"]!="passed":
                    self.failures.append(attempt)
                pending=attempt
            final=stub | dict(first_status=attempts[0]["status"] if attempts else None,
                 final_status=pending["status"],reason=pending.get("reason"),result_path=pending.get("result_path"),
                 attempt_count=len(attempts),all_attempts=[name if root==batch else str(root/name)
                                                          for name in slot["attempts"]])
            self.slots.append(final)
            if not attempts:
                self.failures.append(final)
            self.groups[slot["section"],slot["case"],slot["method"]].append(pending)
        self.sections={}
        for stage,pairs in self.protocol["cases"].items():
            rows={}
            for case,method in pairs:
                sample=self.groups[stage,case,method]
                valid=[r for r in sample if r["status"]=="passed"]
                counts=Counter(r["status"] for r in sample)
                row=dict(section=stage,case=case,method=method,planned_n=len(sample),passed_n=len(valid),
                         valid_attempt_n=sum(counts[k] for k in VALID),stable=len(sample)==len(valid),
                         status_counts=dict(counts))
                for metric in METRICS:
                    numbers=[r[metric] for r in valid if r.get(metric) is not None]
                    if numbers:
                        row.update({metric:median(numbers),metric+"_min":min(numbers),
                                    metric+"_max":max(numbers),metric+"_n":len(numbers)})
                if stage=="single" and self.protocol.get("single_labels"):
                    walls=[r["solve_wall_s"] for r in sample
                           if r.get("solve_wall_s") is not None and r["status"]!="infra_error"]
                    if walls:
                        row["planning_wall_all_s"]=median(walls)
                rows.setdefault(case,{})[method]=row
            self.sections[stage]=rows
        summary=batch/"summary"
        write(summary/"cases.json",self.sections)
        write(summary/"progress.json",dict(offline_protocol_sha256=self.protocol["protocol_sha256"],
              control_protocol_sha256=self.control_protocol["protocol_sha256"] if self.control_protocol else None,
              counts=dict(Counter(row["final_status"] for row in self.slots)),slots=self.slots))
        if history_only:
            return
        export_csv(summary/"runs.csv",self.slots)
        export_csv(summary/"metrics_by_run.csv",self.trials)
        export_csv(summary/"metrics_by_case.csv",[r for ss in self.sections.values() for mm in ss.values() for r in mm.values()])
        export_csv(summary/"failures.csv",self.failures)
        export_csv(summary/"raw_archives.csv",self.raw_archives)
        self.summary_hash=digest(summary/"metrics_by_case.csv")
        mismatch=[]
        for stage,cases in self.sections.items():
            for c,models in cases.items():
                columns=("request_sha256","map_sha256") if stage in OFFLINE else ("phase_sha256","reference_sha256")
                compared=(list(models),) if stage!="single-exe" else tuple(([m] for m in models))
                for methods in compared:
                    for column in columns:
                        hashes={r[column] for m in methods for r in self.groups[stage,c,m] if r.get(column)}
                        if len(hashes)>1:
                            mismatch.append(dict(section=stage,case=c,field=column,checksums=sorted(hashes)))
        self.errors += [f"对照输入摘要不一致 · {v['case']} {v['field']}" for v in mismatch]
        write(summary/"input_audit.json",dict(differences=mismatch,planned_slots=len(self.slots),
              expected_slots=self.protocol.get("complete_run_count",405)))

    def counts(self,stage,method=None):
        return Counter(r["final_status"] for r in self.slots if r["section"]==stage and
                       (method is None or method==r["method"]))

    def common(self,stage,methods,metric=None,cases=None):
        if stage=="control":
            methods=("baseline","sec","sccc")
        return [case for case,rows in self.sections[stage].items() if (cases is None or case in cases)
                and all(rows[m]["passed_n"] and (metric is None or rows[m].get(metric) is not None) for m in methods)]

    def rep(self,stage,case,method):
        return next((r for r in self.groups[stage,case,method] if r["status"]=="passed"),{})

    def claim(self,stage,cases,methods,metric,value,label,formula="成功运行的工况内中位数",*,scale=1.,digits=None):
        if isinstance(cases,str):
            cases=[cases]
        if isinstance(methods,str):
            methods=[methods]
        raw=[r for case in cases for m in methods for r in self.groups[stage,case,m]]
        chapter=3 if stage in (*OFFLINE,"single-exe") else 4
        field=metric.removesuffix("_change_pct")
        source_unit=next((u for suffix,u in (("_m_s","m·s"),("_mps","m/s"),("_rad","rad"),("_s","s"),("_m","m"))
                          if field.endswith(suffix)),"count")
        unit="%" if field!=metric else source_unit
        if scale==1000.:
            unit={"m":"mm","m/s":"mm/s","m·s":"mm·s"}.get(source_unit,source_unit)
        if source_unit=="rad" and scale==degrees(1.):
            unit="°"
        self.claims.append(dict(claim_id=f"{stage}-{metric}-{len(self.claims)+1:05d}",chapter=chapter,
              tex_file="tex/chap03-planning.tex" if chapter==3 else "tex/chap04-control.tex",label=label,
              metric=metric,method=methods,case_set=cases,repeat_set=sorted({r["repeat"] for r in raw}),
              unit=unit,source_unit=source_unit,display_scale=scale,round_digits=digits,
              denominator=len(raw),formula=formula,rounded_value=value,
              source_csv="summary/metrics_by_case.csv",source_field=field,
              raw_run_ids=[r["run_id"] for r in raw],
              raw_attempts=[dict(path=r.get("result_path"),sha256=r.get("result_sha256"),
                                 source_batch=r.get("source_batch"),evaluation_sha256=r.get("evaluation_sha256"))
                            for r in raw if r.get("result_path")],
              source_sha256=self.summary_hash,batch_id=self.protocol["batch"],script="scripts/paper_report.py"))
        return value

    def value(self,stage,c,m,metric,label,digits=2,scale=1.):
        v=num(self.sections[stage][c][m].get(metric),digits,scale)
        return self.claim(stage,c,m,metric,v,label,scale=scale,digits=digits)

    def ratio(self,stage,c,m,label):
        d=self.sections[stage][c][m]
        return self.claim(stage,c,m,"passed_n",f"{d['passed_n']}/{d['planned_n']}",label,"通过数 / 计划槽位")


def table(title,label,head,rows,layout):
    return "\n".join([r"\begin{table}[htbp]",r"\centering\small",
         r"\caption{"+title+"}"+r"\label{"+label+"}",r"\setlength{\tabcolsep}{4pt}",
         r"\begin{tabularx}{\linewidth}{@{}"+layout+r"@{}}",r"\toprule",
         " & ".join(head)+r" \\",r"\midrule",*(" & ".join(row)+r" \\" for row in rows),
         r"\bottomrule",r"\end{tabularx}",r"\end{table}"])


def tables(a,out):
    s=a.sections
    def save(name,title,label,head,rows,layout,note="",compact=False):
        rendered=[[value.replace(" / ",r"\kern.6pt/\kern.6pt ") for value in row] for row in rows] if compact else rows
        tex(out/"tables"/(name+".tex"),table(title,label,head,rendered,layout)+"\n"+note)
        export_csv(out/"tables"/(name+".csv"),[dict(zip(head,row,strict=True)) for row in rows])
    label="tab:thesis-single"
    rows=[]
    for i,(c,models) in enumerate(s["single"].items()):
        for j,m in enumerate(models):
            row=[order("single",i) if not j else "",METHODS[m],a.ratio("single",c,m,label)]
            for key,d in (("solve_wall_s",2),("planned_s",2),("path_length_m",2),("min_clearance_m",3),
                          ("a_reverse_m",2),("switches",0)):
                row.append(a.value("single",c,m,key,label,digits=d))
            row.append(a.value("single-exe",c,m,"actual_s",label))
            rows.append(row)
    save("single","单车规划与执行结果",label,
         ["工况","方法","通过","求解/s","计划/s","路程/m","净空/m","倒车/m","换模","实际/s"],rows,"lXrrrrrrrr")
    for sec,detail,title,label,fields,layout,comment in (
        ("assembly",False,"集结调度通过次数、计算耗时及计划时长","tab:plan-assembly-comparison",
         ("planning_s","planned_s"),"lXXX","各方法列依次为通过次数/3、计算耗时/s、计划集结时间/s。"),
        ("assembly",True,"集结配对、等待和车间净距","tab:assembly-detail",
         ("dock_pair_queries","route_search_calls","total_wait_s","min_pair_gap_certified_m"),"lXXX",
         "各方法列依次为查询数、实际调用数、总放行等待/s、连续认证的车间分离间隙下界/m。"),
        ("planning",False,"运输规划的逐工况比较","tab:plan-methods",
         ("planning_s","planned_s","min_clearance_m","switches"),"lXXX",
         "各方法列依次为通过次数/3、求解墙钟/s、计划时间/s、采样净空/m、切换次数。P13--P15 的 PPS 和 JMPS 使用四支承点适配。"),
        ("control",False,"工程场景同轨迹闭环结果","tab:control-engineering",
         ("actual_s","spacing_peak_m"),"lrXXX","各方法列依次为完成次数、实际时间/s、观察的间距峰值/mm。")):
        rows=[]
        for i,(c,models) in enumerate(s[sec].items()):
            row=[order(sec,i)]
            if sec=="control":
                ref=next((m for m in models if models[m].get("planned_s") is not None),None)
                row.append(a.value(sec,c,ref,"planned_s",label) if ref is not None else "--")
            for m in models:
                fields0=[] if detail else [a.ratio(sec,c,m,label)]
                for key in fields:
                    fields0.append(a.value(sec,c,m,key,label,digits=0 if key in
                      ("dock_pair_queries","route_search_calls","switches") else 3 if key=="min_clearance_m" else 2,
                      scale=1000. if key=="spacing_peak_m" else 1.))
                row.append(" / ".join(fields0))
            rows.append(row)
        models=next(iter(s[sec].values()))
        header=["工况"]+(["计划/s"] if sec=="control" else [])+[METHODS[m] for m in models]
        save(sec+"-detail" if detail else sec,title,label,header,rows,layout,comment,compact=sec=="planning")
    for sec,title,label,metrics in (
        ("control-b","基础分模式跟踪","tab:control-results",
         (("tracking_position_rmse_m","位置/mm",1000.),("tracking_heading_rmse_rad","航向/°",degrees(1.)),
          ("spacing_peak_m","间距/mm",1000.),("actual_s","实际/s",1.))),
        ("control-g","同步换模专项","tab:control-gates",
         (("motion_start_skew_s","实测时差/s",1.),("command_start_skew_s","指令时差/s",1.),
          ("gate_spacing_peak_m","间距/mm",1000.),("gate_extra_wait_s","额外等待/s",1.),("actual_s","实际/s",1.))),
        ("control-d","构型与响应差异专项","tab:control-disturbance",
         (("spacing_rmse_m","间距RMS/mm",1000.),("spacing_peak_m","间距峰值/mm",1000.),("recovery_s","恢复/s",1.),
          ("correction_peak_mps","补偿/mm/s",1000.),("actual_s","实际/s",1.)))):
        rows=[]
        for c,models in s[sec].items():
            for j,m in enumerate(models):
                case=esc(c.replace("_N"," 名义").replace("_D"," 偏差"))
                rows.append([case if not j else "",METHODS[m],a.ratio(sec,c,m,label),
                    *(a.value(sec,c,m,k,label,scale=scale) for k,_,scale in metrics)])
        save(sec,title,label,["工况","方法","通过",*[h for _,h,_ in metrics]],rows,"lX"+"r"*(1+len(metrics)))

    pose=lambda x:"("+", ".join(f"{v:.2f}" for v in (*x[:2],degrees(x[2])))+")"
    single_rows=[]
    for i,c in enumerate(s["single"]):
        fixture=read(a.batch/"fixtures/single"/(c+".json"))
        cfg=fixture["config"]
        map_proof=read(a.batch/"maps"/c/"map-proof.json")
        single_rows.append([order("single",i),esc(c),num(map_proof["runtime_scale"],2),
                            num(map_proof["resolution"],4),pose(cfg["start"]),pose(cfg["goal"])])
    save("single-fixtures","单车任务的地图尺度及起终状态","tab:single-fixtures",
         ["编号","地图","比例","分辨率/m","起点 (m, m, °)","终点 (m, m, °)"],single_rows,"lXrrrr")

    maps={}
    layouts={}
    rows=[]
    counts={}
    for i,c in enumerate(s["planning"]):
        fixture=read(a.batch/"fixtures"/"planning"/(c+".json"))
        cfg,task=fixture["config"],fixture["transport_task"]
        name=cfg["scenario"]
        count=counts[c]=len(task["offsets"])
        if name not in maps:
            proof=read(a.batch/"maps"/name/"map-proof.json")
            times=lambda vec:" × ".join(f"{x:g}" for x in vec)
            maps[name]=[MAPS.get(name,esc(name)),str(count),times(proof["size_m"]),times(task["cargo"]["size"][:2]),
                        num(proof["resolution"],3),str(cfg["planner_overrides"]["solve_budget_s"])]
        layout=tuple(map(tuple,task["offsets"]))
        offset=tuple(task["cargo"]["offset"])
        code=order("planning",i)
        layouts.setdefault((name,layout,offset),[]).append(code)
        rows.append([order("planning",i),esc(c),pose(cfg["start"]),pose(cfg["goal"])])
    save("maps","运输工况的地图、货物外接尺寸与预算","tab:plan-scenes",
         ["场景","车数","场地/m","货物/m","分辨率/m","预算/s"],list(maps.values()),"Xcrrrr")
    save("transport-fixtures","运输任务的参考位姿","tab:transport-fixtures",
         ["编号","固定工况","起点 (m, m, °)","终点 (m, m, °)"],rows,"lXrr")
    xy=lambda x:"("+", ".join(f"{v:.2f}" for v in x[:2])+")"
    layout_rows=[[MAPS.get(name,name),"、".join(cases),"、".join(xy(p) for p in mount),xy(offset)]
                 for (name,mount,offset),cases in layouts.items()]
    save("supports","货物坐标系的支承点与几何中心偏置","tab:paper-supports",
         ["场景","工况","支承点坐标/m","中心偏置/m"],layout_rows,"llXr")
    for stage,label,name in (("single","tab:single-fixtures","single-fixtures"),("planning","tab:paper-supports","supports")):
        a.claims.append(dict(claim_id="fixtures-"+name,chapter=3,label=label,
            metric="frozen inputs",batch_id=a.batch.name,source_csv="tables/"+name+".csv",
            source_sha256=digest(out/"tables"/(name+".csv")),case_set=list(s[stage]),
            raw_attempts=[dict(path=f"fixtures/{stage}/{c}.json",sha256=digest(a.batch/"fixtures"/stage/(c+".json")))
                          for c in s[stage]],script="scripts/paper_report.py"))
    rows=[]
    methods=("v3","v4","v5")
    for n in (2,3,4):
        cases=[c for c in counts if counts[c]==n]
        pair=a.common("planning",methods,"planned_s",cases)
        for j,m in enumerate(methods):
            passed=sum(s["planning"][c][m]["passed_n"] for c in cases)
            stable=sum(s["planning"][c][m]["stable"] for c in cases)
            metrics=[num(sum(s["planning"][c][m][k] for c in pair) if pair else None,digits)
                     for k,digits in (("planned_s",2),("switches",0))]
            for k,value in zip(("planned_s","switches"),metrics,strict=True):
                a.claim("planning",pair,m,k,value,"tab:plan-groups","共同通过工况的中位数之和")
            rows.append([str(n) if not j else "",METHODS[m],f"{passed}/{len(cases)*3}",f"{stable}/{len(cases)}",str(len(pair)),*metrics])
    save("planning-groups","不同车数的通过率与共同工况的轨迹指标","tab:plan-groups",
         ["车数","方法","通过次数","稳定通过","共同工况","累计时间/s","累计切换"],rows,"lXrrrrr")


def plots_from(a):
    b=a.batch
    plots=dict(sections=a.sections,maps={},single_config={},assembly_config={},transport_config={},
               single_samples={},single_reps={},assembly_samples={},assembly_reps={},transport_samples={},
               transport_reps={},control_samples={},control_reps={})
    for stage in ("single","planning","assembly"):
        for case,methods in a.sections[stage].items():
            fixture=read(b/"fixtures"/stage/(case+".json"))
            cfg=fixture["config"]
            name=cfg["scenario"]
            if "request" in fixture:
                plots["maps"].setdefault(name,fixture["request"]["grid"])
            kind="transport" if stage=="planning" else stage
            d=dict(map=name,start=cfg["start"],goal=cfg["goal"])
            if stage=="assembly":
                x,y,heading=fixture["reference"]
                offsets=fixture["transport_task"]["offsets"]
                positions=[(x+cos(heading)*u-sin(heading)*v,y+sin(heading)*u+cos(heading)*v) for u,v in offsets]
                d.update(start=None,goal=None,vehicle_starts=fixture["starts"],support_positions=positions,
                         vehicle_count=len(positions))
            elif stage=="planning":
                cargo=fixture["transport_task"]["cargo"]
                d.update(label=MAPS.get(name,name),outline=cargo["outline"],offset_m=cargo["offset"],
                         size_m=cargo["size"],budget_s=cfg["planner_overrides"]["solve_budget_s"])
            plots[kind+"_config"][case]=d
            for method in methods:
                row=a.rep(stage,case,method)
                if not row:
                    continue
                row=dict(row)
                folder=(b/row["result_path"]).parent if stage=="assembly" else b/row["artifact"]
                data=folder/("sampled_tracks.json.gz" if stage=="assembly" else "samples.json.gz")
                if not data.exists():
                    continue
                if stage=="assembly":
                    result=read(folder/"assembly.json.gz")
                    row.update(queries=result.get("evidence",[]))
                plots[kind+"_reps"].setdefault(case,{})[method]=row
                plots[kind+"_samples"].setdefault(case,{})[method]=read(data)
    plots["representative_assembly"]=["AS07_01","AS02_04","AS08_01","AS11_01"]
    plots["clearance_case"]=next((c for c in ("V41_D_03","V41_A_01","INDOOR_S1_E")
                                 if c in plots["transport_samples"]),"V41_D_03")
    for stage in CONTROL:
        for case,methods in a.sections[stage].items():
            for method in methods:
                row=a.rep(stage,case,method) or next((r for r in a.groups[stage,case,method]
                        if r.get("aligned_samples",0)>0),{})
                if row:
                    path=(b/row["result_path"]).parent/"aligned_control.json.gz"
                    if path.exists():
                        samples=read(path)
                        stride=max(2,len(samples)//1600) if stage=="control" else 2
                        plots["control_samples"].setdefault(case,{})[method]=samples[::stride]
                        plots["control_reps"].setdefault(case,{})[method]=dict(status=row["status"],
                            gate_events=row.get("gate_motion_events"),run_id=row["run_id"],
                            source=str(path),sha256=digest(path))
                        if stage=="control-g":
                            failed=next((r for r in a.groups[stage,case,method] if r.get("group_stop_s") is not None),None)
                            if failed:
                                plots["control_reps"][case][method]["failure"]={k:failed.get(k) for k in
                                    ("status","gate_motion_events","group_stop_s","run_id","result_path","result_sha256")}
    return plots


def summary_ratios(a,stage,methods):
    counts=[a.counts(stage,m) for m in methods]
    numbers=[f"{c['passed']}/{sum(c.values())}" for c in counts]
    for m,n in zip(methods,numbers,strict=True):
        a.claim(stage,list(a.sections[stage]),m,"passed_n",n,stage+"-discussion","通过数 / 计划槽位")
    return "、".join(numbers)


def paired(a,stage,methods,metric):
    cases=a.common(stage,methods,metric)
    by=a.sections[stage]
    return cases,[sum(by[c][m][metric] for c in cases) for m in methods]


def pair_note(a,stage,methods,metric,title,unit,scale=1.):
    common,(baseline,new)=paired(a,stage,methods,metric)
    if not common:
        return f"{METHODS[methods[0]]}与{METHODS[methods[1]]}缺少{title}的共同通过记录。"
    digits=0 if unit=="次" else 2
    values=[num(x,digits,scale) for x in (baseline,new)]
    for method,value in zip(methods,values,strict=True):
        a.claim(stage,common,method,metric,value,stage+"-discussion","共同通过工况中位数之和",scale=scale,digits=digits)
    change=""
    if baseline>1.e-9 and unit!="次" and abs(new-baseline)*scale>.005:
        fraction=100.*(baseline-new)/baseline
        a.claim(stage,common,methods,metric+"_change_pct",round(fraction,1),stage+"-discussion",
                "100 × (基准工况中位数之和 - 对照工况中位数之和) / 基准之和")
        reduction="缩短" if unit=="s" else "减少"
        change=(f"，{reduction} " if fraction>0 else "，增加 ")+f"{abs(fraction):.1f}"+r"\%"
    return (f"在 {len(common)} 项共同通过工况中，{METHODS[methods[0]]}和{METHODS[methods[1]]}"
            f"的{title}中位数之和分别为 {values[0]} 和 {values[1]} {unit}{change}。")


def narrative(a,out):
    vals=a.sections
    methods=("hybrid_astar_a","aos")
    s_ratio=summary_ratios(a,"single",methods)
    ass_ratio=summary_ratios(a,"assembly",("full","lazy","spatial_st"))
    p_ratio=summary_ratios(a,"planning",("v3","v4","v5"))
    c_ratio=summary_ratios(a,"control",("baseline","sec","sccc"))
    text=f"Hybrid A* 和 AOS 分别通过 {s_ratio} 次离线求解。"
    for c in ("single_map05","single_map09","single_map15"):
        i=list(vals["single"]).index(c)
        x,y=[vals["single"][c][m] for m in methods]
        reps=a.rep("single",c,"aos")
        if x["passed_n"] and y["passed_n"]:
            pair=[a.value("single",c,m,"planned_s","sec:plan-single-experiment") for m in methods]
            text+=f"{order('single',i)}两种方法的计划时长中位数为 {pair[0]} 和 {pair[1]} s。"
        elif y["passed_n"]:
            failed="、".join(GLOSSARY[k] for k in x["status_counts"] if k!="passed")
            modes="--".join(reps.get("mode_sequence",""))
            text+=f"{order('single',i)}的 Hybrid A* 记录为{failed}，AOS 返回的首条认证轨迹采用 {modes} 模式。"
        if (y.get("a_reverse_m") or 0.)>1e-5:
            v=a.value("single",c,"aos","a_reverse_m","sec:plan-single-experiment")
            text+=f"该工况 AOS 的倒车距离中位数为 {v} m。"
    text+="两组的扩展方式和曲线生成均有差异。上述结果反映各自完整规划流程在同一地图、车辆几何和求解预算下的通过能力。"
    receiving=[(c,m,r) for c,methods in vals["single-exe"].items() for m in methods
               for r in a.groups["single-exe",c,m] if r.get("reason")=="receiver_certificate:CERTIFICATION_BUDGET"]
    for c,m,r in receiving:
        rep=a.rep("single",c,m)
        if rep.get("phase_count") is not None:
            phases=rep["phase_count"]
            index=list(vals["single"]).index(c)
            text+=f"{order('single',index)}的 {METHODS[m]} 参考包含 {phases} 个时段，执行端在放行前耗尽复核预算，记录为保护停止。"
            a.claim("single",c,m,"phase_count",phases,"sec:plan-single-experiment","首条认证参考的时段个数")
    tex(out/"single-discussion.tex",text)
    text=f"Full、Lazy 和 SpatialST 的通过次数分别为 {ass_ratio}。"
    for methods,key,title,unit in ((("full","lazy"),"dock_pair_queries","查询数","次"),
            (("full","spatial_st"),"planning_s","计算耗时","s"),
            (("full","spatial_st"),"planned_s","计划集结时间","s")):
        text+=pair_note(a,"assembly",methods,key,title,unit)
    common=a.common("assembly",("full","spatial_st"),"spatial_conflict_pairs")
    if common:
        fewer=sum(vals["assembly"][c]["spatial_st"]["spatial_conflict_pairs"]<
                  vals["assembly"][c]["full"]["spatial_conflict_pairs"] for c in common)
        text+=f"在可比较空间重叠的 {len(common)} 项中，SpatialST 有 {fewer} 项重叠车辆对少于 Full。"
        a.claim("assembly",common,("full","spatial_st"),"spatial_conflict_pairs",fewer,"sec:plan-assembly-experiment",
                "重叠车辆对减少的配对工况数")
    for case,ref,key,methods,phrase in (
          ("AS07_01","A06","spatial_conflict_pairs",("full","spatial_st"),"空间包络重叠的车对数"),
          ("AS02_04","A04","simultaneous_conflict_pairs",("full","spatial_st"),"将各车同时放行时发生冲突的车对数"),
          ("AS08_01","A07","total_wait_s",("full","spatial_st"),"累计放行等待时长")):
        if all(vals["assembly"][case][m].get(key) is not None for m in methods):
            values=[a.value("assembly",case,m,key,"sec:plan-assembly-experiment",digits=2 if key.endswith("_s") else 0)
                    for m in methods]
            unit=" s" if key.endswith("_s") else " 对"
            text+=f"{ref}的{phrase}在 Full 和 SpatialST 下分别为 {values[0]} 和 {values[1]}{unit}。"
    text+="空间包络存在交叠时，放行等待或途中配时仍可使各车分时通过。A09 保留未采用分配及同时放行冲突的审计轨迹，现有日志未单独标记停靠占位造成的阻塞类型。"
    tex(out/"assembly-discussion.tex",text)

    text=f"PPS、JMPS 和 MTCG 的通过次数分别为 {p_ratio}。"
    for key,title,unit in (("planning_s","求解墙钟","s"),("planned_s","计划运输时间","s"),("switches","模式切换","次")):
        text+=pair_note(a,"planning",("v4","v5"),key,title,unit)
    common=a.common("planning",("v4","v5"),"planning_s")
    slower=[c for c in common if vals["planning"][c]["v5"]["planning_s"]-vals["planning"][c]["v4"]["planning_s"]>.005]
    if common:
        text+=f"其中 {len(slower)} 项的 MTCG 求解墙钟长于 JMPS。"
        a.claim("planning",common,("v4","v5"),"planning_s",len(slower),"sec:plan-transport-experiment",
                "MTCG 求解墙钟中位数超过 JMPS 0.005 秒的工况数")
    common=a.common("planning",("v4","v5"),"planned_s")
    if common:
        difference=lambda c:vals["planning"][c]["v5"]["planned_s"]-vals["planning"][c]["v4"]["planned_s"]
        worst=max(common,key=difference)
        if difference(worst)>.01:
            old,new=(vals["planning"][worst][m] for m in ("v4","v5"))
            phases={"a_s":"阿克曼","o_s":"斜行","s_s":"原地转向","prepare_s":"调轮准备","hold_s":"静止保持"}
            cost=max(phases,key=lambda k:new.get(k,0.)-old.get(k,0.))
            value=new.get(cost,0.)-old.get(cost,0.)
            name=order("planning",list(vals["planning"]).index(worst))
            text+=f"{name}中 MTCG 的计划时长较 JMPS 增加 {difference(worst):.2f} s，其中{phases[cost]}时长增加 {value:.2f} s。"
            a.claim("planning",worst,("v4","v5"),cost,round(value,2),"sec:plan-transport-experiment",
                    "MTCG 与 JMPS 对应阶段耗时中位数之差")
    for case,description in (("V51_F_01","叶片干线"),("V41_C_01","四车转运")):
        r=vals["planning"][case]["v5"]
        if r.get("planned_s") is None:
            continue
        plan=a.value("planning",case,"v5","planned_s","sec:plan-transport-experiment")
        switch=a.value("planning",case,"v5","switches","sec:plan-transport-experiment",digits=0)
        gap=a.value("planning",case,"v5","min_clearance_m","sec:plan-transport-experiment",digits=3)
        text+=f"{description}的 MTCG 计划时长中位数为 {plan} s，换模 {switch} 次，最小采样净空中位数为 {gap} m。"
    blade=[case for case in vals["planning"] if case.startswith("V51_F_")]
    if all(vals["planning"][c]["v5"]["passed_n"]==3 and vals["planning"][c]["v5"].get("switches")==0
           and vals["planning"][c]["v5"].get("a_s",0.)>0. for c in blade):
        text+="三条叶片路线均由 MTCG 生成连续阿克曼行驶，说明转弯段可以与长距离巡航共用该模式。"
        a.claim("planning",blade,"v5","switches",0,"sec:plan-transport-experiment","各工况模式切换中位数均为零")
    tex(out/"planning-discussion.tex",text)
    tex(out/"planning-conclusion.tex",f"运输规划的 PPS、JMPS 和 MTCG 分别通过 {p_ratio} 次。")
    b=a.counts("control-b","baseline")
    text=f"B0 在 {sum(b.values())} 个计划槽位中完成 {b['passed']} 次基础跟踪。"
    for case,k,lab,scale,suffix in (("C-B01_D","tracking_position_rmse_m","阿克曼偏差组位置误差",1000.,"mm"),
                           ("C-B02_D","tracking_heading_rmse_rad","斜行偏差组航向误差",degrees(1.),"°"),
                           ("C-B03_D","tracking_position_rmse_m","原地转向偏差组位置误差",1000.,"mm")):
        if vals["control-b"][case]["baseline"].get(k) is not None:
            n=a.value("control-b",case,"baseline",k,"tab:control-results",scale=scale)
            text+=f"{lab}均方根的中位数为 {n} {suffix}。"
    if b["passed"]==24:
        text+="图~\\ref{fig:control-results}中，斜行段的航向保持在各车初始值附近，原地转向段的平移偏差保持在共同初始偏移量附近。这与两个模式分别约束航向和中心位置的运动学模型相符。"
    tex(out/"control-b-discussion.tex",text)
    for stage,choices,metric,lab,suffix,scale in (
        ("control-g",("baseline","sec"),"motion_start_skew_s","起步时差","s",1.),
        ("control-d",("sec","sccc"),"spacing_rmse_m","间距误差均方根","mm",1000.),
        ("control",("baseline","sccc"),"actual_s","实际运输时间","s",1.)):
        ratio=summary_ratios(a,stage,("baseline","sec","sccc"))
        text=f"B0、SEC 和 SCCC 的闭环完成数分别为 {ratio}。"
        common=a.common(stage,choices,metric)
        if stage=="control":
            text+=pair_note(a,stage,choices,metric,lab,suffix)
            text+=pair_note(a,stage,choices,"spacing_peak_m","最大间距误差","mm",scale=1000.)
            c="V51_F_01"
            if all(vals[stage][c][m].get("actual_s") is not None for m in ("baseline","sec","sccc")):
                times=[a.value(stage,c,m,"actual_s","tab:control-engineering") for m in ("baseline","sec","sccc")]
                text+=f"P04 的 B0、SEC 和 SCCC 实际用时分别为 {times[0]}、{times[1]} 和 {times[2]} s。"
                if all(vals[stage][c][m].get("phase_slowdown_s") is not None for m in ("sec","sccc")):
                    extra=[a.value(stage,c,m,"phase_slowdown_s","tab:control-engineering") for m in ("sec","sccc")]
                    text+=f"该工况的公共相位降速折算时间在 SEC 和 SCCC 下分别为 {extra[0]} 和 {extra[1]} s。"
        elif common:
            priority="C-D03" if stage=="control-d" else "C-G03"
            c=priority if priority in common else common[-1]
            v0,v1=[a.value(stage,c,m,metric,stage+"-discussion",scale=scale) for m in choices]
            text+=f"{esc(c)}的{lab}中位数在{METHODS[choices[0]]}和{METHODS[choices[1]]}下为 {v0} 和 {v1} {suffix}。"
        else:
            text+=f"本批次缺少用于配对比较{lab}的共同完成记录。"
        if stage=="control-g":
            for m in ("baseline","sec","sccc"):
                rejected=[r for r in a.groups[stage,"C-G03",m] if "confirmation_timeout" in str(r.get("reason"))]
                if rejected:
                    text+=f"C-G03 中 {METHODS[m]} 有 {len(rejected)} 次因模式确认超时而保护停车。"
                    a.claim(stage,"C-G03",m,"mode_confirmation_timeout_n",len(rejected),"tab:control-gates",
                            "因模式确认超时而保护停车的尝试数")
        if stage=="control-d" and "C-D03" in common:
            for metric,title,scale,unit in (("recovery_s","恢复时长",1.,"s"),
                    ("spacing_integral_m_s","最大间距误差的时间积分",1000.,"mm·s")):
                if all(vals[stage]["C-D03"][m].get(metric) is not None for m in choices):
                    old,new=(a.value(stage,"C-D03",m,metric,"tab:control-disturbance",scale=scale) for m in choices)
                    text+=f"该工况的{title}中位数在 SEC 与 SCCC 下为 {old} 和 {new} {unit}。"
            for m in choices:
                group=a.groups[stage,"C-D03",m]
                observed=[r for r in group if r.get("recovered") is not None]
                recovered=sum(r["recovered"] for r in observed)
                if observed:
                    text+=f"{METHODS[m]}在 C-D03 的 {len(observed)} 条有效时序中有 {recovered} 条达到恢复判据。"
                    a.claim(stage,"C-D03",m,"recovered",recovered,"tab:control-disturbance",
                            "有对齐时序且持续 0.20 秒误差不超过 5 毫米的次数")
            common_offset=vals[stage]["C-D02"]["sccc"].get("initial_common_error_m")
            if common_offset is not None:
                shift=a.value(stage,"C-D02","sccc","initial_common_error_m","tab:control-disturbance",scale=1000.)
                spacing=a.value(stage,"C-D02","sccc","initial_spacing_peak_m","tab:control-disturbance",scale=1000.)
                text+=f"共同偏移工况 C-D02 的初始组位置误差中位数为 {shift} mm，车间距初始误差峰值中位数为 {spacing} mm。"
            for c,mechanism in (("C-D04","响应时间常数差异"),("C-D05","指令延迟")):
                if c in common:
                    old,new=(a.value(stage,c,m,"spacing_rmse_m","tab:control-disturbance",scale=1000.,digits=3)
                             for m in choices)
                    text+=f"{mechanism}工况 {c} 的间距误差均方根中位数在 SEC 与 SCCC 下为 {old} 和 {new} mm。"
        tex(out/(stage+"-discussion.tex"),text)
    tex(out/"control-conclusion.tex",f"工程同轨迹对照中，B0、SEC 和 SCCC 分别完成 {c_ratio} 次。")
    tex(out/"abstract-planning-zh.tex",f"六个单车工况中，Hybrid A* 和 AOS 分别通过 {s_ratio} 次。"
        f"九个集结工况中，Full、Lazy 和 SpatialST 分别通过 {ass_ratio} 次。"
        f"十五个运输工况中，PPS、JMPS 和 MTCG 分别通过 {p_ratio} 次。")
    parts=[]
    for stage,methods,total,title in (("single",("hybrid_astar_a","aos"),18,"single-vehicle planning"),
               ("assembly",("full","lazy","spatial_st"),27,"assembly"),("planning",("v3","v4","v5"),45,"transport planning")):
        parts.append(f"For {title}, "+", ".join(METHODS[m] for m in methods)+" passed "+
                     ", ".join(str(a.counts(stage,m)["passed"]) for m in methods)+f" out of {total} scheduled runs, respectively.")
    tex(out/"abstract-planning-en.tex"," ".join(parts))
    tex(out/"abstract-control-zh.tex",f"工程场景同轨迹闭环对照中，B0、SEC 和 SCCC 的完成数分别为 {c_ratio}。")
    nums=", ".join(str(a.counts("control",m)["passed"]) for m in ("baseline","sec","sccc"))
    tex(out/"abstract-control-en.tex",f"B0, SEC, and SCCC completed {nums} out of 15 scheduled engineering runs, respectively.")


def markdown(a):
    rows=["# 论文实验 V2.1 结果","","冻结协议 "+a.protocol["protocol_sha256"],"",
          "| 模块 | 计划 | 有效算法运行 | 通过 | 算法失败 | 设施异常 | 未执行或不支持 | 待完成 |",
          "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for stage,title in STAGES.items():
        c=a.counts(stage)
        valid=sum(c[k] for k in VALID)
        rows.append(f"| {title} | {sum(c.values())} | {valid} | {c['passed']} | {valid-c['passed']} | {c['infra_error']} | "
                    f"{c['not_run']+c['unsupported']} | {c['running']+c['pending']} |")
    rows+=["","## 各方法的两种分母","","| 模块 | 方法 | 通过 / 计划 | 通过 / 有效运行 |","|---|---|---:|---:|"]
    for stage,cases in a.sections.items():
        for m in next(iter(cases.values())):
            c=a.counts(stage,m)
            rows.append(f"| {STAGES[stage]} | {METHODS[m]} | {c['passed']} / {sum(c.values())} | "
                        f"{c['passed']} / {sum(c[k] for k in VALID)} |")
    rows+=["","## 共同通过工况的配对比较","",
           "| 模块 | 方法 | 指标 | 共同工况 | 基准合计 | 对照合计 | 缩短比例 |",
           "|---|---|---|---:|---:|---:|---:|"]
    for stage,models,k,title in (("assembly",("full","lazy"),"dock_pair_queries","查询数"),
        ("assembly",("full","spatial_st"),"planning_s","计算/s"),("assembly",("full","spatial_st"),"planned_s","计划/s"),
        ("planning",("v4","v5"),"planning_s","求解墙钟/s"),("planning",("v4","v5"),"planned_s","计划/s"),
        ("planning",("v4","v5"),"switches","换模"),("control",("baseline","sccc"),"actual_s","实际/s")):
        cases,(old,new)=paired(a,stage,models,k)
        old_fmt=f"{old:.2f}" if cases else "未测"
        new_fmt=f"{new:.2f}" if cases else "未测"
        delta=f"{100.*(old-new)/old:.1f}%" if cases and old else "—"
        rows.append(f"| {STAGES[stage]} | {METHODS[models[0]]} / {METHODS[models[1]]} | {title} | {len(cases)} | "
                    f"{old_fmt} | {new_fmt} | {delta} |")
    rows+=["","## 终止原因与可追溯记录","","| 模块 | 算法 | 状态 | 原因 | 槽位 |","|---|---|---|---|---:|"]
    reasons=Counter((r["section"],r["method"],r["final_status"],r["reason"]) for r in a.slots
                    if r["final_status"] not in ("passed","pending","running"))
    for (stage,method,status,reason),n in reasons.most_common():
        rows.append(f"| {STAGES[stage]} | {METHODS[method]} | {GLOSSARY[status]} | "
                    f"{str(reason or '—').replace('|','/').replace(chr(10),' ')} | {n} |")
    rows+=["","运输求解墙钟包含共同请求归档和求解进程调用，独立认证单独计时。原生时间保留为 `solve_wall_s`。"
           "首条内部认证时刻只按求解器的原生日志报告，`first_certified_return_s` 记录首条成功返回的墙钟上界。",
           "净空按相应的实体外廓计算。计划时长与仿真实际执行分别计量。",
           "第 2 章为解析算例。第 5 章为系统和实车试验设计。",
           "首次失败与重复设施尝试均保存在逐次目录和 summary/failures.csv。"]
    if a.control_protocol:
        rows+=["","闭环使用协议 "+a.control_protocol["protocol_sha256"]+"。"
               "闭环入口修正原地转向的验收量，使用实测航向变化判定动作发生。"
               "其余终态与安全条件保留。所有闭环对照在同一控制构建上执行，参考来自上述离线批次。"]
        rows+=["逐车位姿以原始 Gazebo 里程计观测时间插值至同一仿真时刻。环境净空保留运行监视的实体采样定义。"
               "同步后的构型统计采用逐车观测时标，原始状态、速度和结果日志保持可追溯。"]
    if a.errors:
        rows+=["","## 数据审计异常","",*("- "+e for e in a.errors)]
    return "\n".join(rows)+"\n"


FIGURE_GROUPS={
    "single-routes":("single","fig:plan-dock-approach"),
    "single-timing":("single","fig:single-timing"),
    "single-distance":("single","fig:single-distance"),
    "assembly-map":("assembly","fig:plan-targets"),
    "assembly-geometry":("assembly","fig:plan-assembly-examples"),
    "assembly-evidence":("assembly","fig:plan-assembly-evidence"),
    "assembly-efficiency":("assembly","fig:plan-assembly-efficiency"),
    "transport-routes":("planning","fig:plan-methods"),
    "transport-passage":("planning","fig:plan-passage"),
    "transport-timing":("planning","fig:plan-ablation-time"),
    "transport-paired":("planning","fig:plan-paired"),
    "transport-costs":("planning","fig:plan-blade-comparison"),
    "control-basic":("control-b","fig:control-results"),
    "control-gate-events":("control-g","fig:control-gate-events"),
    "control-gates":("control-g","fig:control-mixed-results"),
    "control-spacing":("control-d","fig:control-spacing"),
    "control-error-components":("control-d","fig:control-error-components"),
    "control-correction":("control-d","fig:control-correction"),
    "control-engineering":("control","fig:control-engineering"),
    "control-engineering-paths":("control","fig:control-engineering-paths"),
}


def figure_claims(a,plots,bundle):
    bundle_hash=digest(bundle)
    source="thesis_data/plot_inputs.json.gz"
    digest_column={"single":"single_reps","assembly":"assembly_reps","planning":"transport_reps"}
    for figure,(stage,label) in FIGURE_GROUPS.items():
        reps=plots[digest_column.get(stage,"control_reps")]
        trials=[v for case in a.sections[stage] for v in reps.get(case,{}).values()]
        if figure=="control-gate-events":
            trials.extend(v["failure"] for v in trials.copy() if v.get("failure"))
        a.claims.append(dict(claim_id="figure-"+figure,chapter=3 if stage in OFFLINE else 4,
                             label=label,metric="figure",source_csv=source,source_sha256=bundle_hash,
                             batch_id=a.batch.name,script="scripts/paper_figures.py",
                             raw_run_ids=[r["run_id"] for r in trials],
                             raw_attempts=[dict(path=r.get("result_path",r.get("source")),
                                                sha256=r.get("result_sha256",r.get("sha256"))) for r in trials]))
    scene_index=a.batch/"scene_renders/index.json"
    if scene_index.exists():
        a.claims.append(dict(claim_id="figure-transport-scenes",chapter=3,label="fig:plan-scenes",metric="camera frames",
                             source_csv=str(scene_index.relative_to(a.batch)),source_sha256=digest(scene_index),
                             batch_id=a.batch.name,script="scripts/paper_scene_renders.py"))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch",type=Path)
    parser.add_argument("--latex",required=True,type=Path)
    parser.add_argument("--control-batch",type=Path)
    args=parser.parse_args()
    batch=args.batch.resolve()
    a=Archive(batch,args.control_batch.resolve() if args.control_batch else None)
    out=batch/"thesis_data"
    figures=batch/"figures"
    tables(a,out)
    narrative(a,out)
    bundle=out/"plot_inputs.json.gz"
    plots=plots_from(a)
    write(bundle,plots,compress=True)
    draw(plots,figures)
    if (figures/"transport-scenes.pdf").exists():
        tex(out/"transport-scenes.tex",r"""\begin{figure}[htbp]
\centering
\includegraphics[width=.90\linewidth]{figures/thesis_20261212_v21/transport-scenes.pdf}
\caption{五个工程场景的 Gazebo 俯视图及起终位置}\label{fig:plan-scenes}
\end{figure}
图~\ref{fig:plan-scenes}为冻结世界的静态相机图，用于显示货物和任务位置。""")
    else:
        tex(out/"transport-scenes.tex",r"五类地图的代表工况及车货外廓见图~\ref{fig:plan-methods}。")
    figure_claims(a,plots,bundle)
    for p in (batch/"model_figures").glob("K*/samples.csv"):
        a.claims.append(dict(claim_id="model-"+p.parent.name,chapter=2,label="fig:model-two-motions",
                             metric="analytic samples",source_csv=str(p.relative_to(batch)),
                             source_sha256=digest(p),script="scripts/paper_model_figures.py",batch_id=batch.name))
    export_csv(batch/"evidence_index.csv",a.claims)
    write(batch/"evidence_index.json",a.claims)
    tex(batch/"report.md",markdown(a))
    shutil.copytree(batch/"summary",out/"summary",dirs_exist_ok=True)
    shutil.copytree(batch/"model_figures",out/"model_figures",dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("*.pdf","*.svg","*.png"))
    for name in ("evidence_index.csv","evidence_index.json","protocol.json","report.md"):
        shutil.copyfile(batch/name,out/name)
    for name in ("paper_report.py","paper_figures.py","paper_control_metrics.py","paper_model_figures.py",
                 "paper_scene_renders.py"):
        shutil.copyfile(Path(__file__).with_name(name),batch/"scripts"/name)
    if a.control_protocol:
        write(out/"control_protocol.json",a.control_protocol)
    shutil.copytree(batch/"scripts",out/"scripts",dirs_exist_ok=True)
    provenance=dict(experiment_archive=str(batch),protocol_sha256=a.protocol["protocol_sha256"],
                    redraw="python3 scripts/paper_figures.py plot_inputs.json.gz figures")
    if a.control_protocol:
        provenance.update(control_archive=str(args.control_batch.resolve()),
                          control_protocol_sha256=a.control_protocol["protocol_sha256"])
    write(out/"source.json",provenance)
    shutil.copytree(out,args.latex/"experiment_data"/batch.name,dirs_exist_ok=True)
    shutil.copytree(out/"tables",batch/"tables",dirs_exist_ok=True)
    target=args.latex/"figures"/batch.name
    target.mkdir(parents=True,exist_ok=True)
    for f in figures.glob("*.pdf"):
        shutil.copyfile(f,target/f.name)
    print(batch/"report.md")


if __name__=="__main__":
    main()

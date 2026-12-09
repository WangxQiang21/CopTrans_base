function node(tag, text, style) {
  const item = document.createElement(tag);
  if (text !== undefined) item.textContent = text;
  if (style) item.className = style;
  return item;
}

function kpi(label, value, detail) {
  const box = node("dl", undefined, "kpi panel");
  box.append(node("dt", label), node("dd", value), node("div", detail, "meta"));
  return box;
}

function seconds(value) {
  return Number.isFinite(value) ? value.toFixed(2) : "未测";
}

const certified = r => r.witness?.status === "CERTIFIED_WITNESS";
const passedV4 = r => r.v4_solver_audit?.executable === true;
const sum = (rows, key) => rows.reduce((total, r) => total+(r[key] ?? 0), 0);

const metrics = [
  {name: "规划耗时", baseline: r => r.v4_wall_s, current: r => r.v5_wall_s, unit: " s"},
  {name: "计划运输", baseline: r => r.v4_transport_s, current: r => r.witness?.duration_s, unit: " s"},
  {name: "模式切换", baseline: r => r.v4_switches, current: r => r.witness?.switches, unit: " 次"}
];

function values(row, metric) {
  return [metric.baseline(row), metric.current(row)];
}

function comparison(rows, metric) {
  const diff = rows.map(r => values(r, metric)).filter(([a,b]) => Number.isFinite(a) && Number.isFinite(b))
    .map(([a,b]) => b-a);
  return "改善 "+diff.filter(d => d<0).length+" · 回退 "+diff.filter(d => d>0).length+
    " · 持平 "+diff.filter(d => d===0).length;
}

function group(label, rows) {
  const section = node("section", undefined, "panel panel-pad");
  section.append(node("h2", label));
  const holder = node("div", undefined, "table-wrap");
  const grid = node("table");
  const header = grid.createTHead().insertRow();
  for (const title of ["论文用例", "整轨复验 v4 / v5", ...metrics.map(m => m.name+" v4 → v5"),
                       "v5 运动模式", "双向会合截面"]) header.append(node("th", title));
  const body = grid.createTBody();
  for (const r of rows) {
    const tr = body.insertRow();
    tr.append(node("th", r.case));
    const outcome = (passed, count) => count===undefined ? (passed?"通过":"未通过") :
      count+" / "+r.repeats.v5.length+(passed?" 通过":" 通过，未全过");
    tr.insertCell().textContent = outcome(passedV4(r),r.v4_passed_repeats)+" → "+
      outcome(certified(r),r.v5_passed_repeats);
    for (const m of metrics) {
      const cell = tr.insertCell();
      const [a,b] = values(r,m);
      const valid = Number.isFinite(b) && (m===metrics[0] || certified(r));
      const fmt = v => m===metrics[2] ? String(v) : seconds(v);
      cell.append(node("div", (Number.isFinite(a)?fmt(a):"未测")+" → "+(valid?fmt(b):"未测")+m.unit));
      if (valid && Number.isFinite(a)) {
        const delta=b-a;
        cell.append(node("small", delta===0 ? "持平" :
          (delta>0?"回退 +":"改善 −")+fmt(Math.abs(delta))+m.unit, delta>0?"delta-regressed":delta<0?"delta-improved":"meta"));
      }
    }
    tr.insertCell().textContent = r.witness?.mode_sequence || "未测";
    tr.insertCell().textContent = Number.isInteger(r.meeting) ? r.meeting+" / "+r.intervals :
      r.boundary_connected ? "已接通" : "前向 "+(r.furthest ?? "未测")+" · 后向 "+(r.earliest ?? "未测");
  }
  holder.append(grid);
  section.append(holder);
  return section;
}

function detailTable(section, headings, rows) {
  const holder=node("div", undefined, "table-wrap");
  const table=node("table");
  const header=table.createTHead().insertRow();
  for(const name of headings) header.append(node("th",name));
  const body=table.createTBody();
  for(const fields of rows) {
    const tr=body.insertRow();
    tr.append(node("th",fields[0]));
    for(const field of fields.slice(1)) tr.insertCell().textContent=field;
  }
  holder.append(table);
  section.append(holder);
}

function regressionReview(rows, record) {
  const focus=rows.filter(r => r.previous?.regressed_vs_v4);
  if(!focus.length) return;
  const section=node("section",undefined,"panel panel-pad");
  section.append(node("h2","上版运输时间回退用例复核"));
  const old=record.previous_revision.slice(0,8), current=record.code_revision.slice(0,8);
  const recovered=focus.filter(r => certified(r) && passedV4(r) && r.witness.duration_s<=r.v4_transport_s);
  section.append(node("p","上版回退的 "+focus.length+" 例中，本轮有 "+recovered.length+
    " 例通过整轨复验，计划运输时间达到或优于 v4。"));
  detailTable(section,["用例","v4 运输 (s)","上版 v5 · "+old+" (s)","本版 v5 · "+current+" (s)","本版比 v4 (s)"],
    focus.map(r => {
      const dt=r.witness?.duration_s-r.v4_transport_s;
      return [r.case,seconds(r.v4_transport_s),seconds(r.previous.duration_s),
              seconds(certified(r)?r.witness.duration_s:null),certified(r) && passedV4(r)?(dt>0?"+":"")+seconds(dt):"未测"];
    }));
  const yard=focus.find(r => r.case==="YARD_E_S1");
  if(yard?.previous.speed_probe && yard.v4_breakdown && certified(yard)) {
    section.append(node("h3","YARD_E_S1 的时间花在哪里"));
    detailTable(section,["版本","参考点路径 (m)","A/O 行驶 (s)","S 自旋 (s)","轮向准备 (s)","行驶均速 (m/s)","切换"],
      [["v4",yard.v4_breakdown,yard.v4_switches],["上版 v5",yard.previous,yard.previous.switches],
       ["本版 v5",yard.witness,yard.witness.switches]].map(([label,m,switches]) =>
         [label,seconds(m.reference_length_m),seconds(m.drive_s),seconds(m.spin_s),seconds(m.prepare_s),
          seconds(m.mean_drive_speed_mps),String(switches)]));
    const probe=yard.previous.speed_probe, audit=probe.audit;
    if(!audit.executable && probe.span && audit.reason==="YAW_RATE") {
      section.append(node("p","复核上版 v5 时，将同一条 A 巡航的时长缩短 "+
        Math.round((1-probe.duration_factor)*100)+"%。v4 认证器在第 "+probe.span+" / "+probe.spans+
        " 段首先检出第 "+(audit.vehicle+1)+" 辆车航向角速度超限。本版在该弯道附近减速，直道单独提速。"));
    }
  }
  document.querySelector("#regressions").append(section);
}

try {
  const name = new URLSearchParams(location.search).get("report");
  const response = await fetch("/api/mtcg"+(name?"?report="+encodeURIComponent(name):""));
  const record = await response.json();
  if (!response.ok) throw new Error(record.error);
  const rows = record.cases;
  const selected = rows.filter(r => certified(r) && passedV4(r));
  document.querySelector("#source").textContent = record.algorithm+" · "+record.branch+" / "+
    record.code_revision.slice(0,8)+" · 对比 v4 "+(record.v4_revision?.slice(0,8) ?? "归档")+
    " · "+record.generated_at.slice(0,10);
  const summary = document.querySelector("#summary");
  summary.append(kpi("整轨通过", rows.filter(certified).length+" / "+rows.length,
    "v4 通过 "+rows.filter(passedV4).length+" / "+rows.length));
  for (const m of metrics) {
    const pairs = selected.map(r => values(r,m)).filter(([a,b]) => Number.isFinite(a) && Number.isFinite(b));
    const [a,b]=pairs.reduce(([ta,tb],[x,y]) => [ta+x,tb+y],[0,0]);
    summary.append(kpi(m.name+"合计", (m===metrics[2]?b:b.toFixed(2))+m.unit,
      "v4 "+(m===metrics[2]?a:a.toFixed(2))+m.unit+" · "+comparison(selected,m)));
  }
  const repeated=rows.some(r => r.repeats);
  document.querySelector("#comparison").textContent = repeated ?
    "每例两版各跑 "+record.repeats+" 次，交替先后顺序。表中规划耗时取中位数，运输与切换取最接近中位耗时的同一次结果。所有重复均在预算内返回并通过独立整轨复验，才计为通过。" :
    "使用已归档的同输入离线规划记录。";
  regressionReview(rows,record);
  document.querySelector("#cases").append(group("双车 · 三个收窄场景", rows.filter(r => r.vehicles===2)),
    group("三车 · 室内仓库与室外装卸场", rows.filter(r => r.vehicles===3)));
  document.querySelector("#screening").textContent = "扫掠预筛与逐边认证的对照中，少保留 "+
    sum(rows,"lost")+" 条有证书的边，多保留 "+sum(rows,"added")+" 条边。";
} catch (err) {
  document.querySelector("#source").textContent = "读取实验失败。"+err.message;
}

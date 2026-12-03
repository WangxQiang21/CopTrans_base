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
const percent = x => (x*100).toFixed(1)+"%";
const sum = (rows, key) => rows.reduce((total, r) => total+(r[key] ?? 0), 0);

function group(label, rows) {
  const section = node("section", undefined, "panel panel-pad");
  section.append(node("h2", label));
  const holder = node("div", undefined, "table-wrap");
  const grid = node("table");
  const header = grid.createTHead().insertRow();
  for (const title of ["论文用例", "可平移区段", "首尾接通", "逐边 / 预筛 (s)",
    "离线墙钟 v4 / v5 (s)", "计划运输 v4 / v5 (s)", "切换 v4 / v5", "v5 整轨认证"]) {
    header.append(node("th", title));
  }
  const body = grid.createTBody();
  for (const r of rows) {
    const tr = body.insertRow();
    const fields = [r.case, r.intervals ? r.covered+" / "+r.intervals : "未测",
      r.boundary_connected === undefined ? "未测" : r.boundary_connected ? "是" : "止于截面 "+r.furthest,
      seconds(r.exhaustive_s)+" / "+seconds(r.filtered_s), seconds(r.v4_wall_s)+" / "+seconds(r.v5_wall_s),
      seconds(r.v4_transport_s)+" / "+seconds(certified(r) ? r.witness.duration_s : null),
      (r.v4_switches ?? "未测")+" / "+(certified(r) ? r.witness.switches : "未测"),
      certified(r) ? "通过" : r.witness ? r.witness.reason || r.witness.status : r.status==="ANALYZED" ? "区段未接通" : r.reason || r.status];
    for (const value of fields) tr.insertCell().textContent = value;
  }
  holder.append(grid);
  section.append(holder);
  return section;
}

try {
  const response = await fetch("/api/mtcg");
  const record = await response.json();
  if (!response.ok) throw new Error(record.error);
  const rows = record.cases;
  const analyzed = rows.filter(r => Number.isFinite(r.filtered_s) && Number.isFinite(r.exhaustive_s));
  const improved = analyzed.filter(r => r.filtered_s < r.exhaustive_s).length;
  const regressed = analyzed.filter(r => r.filtered_s > r.exhaustive_s).length;
  const kept = rows.filter(certified);
  const paired = kept.filter(passedV4);
  const durationGain = paired.filter(r => r.witness.duration_s < r.v4_transport_s).length;
  const durationLoss = paired.filter(r => r.witness.duration_s > r.v4_transport_s).length;
  const wallGain = paired.filter(r => r.v5_wall_s < r.v4_wall_s).length;
  const wallLoss = paired.filter(r => r.v5_wall_s > r.v4_wall_s).length;
  document.querySelector("#comparison").textContent =
    "两版都有整轨证书的 "+paired.length+" 例中，规划墙钟改善 "+wallGain+" 例、回退 "+wallLoss+
    " 例、持平 "+(paired.length-wallGain-wallLoss)+" 例。计划运输时间改善 "+durationGain+
    " 例、回退 "+durationLoss+" 例、持平 "+(paired.length-durationGain-durationLoss)+
    " 例。其余 "+(rows.length-paired.length)+" 例缺少可比的完整轨迹。";
  document.querySelector("#source").textContent =
    (record.branch ?? "hybrid-joint-v5-mtcg")+" / "+(record.code_revision?.slice(0, 8) ?? "MTCG P0")+
    " · 对比 v4 "+(record.v4_revision?.slice(0, 8) ?? "归档")+
    " · "+record.generated_at.slice(0,10)+" · 每种扫掠策略 "+record.repeats+" 次";
  document.querySelector("#summary").append(
    kpi("整条轨迹通过", kept.length+" / "+rows.length, "v4 同输入通过 "+rows.filter(passedV4).length+" 例"),
    kpi("区段可以平移", sum(analyzed,"covered")+" / "+sum(analyzed,"intervals"),
        rows.filter(r => r.boundary_connected).length+" 例首尾边界可接通"),
    kpi("提前排除的试探动作", sum(analyzed,"trials") ? percent(sum(analyzed,"screened_out")/sum(analyzed,"trials")) : "未测",
        "与逐边扫掠相比少保留 "+sum(analyzed,"lost")+" 条，多保留 "+sum(analyzed,"added")+" 条"),
    kpi("预筛缩短认证耗时", improved+" / "+analyzed.length,
        "回退 "+regressed+" 例 · 持平 "+(analyzed.length-improved-regressed)+" 例"));
  document.querySelector("#cases").append(group("双车 · 三个收窄场景", rows.filter(r => r.vehicles===2)),
    group("三车 · 室内仓库与室外装卸场", rows.filter(r => r.vehicles===3)));
} catch (err) {
  document.querySelector("#source").textContent = "读取实验失败。"+err.message;
}

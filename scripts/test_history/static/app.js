import {drawRoutePreview,mountReplay} from "/replay.js";

const STATUSES = {
  passed:"通过", failed:"失败", timed_out:"超时", cancelled:"取消",
  incomplete:"数据不足", running:"未结束", unrun:"未运行",
};
const KINDS = {closed_loop:"闭环联调",offline:"离线规划",unknown:"类型未记录"};
const TASKS = {single:"单车",double:"双车",multi:"三车",formation:"三车"};
const TRANSPORT_CONTROL = {baseline:"B0 原控制器",sec:"B1 SEC",sccc:"SCCC"};
const METRICS = [
  ["planner_s","规划墙钟","s"],["assembly_s","集结规划","s"],
  ["plan_s","计划执行","s"],["execution_s","实测执行","s"],
  ["spacing_m","最大车间距误差","m"],["mount_m","最大挂点误差","m"],
  ["body_gap_m","最小车体间距","m"],["clearance_m","最小环境净空","m"],
  ["terminal_m","终点位置误差","m"],["terminal_deg","终点航向误差","°"],
  ["rmse_m","最差单车位置 RMSE","m"],["center_gap_m","最小中心距","m"],
  ["start_skew_s","启动偏差","s"],["switches","模式切换","次"],
  ["first_certified_s","首条认证轨迹","s"],["prepare_s","轮端准备时长","s"],
];
const METRIC_TABLE = METRICS.slice(0,10);
const HIGHER_IS_BETTER = new Set(["body_gap_m","center_gap_m","clearance_m"]);
const COLORS = ["#207b70","#497ab2","#b56131","#78549b"];
const view = document.querySelector("#view");
const notice = document.querySelector("#notice");
const refresh = document.querySelector("#refresh");
let index = null, routeVersion = 0, replayCleanup = null, paperChoice = null, runChoices = [];
const compareSelections = new Map();
const filters = {};
let pageNumber = 0;
const PAGE_SIZE = 25;

function element(tag, content = "", className = "") {
  const node = document.createElement(tag);
  node.className = className;
  const parts = Array.isArray(content) ? content : [content];
  node.append(...parts.filter(part => part != null));
  return node;
}
function button(text, action, className = "") {
  const node = element("button", text, className);
  node.type = "button";
  node.addEventListener("click", action);
  return node;
}
function field(name, input) {
  return element("label", [name,input]);
}
function select(options, value) {
  const node = element("select");
  for (const [id,label] of options) {
    const option = element("option",label);
    option.value = id;
    node.append(option);
  }
  if (value != null) node.value = value;
  return node;
}
function heading(title, summary, action) {
  const text = element("div", [element("h1", title),summary ? element("p",summary) : null]);
  return element("header", [text,action], "page-head");
}
function status(key) { return element("span", STATUSES[key] || STATUSES.incomplete, "status status-"+(STATUSES[key] ? key : "incomplete")); }
function kind(key) { return element("span", KINDS[key] || KINDS.unknown, "tag "+(KINDS[key] ? key : "unknown")); }
function display(value, fallback = "N/A") {return value == null || value === "" ? fallback : String(value);}
function number(value, unit = "", digits) {
  if (!Number.isFinite(value)) return "N/A";
  return value.toFixed(digits ?? (unit === "m" ? 3 : unit === "次" ? 0 : 2)) + (unit ? " "+unit : "");
}
function dateLabel(value) {
  return value ? value.slice(0,19).replace("T"," ") : "时间未记录";
}
function small(text) {return element("small",text,"meta");}
function sha(commit) {return commit?.slice(0,9) || "未记录";}
function nameOf(row) {return row.case_id || row.scenario || row.experiment_id;}
function detailsLink(row, label = nameOf(row)) {
  const link = element("a",label);
  link.href = "#run/" + row.id;
  return link;
}
function tagOptions(field, label = value => value) {
  return [...new Set(index.runs.map(row => row[field]).filter(value => value && typeof value === "string"))]
    .sort((a,b) => label(a).localeCompare(label(b),"zh-CN"))
    .map(value => [value,label(value)]);
}
function table(headers, rows, className = "") {
  const head = element("thead", element("tr", headers.map(text => {
    const cell = element("th",text);
    cell.scope = "col";
    return cell;
  })));
  const body = element("tbody",rows.map(row => element("tr",row.map(value => element("td",value)))));
  return element("div", element("table",[head,body],className),"table-wrap");
}
function factList(fields, className = "record-facts") {
  const nodes = [];
  for (const [label,value] of fields) nodes.push(element("dt",label), element("dd",display(value)));
  return element("dl",nodes,className);
}
function metric(label, value) {
  return element("div",[element("h3",label),element("strong",value,"tabular")],"metric");
}
function kpi(label, count, detail) {
  return element("dl",[element("dt",label),element("dd",String(count)),small(detail)],"panel kpi");
}
function empty(message) {return element("p",message,"empty");}
function warnings(items) {
  if (!items?.length) return null;
  const panel = element("details", [element("summary","归档提示 · " + items.length + " 项"),
                                    element("ul",items.map(item => element("li",String(item))))],"warning");
  return panel;
}
async function get(path, options) {
  const response = await fetch(path, options);
  const payload = await response.json();
  if (!response.ok) throw new Error(payload.error || "读取失败");
  return payload;
}
async function loadIndex(rescan) {
  refresh.disabled = true;
  refresh.textContent = rescan ? "正在扫描…" : "正在加载…";
  try {
    index = await get("/api/index" + (rescan ? "?refresh=1" : ""));
    document.querySelector("#roots").replaceChildren(...index.roots.map(root => element("div",root,"mono")));
    notice.textContent = rescan ? ("已刷新 · "+index.runs.length+" 条记录") : "";
    await render();
  } catch (error) {
    notice.replaceChildren(element("div","加载归档失败 · "+error.message,"warning"));
  } finally {
    refresh.disabled = false;
    refresh.textContent = "刷新归档";
  }
}

function historyView() {
  const sidebar = element("aside","","panel filters");
  const main = element("section","","panel");
  const results = element("div");
  const sort = select([["recent","测试时间从新到旧"],["old","测试时间从旧到新"]],filters.sort || "recent");
  sort.setAttribute("aria-label","排序");
  sort.addEventListener("change",() => {filters.sort = sort.value; pageNumber = 0; update();});
  const matching = element("p");
  const fields = [
    ["query","搜索记录", "search", "用例、优化项目或摘要"],
    ["from","起始日期","date"],["to","结束日期","date"],
    ["branch","分支", "select",tagOptions("branch")],
    ["commit","Commit", "search", "输入 SHA 片段"],
    ["task","车辆", "select",tagOptions("task", value => TASKS[value] || value)],
    ["scenario","场景", "select",tagOptions("scenario")],
    ["case_id","论文用例", "select",index.cases.map(c => [c.id,c.id])],
    ["kind","测试类型", "select",Object.entries(KINDS)],
    ["status","状态", "select",Object.entries(STATUSES).filter(([id]) => id !== "unrun")],
    ["planner","规划器", "select",tagOptions("planner")],
  ];
  const controls = fields.map(([key,name,type,options]) => {
    const input = type === "select" ? select([["","全部"],...options],filters[key] || "") : element("input");
    if (type !== "select") {
      input.type = type;
      if (options) input.placeholder = options;
      input.value = filters[key] || "";
    }
    input.addEventListener(type==="select" ? "change" : "input",() => {
      filters[key] = input.value; pageNumber = 0; update();
    });
    return field(name,input);
  });
  sidebar.append(element("div",[element("h2","筛选"),button("清空", () => {
    for (const key of Object.keys(filters)) delete filters[key];
    pageNumber = 0;
    historyView();
  },"quiet")],"filter-head"),controls[0],element("div",controls.slice(1,3),"dates"),...controls.slice(3));
  const sortBox = element("div",sort);
  main.append(element("div",[element("div",[element("h2","实验记录"),matching]),sortBox],"panel-heading"),results);
  const all = index.runs;
  const valid = all.filter(row => row.status==="passed").length;
  const closed = all.filter(row => row.kind==="closed_loop").length;
  const offline = all.filter(row => row.kind==="offline").length;
  const overview = element("div",[
    kpi("归档记录",all.length,"来自 "+index.roots.length+" 个本地目录"),
    kpi("通过",valid,"按归档状态统计"),
    kpi("闭环联调",closed,"包括有状态的历史联调"),
    kpi("离线规划",offline,"独立索引规划结果"),
  ],"kpis");
  view.replaceChildren(...[heading("测试历史","按版本查看 CopTrans 实验、运行状态和原始记录。"),
                       overview,warnings(index.warnings),element("div",[sidebar,main],"history-layout")].filter(Boolean));
  update();

  function update() {
    const searched = all.filter(row => {
      if (filters.from && (!row.started_at || row.started_at.slice(0,10) < filters.from)) return false;
      if (filters.to && (!row.started_at || row.started_at.slice(0,10) > filters.to)) return false;
      if (filters.commit && !row.commit?.toLowerCase().includes(filters.commit.trim().toLowerCase())) return false;
      if (filters.query && ![row.experiment_id,row.case_id,row.scenario,row.branch,row.commit,row.title,row.summary,row.experiment]
        .filter(Boolean).join(" ").toLowerCase().includes(filters.query.trim().toLowerCase())) return false;
      return ["branch","task","scenario","case_id","kind","status","planner"]
        .every(key => !filters[key] || row[key] === filters[key]);
    });
    if (filters.sort === "old") searched.reverse();
    const pages = Math.max(1,Math.ceil(searched.length/PAGE_SIZE));
    pageNumber = Math.min(pageNumber,pages-1);
    matching.textContent = "显示 "+searched.length+" / "+all.length+" 条";
    if (!searched.length) {
      results.replaceChildren(empty("此筛选条件下没有实验。"));
      return;
    }
    const rows = searched.slice(pageNumber*PAGE_SIZE,(pageNumber+1)*PAGE_SIZE).map(row => {
      const commit = element("span",sha(row.commit),"mono");
      commit.title = display(row.commit,"");
      return [
        [detailsLink(row,dateLabel(row.started_at)),small(row.experiment_id)],
        [detailsLink(row),small((TASKS[row.task] || "车辆未记录") + " · " + (KINDS[row.kind] || KINDS.unknown))],
        [display(row.branch,"分支未记录"),small(commit),small(display(row.planner,"规划器未记录"))],
        [display(row.title,"未填写"),row.summary ? element("small",row.summary,"ellipsize") : null],
        [element("span",number(row.metrics.planner_s,"s"),"mono"),small("车间距 "+number(row.metrics.spacing_m,"m"))],
        [status(row.status),row.status !== "passed" && row.reason ? element("small",row.reason,"ellipsize") : null],
      ];
    });
    const previous = button("上一页",() => {pageNumber--; update();});
    const next = button("下一页",() => {pageNumber++; update();});
    previous.disabled = pageNumber===0;
    next.disabled = pageNumber===pages-1;
    results.replaceChildren(table(["测试时间","场景 / 用例","版本 / 规划器","优化项目","规划 / 车间距","状态"],rows,"history-table"),
      element("div",[small("每页 "+PAGE_SIZE+" 条"),element("div",[previous,small((pageNumber+1)+" / "+pages),next],"pager")],"table-actions"));
  }
}

function paperCases(task = "multi") { return index.cases.filter(item => (item.task || "multi") === task); }

function versionName(batch) { return (batch.branch || "分支未记录")+" · "+sha(batch.commit); }
function versionLabel(batch) {
  const task = batch.task === "double" ? "双车叶片" : "三车 CTS";
  return [KINDS[batch.kind] || KINDS.unknown,task,TRANSPORT_CONTROL[batch.transport_control],versionName(batch),
          dateLabel(batch.started_at),batch.total+"/"+paperCases(batch.task).length+" 用例"].filter(Boolean).join(" · ");
}
function ctsBatches() { return index.batches.filter(batch => batch.task !== "double"); }
function batchOptions() {return ctsBatches().map(batch => [batch.id,versionLabel(batch)]);}
function batchFacts(batch) {
  return factList([
    ["分支",display(batch.branch,"未记录")],["Commit",display(batch.commit,"未记录")],
    ["归档构建 SHA-256",display(batch.build_sha256,"未记录")],
    ["测试时间",dateLabel(batch.started_at)],["优化项目",display(batch.title,"未填写")],
    ["改动摘要",display(batch.summary,"未填写")],["归档分组",batch.explicit ? batch.label : "该构建下各用例最近一条记录"],
  ]);
}

function paperView(version, batchId, bladeId) {
  const replays = element("a","查看三车用例回放","button");
  replays.hidden = true;
  const paired = pairedBladeStudy(bladeId);
  const study = bladeId === "history" ? null : paired;
  const bladeToggle = paired ? element("a",study ? "最近双车联调" : "双车对照","button") : null;
  if (bladeToggle) {
    const query = new URLSearchParams({blade:study ? "history" : ""});
    if (batchId || paperChoice) query.set("batch",batchId || paperChoice);
    bladeToggle.href = "#paper?"+query;
  }
  const total = paperCases().length;
  const headingNode = heading(index.cases.length+" 个论文用例",
    "三车 CTS "+total+" 例 · 双车叶片 "+paperCases("double").length+" 例",
    element("div",[bladeToggle,replays],"subnav"));
  const body = element("div","","section-stack");
  const blade = element("div",study ? element("p","正在加载双车对照…","loading") : bladePaperTable(),"section-stack");
  if (study) loadBladeStudy(study,blade,version);
  const options = batchOptions();
  if (!options.length) {
    view.replaceChildren(headingNode,element("div",[blade,paperTable({})],"section-stack"));
    return;
  }
  const requested = batchId || paperChoice;
  paperChoice = options.some(([id]) => id===requested) ? requested : options[0][0];
  const selection = select(options,paperChoice);
  const picker = element("div",[field("三车测试批次 / 版本",selection)],"batch-picker");
  view.replaceChildren(headingNode,element("div",[blade,picker,body],"section-stack"));
  let selectionVersion = 0;
  const apply = async () => {
    const id = selection.value;
    const local = ++selectionVersion;
    paperChoice = id;
    replays.hidden = true;
    body.replaceChildren(element("p","正在加载本批次的指标…","loading"));
    try {
      const batch = await get("/api/batch/"+id);
      if (version !== routeVersion || selectionVersion !== local) return;
      if (!study) blade.replaceChildren(bladePaperTable(batch));
      if (batch.kind === "offline") {
        replays.href = "#paper-replays?batch=" + id;
        replays.hidden = false;
      }
      const data = Object.values(batch.rows);
      const counts = {};
      for (const row of data) counts[row.status]=(counts[row.status]||0)+1;
      const rated = (counts.passed||0)+(counts.failed||0)+(counts.timed_out||0)+(counts.cancelled||0);
      const source = element("details",[element("summary","批次元信息"),batchFacts(batch)],"panel details-panel");
      const summary = element("section",[element("h2","三车用例汇总"),element("p",
        ["已归档 "+data.length+" / "+total,"通过 "+(counts.passed||0),"失败 "+(counts.failed||0),
         "超时 "+(counts.timed_out||0),"取消 "+(counts.cancelled||0),"未运行 "+(total-data.length),
         "数据不足 "+((counts.incomplete||0)+(counts.running||0)),
         "成功率 "+(rated ? ((counts.passed||0)/rated*100).toFixed(1)+"%（"+rated+" 个已判定）" : "N/A")].join(" · "),"intro"),
        batchStats(data)],"panel panel-pad");
      const components = [
        summary,source,paperTable(batch.rows),
        element("div",[
          chart("规划墙钟","planner_s","s",[{name:KINDS[batch.kind],rows:batch.rows,color:COLORS[0]}]),
          chart("最大车间距误差","spacing_m","m",[{name:"闭环实测",rows:batch.rows,color:COLORS[1]}]),
          chart("最小车体间距与环境净空","clearance_m","m",[
            {name:"环境净空",rows:batch.rows,color:COLORS[0]},
            {name:"车体间距",rows:batch.rows,color:COLORS[1],key:"body_gap_m"},
          ]),
        ],"charts"),
      ];
      if (batch.kind==="offline") components.unshift(element("p","离线规划批次 · 实测执行时长、车间距和跟踪指标均不适用。","warning"));
      else if (!batch.explicit) components.unshift(element("p","历史记录没有批次号，本视图按同一构建的用例分别取最近记录。","help"));
      body.replaceChildren(...components);
    } catch (error) {
      if (version===routeVersion && selectionVersion===local) body.replaceChildren(empty(error.message));
    }
  };
  selection.addEventListener("change",apply);
  apply();
}

function pairedBladeStudy(id) {
  const studies = new Map();
  for (const batch of index.batches) {
    if (batch.task !== "double" || !batch.comparison_id || !["joint-v3","latest"].includes(batch.comparison_role)) continue;
    if (!studies.has(batch.comparison_id)) studies.set(batch.comparison_id,{offline:{},closed_loop:{}});
    const phase = studies.get(batch.comparison_id)[batch.kind];
    if (phase && !phase[batch.comparison_role]) phase[batch.comparison_role] = batch;
  }
  return studies.get(id) || [...studies.values()].find(study => study.offline["joint-v3"] && study.offline.latest);
}

async function loadBladeStudy(study, container, version) {
  try {
    const stages = await Promise.all(Object.entries(study).map(async ([kind,stage]) => [kind,
      ...await Promise.all([stage["joint-v3"],stage.latest].map(batch => batch ? get("/api/batch/"+batch.id) : null))]));
    if (version !== routeVersion) return;
    const blocks = stages.filter(([,base,current]) => base || current).map(([kind,base,current]) =>
      bladeComparisonTable(kind,base,current));
    container.replaceChildren(...blocks);
  } catch (error) {
    if (version === routeVersion) container.replaceChildren(bladePaperTable(),empty("读取双车对照失败 · "+error.message));
  }
}

function bladeComparisonTable(type, base, current, [baseLabel,targetLabel] = ["joint-v3","当前版"]) {
  const offline = type === "offline";
  const metrics = offline ? [["planner_s","规划墙钟","s"],["plan_s","计划运输","s"]] :
    [["execution_s","实测运输（仿真秒）","s"],["clearance_m","最小净距","m"],["mount_m","最大挂点误差","m"]];
  const rows = paperCases("double").map(item => {
    const before = base?.rows[item.id], after = current?.rows[item.id];
    const match = checkedConditions(before,after);
    const bothPassed = match.ok && before?.status === "passed" && after?.status === "passed";
    const playable = row => row && (row.status === "passed" || row.kind === "closed_loop");
    return [
      [item.id,small(item.area)],
      [status(before?.status || "unrun")," → ",status(after?.status || "unrun")],
      ...metrics.map(([key,,unit]) => delta(before?.metrics[key],after?.metrics[key],key,unit,bothPassed)),
      [display(before?.metrics.mode_sequence)," → ",display(after?.metrics.mode_sequence)],
      match.ok ? element("span","条件匹配","cond-ok") : small(match.labels.join("、")),
      [before ? detailsLink(before,playable(before) ? baseLabel : baseLabel+"记录") : "—",
       small(after ? detailsLink(after,playable(after) ? targetLabel : targetLabel+"记录") : "—")],
    ];
  });
  const action = current ? element("a",targetLabel+" 回放","button") : null;
  if (action) action.href = "#paper-replays?batch="+current.id;
  const title = "双车叶片 · " + (offline ? "离线规划" : "Gazebo + RViz 闭环");
  const context = baseLabel+" "+sha(base?.commit)+" → "+targetLabel+" "+sha(current?.commit)+" · " +
    dateLabel(current?.started_at || base?.started_at);
  return element("section",[
    element("div",[element("div",[element("h2",title),element("p",context)]),action],"panel-heading"),
    table(["收窄版用例","结果",...metrics.map(([,label]) => label),"计划模式","输入核对","回放"],rows,"blade-comparison"),
  ],"panel");
}

function bladePaperTable(batch) {
  const cases = paperCases("double");
  if (!cases.length) return null;
  const root = Object.values(batch?.rows || {})[0]?.root;
  const rows = cases.map(item => {
    const runs = index.runs.filter(row => row.case_id === item.id && row.task === "double");
    const sameBatch = runs.filter(row => batch?.archive_batch_id && row.batch_id === batch.archive_batch_id &&
      batch.build_sha256 && row.build_sha256 === batch.build_sha256 && row.root === root);
    const selected = sameBatch.find(row => row.kind === "closed_loop" && row.joint_gui) ||
      sameBatch.find(row => row.kind === "offline");
    const run = selected || runs.find(row => row.kind === "closed_loop" && row.joint_gui);
    const label = selected ? (selected.kind === "offline" ? "同批规划" : "同批联调") : "历史联调";
    return [
      [run ? detailsLink(run,item.id) : item.id,small(item.area)],status(run?.status || "unrun"),
      number(run?.metrics.planner_s,"s"),number(run?.metrics.execution_s,"s"),display(run?.metrics.mode_sequence),
      run ? [label,small(dateLabel(run.started_at))] : "—",
    ];
  });
  return element("section",[element("div",[element("h2","双车叶片"),element("p","Gazebo + RViz · 收窄版")],"panel-heading"),
    table(["用例 / 回放","结果","规划墙钟","仿真实际运输","运动模式","记录来源"],rows)],"panel");
}

function paperReplayView(version, batchId, caseId) {
  const batch = index.batches.find(item => item.id === batchId && (item.kind === "offline" || item.task === "double"));
  const back = element("a","用例指标","button");
  const blade = batch?.task === "double";
  back.href = blade ? "#paper?blade="+encodeURIComponent(batch.comparison_id || "") : batch ? "#paper?batch="+batch.id : "#paper";
  if (!batch) {
    view.replaceChildren(heading("用例回放","",back),empty("当前目录找不到该归档批次。"));
    return;
  }
  const cases = paperCases(batch.task).filter(item => batch.members[item.id]);
  const title = heading(cases.length+" 个用例回放",
    [batch.title || batch.label,batch.kind === "offline" ? "离线运输轨迹" : "Gazebo 闭环实测轨迹",
      dateLabel(batch.started_at)].join(" · "),back);
  const player = element("div","","section-stack");
  const legend = element("div",[["A 巡航","#176da5"],["O 斜移","#b84f22"],["S 自转","#7847ad"],
    ["起点","#087759"],["终点","#a33338"]].map(([label,color]) => {
    const swatch = element("i");
    swatch.style.setProperty("--swatch",color);
    return element("span",[swatch,label],"legend-chip");
  }),"chart-legend");
  const gallery = element("aside",[element("h2","路线总览"),legend],"panel panel-pad replay-gallery");
  const buttons = new Map(), requests = new Map();
  let active, selectionVersion = 0;
  const pick = async (item, fromClick = false) => {
    if (active === item.id) return;
    active = item.id;
    const selected = ++selectionVersion;
    if (replayCleanup) {replayCleanup(); replayCleanup = null;}
    for (const [id,tile] of buttons) tile.setAttribute("aria-pressed",String(id === active));
    const name = element("h2",item.id);
    const head = element("div",[name,small(item.direction || item.area)],"panel-heading");
    player.replaceChildren(element("section",[head,empty("正在读取轨迹…")],"panel"));
    if (fromClick) {
      history.replaceState(null,"","#paper-replays?batch="+batch.id+"&case="+item.id);
      if (player.getBoundingClientRect().top < 0) player.scrollIntoView({block:"start"});
    }
    try {
      const data = await requests.get(item.id);
      if (version !== routeVersion || selectionVersion !== selected) return;
      const info = element("div",[kind(data.kind),status(data.status),detailsLink(data,"实验记录")],"head-meta");
      head.append(info);
      const stats = element("div",[
        metric("计划运输",number(data.metrics.plan_s,"s")),
        metric("模式序列",display(data.metrics.mode_sequence)),
        data.kind === "closed_loop" ? metric("实测运输",number(data.metrics.execution_s,"s")) :
          metric("Prepare",number(data.metrics.prepare_s,"s")),
      ],"metrics-grid panel-pad replay-metrics");
      const summary = element("section",[head,stats],"panel");
      player.replaceChildren(summary);
      if (data.plan_model || data.plan_frames.length || data.actual_frames.length) {
        const visual = element("section","","panel map-panel");
        const vehicles = element("section",element("h2","车辆状态"),"panel panel-pad");
        player.append(visual,vehicles);
        replayCleanup = mountReplay(visual,vehicles,data,4);
      } else player.append(empty(data.reason || "未归档可播放的轨迹。"));
    } catch (error) {
      if (version === routeVersion && selectionVersion === selected) player.replaceChildren(head,empty(error.message));
    }
  };
  const areaOf = item => blade ? "BLADE" : item.area;
  for (const area of new Set(cases.map(areaOf))) {
    const grid = element("div","","route-grid");
    gallery.append(element("section",[element("h3",{INDOOR:"室内仓库",YARD:"室外装卸场",BLADE:"收窄版"}[area] || area),grid]));
    for (const item of cases.filter(candidate => areaOf(candidate) === area)) {
      const tile = button([],() => pick(item,true),"route-tile");
      tile.setAttribute("aria-label",item.id);
      const canvas = element("canvas");
      canvas.width = 320;
      canvas.height = 215;
      canvas.setAttribute("aria-hidden","true");
      const duration = small("读取中…");
      tile.append(element("strong",item.direction || item.area.replace("收窄版","")),canvas,duration);
      buttons.set(item.id,tile);
      grid.append(tile);
      const request = get("/api/run/"+batch.members[item.id]);
      requests.set(item.id,request);
      request.then(data => {
        if (version !== routeVersion) return;
        duration.textContent = number(data.metrics[data.kind === "closed_loop" ? "execution_s" : "plan_s"],"s",1);
        if (data.map && data.plan_model) return drawRoutePreview(canvas,data);
        duration.textContent = "预览未归档";
      }).catch(() => {duration.textContent = "预览读取失败";});
    }
  }
  view.replaceChildren(title,element("div",[player,gallery],"paper-replay-layout"));
  pick(cases.find(item => item.id === caseId) || cases[0]);
}

function paperTable(rows) {
  const cells = paperCases().map(c => {
    const row = rows[c.id];
    return [
      row ? detailsLink(row,c.id) : c.id, [c.area,small(c.direction)], status(row?.status || "unrun"),
      ...METRIC_TABLE.map(([key,,unit]) => element("span", number(row?.metrics[key],unit),"mono")),
      [display(row?.metrics.mode_sequence),small("切换 "+number(row?.metrics.switches,"次"))],
      row?.status !== "passed" ? display(row?.reason,"—") : "—",
    ];
  });
  return element("section",[element("div",element("h2","三车 CTS 用例矩阵"),"panel-heading"),
    table(["用例 / 回放","地图 / 方向","结果",...METRIC_TABLE.map(([,label,unit]) => label+" ("+unit+")"),
           "模式序列","失败原因"],cells,"paper-table")],"panel");
}

function batchStats(rows) {
  const avg = list => list.reduce((a,b) => a+b,0)/list.length;
  const middle = list => {
    const ordered = [...list].sort((a,b) => a-b), mid = ordered.length>>1;
    return ordered.length%2 ? ordered[mid] : (ordered[mid-1]+ordered[mid])/2;
  };
  const definitions = [
    ["planner_s","规划均值 / 中位 / 最大","s",list => [avg(list),middle(list),Math.max(...list)]],
    ["plan_s","计划执行均值","s",list => [avg(list)]],
    ["spacing_m","车间距误差最大 / 均值","m",list => [Math.max(...list),avg(list)]],
    ["mount_m","最大挂点误差","m",list => [Math.max(...list)]],
    ["body_gap_m","最小车体间距","m",list => [Math.min(...list)]],
    ["clearance_m","最小环境净空","m",list => [Math.min(...list)]],
    ["terminal_m","终点位置误差均值 / 最大","m",list => [avg(list),Math.max(...list)]],
    ["terminal_deg","终点航向误差均值 / 最大","°",list => [avg(list),Math.max(...list)]],
  ];
  return element("div",definitions.map(([key,label,unit,agg]) => {
    const values = rows.map(row => row.metrics[key]).filter(Number.isFinite);
    const card = metric(label,values.length ? agg(values).map(value => number(value,unit)).join(" / ") : "N/A");
    card.append(small(values.length+" / "+paperCases().length+" 个有效值"));
    return card;
  }),"metrics-grid");
}

function chart(title, metricKey, unit, series) {
  const cases = paperCases();
  const max = Math.max(1e-9,...series.flatMap(s => cases.map(c => s.rows[c.id]?.metrics[s.key || metricKey]).filter(Number.isFinite)));
  const legend = element("div",series.map(s => {
    const marker = element("i"); marker.style.setProperty("--swatch",s.color);
    return element("span",[marker,s.name || "当前批次"],"legend-chip");
  }),"chart-legend");
  const rows = cases.map(c => element("div",[
    element("span",c.id,"mono"),
    element("div",series.map(s => {
      const value = s.rows[c.id]?.metrics[s.key || metricKey];
      const bar = element("div","","chart-bar"+(Number.isFinite(value) ? "" : " missing"));
      if (Number.isFinite(value)) bar.style.width = Math.max(0,value/max*100)+"%";
      bar.style.setProperty("--swatch",s.color);
      return element("div",[element("div",bar,"chart-track"),element("span",number(value,unit),"chart-number mono")],"chart-line");
    }),"chart-values"),
  ],"chart-row"));
  return element("section",[element("h3",title+" ("+unit+")"),legend,element("div",rows,"chart-rows")],"panel chart");
}

function compareView(version, requested, task, kind) {
  const blade = task === "double";
  const stage = kind === "closed_loop" ? "closed_loop" : "offline";
  const taskLinks = element("nav",[["三车 CTS","#compare",!blade],["双车叶片","#compare?task=double",blade]]
    .map(([label,href,active]) => {
      const link = element("a",label,"button");
      link.href = href;
      if (active) link.setAttribute("aria-current","page");
      return link;
    }),"subnav compare-tasks");
  taskLinks.setAttribute("aria-label","对比用例类型");
  const single = element("a","比较单轮记录","button");
  single.href = "#compare-runs";
  const head = heading("版本对比","选择相同用例的历史版本，核对条件后计算差值。",single);
  const controls = element("section",taskLinks,"panel panel-pad section-stack");
  if (blade) {
    const stageSelect = select([["offline","离线规划"],["closed_loop","Gazebo + RViz 闭环"]],stage);
    stageSelect.addEventListener("change",() => location.hash = "#compare?task=double&kind="+stageSelect.value);
    controls.append(element("div",field("测试类型",stageSelect),"batch-picker"));
  }
  const body = element("div","","section-stack");
  view.replaceChildren(head,element("div",[controls,body],"section-stack"));
  const pick = blade ? index.batches.filter(batch => batch.task === "double" && batch.kind === stage) : ctsBatches();
  const options = pick.map(batch => [batch.id,versionLabel(batch)]);
  if (pick.length<2) {
    body.replaceChildren(empty("至少需要两个可识别的论文批次或版本。"));
    return;
  }
  const selectionKey = blade ? "double/"+stage : "multi";
  const available = new Set(pick.map(batch => batch.id));
  let compareChoices = (compareSelections.get(selectionKey) || []).filter(id => available.has(id));
  if (requested.length) {
    if (requested.length<2 || requested.length>4 || !requested.every(id => available.has(id))) {
      body.replaceChildren(empty("当前任务和测试类型下找不到链接中的批次。"));
      return;
    }
    compareChoices = requested;
  }
  const form = element("div","","compare-controls");
  let compareVersion = 0;
  if (compareChoices.length<2) {
    const pair = blade && pairedBladeStudy()?.[stage];
    compareChoices = pair?.["joint-v3"] && pair.latest ? [pair["joint-v3"].id,pair.latest.id] :
      [pick[0].id,(pick.find(b => b.kind===pick[0].kind && b.id!==pick[0].id) || pick[1]).id];
  }
  compareSelections.set(selectionKey,compareChoices);
  const add = button("添加版本",() => {
    const candidate = options.find(([id]) => !compareChoices.includes(id));
    if (candidate) {compareChoices.push(candidate[0]); showSelects();}
  });
  const go = button("应用比较",run,"primary");
  const bars = element("div",[go,add],"fields");
  controls.append(form,bars);
  showSelects();
  run();

  function showSelects() {
    form.replaceChildren(...compareChoices.map((choice,i) => {
      const selector = select(options,choice);
      selector.addEventListener("change",() => compareChoices[i]=selector.value);
      return element("div",[field(i===0 ? "基线版本" : "对比版本 "+i,selector),
        i>1 ? button("移除",() => {compareChoices.splice(i,1); showSelects();}) : null],"compare-control");
    }));
    add.disabled = compareChoices.length>=Math.min(options.length,4);
  }
  async function run() {
    const local = ++compareVersion;
    if (new Set(compareChoices).size!==compareChoices.length) {
      body.replaceChildren(empty("请选择不同的批次或版本。"));
      return;
    }
    body.replaceChildren(element("p","正在读取每个版本的指标和约束…","loading"));
    try {
      const batches = await Promise.all(compareChoices.map(id => get("/api/batch/"+id)));
      if (version!==routeVersion || compareVersion!==local) return;
      const base = batches[0];
      const badges = batches.map((batch,i) => element("details",[
        element("summary",(i?"对比 "+i:"基线")+"批次详情 · "+versionName(batch)),batchFacts(batch),
      ],"panel details-panel"));
      if (blade) {
        body.replaceChildren(...batches.slice(1).map((batch,i) =>
          bladeComparisonTable(stage,base,batch,["基线","对比 "+(i+1)])),...badges);
        return;
      }
      const rawSeries = batches.map((b,i) => ({name:(i ? "对比 "+i : "基线")+" · "+sha(b.commit),rows:b.rows,color:COLORS[i]}));
      const comparisons = batches.slice(1).map((batch,i) => compareTable(base,batch,i+1));
      body.replaceChildren(compareOverview(batches),...badges,...comparisons,element("div",[
        chart("规划墙钟（原始测量）","planner_s","s",rawSeries),
        chart("车间距误差（原始测量）","spacing_m","m",rawSeries),
      ],"charts"));
    } catch (error) {
      if (version===routeVersion && compareVersion===local) body.replaceChildren(empty(error.message));
    }
  }
}

const CHECKS = [["kind","测试类型"],["scenario","场景"],["map_sha256","地图哈希"],["start","起点"],
  ["goal","终点"],["geometry","车货几何"],["limits","规划约束"],["speed_profile","速度配置"],
  ["budget_s","求解预算"],["metric_basis","指标口径"]];
function same(a,b) {
  if (Array.isArray(a)) return Array.isArray(b) && a.length===b.length && a.every((value,i) => same(value,b[i]));
  if (a && typeof a==="object") return b && typeof b==="object" &&
    Object.keys(a).length===Object.keys(b).length && Object.keys(a).every(key => same(a[key],b[key]));
  return typeof a==="number" && typeof b==="number" ? Math.abs(a-b)<=1e-9 : a===b;
}
function checkedConditions(a,b) {
  if (!a || !b) return {ok:false, labels:["用例未覆盖"]};
  const labels = [], x = a.conditions, y = b.conditions;
  let different = false;
  for (const [key,label] of [...CHECKS,["request_settings","请求限制"],["assembly","集结输入"]]) {
    if (x[key] == null || y[key] == null) {
      if (CHECKS.some(([required]) => required===key)) labels.push(label+"缺失");
    } else if (!same(x[key],y[key])) {
      labels.push(label);
      different = true;
    }
  }
  if (stage === "conditions" && a.task === "double" && a.kind === "closed_loop" &&
      a.transport_control && b.transport_control && a.transport_control !== b.transport_control) {
    if (!x.plan_sha256 || !y.plan_sha256) labels.push("轨迹哈希缺失");
    else if (x.plan_sha256 !== y.plan_sha256) {labels.push("执行轨迹"); different = true;}
  }
  return {ok:!labels.length, different, labels};
}
function delta(x,y,key,unit,ok) {
  const values = number(x,unit)+" → "+number(y,unit);
  if (!ok || !Number.isFinite(x) || !Number.isFinite(y)) return values;
  const change = y-x;
  const extra = key==="planner_s" && x!==0 ? " · " + (change>0?"+":"") + (100*change/x).toFixed(1)+"%" : "";
  const smaller = change < 0;
  const visible = Math.abs(change) >= (unit==="次" ? 1 : unit==="m" ? .0005 : .005);
  if (!visible) return [values,small("持平")];
  const improved = smaller !== HIGHER_IS_BETTER.has(key);
  return [values,element("small",(improved ? "改善 " : "回退 ")+
    (change>0?"+":"")+number(change,unit)+extra,improved ? "delta-improved" : "delta-regressed")];
}
function compareOverview(batches) {
  const [base,...targets] = batches;
  const cases = paperCases();
  const matched = cases.filter(({id}) => targets.every(b => checkedConditions(base.rows[id],b.rows[id]).ok));
  const median = values => {
    const ordered = [...values].sort((a,b)=>a-b), mid = ordered.length >> 1;
    return ordered.length % 2 ? ordered[mid] : (ordered[mid-1]+ordered[mid])/2;
  };
  const sum = values => values.reduce((total,value) => total+value,0);
  const definitions = [
    ["planner_s","规划墙钟中位数","s",median],
    ["plan_s","计划执行累计","s",sum],
    ["switches","模式切换合计","次",sum],
    ["first_certified_s","首条认证轨迹中位数","s",median],
    ["prepare_s","轮端准备累计","s",sum],
  ];
  const rows = definitions.map(([key,label,unit,aggregate]) => {
    const comparable = matched.filter(({id}) => batches.every(b => Number.isFinite(b.rows[id]?.metrics[key])));
    const values = comparable.length ? batches.map(b => aggregate(comparable.map(({id})=>b.rows[id].metrics[key]))) : batches.map(()=>null);
    return [[label,small(comparable.length+" / "+cases.length+" 同条件有效用例")],number(values[0],unit),
      ...values.slice(1).map(value => delta(values[0],value,key,unit,true))];
  });
  return element("section",[element("div",[element("h2","优化与回退"),
    element("p","同条件 "+matched.length+" / "+cases.length+" · 相对首列基线")],"panel-heading"),
    table(["指标",...batches.map(versionName)],rows,"comparison-overview")],"panel");
}
function compareTable(base,target,i) {
  let covered = 0;
  const cases = paperCases();
  const rows = cases.map(c => {
    const x=base.rows[c.id], y=target.rows[c.id], match=checkedConditions(x,y);
    if (match.ok) covered++;
    return [
      c.id,[x?detailsLink(x,"基线"):"基线未运行",small(y?detailsLink(y,"对比"):"对比未运行")],
      [status(x?.status || "unrun")," → ",status(y?.status || "unrun")],
      match.ok ? element("span","条件匹配","cond-ok") :
        element("span",(match.different ? "测试条件不同，不宜直接比较" : "条件不足，未计算差值") + " · " + match.labels.join("、"),"comparison-reason"),
      [display(x?.metrics.mode_sequence)," → ",display(y?.metrics.mode_sequence)],
      ...[["planner_s","s"],["first_certified_s","s"],["plan_s","s"],["prepare_s","s"],
        ["switches","次"],["spacing_m","m"],["clearance_m","m"],["rmse_m","m"]]
        .map(([key,unit]) => delta(x?.metrics[key],y?.metrics[key],key,unit,match.ok)),
    ];
  });
  return element("section",[
    element("div",[element("h2","对比 "+i+" · "+sha(base.commit)+" → "+sha(target.commit)),
                   element("p","条件匹配 "+covered+" / "+cases.length+" · 差值以基线为分母")],"panel-heading"),
    table(["用例","原始记录","状态变化","条件核对","运动模式","规划墙钟","首条认证","计划执行","轮端准备",
      "模式切换","车间距误差","最小净空","位置 RMSE"],rows,"comparison-table"),
  ],"panel");
}

function compareRunsView(version, requested) {
  const back = element("a","比较论文批次","button");
  back.href = "#compare";
  const head = heading("单轮记录对比","选择同一场景或用例的历史实验。",back);
  const panel = element("section","","panel panel-pad section-stack");
  const fields = element("div","","compare-controls");
  const results = element("div","","section-stack");
  if (requested.length) runChoices = requested;
  const selected = index.runs.find(row => row.id === runChoices[0]);
  const scenario = select([["","全部场景"],...tagOptions("scenario")],selected?.scenario || "");
  const apply = button("应用比较", run, "primary");
  const add = button("添加记录", () => {runChoices.push(available().find(r => !runChoices.includes(r.id)).id); draw();});
  let invocation = 0;
  panel.append(field("场景",scenario),fields,element("div",[apply,add],"fields"));
  view.replaceChildren(head,element("div",[panel,results],"section-stack"));
  scenario.addEventListener("change",() => {invocation++; results.replaceChildren(); draw();});
  draw();
  if (runChoices.length>=2) run();

  function available() {return index.runs.filter(row => !scenario.value || row.scenario===scenario.value);}
  function draw() {
    const runs = available();
    const lookup = new Set(runs.map(r => r.id));
    runChoices = runChoices.filter(id => lookup.has(id));
    for (const row of runs) {
      if (runChoices.length>=2) break;
      if (!runChoices.includes(row.id)) runChoices.push(row.id);
    }
    const options = runs.map(r => [r.id,[nameOf(r),KINDS[r.kind],TRANSPORT_CONTROL[r.transport_control],sha(r.commit),
      dateLabel(r.started_at),r.experiment_id].filter(Boolean).join(" · ")]);
    fields.replaceChildren(...runChoices.map((id,i) => {
      const input = select(options,id);
      input.addEventListener("change",() => {runChoices[i]=input.value;});
      return element("div",[field(i ? "对比记录 " + i : "基线记录",input),
        i>1 ? button("移除",() => {runChoices.splice(i,1); draw();}) : null],"compare-control");
    }));
    apply.disabled = runChoices.length<2;
    add.disabled = runChoices.length>=Math.min(4,runs.length);
    if (runs.length<2) results.replaceChildren(empty("此场景没有足够的实验记录。"));
  }
  async function run() {
    const current = ++invocation;
    if (new Set(runChoices).size!==runChoices.length) {
      results.replaceChildren(empty("请选择不同的实验记录。"));
      return;
    }
    results.replaceChildren(element("p","正在核对这几条记录的条件…","loading"));
    try {
      const rows = await Promise.all(runChoices.map(id => get("/api/metrics/"+id)));
      if (version!==routeVersion || current!==invocation) return;
      const base = rows[0];
      results.replaceChildren(...rows.slice(1).map((target,i) => {
        const match = checkedConditions(base,target);
        const summary = element("p",match.ok ? "条件匹配" :
          (match.different ? "测试条件不同，不宜直接比较" : "条件不足，未计算差值") + " · " + match.labels.join("、"),
          match.ok ? "cond-ok" : "comparison-reason");
        const pairs = METRICS.map(([key,label,unit]) => [label,delta(base.metrics[key],target.metrics[key],key,unit,match.ok)]);
        return element("section",[element("div",[element("h2","对比 "+(i+1)),summary],"panel-heading"),
          element("div",[detailsLink(base,base.experiment_id),status(base.status)," → ",
                         detailsLink(target,target.experiment_id),status(target.status)],"panel-pad fields"),
          table(["指标","基线 → 对比"],pairs)],"panel");
      }));
    } catch (error) {
      if (version===routeVersion && current===invocation) results.replaceChildren(empty(error.message));
    }
  }
}

async function detailView(id,version) {
  const row = index.runs.find(item => item.id===id);
  const paperBlade = row?.task === "double" && paperCases("double").some(item => item.id === row.case_id);
  const back = element("a",paperBlade ? "论文用例" : "返回开发历史","button");
  back.href = paperBlade ? "#paper" : "#history";
  if (!row) {view.replaceChildren(heading("实验记录","",back),empty("当前目录找不到这条记录。")); return;}
  view.replaceChildren(heading(nameOf(row),row.experiment_id,back),element("p","正在读取地图、参考轨迹和实测样本…","loading"));
  try {
    const data = await get("/api/run/"+id);
    if (routeVersion !== version) return;
    const meta = element("div",[kind(data.kind),status(data.status),element("span",dateLabel(data.started_at),"meta"),
                               element("span",sha(data.commit),"meta mono")],"head-meta");
    const caption = data.title || data.experiment_id;
    const compare = button("加入单轮对比",() => {
      runChoices = [id,...runChoices.filter(old => old!==id)].slice(0,4);
      location.hash = "#compare-runs";
    });
    const head = heading(nameOf(data),caption,element("div",[compare,back],"subnav"));
    head.firstElementChild.append(meta);
    const visual = element("section","","panel map-panel");
    const carArea = element("section",element("h2","车辆状态"),"panel panel-pad");
    const values = element("section",[element("h2","归档指标"),element("div",METRICS.map(
      ([key,label,unit]) => metric(label,number(data.metrics[key],unit))),"metrics-grid")],"panel panel-pad");
    const facts = element("details",[element("summary","版本、场景和数据来源"),factList([
      ["场景",display(data.scenario)+" / "+display(data.variant)],["车辆",TASKS[data.task] || data.task],
      ["分支",display(data.branch,"未记录")],["Commit",display(data.commit,"未记录")],
      ["开始",data.started_at],["结束",data.finished_at],["规划器",data.planner],["控制器",data.controller],
      ["运输控制",display(TRANSPORT_CONTROL[data.transport_control],"未记录")],
      ["速度配置",data.speed_profile],["地图哈希",data.map_sha256],["状态原因",data.reason],
      ["模式序列",data.metrics.mode_sequence],["实测记录",data.actual_count+" 条"],
      ["采样间隔",number(data.actual_period_s,"s",3)],
    ]),factList([["归档目录",data.path],...Object.entries(data.sources)],"source-list")],"panel details-panel");
    const notes = noteForm(data);
    const metadata = element("div",[carArea,values],"section-stack");
    const sensors = data.kind==="offline" ?
      element("p","离线规划结果，无闭环执行数据。","warning") :
      data.actual_count ? null : element("p","该记录没有可用的实测运动。","warning");
    view.replaceChildren(...[head,sensors,warnings(data.warnings),element("div",[
      element("div",[visual,facts,notes],"section-stack"),metadata,
    ],"detail-grid")].filter(Boolean));
    if (data.plan_model || data.plan_frames.length || data.actual_frames.length || data.map) {
      replayCleanup = mountReplay(visual,carArea,data);
    } else {
      visual.append(empty("此归档缺少回放数据。请查看状态原因或源文件。"));
      carArea.append(small("没有可显示的车身状态"));
    }
  } catch (error) {
    if (routeVersion===version) view.replaceChildren(heading(nameOf(row),row.experiment_id,back),empty(error.message));
  }
}

function noteForm(data) {
  const title = element("input");
  title.maxLength = 180; title.value = data.title || "";
  const summary = element("textarea");
  summary.maxLength = 4000; summary.rows=4; summary.value=data.summary || "";
  const indicator = element("span","","meta"); indicator.setAttribute("role","status");
  const current = element("p",data.summary || "未填写","intro");
  const save = element("button","保存备注","primary"); save.type="submit";
  const form = element("form",[field("优化项目",title),field("改动摘要",summary),
                               element("div",[save,indicator],"fields")],"notes-form");
  form.addEventListener("submit",async event => {
    event.preventDefault();
    save.disabled = true;
    try {
      await get("/api/notes/"+data.id,{method:"POST",headers:{"Content-Type":"application/json","X-CopTrans-Token":index.token},
      body:JSON.stringify({title:title.value,summary:summary.value})});
      index=await get("/api/index");
      current.textContent=summary.value.trim() || "未填写";
      indicator.textContent="已保存到本地归档";
    } catch (error) {indicator.textContent=error.message;}
    finally {save.disabled=false;}
  });
  return element("details",[element("summary","优化项目与改动摘要"),
    current,
    data.kind==="offline" && data.task==="multi" ? small("此备注随同一离线批次一起保存。") : null,form],"panel details-panel");
}

async function render() {
  if (!index) return;
  const version = ++routeVersion;
  if (replayCleanup) {replayCleanup(); replayCleanup=null;}
  const [key,query] = (location.hash.slice(1) || "history").split("?",2);
  const params = new URLSearchParams(query);
  const ids = name => [...new Set((params.get(name) || "").split(",").filter(Boolean))];
  const page = key.startsWith("run/") ? "history" : key==="compare-runs" ? "compare" : key==="paper-replays" ? "paper" : key;
  for (const anchor of document.querySelectorAll("#navigation a")) {
    if (anchor.dataset.page===page) anchor.setAttribute("aria-current","page");
    else anchor.removeAttribute("aria-current");
  }
  if (key.startsWith("run/")) await detailView(key.slice(4),version);
  else if (key==="paper") paperView(version,params.get("batch"),params.get("blade"));
  else if (key==="paper-replays") paperReplayView(version,params.get("batch"),params.get("case"));
  else if (key==="compare") compareView(version,ids("batches"),params.get("task"),params.get("kind"));
  else if (key==="compare-runs") compareRunsView(version,ids("runs"));
  else historyView();
}
refresh.addEventListener("click",()=>loadIndex(true));
window.addEventListener("hashchange",() => {window.scrollTo(0,0); render();});
loadIndex(false);

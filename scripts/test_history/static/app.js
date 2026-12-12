import {drawRoutePreview,mountReplay} from "/replay.js";

const STATUSES = {
  passed:"通过", failed:"失败", timed_out:"超时", cancelled:"取消",
  incomplete:"数据不足", running:"未结束", unrun:"未运行",
};
const KINDS = {closed_loop:"闭环联调",offline:"离线规划",unknown:"类型未记录"};
const TASKS = {single:"单车",double:"双车",multi:"多车",formation:"多车"};
function vehicleLabel(row) {
  return ({1:"单车",2:"双车",3:"三车",4:"四车"})[row.vehicle_count] ||
         (row.vehicle_count ? row.vehicle_count+" 辆车" : TASKS[row.task] || "车辆未记录");
}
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
const HIGHER_IS_BETTER = new Set(["body_gap_m","center_gap_m","clearance_m","clearance_lower_m"]);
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
function detailsLink(row, label = nameOf(row), paper) {
  const link = element("a",label);
  link.href = "#run/" + row.id + (paper ? "?"+new URLSearchParams({paper}) : "");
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
        [detailsLink(row),small(vehicleLabel(row) + " · " + (KINDS[row.kind] || KINDS.unknown))],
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

function paperCases(task = "multi", suite = "legacy") {
  return index.cases.filter(item => (item.task || "multi") === task && (item.suite || "legacy") === suite);
}

function versionName(batch) {
  return [batch.branch || "分支未记录",sha(batch.commit),
    batch.build_sha256 ? "构建 "+batch.build_sha256.slice(0,9) : null].filter(Boolean).join(" · ");
}
function versionLabel(batch) {
  const task = batch.suite === "v41" ? "V4.1 CTS" : batch.task === "double" ? "双车叶片" : "三车 CTS";
  return [KINDS[batch.kind] || KINDS.unknown,task,TRANSPORT_CONTROL[batch.transport_control],versionName(batch),
          dateLabel(batch.started_at),batch.total+"/"+paperCases(batch.task,batch.suite).length+" 用例"].filter(Boolean).join(" · ");
}
function ctsBatches(suite = "legacy") {
  return index.batches.filter(batch => batch.task !== "double" && (batch.suite || "legacy") === suite);
}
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
  const bladeBatches = index.batches.filter(batch => batch.task === "double");
  const bladeBatch = bladeBatches.find(batch => batch.id === bladeId);
  const study = bladeId === "history" || bladeBatch ? null : pairedBladeStudy(bladeId);
  const total = paperCases().length;
  const newSuite = element("a","V4.1 新场景","button");
  newSuite.href = "#paper?suite=v41";
  const headingNode = heading((total+paperCases("double").length)+" 个论文用例",
    "三车 CTS "+total+" 例 · 双车叶片 "+paperCases("double").length+" 例",element("div",[newSuite,replays],"fields"));
  const body = element("div","","section-stack");
  const blade = element("div",element("p","正在读取双车归档…","loading"),"section-stack");
  const hasStudy = Boolean(pairedBladeStudy());
  const bladePicker = select([
    ...(hasStudy ? [["study","配对版本对照"]] : []),["history","各用例最近联调"],
    ...bladeBatches.map(batch => [batch.id,versionLabel(batch)]),
  ],bladeBatch?.id || (study ? "study" : "history"));
  bladePicker.addEventListener("change",() => {
    const query = new URLSearchParams({blade:bladePicker.value});
    if (paperChoice) query.set("batch",paperChoice);
    location.hash = "#paper?"+query;
  });
  const bladeSection = element("section",[
    element("div",field("双车叶片测试批次 / 版本",bladePicker),"batch-picker"),blade,
  ],"section-stack");
  if (study) loadBladeStudy(study,blade,version);
  else loadBladeHistory(bladeBatch,blade,version);
  const options = batchOptions();
  if (!options.length) {
    view.replaceChildren(headingNode,element("div",[evaluationGuide(),bladeSection,
      empty("暂无三车论文用例批次。")],"section-stack"));
    return;
  }
  const requested = batchId || paperChoice;
  const latest = ctsBatches().filter(batch => batch.total === total);
  paperChoice = options.some(([id]) => id===requested) ? requested :
    (latest.find(batch => batch.branch && batch.branch !== "hybrid-joint-v3") || latest[0])?.id || options[0][0];
  const selection = select(options,paperChoice);
  const picker = element("div",[field("三车测试批次 / 版本",selection)],"batch-picker");
  view.replaceChildren(headingNode,element("div",[evaluationGuide(),picker,body,bladeSection],"section-stack"));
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
      if (batch.kind !== "unknown") {
        replays.href = "#paper-replays?batch=" + id;
        replays.hidden = false;
      }
      const source = element("details",[element("summary","批次元信息"),batchFacts(batch)],"panel details-panel");
      body.replaceChildren(...[...evaluationTables("multi",batch),evaluationCharts("multi",[batch]),source].filter(Boolean));
    } catch (error) {
      if (version===routeVersion && selectionVersion===local) body.replaceChildren(empty(error.message));
    }
  };
  selection.addEventListener("change",apply);
  apply();
}

function v41PaperView(version, batchId) {
  const batches = ctsBatches("v41");
  const options = batches.map(batch => [batch.id,versionLabel(batch)]);
  const back = element("a","旧论文用例","button");
  back.href = "#paper";
  const compare = element("a","版本对比","button");
  compare.href = "#compare?task=v41&kind=closed_loop";
  const header = heading("V4.1 新论文用例",
    "A、D、C 加障版与 F 山区 · 每张地图三条长路线",element("div",[back,compare],"fields"));
  if (!options.length) {
    view.replaceChildren(header,empty("暂无 V4.1 用例批次。"));
    return;
  }
  const selected = batches.find(batch => batch.id === batchId) || batches[0];
  const picker = select(options,selected.id);
  picker.addEventListener("change",() => {
    location.hash = "#paper?"+new URLSearchParams({suite:"v41",batch:picker.value});
  });
  const body = element("div",element("p","正在读取该批次…","loading"),"section-stack");
  view.replaceChildren(header,element("div",[element("div",field("V4.1 测试批次",picker),"batch-picker"),
    evaluationGuide(),body],"section-stack"));
  get("/api/batch/"+selected.id).then(batch => {
    if (version !== routeVersion) return;
    const facts = element("details",[element("summary","批次元信息"),batchFacts(batch)],"panel details-panel");
    body.replaceChildren(...[...evaluationTables("multi",batch),evaluationCharts("multi",[batch]),facts].filter(Boolean));
  }).catch(error => {
    if (version === routeVersion) body.replaceChildren(empty(error.message));
  });
}

function pairedBladeStudy(id) {
  const studies = new Map();
  for (const batch of index.batches) {
    if (batch.task !== "double" || !batch.comparison_id || !["joint-v3","latest"].includes(batch.comparison_role)) continue;
    if (!studies.has(batch.comparison_id)) studies.set(batch.comparison_id,{offline:{},closed_loop:{}});
    const phase = studies.get(batch.comparison_id)[batch.kind];
    if (phase && !phase[batch.comparison_role]) phase[batch.comparison_role] = batch;
  }
  if (studies.has(id)) return studies.get(id);
  const paired = kind => [...studies.values()].map(study => study[kind])
    .find(stage => stage["joint-v3"] && stage.latest);
  const offline = paired("offline"), closedLoop = paired("closed_loop");
  return offline || closedLoop ? {offline,closed_loop:closedLoop} : null;
}

async function loadBladeStudy(study, container, version) {
  try {
    const stages = await Promise.all(Object.values(study).filter(Boolean).map(stage =>
      Promise.all([stage["joint-v3"],stage.latest].filter(Boolean).map(batch => get("/api/batch/"+batch.id)))));
    if (version !== routeVersion) return;
    container.replaceChildren(...stages.flatMap(([base,current]) => evaluationTables("double",base,current)));
  } catch (error) {
    if (version === routeVersion) container.replaceChildren(empty("读取双车对照失败 · "+error.message));
  }
}

async function loadBladeHistory(batch, container, version) {
  try {
    let data;
    if (batch) {
      data = await get("/api/batch/"+batch.id);
    } else {
      const rows = paperCases("double").map(item => index.runs.find(row =>
        row.case_id === item.id && row.task === "double" && row.kind === "closed_loop" && row.joint_gui));
      const details = await Promise.all(rows.filter(Boolean).map(row => get("/api/metrics/"+row.id)));
      data = {kind:"closed_loop", label:"各用例最近联调", rows:Object.fromEntries(details.map(row => [row.case_id,row]))};
    }
    if (version === routeVersion) container.replaceChildren(...evaluationTables("double",data));
  } catch (error) {
    if (version === routeVersion) container.replaceChildren(empty(error.message));
  }
}

function paperReplayView(version, batchId, caseId) {
  const batch = index.batches.find(item => item.id === batchId);
  const back = element("a","用例指标","button");
  const blade = batch?.task === "double";
  back.href = blade ? "#paper?blade="+batch.id : batch ? "#paper?"+new URLSearchParams({
    batch:batch.id,suite:batch.suite || "legacy",
  }) : "#paper";
  if (!batch) {
    view.replaceChildren(heading("用例回放","",back),empty("当前目录找不到该归档批次。"));
    return;
  }
  const cases = paperCases(batch.task,batch.suite).filter(item => batch.members[item.id]);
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
      const transport = data.evaluation.transport;
      const stats = element("div",[
        metric("计划运输",measured(transport.plan_s,"s")),
        metric("模式序列",display(transport.mode_sequence,"未测")),
        data.kind === "closed_loop" ? metric("实测运输",measured(transport.execution_s,"s")) :
          metric("Prepare",measured(transport.prepare_s,"s")),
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
        duration.textContent = measured(data.evaluation.transport[data.kind === "closed_loop" ? "execution_s" : "plan_s"],"s",1);
        if (data.map && data.plan_model) return drawRoutePreview(canvas,data);
        duration.textContent = "预览未归档";
      }).catch(() => {duration.textContent = "预览读取失败";});
    }
  }
  view.replaceChildren(title,element("div",[player,gallery],"paper-replay-layout"));
  pick(cases.find(item => item.id === caseId) || cases[0]);
}

function compareView(version, requested, task, kind) {
  const blade = task === "double";
  const suite = task === "v41" || index.batches.find(batch => batch.id === requested[0])?.suite === "v41"
    ? "v41" : "legacy";
  const requestedKind = index.batches.find(batch => batch.id === requested[0])?.kind;
  const stage = (kind || requestedKind) === "closed_loop" ? "closed_loop" : "offline";
  const taskLinks = element("nav",[["三车 CTS","multi",!blade && suite === "legacy"],
    ["双车叶片","double",blade],["V4.1 CTS","v41",!blade && suite === "v41"]]
    .map(([label,type,active]) => {
      const link = element("a",label,"button");
      link.href = "#compare?"+new URLSearchParams({task:type,kind:stage});
      if (active) link.setAttribute("aria-current","page");
      return link;
    }),"subnav compare-tasks");
  taskLinks.setAttribute("aria-label","对比用例类型");
  const single = element("a","比较单轮记录","button");
  single.href = "#compare-runs";
  const head = heading("版本对比","选择相同用例的历史版本，核对条件后计算差值。",single);
  const controls = element("section",taskLinks,"panel panel-pad section-stack");
  const stageSelect = select([["offline","离线规划"],["closed_loop","Gazebo + RViz 闭环"]],stage);
  stageSelect.addEventListener("change",() =>
    location.hash = "#compare?"+new URLSearchParams({task:blade ? "double" : suite === "v41" ? "v41" : "multi",kind:stageSelect.value}));
  controls.append(element("div",field("测试类型",stageSelect),"batch-picker"));
  const body = element("div","","section-stack");
  view.replaceChildren(head,element("div",[controls,evaluationGuide(),body],"section-stack"));
  const pick = (blade ? index.batches.filter(batch => batch.task === "double") : ctsBatches(suite))
    .filter(batch => batch.kind === stage);
  const options = pick.map(batch => [batch.id,versionLabel(batch)]);
  if (pick.length<2) {
    body.replaceChildren(empty("至少需要两个可识别的论文批次或版本。"));
    return;
  }
  const selectionKey = (blade ? "double" : suite === "v41" ? "v41" : "multi")+"/"+stage;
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
    const full = pick.filter(batch => batch.total === paperCases(blade ? "double" : "multi",suite).length);
    const knownV3 = new Set(index.batches.filter(batch => batch.branch === "hybrid-joint-v3").map(batch => batch.commit));
    const baseline = full.find(batch => batch.commit && knownV3.has(batch.commit)) || full[1] || pick[1];
    const current = full.find(batch => batch.commit !== baseline.commit) || pick.find(batch => batch.id !== baseline.id);
    compareChoices = pair?.["joint-v3"] && pair.latest ? [pair["joint-v3"].id,pair.latest.id] : [baseline.id,current.id];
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
      const selectedTask = blade ? "double" : "multi";
      const comparisons = batches.slice(1).flatMap(batch => evaluationTables(selectedTask,base,batch));
      history.replaceState(null,"","#compare?"+new URLSearchParams({task:selectedTask,kind:stage,batches:compareChoices.join(",")}));
      body.replaceChildren(...[...comparisons,evaluationCharts(selectedTask,batches),...badges].filter(Boolean));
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
function checkedConditions(a,b,stage = "conditions") {
  if (!a || !b) return {ok:false, labels:["用例未覆盖"]};
  const labels = [], x = a[stage] || {}, y = b[stage] || {};
  let different = false;
  const required = x.kind==="single_planning" || y.kind==="single_planning" ?
    [...CHECKS,["grid_resolution_m","栅格分辨率"],["grid_origin","地图原点"]] : CHECKS;
  for (const [key,label] of [...required,["request_settings","请求限制"],["assembly","集结输入"]]) {
    if (x[key] == null || y[key] == null) {
      if (required.some(([field]) => field===key)) labels.push(label+"缺失");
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
const STAGE_FIELDS = [
  ["planner_s","规划耗时","s"],["plan_s","计划执行时间","s"],["execution_s","实际执行时间","s"],
  ["path_m","计划路径长度","m"],["switches","计划模式切换","次"],
  ["body_gap_m","最小车间净距","m"],["prepare_s","计划 Prepare","s"],
];
const TRANSPORT_FIELDS = [
  ["spacing_m","最大队形误差","m"],["clearance_m","实测环境净距","m"],
  ["clearance_lower_m","认证净距下界","m"],["first_certified_s","首条认证","s"],
];
const ACTUAL_FIELDS = new Set(["execution_s","body_gap_m","spacing_m","clearance_m"]);

function measured(value, unit, digits) {
  return Number.isFinite(value) ? number(value,unit,digits) : "未测";
}

function evaluationGuide() {
  return element("details",[
    element("summary","指标口径与联调测量"),
    element("ul",[
      "规划耗时按墙钟计，计划执行时间按轨迹时间轴计，实际执行时间按 Gazebo 仿真时钟计。",
      "集结计划以最后一辆车的排程结束为准，实际执行以所有车辆停稳挂接为准；路径长度和切换次数汇总各车。",
      "运输路径取货物中心，计划执行包括 Prepare 和 Hold。队形误差取所有车对中，实测中心距与预设中心距之差的最大绝对值。",
      "最小车间净距按实测车体轮廓计。旧集结记录标注 SAT 下界。环境净距和车间净距分别显示。",
      "成功率以通过、失败、超时的已判定用例为分母，取消、未结束、未测和未运行另计。实际执行时间仅统计完成的阶段。",
    ].map(line => element("li",line))),
    element("p",["补测时启动 Gazebo + RViz 联调。全部论文用例使用 ",element("code","bash test --all"),"。"]),
  ],"panel details-panel evaluation-guide");
}

function stageStatus(row, stage, key) {
  if (!row) return status("unrun");
  const record = row.evaluation?.[stage];
  if (record?.applicable === false) return small("不适用");
  return record?.[key] ? status(record[key]) : small("未测");
}

function stageRates(batch, cases, stage, key) {
  const counts = {};
  for (const {id} of cases) {
    const row = batch.rows[id];
    const state = row ? row.evaluation?.[stage]?.[key] || "missing" : "unrun";
    counts[state] = (counts[state] || 0) + 1;
  }
  const passed = counts.passed || 0;
  const total = passed + (counts.failed || 0) + (counts.timed_out || 0);
  const coverage = [
    ["failed","失败"],["timed_out","超时"],["cancelled","取消"],["running","未结束"],
    ["missing","未测"],["unrun","未运行"],
  ].filter(([state]) => counts[state]).map(([state,label]) => label+" "+counts[state]);
  const rate = total ? (100*passed/total).toFixed(1)+"%（"+passed+"/"+total+"）" : "未测";
  return [rate,...coverage].join(" · ");
}

function evaluationBasis(entry, key) {
  return key === "body_gap_m" ? entry?.body_gap_basis : key === "clearance_m" ? entry?.clearance_basis : null;
}

function evaluationResult(before, after, key, unit, match) {
  if (!Number.isFinite(before?.[key]) || !Number.isFinite(after?.[key])) return "missing";
  const evidence = ACTUAL_FIELDS.has(key) ? "execution_status" : "plan_status";
  if (!match.ok || before[evidence] !== "passed" || after[evidence] !== "passed" ||
      evaluationBasis(before,key) !== evaluationBasis(after,key)) return "excluded";
  const difference = after[key] - before[key];
  if (Math.abs(difference) < (unit==="次" ? 1 : unit==="m" ? .0005 : .005)) return "same";
  return (difference < 0) !== HIGHER_IS_BETTER.has(key) ? "improved" : "regressed";
}

function evaluationCell(before, after, key, unit, result, paired) {
  const digits = unit === "m" ? (key==="spacing_m" ? 6 : key==="path_m" ? 3 : 4) : unit==="次" ? 0 : 2;
  const value = entry => measured(entry?.[key],"",digits);
  const contents = [element("span",paired ? value(before)+" → "+value(after) : value(before),"tabular")];
  const basisLabel = [...new Set([evaluationBasis(before,key),evaluationBasis(after,key)].filter(Boolean))].join(" / ");
  if (basisLabel) contents.push(small(basisLabel));
  if (result === "same") contents.push(small("持平"));
  if (result === "improved" || result === "regressed") {
    const difference = after[key] - before[key];
    contents.push(element("small",(result==="improved" ? "改善 " : "回退 ") +
      (difference > 0 ? "+" : "") + measured(difference,unit,digits),"delta-"+result));
  }
  if (key === "switches" && (before?.mode_sequence != null || after?.mode_sequence != null)) {
    const modes = entry => entry?.mode_sequence === "" ? "静止" : display(entry?.mode_sequence,"未测");
    contents.push(small(paired ? modes(before)+" → "+modes(after) : modes(before)));
  }
  return contents;
}

function assemblyCars(before, after) {
  const sides = [before,after].filter(row => Object.keys(row?.evaluation?.assembly?.vehicles || {}).length);
  if (!sides.length) return null;
  return element("details",[
    element("summary","各车明细"),
    ...sides.map(row => element("div",[
      small(sha(row.commit)),
      ...Object.entries(row.evaluation.assembly.vehicles).map(([id,car]) => small(
        ["V"+id,measured(car.path_m,"m"),"计划 "+measured(car.plan_s,"s"),
         "挂接 "+measured(car.execution_s,"s"),"切换 "+measured(car.switches,"次")].join(" · "))),
    ])),
  ],"evaluation-cars");
}

function evaluationTables(task, base, target) {
  const stages = task === "double" ? ["transport"] : ["assembly","transport"];
  return stages.map(stage => evaluationTable(task,stage,base,target));
}

function evaluationTable(task, stage, base, target) {
  const paired = Boolean(target);
  const cases = paperCases(task,base.suite);
  const assembly = stage === "assembly";
  let fields = STAGE_FIELDS.map(([key,label,unit]) => [key,key==="path_m" && !assembly ? "货物中心路程" : label,unit]);
  if (!assembly) {
    fields = fields.concat(TRANSPORT_FIELDS.filter(([key]) => key !== "clearance_lower_m" || task === "double"));
  }
  const batchLine = batch => batch.id ? versionName(batch) : batch.label;
  const gui = [base,target].filter(Boolean).every(batch => Object.values(batch.rows).every(row => row.joint_gui === true));
  const descriptor = [base.kind === "closed_loop" && gui ? "Gazebo + RViz 闭环归档" : KINDS[base.kind],
    batchLine(base) + (paired ? " → "+batchLine(target) : "")].join(" · ");
  const rates = [base,target].filter(Boolean).map((batch,i) => element("p",
    [(paired ? (i ? "对比版" : "基线") : null),"规划成功率 "+stageRates(batch,cases,stage,"plan_status"),
     "执行成功率 "+stageRates(batch,cases,stage,"execution_status")].filter(Boolean).join(" · ")));
  const counts = fields.map(() => ({improved:0,regressed:0,same:0,missing:0,excluded:0}));
  const values = fields.map(() => []);
  let matched = 0;
  const rows = cases.map(item => {
    const x = base.rows[item.id], y = target?.rows[item.id];
    const before = x?.evaluation?.[stage], after = y?.evaluation?.[stage];
    const match = paired ? checkedConditions(x,y,assembly ? "assembly_conditions" : "conditions") : null;
    if (match?.ok) matched++;
    const state = key => [small(key === "plan_status" ? "规划" : "执行"),stageStatus(x,stage,key),
      paired ? " → " : null,paired ? stageStatus(y,stage,key) : null];
    const cells = fields.map(([key,,unit],i) => {
      const result = match ? evaluationResult(before,after,key,unit,match) : null;
      if (result) {
        counts[i][result]++;
        if (result !== "missing" && result !== "excluded") values[i].push([before[key],after[key]]);
      }
      return evaluationCell(before,after,key,unit,result,paired);
    });
    return [
      [element("strong",item.id),small(item.direction || item.area),
       x ? detailsLink(x,paired ? "基线记录" : "回放与归档") : null,
       y ? small(detailsLink(y,"对比记录")) : null,
       x && !base.id ? small(versionName(x)) : null,
       assembly ? assemblyCars(x,y) : null],
      [element("div",state("plan_status")),element("div",state("execution_status"))],
      ...cells,
      ...(match ? [match.ok ? element("span","条件匹配","cond-ok") : small(match.labels.join("、"))] : []),
    ];
  });
  const summary = paired ? element("details",[
    element("summary","改善、回退与缺失统计"),
    table(["指标","同条件均值","改善","回退","持平","未测","未比较"],
      fields.map(([,label,unit],i) => {
        const averages = values[i].length ? [0,1].map(side =>
          measured(values[i].reduce((sum,pair) => sum+pair[side],0)/values[i].length,unit,unit==="m" ? 4 : 2)).join(" → ") : "未测";
        return [label,averages,...Object.values(counts[i]).map(String)];
      }),"evaluation-totals"),
    element("p","未比较包括输入、指标口径或阶段结果无法配对的用例。","help"),
  ],"evaluation-summary") : null;
  const title = (base.suite === "v41" ? "V4.1 CTS" : task === "double" ? "双车叶片" : "三车 CTS")
    + (assembly ? " · 集结评价" : " · 运输评价");
  const replay = (target || base).id ? element("a","查看批次回放","button") : null;
  if (replay) replay.href = "#paper-replays?batch="+(target || base).id;
  return element("section",[
    element("div",[element("div",[element("h2",title),element("p",descriptor)]),replay],"panel-heading"),
    element("div",[...rates,paired ? small("可核对的同条件用例 "+matched+" / "+cases.length) : null,
      task==="double" ? element("p","双车以挂接状态启动，集结不适用。") : null],"evaluation-rates"),
    table(["论文用例 / 回放","阶段结果",...fields.map(([key,label,unit]) =>
      [label,small(key==="execution_s" ? "仿真 s" : unit)]),...(paired ? ["条件核对"] : [])],
      rows,"evaluation-table"),
    summary,
  ],"panel");
}

function evaluationCharts(task, batches) {
  const cases = paperCases(task,batches[0]?.suite);
  const colors = ["#207b70","#497ab2","#b56131","#78549b"];
  const charts = [["planner_s","运输规划耗时","s"],["execution_s","运输实际执行时间","仿真 s"],
    ["spacing_m","最大队形误差","m"],["clearance_m","实测环境净距","m"]].map(([key,label,unit]) => {
    const value = (batch,id) => batch.rows[id]?.evaluation.transport[key];
    const maximum = Math.max(0,...batches.flatMap(batch => cases.map(({id}) => value(batch,id)).filter(Number.isFinite)));
    if (!batches.some(batch => cases.some(({id}) => Number.isFinite(value(batch,id))))) return null;
    const legend = element("div",batches.map((batch,i) => {
      const swatch = element("i");
      swatch.style.setProperty("--swatch",colors[i]);
      return element("span",[swatch,sha(batch.commit)],"legend-chip");
    }),"chart-legend");
    return element("section",[
      element("h3",label+" ("+unit+")"),legend,
      element("div",cases.map(({id}) => element("div",[
        element("span",id,"mono"),
        element("div",batches.map((batch,i) => {
          const sample = value(batch,id);
          const bar = element("div","","chart-bar"+(Number.isFinite(sample) ? "" : " missing"));
          bar.style.setProperty("--swatch",colors[i]);
          bar.style.width = maximum && Number.isFinite(sample) ? 100*sample/maximum+"%" : "0%";
          return element("div",[element("div",bar,"chart-track"),
            element("span",measured(sample,"",unit==="m" ? 5 : 2),"chart-number mono")],"chart-line");
        }),"chart-values"),
      ],"chart-row")),"chart-rows"),
    ],"panel chart");
  }).filter(Boolean);
  return charts.length ? element("details",[element("summary","运输指标图表"),
    element("div",charts,"charts")],"panel details-panel") : null;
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

async function detailView(id,version,params) {
  const row = index.runs.find(item => item.id===id);
  const paperBlade = row?.task === "double" && paperCases("double").some(item => item.id === row.case_id);
  const back = element("a",params?.has("paper") || paperBlade || row?.paper_section ? "论文用例" : "返回开发历史","button");
  back.href = params?.has("paper") ? "#paper?"+new URLSearchParams(params.get("paper")) :
              row?.paper_section ? "#paper?"+new URLSearchParams({batch:row.paper_batch,section:row.paper_section}) :
              paperBlade ? "#paper" : "#history";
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
      ["场景",display(data.scenario)+" / "+display(data.variant)],["车辆",vehicleLabel(data)],
      ["分支",display(data.branch,"未记录")],["Commit",display(data.commit,"未记录")],
      ["开始",data.started_at],["结束",data.finished_at],["规划器",data.planner],["控制器",data.controller],
      ["运输控制",display(TRANSPORT_CONTROL[data.transport_control],"未记录")],
      ["速度配置",data.speed_profile],["地图哈希",data.map_sha256],["状态原因",data.reason],
      ["模式序列",data.metrics.mode_sequence],["实测记录",data.actual_count+" 条"],
      ["采样间隔",number(data.actual_period_s,"s",3)],
    ]),factList([["归档目录",data.path],...Object.entries(data.sources)],"source-list")],"panel details-panel");
    const notes = noteForm(data);
    const cars = Object.entries(data.evaluation?.assembly?.vehicles || {});
    const timing = cars.length ? element("section",[
      element("h2","集结发车与挂接"),
      element("p","各时刻从共用的集结起始时刻算起。首次运动包含原地转向，首次平移取里程计线速度首次达到 0.05 m/s 的时刻。","help"),
      table(["车辆","计划放行 (s)","首次运动 (s)","首次平移 (s)","实际挂接 (s)"],
        cars.map(([id,car])=>["V"+id,...[car.release_s,car.first_motion_s,car.first_translation_s,car.execution_s]
          .map(value=>measured(value,"",2))])),
    ],"panel panel-pad") : null;
    const metadata = element("div",[carArea,timing,values],"section-stack");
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

async function pairedReplay(version, groups, current, url, aliases, num, modes) {
  const back = element("a","返回结果表","button");
  back.href = url();
  const nav = element("div", [...groups.keys()].map(id=>{
    const link=element("a",id,"button");
    link.href=url(id);
    if(id===current)link.setAttribute("aria-current","page");
    return link;
  }),"fields");
  const grid=element("div",null,"pair-grid");
  const sync=element("div","加载回放…","panel panel-pad pair-sync");
  view.replaceChildren(heading(current+" · 双算法对比","按各自出发时刻对齐，先到达的一侧停在终点。",back),nav,sync,grid);
  window.scrollTo(0,0);
  let frame=0,last=0;
  const dispose=[];
  const play=button("同步播放",()=>frame ? pause() : start(),"primary");
  function pause(){
    cancelAnimationFrame(frame);
    frame=last=0;
    play.textContent="同步播放";
  }
  replayCleanup=()=>{pause();dispose.forEach(stop=>stop());};
  const entries=groups.get(current);
  const players=await Promise.all(entries.map(async ({row:r,run})=>{
    const plot=element("div"), state=element("div");
    const details=element("details",[element("summary","车辆状态与跟踪误差"),state]);
    const title=element("div",[element("h2",aliases[r.variant]||r.variant),
      run ? detailsLink(run,"单独查看",url(current).split("?")[1]) : null],"panel-heading");
    const card=element("section",[title,element("div",[
      ["规划 s",num(r.planning_s)],["计划 s",num(r.planned_s)],["实测 s",num(r.actual_s)],
      ["路径 m",num(r.path_m)],["停车",num(r.stop_events,0)],["换向",num(r.gear_changes,0)],
      ["换模",num(r.switches,0)],["调轮 s",num(r.prepare_s)]
    ].map(([k,v])=>element("div",[small(k),element("strong",v)])),"pair-stats"),
    element("p",modes(r),"muted"),plot,details],"panel pair-card");
    grid.append(card);
    if(!run){plot.append(empty(r.reason||"暂无回放"));return;}
    try {
      const data=await get("/api/run/"+run.id);
      if(version!==routeVersion)return;
      if(!data.plan_model && !data.plan_frames?.length && !data.actual_frames?.length){
        plot.append(empty(r.reason||"没有可播放的轨迹"));return;
      }
      dispose.push(mountReplay(plot,state,data,4));
      const slider=plot.querySelector('input[type="range"]');
      const origin=+slider.value;
      const end=Math.min(+slider.max-origin,Number.isFinite(r.actual_s)?r.actual_s:Infinity);
      if(end<=0)return;
      return {slider,origin,end};
    }catch(e){plot.append(empty(e.message));}
  }));
  if(version!==routeVersion)return;
  if(players.length!==2 || !players.every(Boolean)){
    sync.textContent="缺少成对轨迹，可单独查看已有记录。";
    return;
  }
  const time=element("input"), elapsed=element("output");
  time.type="range";time.step=".001";time.min=0;time.max=Math.max(...players.map(p=>p.end));
  time.setAttribute("aria-label","同步回放进度");
  const rate=select([.5,1,2,4,8].map(x=>[x,x+"×"]),4);
  rate.setAttribute("aria-label","同步播放速度");
  function seek(t){
    time.value=t;
    elapsed.textContent=num(+time.value)+" / "+num(+time.max)+" s";
    for(const {slider,origin,end} of players){
      slider.value=origin+Math.min(end,+time.value);
      slider.dispatchEvent(new Event("input"));
    }
  }
  function tick(now){
    if(last)seek(+time.value+(now-last)*rate.value/1000);
    last=now;
    if(+time.value>=+time.max-.0005)pause();
    else frame=requestAnimationFrame(tick);
  }
  function start(){
    if(+time.value>=+time.max-.0005)seek(0);
    play.textContent="暂停同步";
    frame=requestAnimationFrame(tick);
  }
  time.oninput=()=>{pause();seek(+time.value);};
  sync.replaceChildren(play,button("回到起点",()=>{pause();seek(0);}),rate,time,elapsed);
  grid.classList.add("paired");
  seek(0);
}

async function thesisView(version, params) {
  const sections = {single:"3.3.2　单车通行", assembly:"3.4.3　多车集结", planning:"3.6　协同运输规划", control:"第 4 章　协同控制"};
  const special = {"control-b":"基础跟踪","control-g":"同步换模","control-d":"构型与响应差异"};
  const aliases = {v3:"PPS · v3",v4:"JMPS · v4",v5:"MTCG · v5",full:"Full",lazy:"原集结调度",spatial_st:"空间优先＋时序调度",
                   baseline:"B0",sec:"SEC",sccc:"SCCC"};
  const states = {passed:"通过",failed:"失败",timed_out:"超时",launch_failed:"启动失败",cancelled:"已取消",
                  pending:"待运行",unsupported:"版本不支持",not_run:"未运行",running:"测量中",timeout:"超时",
                  no_solution:"未求得解",certification_failed:"认证未通过",safety_stop:"保护停止",
                  collision:"碰撞",terminal_error:"终态超差",infra_error:"设施异常"};
  const change = (key,value) => {params.set(key,value);location.hash = "#paper?"+params;};
  try {
    const data = await get("/api/thesis?"+new URLSearchParams({batch:params.get("batch")||""}));
    if (version !== routeVersion) return;
    if(data.v21){
      Object.assign(sections,{single:"3.3.4　单车窄道规划",assembly:"3.4.5　集结调度"},special);
      Object.assign(aliases,{lazy:"Lazy",spatial_st:"SpatialST"});
    }
    const study=data.unbounded;
    const mainSingle=data.study==="single_planner_upgrade";
    const section = data.single_budget_s || study ? "single" :
      Object.hasOwn(sections,params.get("section")) ? params.get("section") : "planning";
    const isControl=section.startsWith("control");
    if (section==="single") Object.assign(aliases,{v5:"单车规划 · v5"},data.single_labels);
    const previous = element("a","历史论文批次","button");
    previous.href = "#paper?suite=legacy";
    const budget=data.sensitivity;
    const title = study ? heading("单车规划 · 纯阿克曼不限求解时间",
      "原版与双向 Hybrid A* 各 18 次 · AOS 复用 8 秒主实验 · 任务时限均为 300 秒",previous) :
      mainSingle ? heading("单车规划 · 8 秒预算",
      "六张地图 · 每种方法每图三次离线规划 · Gazebo 以 B0 跟踪首条通过认证的参考",previous) :
      data.single_budget_s ? heading("单车规划 · "+data.single_budget_s+" 秒预算",
      "离线补充实验 · 六张地图 · 每种方法每图三次 · 计划时长与实际执行分开记录",previous) :
      heading("论文实验","固定地图、车辆起点和货物位姿",previous);
    const sectionRows = data.sections[section];
    if (!sectionRows) { view.replaceChildren(title,empty("当前归档目录还没有论文实验。"));return; }
    const offline = data.offline_baseline?.sections?.[section];
    const rows = offline?.length ? sectionRows.filter(row=>offline.some(old=>old.case===row.case &&
      old.variant===row.variant)) : sectionRows;
    const singleVersion = rows.find(row=>(row.variant==="v5" || row.variant==="aos") && !row.baseline)?.variant ??
      rows.find(row=>!row.baseline)?.variant;
    const displayed = section==="single" ? [...rows].sort((a,b)=>a.case.localeCompare(b.case) ||
      Number(b.variant===singleVersion)-Number(a.variant===singleVersion)) : rows;
    const choose = select(data.batches.map(id => [id,id]),data.batch);
    choose.onchange=()=>change("batch",choose.value);
    const tabs = Object.entries(sections).filter(([id])=>!(data.single_budget_s || study) || id==="single").map(([id,name])=>{
      const link=element("a",name,"button");const next=new URLSearchParams(params);next.set("section",id);
      link.href="#paper?"+next;if(id===section)link.setAttribute("aria-current","page");return link;
    });
    const counted = section==="single" && !data.v21 ? rows.filter(row=>row.variant===singleVersion) : rows;
    const status = counted.reduce((t,r)=>{
      for(const [key,n] of Object.entries(r.status_counts||{[r.status]:1})) t[key]=(t[key]||0)+n;
      return t;
    },{});
    const total=Object.values(status).reduce((a,b)=>a+b,0);
    const failed=["failed","timed_out","launch_failed","timeout","no_solution","certification_failed","safety_stop",
      "collision","terminal_error","infra_error"].reduce((n,s)=>n+(status[s]||0),0);
    const summary = element("div",[
      kpi("已通过",status.passed||0,total+" 个计划槽位"),kpi("已失败",failed,"含超时和设施异常"),
      kpi("未完成",(status.pending||0)+(status.running||0),"当前批次"),kpi("未执行／取消",(status.unsupported||0)+(status.not_run||0)+(status.cancelled||0),"详见各行结果")
    ],"kpis");
    const num = (v,n=2)=>Number.isFinite(v)?v.toFixed(n):"未测";
    const modes = row => Array.isArray(row.motion_labels) ? row.motion_labels.join(" → ") :
      /^A{2,}$/.test(row.mode_sequence) ? "全程 A（"+row.mode_sequence.length+" 段）" :
      /^[AOS]+$/.test(row.mode_sequence) ? [...row.mode_sequence].join(" → ") : row.mode_sequence || "未测";
    const reverse = (t,m) => element("div",[num(t),Number.isFinite(m)?small(num(m)+" m"):null]);
    const paired=data.single_upgrade && section==="single";
    const groups=new Map();
    const pairUrl=id=>{
      const q=new URLSearchParams(params);
      q.set("batch",data.batch);
      q.set("section","single");
      if(id)q.set("pair",id);else q.delete("pair");
      return "#paper?"+q;
    };
    const shown = displayed.map(r=>{
      const run = index.runs.find(item=>r.archive ? item.experiment_id===r.archive :
        item.paper_batch===data.batch && item.paper_section===section && item.case_id===r.case && item.paper_variant===r.variant);
      const method = (aliases[r.variant]||r.variant)+(r.four_mount_port?"（四挂点适配）":"");
      const outcome=states[r.status]||r.status;
      const coverage=data.v21 ? `${r.passed_n}/${r.planned_n} · ${outcome}` : outcome;
      const result = [r.case,method,coverage,num(r.planning_s),num(r.planned_s)];
      if(study && r.status==="no_solution"){
        result[3]=num(study.cases.find(c=>c.case===r.case)?.original_search,3);
      }
      if (budget && r.status==="no_solution") {
        const trial=budget.cases.find(c=>c.case===r.case)?.["extended_"+r.variant];
        if(trial) result[3]=num(trial.solve_wall_s,3);
      }
      if (section==="single") {
        const measured = {closed_loop:"Gazebo + RViz",headless:"Gazebo 实测",offline:"离线规划",archived:"历史归档"};
        result[1]=element("div",[method,measured[r.measurement]?small(measured[r.measurement]):null]);
        result[2]=element("span",result[2],"tabular");
        result[2].style.whiteSpace="nowrap";
        const execution=element("div",[num(r.actual_s),r.execution_status && r.execution_status!=="passed" ?
          small(states[r.execution_status] || r.execution_status) : Number.isFinite(r.metrics?.rmse_m)?
          small("位置 RMSE "+num(r.metrics.rmse_m,3)+" m"):null]);
        if(data.single_upgrade) {
          result.push(execution,num(r.path_m,2),num(r.first_certified_s),num(r.switches,0),num(r.gear_changes,0),
            num(r.stop_events,0),num(r.prepare_s),num(r.min_clearance_m,3),modes(r));
        } else result.push(execution,num(r.path_m,2),element("div",[num(r.forward_ackermann_m),
          Number.isFinite(r.forward_share_pct)?small(num(r.forward_share_pct,1)+"%"):null]),num(r.oblique_m),num(r.switches,0),num(r.prepare_s),modes(r),
          reverse(r.reverse_ackermann_s,r.reverse_ackermann_m),
          reverse(r.actual_reverse_ackermann_s,r.actual_reverse_ackermann_m),num(r.actual_longitudinal_reverse_m));
      }
      if (isControl) result.push(num(r.metrics?.planner_s));
      if (section==="planning") result.push(num(r.switches,0),num(r.reverse_ackermann_s));
      if (section==="assembly") {
        const ids=Object.keys(r.assignment||{}).sort((a,b)=>Number(a)-Number(b));
        const perCar=(values,digits,defaultValue)=>values && ids.length ?
          ids.map(id=>num(values[id]??defaultValue,digits)).join(" / "):"未测";
        result.push(perCar(r.delays,2),perCar(r.extensions,2,0),perCar(r.assignment,0),num(r.spatial_conflict_pairs,0));
      }
      if (isControl) result.push(num(r.actual_s),num(r.metrics?.rmse_m,3),
        num(r.max_pairwise_spacing_error_m,3),num(r.max_mount_error_m,3));
      if (section==="control-g") result.push(num(r.motion_start_skew_s,3),num(r.gate_extra_wait_s,3));
      if (section==="control-d") result.push(num(r.recovery_s,2),num(r.correction_peak_mps,4));
      const reason=r.reason==="HYBRID_ASTAR_OPEN_EMPTY"?"待扩展节点耗尽":r.reason||"";
      if (r.status!=="passed" && reason) result[2]=element("div",[result[2],small(reason)]);
      if(paired){
        if(!groups.has(r.case))groups.set(r.case,[]);
        groups.get(r.case).push({row:r,run});
      }else if (run) result[0]=element("div",[r.case,detailsLink(run,r.status==="passed"?"回放":"记录",
        section==="single"?params.toString():null)],"case-replay");
      return result;
    });
    const headers=["用例","算法","结果",isControl?"参考轨迹规划 (s)":"规划耗时 (s)","计划执行 (s)"];
    if(section==="single") {
      if(data.single_upgrade) headers.push("实际执行 (s)","路径 (m)","首条认证 (s)","换模 (次)","换向 (次)",
        "停车 (次)","调轮 (s)","采样净空 (m)","首条计划模式");
      else headers.push("实际执行 (s)","路径 (m)","前进 A (m)","O 平移 (m)","切换 (次)","Prepare (s)","计划运动模式","计划 A 倒车 (s)","实测 A 倒车 (s)","实测纵向后退 (m)");
    }
    if(isControl)headers.push("联调接收及认证 (s)");
    if(section==="planning")headers.push("切换次数","倒车 A (s)");
    if(section==="assembly")headers.push("推迟发车 (s)","行驶中让行增加 (s)","各车挂点","扫掠可能相交的车对数");
    if(isControl)headers.push("实际执行 (s)","位置 RMSE (m)","车间距最大偏差 (m)","最大挂点误差 (m)");
    if(section==="control-g")headers.push("起步时差 (s)","额外等待 (s)");
    if(section==="control-d")headers.push("构型恢复 (s)","峰值补偿 (m/s)");
    headers[0]="用例 / 回放";
    const explanations = {single:"规划耗时取计算机墙钟，实际执行取仿真时钟。前进 A 占比按车体中心平移里程计算，原地 S 的里程为零。切换统计相邻运动段的 A/O/S 变化。实测纵向后退累计 A 和 O 中里程计纵向速度低于 −0.02 m/s 的距离。A 倒车另列。",
      assembly:"每组两种调度共用起点、挂点、速度和碰撞约束。按车号依次列出发车等待、通过减速增加的行驶时间和所选挂点。扫掠可能相交的路径按行驶时序逐对认证。",
      planning:"离线、预挂接。三个规划器使用相同输入和完整车货包络认证。",
      control:"同一用例的三个控制器在 Gazebo 与 RViz 中执行同一条第 3.6 节轨迹。联调时单独计量接收及认证耗时，实际执行时间取仿真时钟。"};
    if(data.v21) Object.assign(explanations,{
      assembly:"Full、Lazy 和 SpatialST 共用起点、挂点、速度及碰撞约束。指标取通过运行的工况内中位数。",
      control:"三个控制器在同一 Gazebo 车体环境执行相同的认证参考，实际时长取仿真时间。",
      "control-b":"B0 分别执行四种参考，表中分开列出名义初态和偏差初态。",
      "control-g":"同步换模使用同一条参考，逐组改变第二辆车的模式完成延迟。",
      "control-d":"同一斜行参考下改变初始偏差或第二辆车的响应，其他车辆维持名义设置。"});
    if(data.single_upgrade) explanations.single="规划耗时取全部有效返回的中位数，含超时。路径、换模、中途停车、前后换向和调轮时间取通过认证的计划中位数。采样净空采用实体车身，独立连续认证另行检查。回放取首条通过认证的计划。";
    if(data.selection?.selected) {
      const winner=data.selection.selected, total=new Set(data.sections.planning.map(row=>row.case)).size;
      explanations.control+=" 本批次选用 "+(aliases[winner]||winner)+"，规划通过 "+data.selection.passed[winner]+"/"+total+" 例。";
    }
    const variants=[...new Set(rows.map(row=>row.variant))];
    const coverage=variants.map(v=>{
      const trials=rows.filter(row=>row.variant===v);
      const passed=trials.reduce((n,r)=>n+(r.passed_n??Number(r.status==="passed")),0);
      const scheduled=trials.reduce((n,r)=>n+(r.planned_n??1),0);
      return (aliases[v]||v)+"　"+passed+"/"+scheduled+" 通过";
    });
    const panel=element("section",[element("h2",sections[section]),element("p",explanations[section],"muted"),
                                  variants.length>1?element("p",coverage.join("　　")):null],"panel");
    if(mainSingle && data.batches.includes(data.batch+"/sensitivity")) {
      const more=element("a","查看 30 秒离线补充实验","button");
      more.href="#paper?"+new URLSearchParams({batch:data.batch+"/sensitivity",section:"single"});
      panel.append(more);
    }
    if(study){
      const link=element("a","查看原始主实验与闭环记录","button");
      link.href="#paper?"+new URLSearchParams({batch:study.main,section:"single"});
      const actual=r=>Number.isFinite(r.bi_actual)&&Number.isFinite(r.aos_actual)?
        r.bi_actual-r.aos_actual:null;
      const diff=x=>Number.isFinite(x)?(x>0?"+":"")+num(x):"未测";
      const replay=(caseId,variant,measured)=>{
        const archive=rows.find(r=>r.case===caseId && r.variant===variant)?.archive;
        const trial=measured ? archive && index.runs.find(item=>item.experiment_id===archive) :
          index.runs.find(item=>item.paper_batch===data.batch && item.paper_section==="single" &&
            item.case_id===caseId && item.paper_variant===variant);
        return trial?detailsLink(trial,variant==="aos"?"AOS":"纯 A",params.toString()):"未归档";
      };
      const links=(id,measured)=>element("div",[replay(id,"bidirectional_a",measured)," · ",replay(id,"aos",measured)]);
      const shorter=study.cases.filter(c=>actual(c)>0).length;
      const longer=study.cases.filter(c=>actual(c)<0).length;
      panel.append(element("h3","双向 Hybrid A* 与 AOS 的执行代价"),
        element("p","双向纯 A 与 AOS 均已通过的闭环中，AOS 用时更短 "+shorter+" 个，更长 "+longer+" 个。"),
        element("p","同一地图、起终位姿、车辆和约束。差值按双向纯 A 减 AOS 计算，正数表示纯 A 更慢。换向统计前进与倒车之间的切换。"),
        table(["工况","地图","规划回放","闭环回放","原版通过","双向通过","纯 A 换向","纯 A 计划 (s)","AOS 计划 (s)","计划差 (s)","纯 A 实测 (s)","AOS 实测 (s)","实测差 (s)"],
          study.cases.map(c=>[c.label,c.case,links(c.case,false),links(c.case,true),c.original_n+"/3",c.bi_n+"/3",String(c.bi_changes),num(c.bi_plan),
            num(c.aos_plan),diff(c.delta_s),num(c.bi_actual),num(c.aos_actual),diff(actual(c))]),"paper-replays"),
        element("p","S02 出位 · 固定首段横移的两端位姿，O 模式含准备耗时 "+num(study.bound.oblique_including_prepare_s)+
          " s。由车位余量与换向要求推得，纯 A 需要超过 "+num(study.bound.strict_lower_bound_s)+" s。该下界仅适用于此局部动作。"),
        element("p","两组纯 A 取消求解时限。AOS 沿用主实验，规划耗时只作记录。计划时长取三次中位数，闭环取首条认证参考，用同一 B0 控制器各执行一次。","help"),link);
    }
    if(budget && section==="single"){
      const jump=element("a","查看 8 秒主实验和闭环回放","button");
      jump.href="#paper?"+new URLSearchParams({batch:budget.baseline,section:"single"});
      const fine=budget.totals.fine_hybrid_astar_a;
      const count=r=>r.passed+"/"+r.n;
      const seconds=r=>num(r.solve_wall_s,3);
      panel.append(element("h3","Hybrid A* · 8 秒与 30 秒对照"),
        element("p","原分辨率下两组使用同一求解程序和相同输入。两种方法共 "+budget.identical+
          " 条认证轨迹逐轮一致。另将 Hybrid A* 步长从 20 cm 缩短到 10 cm，位置和航向间隔减半。细分组通过 "+
          count(fine)+" 次，独立于上方统计。"),
        table(["工况","地图","8 秒通过","30 秒通过","原扩展数","耗时 (s) · 8 → 30","细分通过","细分扩展数","细分耗时 (s)"],
          budget.cases.map(row=>{
            const m=row.main_hybrid_astar_a,t=row.extended_hybrid_astar_a,f=row.fine_hybrid_astar_a;
            return [row.label,row.case,count(m),count(t),String(t.expansions),seconds(m)+" → "+seconds(t),
              count(f),String(f.expansions),seconds(f)];
          })),
        element("p","表内耗时取三次原生求解的中位数，含未求得解的运行。待扩展节点耗尽仅说明当前离散搜索结束。","help"),jump,
        element("h3","局部对位 · 保持动作起终位姿"),
        table(["工况","位置","AOS 的局部动作","纯 A 所需行程下界 (m)"],budget.endpoints.map(p=>[
          p.label,p.endpoint==="start"?"起点":"终点",p.mode==="O"?"横移 "+num(p.lateral_m,4)+" m":
            "原地转向 "+num(p.rotation_deg)+"°",num(p.minimum_a_travel_m,3)])),
        element("p","下界由最小转弯半径推得，允许前后换向。全程规划可另选中间位姿。","help"));
    }
    const comparisons={single:variants.filter(v=>v!==singleVersion).map(v=>[singleVersion,v]),
      assembly:data.v21?[["spatial_st","full"],["lazy","full"],["spatial_st","lazy"]]:[["spatial_st","lazy"]],
      planning:[["v5","v4"],["v5","v3"],["v4","v3"]],
      control:[["sccc","baseline"],["sec","baseline"],["sccc","sec"]],
      "control-g":[["sec","baseline"],["sccc","sec"]],"control-d":[["sccc","sec"],["sccc","baseline"]]};
    if(study) comparisons.single=[["aos","bidirectional_a"],["bidirectional_a","hybrid_astar_a"],["aos","hybrid_astar_a"]];
    if(offline?.length) {
      const fmt = (a,b,digits=2) => Number.isFinite(a) && Number.isFinite(b) ?
        num(a,digits)+" → "+num(b,digits) : "未测";
      const columns=["用例","算法","结果（旧 → 新）","规划耗时 (s)","计划执行 (s)"];
      if(section==="planning")columns.push("模式切换 (次)");
      const values=offline.map(old=>{
        const current=rows.find(row=>row.case===old.case && row.variant===old.variant);
        const outcome=row=>states[row?.status]||row?.status||"未测";
        const cells=[old.case,aliases[old.variant]||old.variant,outcome(old)+" → "+outcome(current),
          fmt(old.planning_s,current?.planning_s),fmt(old.planned_s,current?.planned_s)];
        if(section==="planning")cells.push(fmt(old.switches,current?.switches,0));
        return cells;
      });
      panel.append(element("h3","同输入离线回归"),
        element("p","基线 "+data.offline_baseline.build.slice(0,12)+" → 当前 "+data.build.slice(0,12),"muted"),
        table(columns,values));
    } else if(comparisons[section]?.length){
      const choices=comparisons[section];
      const [newer,old]=choices.find(pair=>pair.join("_vs_")===params.get("pair"))||choices[0];
      const selector=select(choices.map(pair=>[pair.join("_vs_"),pair.map(v=>aliases[v]||v).join(" 对比 ")]),
        [newer,old].join("_vs_"));
      selector.onchange=()=>change("pair",selector.value);
      const fields=isControl?[["实际执行 (s)","actual_s"],["跟踪位置 RMSE (m)","rmse_m"],
        ["最大挂点误差 (m)","max_mount_error_m"],["车间距最大偏差 (m)","max_pairwise_spacing_error_m"]]:
        [["规划耗时 (s)","planning_s"],["计划执行时间 (s)","planned_s"]];
      if(study && newer==="aos") fields.shift();
      if(section==="planning")fields.push(["模式切换次数","switches"],["倒车 A (s)","reverse_ackermann_s"]);
      if(section==="control-g")fields.push(["实测起步时差 (s)","motion_start_skew_s"]);
      if(section==="control-d")fields.push(["构型恢复时间 (s)","recovery_s"]);
      const singleActual = new Set(["actual_s","actual_reverse_ackermann_s","actual_reverse_ackermann_m","actual_longitudinal_reverse_m"]);
      if(section==="single")fields.push(["实际执行 (s)","actual_s"],["计划路径 (m)","path_m"],["前进 A 占比 (%)","forward_share_pct"],["O 平移 (m)","oblique_m"],
        ["计划模式切换 (次)","switches"],["同向 A→A 停车 (次)","same_gear_a_stops"],
        ["同向 A→A 准备 (s)","same_gear_a_prepare_s"],["计划 Prepare (s)","prepare_s"],
        ["计划 A 倒车 (s)","reverse_ackermann_s"],["计划 A 倒车 (m)","reverse_ackermann_m"],
        ["实测 A 倒车 (s)","actual_reverse_ackermann_s"],["实测 A 倒车 (m)","actual_reverse_ackermann_m"],
        ["计划纵向后退 (m)","longitudinal_reverse_m"],["实测纵向后退 (m)","actual_longitudinal_reverse_m"]);
      if(data.single_upgrade && section==="single") {
        fields.splice(2,fields.length,["首条认证 (s)","first_certified_s"],["计划路径 (m)","path_m"],
          ["计划前后换向 (次)","gear_changes"],["计划中途停车 (次)","stop_events"],["计划调轮 (s)","prepare_s"]);
        if(mainSingle) fields.splice(2,0,["实际执行 (s)","actual_s"]);
      }
      const pairs = rows.filter(r=>r.variant===newer).map(current=>{
        const base=rows.find(r=>r.case===current.case && r.variant===old);
        const match=section==="single" && !data.v21?checkedConditions(current,base):{ok:true,labels:[]};
        const comparableExecution=match.ok && base?.measurement==="closed_loop" &&
          current.measurement==="closed_loop" && same(base.execution_conditions,current.execution_conditions)
          || data.v21 && base?.measurement==="headless" && current.measurement==="headless"
          && base.execution_status==="passed" && current.execution_status==="passed";
        return {current,base,match,comparableExecution};
      });
      const changes=fields.map(([label,key])=>{
        let up=0,down=0,same=0,missing=0;
        const regressions=[];
        for(const {current,base,match,comparableExecution} of pairs){
          const allEngineering=data.v21 && section==="control" ? rows.filter(r=>r.case===current.case && r.status==="passed").length===3 : true;
          const comparable=match.ok && allEngineering && (section!=="single" || !singleActual.has(key) || comparableExecution);
          const before=base?.[key]??base?.metrics?.[key], after=current[key]??current.metrics?.[key];
          if(!comparable || base?.status!=="passed" || current.status!=="passed" || !Number.isFinite(before) || !Number.isFinite(after)){missing++;continue;}
          const delta=after-before, digits=key==="switches"?0:key.endsWith("_m")?3:2;
          if(Math.abs(delta)<.5*10**(-digits))same++;else if(key==="forward_share_pct" ? delta>0 : delta<0)up++;
          else {down++;regressions.push(current.case+" "+(delta>0?"+":"")+num(delta,digits));}
        }
        return [label,String(up),String(down),String(same),String(missing),regressions.join("，")||"—"];
      });
      panel.append(element("h3","同用例比较"),choices.length>1?field("比较算法",selector):element("p",(aliases[newer]||newer)+" 对比 "+(aliases[old]||old)),
        table(["指标","改善","回退","持平","未能对比","回退用例和差值"],changes));
      if(section==="single" && !data.single_upgrade) {
        const values = pairs.map(({current,base,match,comparableExecution})=>{
          const comparison = study && newer==="aos" ? "同输入，求解时限不同" : match.ok ? (comparableExecution ? "规划与实测条件一致" :
            base?.measurement==="closed_loop" && current.measurement==="closed_loop" ?
              "规划条件一致，执行配置有差异" : "规划条件一致") : match.labels.join("、");
          return [current.case,comparison,
            ...[["forward_share_pct",1],["oblique_m",2],["switches",0],["same_gear_a_stops",0],["same_gear_a_prepare_s",2],["longitudinal_reverse_m",2],["actual_longitudinal_reverse_m",2],["planned_s",2],["actual_s",2]].map(([key,digits])=>{
              if(!match.ok || (singleActual.has(key) && !comparableExecution) ||
                 current.status!=="passed" || base?.status!=="passed" || !Number.isFinite(current[key]) ||
                 !Number.isFinite(base[key]))return "—";
              return num(base[key],digits)+" → "+num(current[key],digits);
            })];
        });
        panel.append(table(["用例","条件核对","前进 A (%)","O 平移 (m)","切换 (次)","同向 A→A 停车 (次)","相应准备 (s)","计划纵向后退 (m)","实测纵向后退 (m)","计划执行 (s)","实际执行 (s)"],values));
      }
    }
    if(section==="assembly" && data.field_runs?.length){
      const fieldRows=data.field_runs.map(r=>{
        const ordered=Object.entries(r.timings).sort(([a],[b])=>Number(a)-Number(b)).map(([,t])=>t);
        const times=key=>ordered.map(t=>num(t[key])).join(" / ");
        const replay=(archive,label)=>{
          const run=index.runs.find(item=>item.experiment_id===archive);
          return run?detailsLink(run,label):archive;
        };
        return [r.case,aliases[r.strategy]||r.strategy,states[r.status]||r.status,times("scheduled_release_s"),
          times("first_motion_s"),times("first_translation_s"),times("docked_s"),
          [replay(r.archive,"本次实测"),small(replay(r.source_run,"原现场记录"))]];
      });
      panel.append(element("h3","现场用例的实际发车与挂接"),
        element("p","按车号列出 Gazebo 读数。复测匹配本批次构建、地图、起终点、车位和集结配置。原现场记录保留当时的地图。","help"),
        table(["用例","调度","结果","计划放行 (s)","首次运动 (s)","首次平移 (s)","实际挂接 (s)","回放"],fieldRows));
    }
    if(comparisons[section]?.length)panel.append(element("h3","逐用例结果与回放"));
    const current=params.get("pair");
    if(paired && groups.has(current)){
      await pairedReplay(version,groups,current,pairUrl,aliases,num,modes);
      return;
    }
    const results=table(headers,shown,"paper-results");
    if(paired){
      results.classList.add("paired-results");
      const trs=results.querySelectorAll("tbody tr");
      let i=0;
      for(const [id,items] of groups){
        const cell=trs[i].cells[0];
        const link=element("a",[id,element("span","对比回放")],"pair-link");
        link.href=pairUrl(id);
        cell.replaceChildren(link);
        cell.rowSpan=items.length;
        for(let j=1;j<items.length;j++)trs[i+j].cells[0].remove();
        i+=items.length;
      }
    }
    panel.append(results);
    view.replaceChildren(title,element("div",[choose,...tabs],"fields"),summary,panel);
  } catch(error) {if(version===routeVersion)view.replaceChildren(empty(error.message));}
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
  view.closest(".workspace").classList.toggle("paper-wide",key==="paper");
  if (key.startsWith("run/")) await detailView(key.slice(4),version,params);
  else if (key==="paper") {
    const batch = params.get("batch");
    if (!params.get("suite") && !params.get("blade") && (!batch || !index.batches.some(item=>item.id===batch))) {
      await thesisView(version,params);return;
    }
    const v41 = params.get("suite") === "v41" || index.batches.find(item => item.id === batch)?.suite === "v41";
    if (v41) v41PaperView(version,batch);
    else paperView(version,batch,params.get("blade"));
  }
  else if (key==="paper-replays") paperReplayView(version,params.get("batch"),params.get("case"));
  else if (key==="compare") compareView(version,ids("batches"),params.get("task"),params.get("kind"));
  else if (key==="compare-runs") compareRunsView(version,ids("runs"));
  else historyView();
}
refresh.addEventListener("click",()=>loadIndex(true));
window.addEventListener("hashchange",() => {window.scrollTo(0,0); render();});
loadIndex(false);

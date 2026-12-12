const PALETTE = ["#157b65", "#bd552f", "#396bb7", "#7542a8"];
const finite = Number.isFinite;
const clamp = (n, lo, hi) => Math.max(lo, Math.min(hi, n));

function el(tag, text = "", className = "") {
  const node = document.createElement(tag);
  node.textContent = text;
  node.className = className;
  return node;
}
function button(text, callback, className = "") {
  const node = el("button", text, className);
  node.type = "button";
  node.addEventListener("click", callback);
  return node;
}
function combo(values, label) {
  const node = el("select");
  node.setAttribute("aria-label", label);
  for (const [value, name] of values) {
    const option = el("option", name);
    option.value = value;
    node.append(option);
  }
  return node;
}
function toggle(text, checked, changed, disabled = false) {
  const label = el("label", "", "toggle");
  const input = el("input");
  input.type = "checkbox";
  input.checked = checked;
  input.disabled = disabled;
  input.addEventListener("change", () => changed(input.checked));
  label.append(input, text);
  return label;
}

function blend(a, b, u) { return a + (b - a) * u; }
function angle(a, b, u) {
  const d = b - a;
  return a + Math.atan2(Math.sin(d), Math.cos(d)) * u;
}
function move(pose, x, y) {
  const [px, py, yaw] = pose, c = Math.cos(yaw), s = Math.sin(yaw);
  return [px + c*x - s*y, py + s*x + c*y, yaw];
}

function mapLocal([ox, oy, yaw]) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return ([x,y]) => [c*(x-ox)+s*(y-oy), -s*(x-ox)+c*(y-oy)];
}

function rampAt(u, width) {
  const z = Math.min(u, 1-u);
  if (!width) {
    const p = z*z*z*(10+z*(-15+6*z));
    return [u <= .5 ? p : 1-p, 30*u*u*(1-u)*(1-u)];
  }
  const peak = 1/(1-width);
  if (u > width && u < 1-width) return [(u-.5*width)*peak, peak];
  const v = z/width, p = width*peak*v*v*v*(1-.5*v);
  return [u <= .5 ? p : 1-p, peak*v*v*(3-2*v)];
}

function stationAt(u, width) {
  const fast = rampAt(clamp(u, 0, 1), width);
  if (width > 0 && width < .125) {
    const slow = rampAt(u, .125);
    return fast.map((value, i) => .875*value + .125*slow[i]);
  }
  return fast;
}

function poly(coefficients, s) {
  const values = coefficients.slice();
  for (let n = values.length - 1; n > 0; --n) {
    for (let i = 0; i < n; ++i) values[i] = blend(values[i], values[i+1], s);
  }
  return values[0];
}

export async function drawRoutePreview(canvas, data) {
  const map = data.map, phases = data.plan_model.phases;
  const image = new Image();
  image.src = "/api/map/" + data.id;
  await image.decode();
  const ctx = canvas.getContext("2d");
  const extentX = map.width*map.resolution, extentY = map.height*map.resolution;
  const scale = Math.min((canvas.width-12)/extentX, (canvas.height-12)/extentY);
  const w = extentX*scale, h = extentY*scale;
  const left = (canvas.width-w)/2, top = (canvas.height-h)/2;
  const local = mapLocal(map.origin);
  const point = pose => {
    const [x,y] = local(pose);
    return [left+x*scale, top+h-y*scale];
  };
  const dot = (pose, color, radius) => {
    if (!pose) return;
    ctx.beginPath();
    ctx.arc(...point(pose),radius,0,Math.PI*2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = "white";
    ctx.lineWidth = 1.5;
    ctx.stroke();
  };
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(image,left,top,w,h);
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  const spins = [];
  for (const phase of phases) {
    if (phase.kind !== "motion") continue;
    if (phase.mode === "S") {
      spins.push(phase.pieces[0].map(axis => axis[0]));
      continue;
    }
    ctx.beginPath();
    ctx.moveTo(...point(phase.pieces[0].map(axis => axis[0])));
    for (const [xs,ys] of phase.pieces) {
      for (let i = 1; i <= 12; i++) ctx.lineTo(...point([poly(xs,i/12),poly(ys,i/12)]));
    }
    ctx.strokeStyle = "white";
    ctx.lineWidth = 5;
    ctx.stroke();
    ctx.strokeStyle = phase.mode === "O" ? "#b84f22" : "#176da5";
    ctx.lineWidth = 3;
    ctx.stroke();
  }
  for (const pose of spins) dot(pose,"#7847ad",4.5);
  dot(data.conditions.start,"#087759",6);
  dot(data.conditions.goal,"#a33338",6);
}

function difference(coefficients) {
  return coefficients.slice(1).map((v, i) => (coefficients.length-1)*(v-coefficients[i]));
}

function phaseAt(model, phase, time) {
  const [station, rate] = stationAt(clamp(time/phase.duration, 0, 1), phase.ramp);
  const count = phase.pieces.length, position = clamp(station, 0, 1)*count;
  const index = Math.min(count-1, Math.floor(position)), u = position-index;
  const p = phase.pieces[index];
  const q = p.map(axis => poly(axis, u));
  const jets = p.map(difference);
  const [dx, dy, turn] = jets.map(axis => poly(axis, u)*count);
  const [ax, ay, turn2] = jets.map(axis => poly(difference(axis), u)*count*count);
  const clock = rate/phase.duration;
  const poses = {}, modes = {}, twist = {};
  for (let i = 0; i < model.ids.length; ++i) {
    const id = model.ids[i];
    const [x, y] = move(q, ...model.mounts[i].slice(0, 2));
    const rx = x-q[0], ry = y-q[1], vx = dx-turn*ry, vy = dy+turn*rx;
    let yaw = phase.heading0[i];
    let command = [0, 0, 0];
    if (phase.kind === "motion" && phase.mode === "A") {
      const g = phase.gear[i];
      const speed = Math.hypot(vx, vy);
      const yawRate = speed > 1e-10 ? (vx*(ay+turn2*rx-turn*turn*ry) -
                                      vy*(ax-turn2*ry-turn*turn*rx))/(speed*speed) : 0;
      yaw = Math.atan2(g*vy, g*vx);
      command = [g*speed*clock, 0, yawRate*clock];
    } else if (phase.kind === "motion" && phase.mode === "O") {
      const c = Math.cos(yaw), s = Math.sin(yaw);
      command = [(c*vx+s*vy)*clock, (-s*vx+c*vy)*clock, 0];
    } else if (phase.kind === "motion" && phase.mode === "S") {
      const change = phase.heading1[i] - yaw;
      yaw += change*station;
      command = [0, 0, change*clock];
    }
    poses[id] = [x, y, yaw];
    modes[id] = phase.mode;
    twist[id] = command;
  }
  return {poses, modes, odom: twist, cargo: model.ids.length > 1 ? q : null, kind: phase.kind};
}

// Only the display is sampled. The reference model and archived measures remain separate.
export function analyticPlan(model) {
  const frames = [], changes = [], ackermannStops = [], reversals = [], spins = [];
  let start = 0, previous = null, lastAckermannGear = null;
  for (const phase of model.phases) {
    const steps = Math.max(1, Math.ceil(phase.duration/Math.max(.10, model.duration/10000)));
    const entry = phaseAt(model, phase, 0);
    if (phase.kind === "motion") {
      if (previous && previous !== phase.mode) {
        for (const id of model.ids) changes.push({t: start, vehicle: id, mode: phase.mode, pose: entry.poses[id]});
      }
      if (model.ids.length === 1 && phase.mode === "A" && lastAckermannGear !== null) {
        const id = model.ids[0];
        const marks = phase.gear[0] === lastAckermannGear ? ackermannStops : reversals;
        marks.push({t:start, vehicle:id, pose:entry.poses[id]});
      }
      if (model.ids.length === 1 && phase.mode === "S") {
        const id = model.ids[0];
        spins.push({t:start, vehicle:id, pose:entry.poses[id]});
      }
      previous = phase.mode;
      lastAckermannGear = phase.mode === "A" ? phase.gear[0] : null;
    }
    for (let i = 0; i < steps; ++i) {
      const local = phase.duration*i/steps;
      frames.push({t: start+local, ...(i ? phaseAt(model, phase, local) : entry)});
    }
    start += phase.duration;
  }
  const phase = model.phases.at(-1);
  frames.push({t: start, ...phaseAt(model, phase, phase.duration)});
  return {frames, changes, ackermannStops, reversals, spins};
}

function firstAfter(frames, t) {
  let lo = 0, hi = frames.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (frames[mid].t <= t) lo = mid+1;
    else hi = mid;
  }
  return lo;
}

export function sampleFrames(rows, t, gaps = []) {
  if (!rows.length || t < rows[0].t-1e-8 || t > rows.at(-1).t+1e-8) return null;
  const i = firstAfter(rows, t);
  const a = rows[Math.max(0,i-1)], b = rows[i];
  if (!b || Math.abs(t-a.t) < 1e-8) return a;
  if (gaps.some(([start,end]) => t > start && t < end)) return null;
  const fraction = (t-a.t)/(b.t-a.t);
  const pose = (x,y) => [blend(x[0],y[0],fraction), blend(x[1],y[1],fraction), angle(x[2],y[2],fraction)];
  const poses = {};
  for (const id of Object.keys(a.poses)) {
    if (a.poses[id] && b.poses[id]) poses[id] = pose(a.poses[id],b.poses[id]);
  }
  return {...a, t, poses, cargo: a.cargo && b.cargo ? pose(a.cargo,b.cargo) : null,
          interpolated: true, sourceTime: a.t};
}

function archivedPlanChanges(rows) {
  const marks = [], prev = {};
  for (const row of rows) {
    for (const [id, mode] of Object.entries(row.modes || {})) {
      if (mode && prev[id] && prev[id] !== mode && row.poses[id]) {
        marks.push({t:row.t, vehicle:id, mode, pose:row.poses[id]});
      }
      if (mode) prev[id] = mode;
    }
  }
  return marks;
}

function assemblyPlan(tracks, reference) {
  const timed = tracks.map(({id,delay,model})=>({id,delay,car:model.ids[0],...analyticPlan(model)}));
  const end = Math.max(...timed.map(track=>track.delay+track.frames.at(-1).t));
  const steps = Math.max(1,Math.min(10000,Math.ceil(end/.1)));
  const frames = [], changes = [];
  for(const track of timed)
    changes.push(...track.changes.map(marker=>({...marker,t:track.delay+marker.t,vehicle:track.id})));
  for(let step=0;step<=steps;step++) {
    const t=end*step/steps, poses={}, modes={}, odom={};
    for(const track of timed) {
      const elapsed=t-track.delay, last=track.frames.at(-1).t;
      const sample=sampleFrames(track.frames,clamp(elapsed,0,last));
      poses[track.id]=sample.poses[track.car];
      modes[track.id]=sample.modes[track.car];
      odom[track.id]=elapsed<0 || elapsed>=last ? [0,0,0] : sample.odom[track.car];
    }
    frames.push({t,poses,modes,odom,cargo:reference});
  }
  return {frames,changes};
}

export function mountReplay(container, vehiclePanel, data, initialRate = 1) {
  const native = data.plan_model ? analyticPlan(data.plan_model) :
                 data.assembly_models?.length ? assemblyPlan(data.assembly_models,data.assembly_reference) : null;
  const predicted = native?.frames ?? data.plan_frames;
  const planChanges = native?.changes ?? archivedPlanChanges(predicted);
  const ackermannStops = native?.ackermannStops || [];
  const actual = data.actual_frames;
  const hasPlan = !!predicted.length, hasActual = !!actual.length;
  const both = hasPlan && hasActual;
  const modesMeasured = actual.some(row => Object.values(row.modes || {}).some(Boolean));
  const aligned = both && finite(data.release_s);
  const gapList = data.gaps;
  const solo = data.plan_model?.ids?.length === 1;
  const plannedModes = new Set(data.plan_model?.phases.filter(p=>p.kind==="motion").map(p=>p.mode));
  const plannedReversals = native?.reversals || [];
  const plannedSpins = native?.spins || [];
  const measuredEvents = !aligned || !solo ? [] : (data.actual_single_events || []).map(event=>{
    const sample = sampleFrames(actual,event.begin_s+data.release_s,gapList);
    const vehicle = data.plan_model.ids[0];
    return {vehicle, pose:sample?.poses[vehicle], ...event};
  }).filter(event=>event.pose);
  const measuredStops = measuredEvents.filter(e=>e.event==="stop");
  const measuredReversals = measuredEvents.filter(e=>e.event==="gear_reversal");
  let clock = hasActual ? "actual" : "plan";
  let platformOffset = 0;
  let lo = 0, hi = 0, now = 0, playing = false, rate = initialRate, tick = null, request = 0;
  let planVisible = hasPlan, actualVisible = hasActual, tails = true, names = true, switches = true;
  const ids = [...new Set([...predicted.flatMap(row => Object.keys(row.poses)),
                           ...actual.flatMap(row => Object.keys(row.poses))])].sort();
  const vehicles = new Set(ids);
  let active = ids[0];
  const canvas = el("canvas");
  canvas.setAttribute("aria-label", "车辆、货物、归档地图和轨迹");
  const ctx = canvas.getContext("2d");
  const pane = el("div", "", "map-box");
  const tools = el("div", "", "map-tools");
  pane.append(canvas,tools);
  const map = data.map, image = new Image();
  let zoom = 1, panX = 0, panY = 0, pointer = null;
  let scale = 1, left = 0, top = 0, width = 0, height = 0;
  const origin = map?.origin || [0,0,0];
  const local = mapLocal(origin);
  let minX = 0, minY = 0;
  let extentX = map ? map.width*map.resolution : data.scene_size?.[0];
  let extentY = map ? map.height*map.resolution : data.scene_size?.[1];
  if (!extentX || !extentY) {
    const points = [...predicted, ...actual].flatMap(row => Object.values(row.poses).filter(Boolean));
    if (points.length) {
      minX = Math.min(...points.map(p => p[0]))-1.5;
      minY = Math.min(...points.map(p => p[1]))-1.5;
      extentX = Math.max(...points.map(p => p[0]))+1.5-minX;
      extentY = Math.max(...points.map(p => p[1]))+1.5-minY;
    } else {
      extentX = 10;
      extentY = 8;
    }
  }
  const pos = pose => {
    const [x,y] = local(pose);
    return [left+(x-minX)*scale, top+(minY+extentY-y)*scale];
  };
  const color = id => PALETTE[ids.indexOf(id) % PALETTE.length] || "#215775";
  const description = el("p", "", "meta replay-status");
  const slider = el("input");
  slider.type = "range";
  slider.step = ".001";
  slider.setAttribute("aria-label", "回放时间轴");
  const output = el("span", "", "mono");
  const play = button("播放", () => playing ? pause() : begin(), "primary");
  const speeds = combo([[".25","0.25×"],[".5","0.5×"],["1","1×"],["2","2×"],["4","4×"],["8","8×"]], "播放速度");
  speeds.value = String(initialRate);
  speeds.addEventListener("change", () => rate = Number(speeds.value));
  const clockSelection = combo([["actual","实测"],["plan","计划"]], "回放时钟");
  clockSelection.value = clock;
  clockSelection.addEventListener("change", () => {
    clock = clockSelection.value;
    setRange();
    draw();
  });
  const vehicleSelect = combo(ids.map(id => [id, "车辆 " + id]), "所选车辆");
  vehicleSelect.addEventListener("change", () => {
    active = vehicleSelect.value;
    draw();
  });
  const carDetails = el("div", "", "vehicle-status");
  const carInput = el("div", "", "vehicle-inputs");
  carInput.append(vehicleSelect,button("定位", () => {
    const pair = samples(), pose = pair.actual?.poses[active] || pair.plan?.poses[active];
    if (!pose) return;
    zoom = Math.max(4, zoom);
    const [x,y] = local(pose);
    const next = fitted()*zoom;
    panX = (minX+extentX/2-x)*next;
    panY = (y-minY-extentY/2)*next;
    draw();
  }));
  vehiclePanel.append(carInput,carDetails);
  const header = el("div", "", "panel-heading");
  header.append(el("h2", "车辆运动回放"), el("p", map ? "归档地图 · 米" : "坐标视图"));
  const legend = el("div", "", "map-legend");
  for (const [text,style] of [[solo ? (plannedModes.has("A") ? "计划 A" : "") : (hasPlan ? "规划轨迹" : ""), "planned"],
                             [solo && plannedModes.has("O") ? "计划 O" : "", "oblique"],
                             [plannedSpins.length ? "计划 S" : "", "spin"],
                             [hasActual ? "实测轨迹" : "", "measured"],["模式切换", "switch"],
                             [ackermannStops.length ? "计划同向 A→A 停车" : "", "a-stop"],
                             [plannedReversals.length ? "计划换向" : "", "reverse"],
                             [measuredStops.length ? "实测中途停车" : "", "measured-stop"],
                             [measuredReversals.length ? "实测换向" : "", "measured-reverse"]]) {
    if (!text) continue;
    const chip = el("span", "", "legend-chip");
    chip.append(el("i","",style),text);
    legend.append(chip);
  }
  const topRow = el("div", "", "player-top");
  const back = button("上一步", () => step(-1)), next = button("下一步", () => step(1));
  const speedLabel = el("label","倍速"); speedLabel.append(speeds);
  topRow.append(play,back,next,speedLabel,output);
  if (both && !aligned) {
    const label = el("label","时钟"); label.append(clockSelection); topRow.append(label);
  }
  const display = el("div", "", "display-options");
  display.append(
    toggle("规划", planVisible, value => {planVisible = value; draw();}, !hasPlan),
    toggle("实测", actualVisible, value => {actualVisible = value; draw();}, !hasActual),
    toggle("尾迹", tails, value => {tails = value; draw();}),
    toggle("编号", names, value => {names = value; draw();}),
    toggle(solo ? "换模、换向与停车点" : "切换点", switches, value => {switches = value; draw();}),
    ...ids.map(id => toggle("车 " + id, true, value => {if (value) vehicles.add(id); else vehicles.delete(id); draw();}))
  );
  const controls = el("div", "", "player");
  controls.append(topRow,slider,display,description);
  container.append(header,pane,legend,controls);
  tools.append(button("放大", () => adjust(1.25)),button("缩小", () => adjust(.8)),
               button("适应窗口", () => {zoom = 1; panX = panY = 0; draw();}));

  function fitted() {
    return Math.min(Math.max(10,width-52)/extentX,Math.max(10,height-44)/extentY);
  }
  function adjust(factor, x = width/2, y = height/2) {
    const next = clamp(factor*zoom, 1, 26), ratio = next/zoom;
    panX = (panX + width/2 - x)*ratio + x-width/2;
    panY = (panY + height/2 - y)*ratio + y-height/2;
    zoom = next;
    draw();
  }
  canvas.addEventListener("wheel", event => {
    event.preventDefault();
    const box = canvas.getBoundingClientRect();
    adjust(event.deltaY < 0 ? 1.14 : 1/1.14,event.clientX-box.left,event.clientY-box.top);
  }, {passive:false});
  canvas.addEventListener("pointerdown", event => {
    pointer = [event.clientX, event.clientY];
    canvas.setPointerCapture(event.pointerId);
    canvas.classList.add("dragging");
  });
  canvas.addEventListener("pointermove", event => {
    if (pointer) {
      panX += event.clientX-pointer[0];
      panY += event.clientY-pointer[1];
      pointer = [event.clientX, event.clientY];
      draw();
    }
  });
  function dragEnd() {pointer = null; canvas.classList.remove("dragging");}
  canvas.addEventListener("pointerup", dragEnd);
  canvas.addEventListener("pointercancel", dragEnd);

  function setRange() {
    pause();
    platformOffset = aligned ? data.release_s : 0;
    const sequence = clock === "actual" ? actual : predicted;
    lo = sequence[0]?.t ?? 0;
    hi = sequence.at(-1)?.t ?? lo;
    if (aligned) {
      lo = Math.min(actual[0].t, platformOffset+predicted[0].t);
      hi = Math.max(actual.at(-1).t, platformOffset+predicted.at(-1).t);
    }
    now = aligned ? clamp(data.release_s,lo,hi) : lo;
    slider.min = lo;
    slider.max = hi;
    slider.value = now;
    for (const item of [slider,play,back,next]) item.disabled = hi <= lo;
  }
  slider.addEventListener("input", () => {pause(); now = Number(slider.value); draw();});
  function step(direction) {
    pause();
    const sequence = clock === "actual" ? actual : predicted;
    const after = firstAfter(sequence, now + (direction > 0 ? 1e-7 : -1e-7));
    now = sequence[direction > 0 ? after : after-1]?.t ?? (direction > 0 ? hi : lo);
    draw();
  }
  function begin() {
    if (hi <= lo) return;
    if (now >= hi) now = lo;
    playing = true;
    play.textContent = "暂停";
    tick = null;
    request = requestAnimationFrame(playFrame);
  }
  function pause() {
    playing = false;
    play.textContent = "播放";
    cancelAnimationFrame(request);
  }
  function playFrame(wall) {
    if (!playing) return;
    if (tick !== null) now = Math.min(hi, now+(wall-tick)*.001*rate);
    tick = wall;
    draw();
    if (now >= hi) pause();
    else request = requestAnimationFrame(playFrame);
  }

  function samples() {
    return {
      plan: (aligned || clock === "plan") ? sampleFrames(predicted, now-platformOffset) : null,
      actual: (aligned || clock === "actual") ? sampleFrames(actual, now, gapList) : null,
    };
  }
  function path(rows, key, stroke, dashed, end, gaps = []) {
    ctx.beginPath();
    let down = false, previous = null, gapIndex = 0;
    let mode = null;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = dashed ? 1.65 : 1.9;
    ctx.setLineDash(dashed ? [5,4] : []);
    for (const row of rows) {
      if (row.t > end) break;
      const pose = key === "cargo" ? row.cargo : row.poses[key];
      if (!pose) {down = false; continue;}
      while (gapIndex < gaps.length && row.t >= gaps[gapIndex][1]) {
        if (previous !== null && previous <= gaps[gapIndex][0]) down = false;
        gapIndex++;
      }
      const [x,y] = pos(pose);
      if (down) ctx.lineTo(x,y);
      else ctx.moveTo(x,y);
      if (solo && dashed && mode!==row.modes[key]) {
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(x,y);
        mode = row.modes[key];
        ctx.strokeStyle = mode==="O" ? "#b77913" : "#356baf";
      }
      down = true;
      previous = row.t;
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }
  function vehicle(id, pose, planned) {
    const [x,y] = pos(pose);
    ctx.save();
    ctx.translate(x,y);
    ctx.rotate(origin[2]-pose[2]);
    const [length,width] = data.ranger.body.map(value => value*scale);
    ctx.fillStyle = planned ? "#ffffffbb" : color(id);
    ctx.strokeStyle = color(id);
    ctx.lineWidth = planned ? 1.5 : 1;
    if (planned) ctx.setLineDash([3,2]);
    ctx.fillRect(-length/2,-width/2,length,width);
    ctx.strokeRect(-length/2,-width/2,length,width);
    ctx.setLineDash([]);
    ctx.fillStyle = planned ? "#476271b5" : "#142b39";
    const [a,b] = data.ranger.wheel_size.map(value => value*scale);
    for (const [wx,wy] of data.ranger.wheels) ctx.fillRect(wx*scale-a/2,-wy*scale-b/2,a,b);
    ctx.beginPath();
    ctx.moveTo(length*.48,0);
    ctx.lineTo(length*.12,-width*.26);
    ctx.lineTo(length*.12,width*.26);
    ctx.fillStyle = planned ? color(id) : "white";
    ctx.fill();
    ctx.restore();
    if (names) {
      ctx.font = "600 11px system-ui";
      ctx.fillStyle = color(id);
      ctx.fillText("V" + id,x+5,y-Math.max(9,width/2+3));
    }
  }
  function cargo(pose, planned) {
    if (!data.cargo?.size_m) return;
    const [l,w] = data.cargo.size_m, [ox,oy] = data.cargo.offset_m || [0,0];
    const vertices = data.cargo.outline_xy_m?.length ? data.cargo.outline_xy_m :
      [[ox-l/2,oy-w/2],[ox+l/2,oy-w/2],[ox+l/2,oy+w/2],[ox-l/2,oy+w/2]];
    ctx.beginPath();
    vertices.map(([x,y]) => pos(move(pose,x,y))).forEach(([x,y],i) => i ? ctx.lineTo(x,y) : ctx.moveTo(x,y));
    ctx.closePath();
    ctx.fillStyle = planned ? "#e6a43724" : "#dfa53b66";
    ctx.fill();
    ctx.strokeStyle = "#95641f";
    ctx.lineWidth = 1.5;
    if (planned) ctx.setLineDash([5,3]);
    ctx.stroke();
    ctx.setLineDash([]);
    const [x,y] = pos(pose);
    ctx.fillStyle = "#7d5224";
    ctx.fillRect(x-3,y-1,6,2);
    ctx.fillRect(x-1,y-3,2,6);
    for (const mount of data.offsets || []) {
      const [x,y] = pos(move(pose,mount[0],mount[1]));
      ctx.beginPath();
      ctx.arc(x,y,3,0,Math.PI*2);
      ctx.fillStyle = "#f4d6a5";
      ctx.fill();
      ctx.stroke();
    }
  }
  function switchMarks(events, planned) {
    if (!switches) return;
    for (const event of events) {
      if (!event.pose || !vehicles.has(event.vehicle)) continue;
      const [x,y] = pos(event.pose);
      ctx.fillStyle = planned ? "#6a4ea7" : "#ab5627";
      ctx.save();
      ctx.translate(x,y); ctx.rotate(Math.PI/4);
      ctx.fillRect(-2.6,-2.6,5.2,5.2);
      ctx.restore();
    }
  }
  function endpoint(pose, text, color) {
    if (!pose) return;
    const [x,y] = pos(pose);
    ctx.beginPath(); ctx.arc(x,y,5,0,Math.PI*2);
    ctx.fillStyle = color; ctx.fill();
    ctx.strokeStyle = "white"; ctx.lineWidth = 1.4; ctx.stroke();
    ctx.fillStyle = color; ctx.font = "700 11px system-ui"; ctx.fillText(text,x+8,y+4);
  }
  function draw() {
    width = canvas.clientWidth; height = canvas.clientHeight;
    if (!width || !height) return;
    const dpr = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width*dpr) || canvas.height !== Math.round(height*dpr)) {
      canvas.width = Math.round(width*dpr);
      canvas.height = Math.round(height*dpr);
    }
    ctx.setTransform(dpr,0,0,dpr,0,0);
    ctx.clearRect(0,0,width,height);
    scale = fitted()*zoom;
    left = (width-extentX*scale)/2+panX;
    top = (height-extentY*scale)/2+panY;
    ctx.fillStyle = "#f3f7f6";
    ctx.fillRect(left,top,extentX*scale,extentY*scale);
    ctx.save(); ctx.imageSmoothingEnabled = false;
    if (image.complete && image.naturalWidth) ctx.drawImage(image,left,top,extentX*scale,extentY*scale);
    ctx.restore();
    ctx.strokeStyle = "#aec0c5"; ctx.strokeRect(left,top,extentX*scale,extentY*scale);
    const scene = samples();
    if (tails && planVisible) {
      if (data.cargo?.size_m) path(predicted,"cargo","#775998",true,Infinity);
      for (const id of vehicles) path(predicted,id,color(id)+"99",true,Infinity);
    }
    if (tails && actualVisible) {
      if (data.cargo?.size_m) path(actual,"cargo","#915e21",false,clock==="actual" || aligned ? now : Infinity,gapList);
      for (const id of vehicles) path(actual,id,color(id),false,clock==="actual" || aligned ? now : Infinity,gapList);
    }
    if (planVisible) switchMarks(planChanges, true);
    if (actualVisible) switchMarks(data.actual_switches,false);
    if (solo && switches) {
      for (const [visible,events,shape,tone] of [
        [planVisible,plannedSpins,"spin","#864fa4"],
        [planVisible,ackermannStops,"circle","#813b69"],
        [planVisible,plannedReversals,"box","#356baf"],
        [actualVisible,measuredStops,"circle","#157b65"],
        [actualVisible,measuredReversals,"dot","#157b65"]]) {
        if (!visible) continue;
        for (const mark of events) {
          if (!mark.pose || !vehicles.has(mark.vehicle)) continue;
          const [x,y] = pos(mark.pose);
          ctx.beginPath();
          if (shape==="circle") ctx.arc(x,y,events===measuredStops ? 7 : 5,0,2*Math.PI);
          else if (shape==="spin") ctx.arc(x,y,10,-Math.PI*.3,Math.PI*1.37);
          else if (shape==="box") ctx.rect(x-4,y-4,8,8);
          else ctx.rect(x-1.5,y-1.5,3,3);
          ctx.lineWidth = 1.8; ctx.strokeStyle = tone; ctx.stroke();
        }
      }
    }
    endpoint(data.conditions.start,"起点","#116356");
    endpoint(data.conditions.goal,"终点","#b04d2f");
    for (const [kind,visible] of [["plan",planVisible],["actual",actualVisible]]) {
      if (!visible || !scene[kind]) continue;
      if (scene[kind].cargo) cargo(scene[kind].cargo,kind==="plan");
      for (const id of vehicles) {
        const pose = scene[kind].poses[id];
        if (pose) vehicle(id,pose,kind==="plan");
      }
    }
    const span = Math.pow(10,Math.floor(Math.log10(85/scale)));
    ctx.fillStyle = "#2b4856"; ctx.fillRect(14,height-18,span*scale,2);
    ctx.font = "11px system-ui"; ctx.fillText(String(span)+" m",14,height-23);
    const status = [(clock==="plan" && !aligned ? "计划 " : "仿真 ") + now.toFixed(2)+" s"];
    if (data.plan_model?.ids?.length === 1) {
      const motion = scene.plan?.modes?.[active];
      const phase = {prepare:"准备", hold:"保持", motion:"行驶"}[scene.plan?.kind];
      if (motion && phase) status.push("计划 " + (phase==="行驶" ? motion : phase+" "+motion));
      const mode = scene.actual?.modes?.[active], odom = scene.actual?.odom?.[active];
      if (mode) status.push("实测 "+mode);
      if (measuredStops.some(e=>now>=e.begin_s+data.release_s && now<=e.end_s+data.release_s)) {
        status.push("中途停车");
      }
      if (odom && finite(odom[0]) && finite(odom[1])) {
        status.push("车速 "+Math.hypot(odom[0],odom[1]).toFixed(2)+" m/s");
      }
    }
    output.textContent = status.join(" · ");
    slider.value = now;
    describe(scene);
  }
  function describe(scene) {
    const label = !hasActual ? (data.kind === "offline" ? "离线规划结果，无闭环执行数据" : "无闭环运动样本") :
      scene.actual?.interpolated ? "动画插值 · 最近原始样本 " + scene.actual.sourceTime.toFixed(3) + " s" :
      scene.actual ? "原始实测样本 " + scene.actual.t.toFixed(3) + " s" : "当前时刻无实测样本";
    const meta = both && !aligned ? " · 计划和实测时钟分别播放" :
      (hasActual && !modesMeasured ? " · 实际模式未采集" : "");
    description.textContent = label+meta;
    const measured = scene.actual?.poses[active], planned = scene.plan?.poses[active];
    const fmt = pose => pose ? pose[0].toFixed(3)+" m，"+pose[1].toFixed(3)+" m，"+(pose[2]*180/Math.PI).toFixed(1)+"°" : "N/A";
    const fields = [
      ["计划位姿", fmt(planned)], ["实测位姿", fmt(measured)],
      ["计划模式", scene.plan?.modes?.[active] ? scene.plan.modes[active] +
        ({prepare:" · 准备",hold:" · 保持"}[scene.plan.kind] || "") : "N/A"],
      ["实测模式", scene.actual?.modes?.[active] || "未采集"],
      ["里程计速度", scene.actual?.odom?.[active]?.map(n => n.toFixed(3)).join(" / ") || "N/A"],
      ["控制命令", scene.actual?.cmd?.[active]?.map(n => n.toFixed(3)).join(" / ") || "N/A"],
    ];
    if (aligned && planned && measured) {
      fields.push(["当前显示偏差",Math.hypot(planned[0]-measured[0],planned[1]-measured[1]).toFixed(3)+" m"]);
    }
    const saved = data.vehicles?.[active];
    if (finite(saved?.position_rmse_m)) fields.push(["归档位置 RMSE",saved.position_rmse_m.toFixed(3)+" m"]);
    if (finite(saved?.terminal_position_error_m)) fields.push(["归档终点误差",saved.terminal_position_error_m.toFixed(3)+" m"]);
    const list = el("dl","","record-facts");
    for (const [key,value] of fields) list.append(el("dt",key),el("dd",value));
    carDetails.replaceChildren(list);
  }
  image.onload = draw;
  if (map) image.src = "/api/map/" + data.id;
  const observer = new ResizeObserver(draw);
  observer.observe(pane);
  setRange();
  draw();
  return () => {pause(); observer.disconnect(); image.onload = null;};
}

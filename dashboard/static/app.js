/* SmartEV dashboard client.
 * Data flow: /api/stream (SSE) -> records from telemetry.jsonl written by build/smartev
 * -> model M -> render(). Nothing here invents vehicle values: every number shown
 * is read from a telemetry record. */
"use strict";

const $ = (id) => document.getElementById(id);
const SVGNS = "http://www.w3.org/2000/svg";
const CSSV = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const C = {
  s1: CSSV("--s1"), s2: CSSV("--s2"), text: CSSV("--text"), text2: CSSV("--text-2"),
  grid: CSSV("--grid"), axis: CSSV("--axis"), surface: CSSV("--surface"),
  good: CSSV("--good"), warning: CSSV("--warning"), serious: CSSV("--serious"), critical: CSSV("--critical"),
};

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined && text !== null) e.textContent = String(text);
  return e;
}
function svg(tag, attrs, parent) {
  const e = document.createElementNS(SVGNS, tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (parent) parent.appendChild(e);
  return e;
}
const fmt = (v, d, unit) => (v === null || v === undefined || Number.isNaN(v)) ? "--" : `${Number(v).toFixed(d)}${unit || ""}`;
const set = (id, text) => { const e = $(id); if (e.textContent !== text) e.textContent = text; };

/* ------------------------------------------------------------------ model */
const M = {};
function resetModel(runId) {
  Object.assign(M, {
    runId, start: null, ticks: [], end: null, events: [], gps: [], obd: [], v2v: [], can: [],
    trail: [], initialRoute: null, reroutes: [], dtcSeen: new Set(), lastSeq: -1,
  });
  clearViews();
}
let STATUS = { status: "idle" };
let CONFIG = null;
let connected = false;

function applyRecord(r) {
  if (r._seq !== undefined) {
    if (r._seq <= M.lastSeq) return;          // duplicate after reconnect
    M.lastSeq = r._seq;
  }
  if (r.type === "start") {
    M.start = r;
    M.initialRoute = r.initial_route;
    buildNav(r);
  } else if (r.type === "tick") {
    M.ticks.push(r);
    const last = M.trail[M.trail.length - 1];
    if (!last || last[0] !== r.nav.pos[0] || last[1] !== r.nav.pos[1]) M.trail.push(r.nav.pos.slice());
    // events = the controller's own log lines of this tick ([t=..] TAG message)
    for (const e of r.events) {
      if (e.tag === "NAV" && e.msg.startsWith("map ")) continue;      // ASCII map: drawn as the SVG grid instead
      const ev = { t: r.t, kind: e.tag, msg: e.msg };
      M.events.push(ev);
      if (e.tag === "V2V") M.v2v.push(ev);
      if (e.tag === "SECURITY") M.can.push(ev);
    }
    const prev = M.ticks.length > 1 ? M.ticks[M.ticks.length - 2].nav.replans : 0;
    if (r.nav.replans > prev) {
      const ev = r.events.find((e) => e.tag === "NAV" && e.msg.startsWith("new route"));
      M.reroutes.push({ t: r.t, msg: ev ? ev.msg : "route recalculated" });
    }
    if (r.gps) M.gps.push({ t: r.t, ...r.gps });
    for (const o of r.obd) M.obd.push({ ...o, t: r.t });
    if (r.events_dropped) M.events.push({ t: r.t, kind: "TELEMETRY", msg: `${r.events_dropped} log lines dropped (buffer full)` });
  } else if (r.type === "end") {
    M.end = r;
  }
}

/* ------------------------------------------------------------------ gauge */
const G = { max: 120, cx: 150, cy: 150, r: 112, a0: -120, a1: 120 };
const ang = (v) => G.a0 + (Math.min(Math.max(v, 0), G.max) / G.max) * (G.a1 - G.a0);
function polar(a, r) {
  const rad = (a - 90) * Math.PI / 180;
  return [G.cx + r * Math.cos(rad), G.cy + r * Math.sin(rad)];
}
function arcPath(v0, v1, r) {
  const [x0, y0] = polar(ang(v0), r), [x1, y1] = polar(ang(v1), r);
  const large = ang(v1) - ang(v0) > 180 ? 1 : 0;
  return `M${x0.toFixed(2)} ${y0.toFixed(2)} A${r} ${r} 0 ${large} 1 ${x1.toFixed(2)} ${y1.toFixed(2)}`;
}
const gaugeEls = {};
function buildGauge() {
  const g = $("gauge");
  g.textContent = "";
  svg("path", { d: arcPath(0, G.max, G.r), stroke: C.grid, "stroke-width": 14, fill: "none", "stroke-linecap": "round" }, g);
  svg("path", { d: arcPath(80, G.max, G.r + 11), stroke: C.critical, "stroke-width": 3, fill: "none" }, g);
  gaugeEls.arc = svg("path", { d: "", stroke: C.s1, "stroke-width": 14, fill: "none", "stroke-linecap": "round" }, g);
  for (let v = 0; v <= G.max; v += 10) {
    const major = v % 20 === 0;
    const [x0, y0] = polar(ang(v), G.r - 12), [x1, y1] = polar(ang(v), G.r - (major ? 22 : 17));
    svg("line", { x1: x0, y1: y0, x2: x1, y2: y1, stroke: major ? C.text2 : C.axis, "stroke-width": major ? 2 : 1 }, g);
    if (major) {
      const [lx, ly] = polar(ang(v), G.r - 34);
      const t = svg("text", { x: lx, y: ly + 4, "text-anchor": "middle", fill: C.text2, "font-size": 11 }, g);
      t.textContent = String(v);
    }
  }
  const ot = svg("text", { x: G.cx, y: 250, fill: C.text2, "font-size": 11, "text-anchor": "middle" }, g);
  ot.textContent = "red zone: overspeed warning above 80 km/h";
  gaugeEls.tmark = svg("g", { class: "tmark" }, g);
  const [tx, ty] = polar(0, G.r + 2);
  svg("path", { d: `M${tx - 7} ${ty - 14} L${tx + 7} ${ty - 14} L${tx} ${ty - 2} Z`, fill: C.s2 }, gaugeEls.tmark);
  gaugeEls.needle = svg("g", { class: "needle" }, g);
  svg("path", { d: `M${G.cx - 4} ${G.cy} L${G.cx} ${G.cy - G.r + 20} L${G.cx + 4} ${G.cy} Z`, fill: C.text }, gaugeEls.needle);
  svg("circle", { cx: G.cx, cy: G.cy, r: 8, fill: C.surface, stroke: C.text, "stroke-width": 2 }, g);
  gaugeEls.val = svg("text", { x: G.cx, y: G.cy + 44, "text-anchor": "middle", fill: C.text, "font-size": 40, "font-weight": 700 }, g);
  gaugeEls.val.textContent = "--";
  const u = svg("text", { x: G.cx, y: G.cy + 60, "text-anchor": "middle", fill: C.text2, "font-size": 12 }, g);
  u.textContent = "km/h";
  gaugeEls.tgt = svg("text", { x: G.cx, y: 232, "text-anchor": "middle", fill: C.s2, "font-size": 12, "font-weight": 600 }, g);
}
function renderGauge(t) {
  const v = t ? t.speed : 0;
  gaugeEls.arc.setAttribute("d", v > 0.05 ? arcPath(0, v, G.r) : "");
  gaugeEls.needle.style.transform = `rotate(${ang(v)}deg)`;
  gaugeEls.tmark.style.transform = `rotate(${ang(t ? t.target : 0)}deg)`;
  gaugeEls.tmark.style.opacity = t ? 1 : 0;
  gaugeEls.val.textContent = t ? v.toFixed(1) : "--";
  gaugeEls.tgt.textContent = t ? `\u25BC target ${t.target.toFixed(0)} km/h` : "";
}

/* ------------------------------------------------------------------ navigation grid */
const NAV = { ox: 22, oy: 22, s: 43, w: 41 };
const cellXY = (r, c) => [NAV.ox + c * NAV.s, NAV.oy + r * NAV.s];
const cellC = (r, c) => { const [x, y] = cellXY(r, c); return [x + NAV.w / 2, y + NAV.w / 2]; };
const navEls = {};
function buildNav(start) {
  const g = $("navgrid");
  g.textContent = "";
  const grid = start ? start.grid : Array(8).fill("........");
  for (let i = 0; i < 8; i++) {
    const tr = svg("text", { x: 10, y: NAV.oy + i * NAV.s + NAV.w / 2 + 4, fill: C.text2, "font-size": 11, "text-anchor": "middle" }, g);
    tr.textContent = String(i);
    const tc = svg("text", { x: NAV.ox + i * NAV.s + NAV.w / 2, y: 13, fill: C.text2, "font-size": 11, "text-anchor": "middle" }, g);
    tc.textContent = String(i);
  }
  const defs = svg("defs", {}, g);
  const pat = svg("pattern", { id: "hatch", width: 6, height: 6, patternUnits: "userSpaceOnUse", patternTransform: "rotate(45)" }, defs);
  svg("rect", { width: 6, height: 6, fill: "#333" }, pat);
  svg("line", { x1: 0, y1: 0, x2: 0, y2: 6, stroke: "#474747", "stroke-width": 2 }, pat);
  navEls.cells = [];
  for (let r = 0; r < 8; r++) {
    for (let c = 0; c < 8; c++) {
      const [x, y] = cellXY(r, c);
      const blocked = grid[r][c] === "#";
      const rect = svg("rect", { x, y, width: NAV.w, height: NAV.w, rx: 5, fill: blocked ? "url(#hatch)" : "#222" }, g);
      const title = svg("title", {}, rect);
      title.textContent = `(${r},${c}) ${blocked ? "blocked" : "free"}`;
      navEls.cells.push(rect);
    }
  }
  navEls.closed = svg("g", {}, g);
  navEls.init = svg("polyline", { fill: "none", stroke: C.text2, "stroke-width": 2, "stroke-dasharray": "5 5", opacity: 0.8 }, g);
  navEls.trail = svg("g", {}, g);
  navEls.route = svg("polyline", { fill: "none", stroke: C.s1, "stroke-width": 4, "stroke-linejoin": "round", "stroke-linecap": "round" }, g);
  const goal = start ? start.goal : [7, 7];
  const [gx, gy] = cellXY(goal[0], goal[1]);
  navEls.goal = svg("g", {}, g);
  svg("rect", { x: gx + 3, y: gy + 3, width: NAV.w - 6, height: NAV.w - 6, rx: 5, fill: "none", stroke: C.good, "stroke-width": 2.5 }, navEls.goal);
  const gt = svg("text", { x: gx + NAV.w / 2, y: gy + NAV.w / 2 + 5, "text-anchor": "middle", fill: C.good, "font-size": 15, "font-weight": 800 }, navEls.goal);
  gt.textContent = "G";
  navEls.veh = svg("g", { class: "veh" }, g);
  svg("circle", { cx: 0, cy: 0, r: 13, fill: C.s1, stroke: "#fff", "stroke-width": 3 }, navEls.veh);
  svg("path", { d: "M-5 3 L0 -6 L5 3 Z", fill: "#fff" }, navEls.veh);
  const p = start ? start.start : [0, 0];
  placeVehicle(p);
  navEls.veh.style.opacity = start ? 1 : 0.25;
  navEls.lastClosed = "";
}
function placeVehicle(pos) {
  const [x, y] = cellC(pos[0], pos[1]);
  navEls.veh.style.transform = `translate(${x}px, ${y}px)`;
}
const pts = (route) => (route || []).map(([r, c]) => cellC(r, c).join(",")).join(" ");
function renderNav(t) {
  if (!M.start) return;
  navEls.init.setAttribute("points", M.reroutes.length ? pts(M.initialRoute) : "");
  const route = t ? t.nav.route : M.initialRoute;
  navEls.route.setAttribute("points", pts(route));
  navEls.veh.style.opacity = 1;
  placeVehicle(t ? t.nav.pos : M.start.start);
  const closed = t ? t.nav.closed : [];
  const key = JSON.stringify(closed);
  if (key !== navEls.lastClosed) {
    navEls.lastClosed = key;
    navEls.closed.textContent = "";
    for (const [r, c] of closed) {
      const [x, y] = cellXY(r, c);
      svg("rect", { x, y, width: NAV.w, height: NAV.w, rx: 5, fill: "rgba(220,60,61,.30)", stroke: C.critical, "stroke-width": 2 }, navEls.closed);
      svg("path", { d: `M${x + 10} ${y + 10} L${x + NAV.w - 10} ${y + NAV.w - 10} M${x + NAV.w - 10} ${y + 10} L${x + 10} ${y + NAV.w - 10}`, stroke: C.critical, "stroke-width": 3, "stroke-linecap": "round" }, navEls.closed);
    }
  }
  navEls.trail.textContent = "";
  for (const [r, c] of M.trail) {
    const [x, y] = cellC(r, c);
    svg("circle", { cx: x, cy: y, r: 3, fill: C.text2, opacity: 0.6 }, navEls.trail);
  }
}

/* ------------------------------------------------------------------ charts */
const crosshair = {
  id: "crosshair",
  afterDatasetsDraw(chart) {
    const a = chart.tooltip && chart.tooltip.getActiveElements();
    if (!a || !a.length) return;
    const x = a[0].element.x, { top, bottom } = chart.chartArea, ctx = chart.ctx;
    ctx.save(); ctx.strokeStyle = C.text2; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke(); ctx.restore();
  },
};
const thresholds = {
  id: "thresholds",
  beforeDatasetsDraw(chart, _args, opts) {
    const lines = (opts && opts.lines) || [];
    const { left, right } = chart.chartArea, ctx = chart.ctx, y = chart.scales.y;
    for (const l of lines) {
      const py = y.getPixelForValue(l.y);
      ctx.save(); ctx.strokeStyle = l.color; ctx.lineWidth = 1; ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(left, py); ctx.lineTo(right, py); ctx.stroke();
      ctx.setLineDash([]); ctx.fillStyle = C.text2; ctx.font = "10px system-ui, sans-serif";
      ctx.textAlign = "right"; ctx.fillText(l.label, right - 2, py - 3); ctx.restore();
    }
  },
};
Chart.register(crosshair, thresholds);
Chart.defaults.color = C.text2;
Chart.defaults.font.family = "system-ui, -apple-system, 'Segoe UI', sans-serif";
Chart.defaults.font.size = 11;

function lineChart(id, datasets, yOpts, lines, legend) {
  return new Chart($(id), {
    type: "line",
    data: { datasets },
    options: {
      animation: false, responsive: true, maintainAspectRatio: false, parsing: false, normalized: true,
      interaction: { mode: "index", intersect: false },
      elements: { point: { radius: 0, hoverRadius: 5, hitRadius: 8 }, line: { borderWidth: 2, tension: 0 } },
      scales: {
        x: { type: "linear", min: 0, max: 70, ticks: { stepSize: 10, color: C.text2 }, grid: { color: C.grid },
             border: { color: C.axis }, title: { display: true, text: "Simulation time (s)", color: C.text2 } },
        y: { ...yOpts, grid: { color: C.grid }, border: { color: C.axis }, ticks: { color: C.text2 } },
      },
      plugins: {
        legend: { display: legend, labels: { boxWidth: 14, boxHeight: 2, color: C.text } },
        thresholds: { lines },
        tooltip: {
          backgroundColor: "#0b0b0b", borderColor: "rgba(255,255,255,.15)", borderWidth: 1,
          titleColor: C.text2, bodyColor: C.text, bodyFont: { weight: "600" }, boxWidth: 10, boxHeight: 2,
          callbacks: { title: (items) => `t = ${items[0].parsed.x} s` },
        },
      },
    },
  });
}
let charts = {};
function buildCharts() {
  for (const k in charts) charts[k].destroy();
  charts.soc = lineChart("chart-soc",
    [{ label: "State of charge (%)", data: [], borderColor: C.s1, backgroundColor: C.s1 }],
    { min: 0, max: 100, title: { display: true, text: "SOC (%)" } },
    [{ y: 20, label: "20 % low battery (30 km/h limit)", color: C.warning }], false);
  charts.temp = lineChart("chart-temp",
    [{ label: "Coolant (\u00B0C)", data: [], borderColor: C.s1, backgroundColor: C.s1 },
     { label: "Battery (\u00B0C)", data: [], borderColor: C.s2, backgroundColor: C.s2 }],
    { min: 20, max: 100, title: { display: true, text: "Temperature (\u00B0C)" } },
    [], true);
  charts.speed = lineChart("chart-speed",
    [{ label: "Speed (km/h)", data: [], borderColor: C.s1, backgroundColor: C.s1 },
     { label: "Target (km/h)", data: [], borderColor: C.s2, backgroundColor: C.s2, borderDash: [6, 4], stepped: true }],
    { min: 0, max: 120, title: { display: true, text: "km/h" } },
    [{ y: 80, label: "80 km/h overspeed warning", color: C.serious }], true);
}
function renderCharts() {
  const T = M.ticks;
  charts.soc.data.datasets[0].data = T.map((t) => ({ x: t.t, y: +t.battery.soc.toFixed(3) }));
  charts.temp.data.datasets[0].data = T.filter((t) => t.thermal.coolant_seen).map((t) => ({ x: t.t, y: t.thermal.coolant_c }));
  charts.temp.data.datasets[1].data = T.map((t) => ({ x: t.t, y: t.thermal.batt_temp_c }));
  charts.speed.data.datasets[0].data = T.map((t) => ({ x: t.t, y: +t.speed.toFixed(2) }));
  charts.speed.data.datasets[1].data = T.map((t) => ({ x: t.t, y: t.target }));
  const L = M.start ? M.start.limits : null;
  charts.temp.options.plugins.thresholds.lines = L ? [
    { y: L.fan_on_c, label: `${L.fan_on_c} \u00B0C fan ON`, color: C.serious },
    { y: L.fan_off_c, label: `${L.fan_off_c} \u00B0C fan OFF`, color: C.text2 },
    { y: L.batt_overtemp_c, label: `${L.batt_overtemp_c} \u00B0C battery limit`, color: C.critical },
  ] : [];
  for (const k in charts) charts[k].update("none");
}

/* ------------------------------------------------------------------ alerts */
function alertEl(sev, title, detail, big) {
  const a = el("div", `alert ${sev}${big ? " big" : ""}`);
  a.appendChild(el("span", "ic", { critical: "\u2715", serious: "!", warning: "!", good: "\u2713", info: "i" }[sev]));
  a.appendChild(el("span", "", title));
  a.appendChild(el("small", "", detail));
  return a;
}
function renderAlerts(t) {
  const box = $("alerts"), list = [];
  const st = STATUS.status;
  if (!connected) list.push(["serious", "Dashboard server disconnected", "reconnecting...", false]);
  if (st === "crashed") list.push(["critical", "SIMULATION ENDED ABNORMALLY", STATUS.message, true]);
  if (STATUS.stalled) list.push(["serious", "Telemetry stalled", STATUS.message, false]);
  if (st === "paused") list.push(["info", "Simulation paused", `at t = ${t ? t.t : 0} s`, false]);
  if (M.start && !M.start.v2v_enabled) list.push(["warning", "V2V disabled", "UDP 127.0.0.1:5005 could not be bound", false]);
  if (t) {
    const L = M.start.limits;
    if (t.state === "BRAKE") list.push(["critical", "BRAKE", reasonText(t), true]);
    if (t.state === "STOPPED" && t.t > 0 && t.awake) list.push(["warning", "STOPPED", reasonText(t), true]);
    if (t.battery.fault) list.push(["critical", "BATTERY FAULT", t.thermal.batt_overtemp ? "over-temperature: controlled stop and hold" : "controlled stop and hold", true]);
    if (t.thermal.batt_overtemp) list.push(["critical", "THERMAL FAULT", `battery ${t.thermal.batt_temp_c.toFixed(1)} \u00B0C > ${L.batt_overtemp_c} \u00B0C`, true]);
    if (t.obstacle.auto_brake) list.push(["critical", "AUTO BRAKE", `TTC ${fmt(t.obstacle.ttc_s, 2, " s")} < ${L.ttc_brake_s} s`, false]);
    if (t.v2v.active) list.push(["warning", "V2V BRAKE WARNING", `limit ${L.v2v_slow_kmh} km/h for t = ${t.v2v.window ? t.v2v.window.join("..") : "?"} s`, false]);
    if (t.battery.low && !t.battery.fault) list.push(["warning", "LOW BATTERY", `${t.battery.soc.toFixed(2)} % - limit ${M.start.limits.low_batt_limit_kmh} km/h`, false]);
    if (t.warnings.names.includes("OVERSPEED")) list.push(["warning", "OVERSPEED", `${t.speed.toFixed(1)} km/h > ${M.start.limits.speed_warn_kmh}`, false]);
    if (t.thermal.fan_on) list.push(["info", "Cooling fan ON", `coolant ${t.thermal.coolant_c} \u00B0C`, false]);
    const canEv = t.events.filter((e) => e.tag === "SECURITY");
    if (t.warnings.names.includes("CAN_FLOOD")) list.push(["serious", "CAN FLOODING", (canEv.find((e) => e.msg.startsWith("FLOOD")) || {}).msg || "", false]);
    else if (canEv.length) list.push(["serious", "CAN ATTACK REJECTED", canEv.map((e) => e.msg).join("; "), false]);
    const rr = M.reroutes[M.reroutes.length - 1];
    if (rr && rr.t === t.t) list.push(["info", "Route recalculated", rr.msg, false]);
    if (t.nav.arrived) list.push(["good", "Destination reached", "", false]);
  }
  if (st === "completed") list.push(["good", "Simulation completed", STATUS.message, false]);
  if (!list.length) list.push(st === "running" ? ["good", "All systems nominal", "", false] : ["info", st === "idle" ? "No simulation running" : "Ready", "Choose a scenario and press Start", false]);
  // Keyed update: an alert that stays active keeps its DOM node (no re-animation,
  // no flicker); only its detail text changes. New alerts animate in.
  const existing = new Map([...box.children].map((c) => [c.dataset.k, c]));
  const keep = [];
  for (const [sev, title, detail, big] of list) {
    const k = `${sev}|${title}|${big ? 1 : 0}`;
    let node = existing.get(k);
    if (node) {
      const sm = node.querySelector("small");
      if (sm && sm.textContent !== (detail || "")) sm.textContent = detail || "";
    } else {
      node = alertEl(sev, title, detail || "", big);
      node.dataset.k = k;
    }
    keep.push(node);
  }
  for (const [k, c] of existing) if (!keep.includes(c)) c.remove();
  keep.forEach((node, i) => { if (box.children[i] !== node) box.insertBefore(node, box.children[i] || null); });
}

/* ------------------------------------------------------------------ panels */
function chip(sev, text) { return el("span", `chip ${sev}`, text); }
const SOURCE_TEXT = {
  "battery-fault": "battery fault (highest priority)", "battery-empty": "battery empty (0 %): stopped", obstacle: "obstacle: TTC below 2 s", v2v: "V2V brake warning",
  "low-battery": "low battery 30 km/h limit", driver: "driver request", idle: "vehicle asleep",
};
function reasonText(t) { return `source: ${SOURCE_TEXT[t.source] || t.source}`; }
/* Severity of a log line, from its tag and text (display only). */
function sevOf(e) {
  const m = e.msg;
  switch (e.kind) {
    case "STATE": { const to = m.split("-> ")[1] || ""; return to.startsWith("BRAKE") ? "critical" : to.startsWith("STOPPED") || to.startsWith("SLOW") ? "warning" : "good"; }
    case "SECURITY": case "TELEMETRY": return "serious";
    case "ERROR": return "critical";
    case "OBSTACLE": return m.includes("BRAKE") ? "critical" : "good";
    case "WARNING": return /cleared/.test(m) ? "good" : "warning";
    case "THERMAL": return m.includes("OVER-TEMPERATURE") ? "critical" : m.includes("FAN ON") ? "warning" : /FAN OFF|cleared|may resume/.test(m) ? "good" : m.includes("BLOCKED") ? "serious" : "";
    case "V2V": return m.startsWith("BRAKE") ? "warning" : m.includes("ended") ? "good" : "";
    case "NAV": return m.startsWith("ROAD CLOSED") || m.startsWith("recalculating") || m.startsWith("WARNING") ? "warning" : m.startsWith("DESTINATION") ? "good" : "";
    case "DTC": return m.includes("refused") ? "serious" : "";
    case "REGEN": case "WAKE": return "good";
    default: return "";
  }
}
function logItem(e) {
  const li = el("li");
  li.appendChild(el("span", "t", `${e.t}s`));
  li.appendChild(el("span", `k ${sevOf(e)}`, e.kind));
  li.appendChild(el("span", "m", e.msg));
  return li;
}
function renderLog(id, items, emptyText, limit) {
  const ul = $(id);
  if (ul.dataset.n === String(items.length)) return;
  ul.dataset.n = String(items.length);
  ul.textContent = "";
  if (!items.length) { ul.appendChild(el("li", "empty", emptyText)); return; }
  for (const e of items.slice(-limit).reverse()) ul.appendChild(logItem(e));
}

function renderVehicle(t) {
  renderGauge(t);
  set("v-target", t ? `${t.target.toFixed(0)} km/h` : "--");
  set("v-request", t ? `${t.driver_request} km/h` : "--");
  set("v-state", t ? t.state : "--");
  set("v-reason", t ? SOURCE_TEXT[t.source] || t.source : "--");
  set("v-pwm", t ? `${t.pwm.toFixed(1)} %` : "--");
  set("v-brake", t ? (t.brake ? "ON" : "OFF") : "--");
  set("v-media", t ? t.media : "--");
  $("bar-pwm").style.width = `${t ? t.pwm : 0}%`;
  $("bar-brake").style.width = `${t ? t.brake : 0}%`;
  const vs = $("veh-state");
  vs.textContent = t ? t.state : "--";
  vs.className = `state-badge state-${t ? t.state : "none"}`;
}

function renderNavInfo(t) {
  set("n-pos", t ? `(${t.nav.pos[0]},${t.nav.pos[1]})` : M.start ? `(${M.start.start[0]},${M.start.start[1]})` : "--");
  set("n-steps", t ? (t.nav.has_route ? `${t.nav.steps_left} cells` : "no route") : M.initialRoute ? `${M.initialRoute.length - 1} cells` : "--");
  set("n-moved", t ? String(t.nav.cells_moved) : "--");
  const rr = M.reroutes[M.reroutes.length - 1];
  set("n-route", rr ? `rerouted at t=${rr.t}s` : M.initialRoute ? `initial, ${M.initialRoute.length - 1} steps` : "--");
}

function renderSafety(t) {
  const o = t ? t.obstacle : null;
  set("s-lidar", o && o.lidar_m !== null ? `${o.lidar_m.toFixed(2)} m` : t ? "clear" : "--");
  set("s-camera", o && o.camera_m !== null ? `${o.camera_m.toFixed(2)} m` : t ? "clear" : "--");
  set("s-fused", o && o.fused_m !== null ? `${o.fused_m.toFixed(2)} m` : "--");
  set("s-closing", o && o.closing_mps !== null ? `${o.closing_mps.toFixed(1)} m/s` : "--");
  set("s-ttc", o && o.ttc_s !== null ? `${o.ttc_s.toFixed(2)} s` : t ? "no object" : "--");
  const f = $("ttc-fill");
  const ttc = o ? o.ttc_s : null;
  f.style.width = ttc === null ? "0%" : `${Math.min(ttc / 5, 1) * 100}%`;
  f.className = ttc !== null && o.auto_brake ? "danger" : "";
  $("ind-autobrake").className = `ind${o && o.auto_brake ? " on-critical" : ""}`;
  $("ind-v2v").className = `ind${t && t.v2v.active ? " on-warning" : ""}`;
  const attack = t && t.warnings.names.some((n) => n.startsWith("CAN_"));
  $("ind-can").className = `ind${attack ? " on-critical" : ""}`;
  set("v2v-sub", M.start ? (M.start.v2v_enabled ? "UDP 127.0.0.1:5005 - listening" : "UDP disabled") : "UDP 127.0.0.1:5005");
  renderLog("v2v-log", M.v2v, "No V2V traffic yet", 30);
  const c = t ? t.can : null;
  set("c-rx", c ? String(c.seen) : "--");
  set("c-acc", c ? String(c.accepted) : "--");
  for (const [id, k] of [["c-id", "rejected_unknown_id"], ["c-len", "rejected_length"], ["c-chk", "rejected_checksum"], ["c-flood", "flood_dropped"]]) {
    set(id, c ? String(c[k]) : "--");
    $(id).className = c && c[k] > 0 ? "hot" : "";
  }
  renderLog("can-log", M.can, "No CAN security events", 30);
}

function renderBattery(t) {
  const b = t ? t.battery : null, L = M.start ? M.start.limits : null;
  set("b-soc", b ? `${b.soc.toFixed(2)} %` : "--");
  set("b-temp", t && t.thermal.batt_seen ? `${t.thermal.batt_temp_c.toFixed(1)} \u00B0C` : "--");
  const bar = $("b-socbar");
  bar.style.width = `${b ? b.soc : 0}%`;
  bar.className = b ? (b.fault ? "crit" : b.low ? "low" : "") : "";
  const rg = $("b-regen");
  const on = b && b.regen_pct > 0;
  rg.className = `regen${on ? " on" : ""}`;
  rg.textContent = on ? `Regen +${b.regen_pct.toFixed(3)} %` : "Regen idle";
  const chips = $("b-chips");
  const over = t ? t.thermal.batt_overtemp : false;
  const key = b ? `${b.fault}${b.low}${over}` : "";
  if (chips.dataset.key === key) return;
  chips.dataset.key = key;
  chips.textContent = "";
  if (!b) return;
  if (b.fault) chips.appendChild(chip("critical", `Battery fault${over ? `: over-temperature > ${L.batt_overtemp_c} \u00B0C` : ""}`));
  if (b.low) chips.appendChild(chip("warning", `Low battery < ${L.low_batt_pct} % - ${L.low_batt_limit_kmh} km/h limit`));
  if (!b.fault && !b.low) chips.appendChild(chip("good", "Battery healthy"));
}

function renderThermal(t) {
  const th = t ? t.thermal : null, L = M.start ? M.start.limits : null;
  set("t-cool", th && th.coolant_seen ? `${th.coolant_c.toFixed(1)} \u00B0C` : "--");
  set("t-batt", th && th.batt_seen ? `${th.batt_temp_c.toFixed(1)} \u00B0C` : "--");
  $("t-fan").className = `fan${th && th.fan_on ? " on" : ""}`;
  set("t-fan-label", th ? (th.fan_on ? "Fan ON" : "Fan OFF") : "Fan --");
  set("t-thresholds", L ? `Fan ON at coolant \u2265 ${L.fan_on_c} \u00B0C, OFF at \u2264 ${L.fan_off_c} \u00B0C. Battery stop above ${L.batt_overtemp_c} \u00B0C, clears at \u2264 ${L.batt_overtemp_c} \u00B0C.` : "--");
  const chips = $("t-chips");
  const lastClear = [...M.events].reverse().find((e) => e.kind === "THERMAL" && e.msg.includes("battery fault cleared"));
  const blocked = lastClear && M.events.some((e) => e.t === lastClear.t && e.kind === "THERMAL" && e.msg.includes("BLOCKED"));
  const key = th ? `${th.batt_overtemp}${th.fan_on}${lastClear ? lastClear.t : ""}` : "";
  if (chips.dataset.key === key) return;
  chips.dataset.key = key;
  chips.textContent = "";
  if (!th) return;
  if (th.batt_overtemp) chips.appendChild(chip("critical", `BATTERY OVER-TEMPERATURE ${th.batt_temp_c.toFixed(1)} \u00B0C`));
  else if (lastClear) chips.appendChild(chip("good", `Over-temp cleared at t=${lastClear.t}s${blocked ? " - resume blocked" : ""}`));
  if (th.fan_on) chips.appendChild(chip("warning", "Cooling fan running"));
  if (!th.batt_overtemp && !lastClear) chips.appendChild(chip("good", "Temperatures normal"));
}

function renderDtc(t) {
  const d0 = M.end ? M.end.dtcs : t ? t.dtcs : { stored: [], cleared: [] };
  const list = [...d0.stored, ...d0.cleared];
  const tb = $("dtc-table").tBodies[0];
  const key = JSON.stringify(list);
  if (tb.dataset.key === key) return;
  tb.dataset.key = key;
  tb.textContent = "";
  if (!list.length) {
    const tr = el("tr", "empty"); const td = el("td", "", "No trouble codes stored"); td.colSpan = 6; tr.appendChild(td); tb.appendChild(tr);
    return;
  }
  for (const d of list) {
    const tr = el("tr", M.dtcSeen.has(d.code + d.status) ? "" : "flash");
    M.dtcSeen.add(d.code + d.status);
    tr.appendChild(el("td", "code", d.code));
    tr.appendChild(el("td", "", d.desc));
    tr.appendChild(el("td", "num", `${d.first} s`));
    tr.appendChild(el("td", "num", `${d.last} s`));
    tr.appendChild(el("td", "num", d.count));
    const td = el("td");
    const label = d.status === "cleared" ? `CLEARED ${d.cleared_at} s (Mode 04)` : d.active ? "ACTIVE" : `STORED, inactive since ${d.inactive_since} s`;
    td.appendChild(el("span", `st ${d.status}`, label));
    tr.appendChild(td);
    tb.appendChild(tr);
  }
}

function renderObd() {
  const box = $("obd-list");
  if (box.dataset.n === String(M.obd.length)) return;
  box.dataset.n = String(M.obd.length);
  box.textContent = "";
  if (!M.obd.length) { box.appendChild(el("div", "empty", "The scan tool connects at t = 60 s")); return; }
  for (const o of M.obd) {
    const c = el("div", "obd");
    const h = el("div", "obd-h"); h.appendChild(el("b", "", o.name)); h.appendChild(el("span", "", `t = ${o.t} s`));
    c.appendChild(h);
    const rq = el("div", "hex"); rq.appendChild(document.createTextNode("REQ  0x7DF  ")); rq.appendChild(el("b", "", o.request)); c.appendChild(rq);
    for (const f of o.frames) { const rs = el("div", "hex"); rs.appendChild(document.createTextNode("RESP 0x7E8  ")); rs.appendChild(el("b", "", f)); c.appendChild(rs); }
    c.appendChild(el("div", "dec", o.decoded));
    box.appendChild(c);
  }
}

function renderGps() {
  const tb = $("gps-table").tBodies[0];
  if (tb.dataset.n === String(M.gps.length)) return;
  tb.dataset.n = String(M.gps.length);
  tb.textContent = "";
  if (!M.gps.length) {
    const tr = el("tr", "empty"); const td = el("td", "", "No GPS fixes yet"); td.colSpan = 5; tr.appendChild(td); tb.appendChild(tr);
    set("g-now", "--");
    return;
  }
  const g = M.gps[M.gps.length - 1];
  set("g-now", `${g.lat}, ${g.lon}  (${g.row},${g.col}) at t=${g.t}s`);
  M.gps.slice().reverse().forEach((p, i) => {
    const tr = el("tr", i === 0 ? "flash" : "");
    for (const v of [p.t, p.row, p.col, p.lat, p.lon]) tr.appendChild(el("td", "num", v));
    tb.appendChild(tr);
  });
}

function renderTickTable() {
  const tb = $("tick-table").tBodies[0];
  while (tb.rows.length < M.ticks.length) {
    const t = M.ticks[tb.rows.length];
    const tr = el("tr");
    for (const [v, cls] of [[t.t, "num"], [t.state, ""], [t.speed.toFixed(1), "num"], [t.target.toFixed(0), "num"], [t.pwm.toFixed(1), "num"],
      [t.brake ? "ON" : "OFF", ""], [t.battery.soc.toFixed(2), "num"], [t.thermal.coolant_c.toFixed(1), "num"], [t.thermal.batt_temp_c.toFixed(1), "num"],
      [t.thermal.fan_on ? "ON" : "OFF", ""], [`(${t.nav.pos[0]},${t.nav.pos[1]})`, ""], [t.warnings.names.join(", ") || "-", ""]]) {
      tr.appendChild(el("td", cls, v));
    }
    tb.appendChild(tr);
  }
}

function renderRun() {
  const info = $("run-info");
  info.textContent = "";
  if (!STATUS.run_id) { info.textContent = "No run yet."; $("run-files").textContent = ""; $("btn-verify").disabled = true; return; }
  const sc = CONFIG ? CONFIG.scenarios.find((s) => s.id === STATUS.scenario) : null;
  const rows = [["Scenario", sc ? sc.label : STATUS.scenario], ["Command", STATUS.command || (sc ? sc.command : "")],
    ["PID", STATUS.pid], ["Tick", `${STATUS.tick_ms} ms per simulated second`], ["Records", M.lastSeq + 1],
    ["Exit code", STATUS.returncode === null ? "--" : STATUS.returncode], ["Run folder", STATUS.run_dir]];
  for (const [k, v] of rows) { const d = el("div"); d.appendChild(el("b", "", `${k}: `)); d.appendChild(document.createTextNode(String(v))); info.appendChild(d); }
  const files = $("run-files");
  const fk = STATUS.run_id + STATUS.status;
  if (files.dataset.key !== fk) {
    files.dataset.key = fk;
    files.textContent = "";
    for (const f of ["simulation_output.txt", "gps.csv", "dtc_report.txt", "telemetry.jsonl"]) {
      const a = el("a", "", f); a.href = `/api/files/${f}?run=${encodeURIComponent(STATUS.run_id)}&s=${STATUS.status}`; a.target = "_blank"; a.rel = "noopener";
      files.appendChild(a);
    }
  }
  $("btn-verify").disabled = !["completed", "crashed", "stopped"].includes(STATUS.status);
}

function clearViews() {
  for (const id of ["v2v-log", "can-log", "event-log", "obd-list", "b-chips", "t-chips", "alerts"]) { const e = $(id); delete e.dataset.n; delete e.dataset.key; }
  for (const id of ["dtc-table", "gps-table"]) { const tb = $(id).tBodies[0]; delete tb.dataset.n; delete tb.dataset.key; }
  $("tick-table").tBodies[0].textContent = "";
  $("verify-list").textContent = "";
  buildNav(null);
  if (charts.soc) renderCharts();
  scheduleRender();
}

/* ------------------------------------------------------------------ top bar + controls */
function renderTop(t) {
  const st = STATUS.status || "idle";
  const pill = $("sim-status");
  pill.className = `pill pill-${st}`;
  pill.querySelector("b").textContent = { idle: "Idle", running: STATUS.stalled ? "Running (stalled)" : "Running", paused: "Paused",
    completed: "Completed", crashed: "Crashed", stopped: "Stopped" }[st] || st;
  const last = M.start ? M.start.last_tick : 70;
  set("sim-duration", String(last));
  set("sim-time", t ? String(t.t) : "--");
  $("sim-progress").style.width = `${t ? (t.t / last) * 100 : 0}%`;
  const busy = st === "running" || st === "paused";
  $("btn-start").disabled = busy || !CONFIG || !CONFIG.binary.exists;
  $("btn-pause").disabled = !busy;
  $("btn-pause").textContent = st === "paused" ? "Resume" : "Pause";
  $("scenario").disabled = busy;
  $("tick-ms").disabled = busy;
  const banner = $("banner");
  if (st === "crashed") { banner.hidden = false; banner.className = "banner"; banner.textContent = STATUS.message; }
  else if (banner.dataset.sticky !== "1") banner.hidden = true;
}

let renderQueued = false;
function scheduleRender() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(() => { renderQueued = false; render(); });
}
function render() {
  const t = M.ticks.length ? M.ticks[M.ticks.length - 1] : null;
  renderTop(t);
  renderAlerts(t);
  renderVehicle(t);
  renderNav(t);
  renderNavInfo(t);
  renderSafety(t);
  renderBattery(t);
  renderThermal(t);
  renderCharts();
  renderDtc(t);
  renderObd();
  renderGps();
  renderLog("event-log", M.events, "Start a simulation to see events", 300);
  renderTickTable();
  renderRun();
}

function showError(msg) {
  const b = $("banner");
  b.hidden = false; b.className = "banner"; b.textContent = msg; b.dataset.sticky = "1";
  setTimeout(() => { b.dataset.sticky = ""; if (STATUS.status !== "crashed") b.hidden = true; }, 8000);
}
async function post(path, body) {
  try {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) });
    const j = await r.json();
    if (!r.ok) showError(j.error || `request failed (${r.status})`);
    return j;
  } catch (e) {
    showError(`cannot reach dashboard server: ${e.message}`);
    return null;
  }
}

$("btn-start").addEventListener("click", () => post("/api/start", { scenario: $("scenario").value, tick_ms: +$("tick-ms").value }));
$("btn-pause").addEventListener("click", () => post(STATUS.status === "paused" ? "/api/resume" : "/api/pause"));
$("btn-reset").addEventListener("click", () => post("/api/reset"));
$("btn-verify").addEventListener("click", async () => {
  const ul = $("verify-list");
  ul.textContent = "";
  ul.appendChild(el("li", "", "Verifying..."));
  const r = await fetch("/api/verify");
  const j = await r.json();
  ul.textContent = "";
  if (!r.ok) { ul.appendChild(el("li", "fail", j.error)); return; }
  for (const c of j.checks) ul.appendChild(el("li", c.pass ? "pass" : "fail", c.name + (c.detail ? ` - ${c.detail}` : "")));
  ul.appendChild(el("li", `sum ${j.passed === j.total ? "pass" : "fail"}`, `${j.passed}/${j.total} checks passed`));
});

/* ------------------------------------------------------------------ stream */
function connect() {
  const es = new EventSource("/api/stream");
  es.addEventListener("open", () => { connected = true; scheduleRender(); });
  es.addEventListener("error", () => { connected = false; scheduleRender(); });
  es.addEventListener("status", (ev) => {
    const s = JSON.parse(ev.data);
    if (s.run_id !== M.runId) resetModel(s.run_id);
    STATUS = s;
    scheduleRender();
  });
  es.addEventListener("record", (ev) => {
    const [run] = (ev.lastEventId || "").split(":");
    if (run && run !== M.runId) resetModel(run);
    applyRecord(JSON.parse(ev.data));
    scheduleRender();
  });
}

async function init() {
  buildGauge();
  buildNav(null);
  buildCharts();
  resetModel(null);
  try {
    CONFIG = await (await fetch("/api/config")).json();
    for (const s of CONFIG.scenarios) { const o = el("option", "", s.label); o.value = s.id; $("scenario").appendChild(o); }
    for (const ms of CONFIG.tick_speeds) {
      const o = el("option", "", `${ms} ms / s${ms === 1000 ? " (real time)" : ""}`); o.value = ms;
      if (ms === CONFIG.default_tick_ms) o.selected = true;
      $("tick-ms").appendChild(o);
    }
    if (!CONFIG.binary.exists) showError(`SmartEV binary not found (${CONFIG.binary.path}). Run "make" in the project folder.`);
    else if (CONFIG.binary.stale) showError("build/smartev is older than the C sources - run \"make\" to rebuild.");
    if (!CONFIG.v2v_port_free) showError("UDP port 5005 is busy - another SmartEV simulation seems to be running.");
  } catch (e) {
    showError(`cannot load configuration: ${e.message}`);
  }
  connect();
}
init();

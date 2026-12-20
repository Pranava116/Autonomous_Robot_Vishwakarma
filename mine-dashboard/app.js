/*
 * app.js : MINUSZERO mine safety dashboard. UI, cave map, DEMO and LIVE data.
 * No libraries, no network except the rover Pi in LIVE mode. Thresholds: config.js.
 */
(function () {
  "use strict";
  const C = window.MZ_CONFIG;
  const $ = (id) => document.getElementById(id);

  /* ---------- small helpers ---------- */
  const store = {
    get(k, d) { try { const v = localStorage.getItem("mz." + k); return v === null ? d : JSON.parse(v); } catch (e) { return d; } },
    set(k, v) { try { localStorage.setItem("mz." + k, JSON.stringify(v)); } catch (e) { /* private mode: fine */ } },
  };
  const NONE = -1, SAFE = 0, WARN = 1, DANGER = 2;
  const LVL_NAME = { [-1]: "NO SENSOR", 0: "SAFE", 1: "WARNING", 2: "DANGER" };
  const LVL_CLS = { [-1]: "lvl-none", 0: "lvl-safe", 1: "lvl-warn", 2: "lvl-danger" };
  const LVL_COLOR = { [-1]: "#6b7280", 0: "#22c55e", 1: "#f59e0b", 2: "#ef4444" };
  const pad2 = (n) => String(n).padStart(2, "0");
  const hms = (ms) => { const d = new Date(ms); return `${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}`; };
  const hm = (ms) => { const d = new Date(ms); return `${pad2(d.getHours())}:${pad2(d.getMinutes())}`; };
  const dur = (s) => { s = Math.max(0, Math.floor(s)); return `${pad2(Math.floor(s / 3600))}:${pad2(Math.floor(s / 60) % 60)}:${pad2(s % 60)}`; };
  const ascii = (f) => f.replace(/₂/g, "2").replace(/₄/g, "4");
  const fmtV = (g, v) => v.toFixed(g.decimals);
  const fmtLim = (n) => String(+n.toFixed(3));
  const xy = (x, y) => `(${x.toFixed(1)}, ${y.toFixed(1)})`;
  const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

  function rawLevel(g, v) {
    if (g.direction === "low") {
      if (v < g.danger) return DANGER;
      if (v < g.warn) return WARN;
      if (g.warnHigh != null && v >= g.warnHigh) return WARN;
      return SAFE;
    }
    if (v >= g.danger) return DANGER;
    if (v >= g.warn) return WARN;
    return SAFE;
  }
  function reason(g, v, lvl) {
    const f = g.formula, u = g.unit;
    if (lvl === SAFE) return `${f} ${fmtV(g, v)} ${u}`;
    if (g.direction === "low") {
      if (g.warnHigh != null && v >= g.warnHigh) return `${f} ${fmtV(g, v)} ${u} above ${fmtLim(g.warnHigh)} ${u} limit (oxygen-enriched)`;
      return `${f} ${fmtV(g, v)} ${u} below ${fmtLim(lvl === DANGER ? g.danger : g.warn)} ${u} limit`;
    }
    return `${f} ${fmtV(g, v)} ${u} above ${fmtLim(lvl === DANGER ? g.danger : g.warn)} ${u} limit`;
  }

  /* ---------- state ---------- */
  let mode = store.get("mode", "demo") === "live" ? "live" : "demo";
  let piUrl = store.get("piUrl", C.piUrl) || C.piUrl;
  let alarmOn = store.get("alarm", true) !== false;
  let simSpeed = Number(store.get("simSpeed", 5)) || 5;

  const state = {};
  function resetState() {
    state.gas = {};
    for (const g of C.gases) state.gas[g.key] = { value: null, level: NONE, pend: null, pendSince: 0, hist: [] };
    state.overall = NONE;
    state.path = [];
    state.people = [];
    state.peopleAvailable = mode === "demo";
    state.rover = { has: false, x: 0, y: 0, hd: 0, speed: 0, dist: 0, t0: null, tNow: null, lastT: null, lastX: 0, lastY: 0, lastWall: 0, glitchLogged: 0 };
    state.statusText = "";
    state.battery = null;
    state.bounds = null;
  }
  resetState();

  /* ---------- event log ---------- */
  const logEl = $("log");
  const logLines = [];
  function log(tMs, text, cls) {
    const line = `${hms(tMs)} ${text}`;
    logLines.push(line);
    if (logLines.length > 500) logLines.shift();
    const li = document.createElement("li");
    li.textContent = line;
    if (cls) li.className = cls;
    logEl.prepend(li);
    while (logEl.children.length > 500) logEl.lastChild.remove();
  }
  $("logClear").onclick = () => { logEl.textContent = ""; logLines.length = 0; };

  /* ---------- gas cards ---------- */
  const cards = {};
  for (const g of C.gases) {
    const el = document.createElement("article");
    el.className = "gas lvl-none";
    const lim = g.direction === "low"
      ? `warn &lt; ${fmtLim(g.warn)} · danger &lt; ${fmtLim(g.danger)} ${g.unit}`
      : `warn ${fmtLim(g.warn)} · danger ${fmtLim(g.danger)} ${g.unit}`;
    el.innerHTML = `<div class="gas-head"><span class="gas-name"><b>${g.formula}</b>${esc(g.name)}</span><span class="badge lvl-none">NO SENSOR</span></div>
      <div class="gas-val">–<small>${esc(g.unit)}</small></div>
      <canvas aria-label="${esc(g.name)} trend, last ${C.sparkSeconds / 60} minutes"></canvas>
      <div class="gas-lim">${lim}${g.reference ? " · " + esc(g.reference) : ""}</div>`;
    $("gasGrid").appendChild(el);
    cards[g.key] = { el, badge: el.querySelector(".badge"), val: el.querySelector(".gas-val"), cv: el.querySelector("canvas") };
  }

  function setGas(g, v, tMs) {
    const s = state.gas[g.key];
    if (v == null || !isFinite(v)) { s.value = null; s.level = NONE; s.pend = null; return; }
    s.value = v;
    s.hist.push({ t: tMs, v });
    while (s.hist.length && s.hist[0].t < tMs - C.sparkSeconds * 1000) s.hist.shift();
    const raw = rawLevel(g, v);
    let next = s.level;
    if (s.level === NONE || raw > s.level) { next = raw; s.pend = null; }
    else if (raw < s.level) {
      if (s.pend !== raw) { s.pend = raw; s.pendSince = tMs; }
      else if (tMs - s.pendSince >= C.downgradeHoldS * 1000) { next = raw; s.pend = null; }
    } else s.pend = null;
    if (next !== s.level) {
      const prev = s.level;
      s.level = next;
      if (!(prev === NONE && next === SAFE)) {
        const where = state.rover.has ? ` at ${xy(state.rover.x, state.rover.y)}` : "";
        log(tMs, `${ascii(g.formula)} ${fmtV(g, v)} ${g.unit} ${LVL_NAME[next]}${where}`, LVL_CLS[next]);
      }
    }
  }

  function computeOverall(tMs) {
    let lvl = NONE;
    for (const g of C.gases) lvl = Math.max(lvl, state.gas[g.key].level);
    const prev = state.overall;
    state.overall = lvl;
    if (lvl === DANGER && prev !== DANGER) {
      log(tMs, `AIR DANGER: ${bannerReason()}`, "lvl-danger");
      alarmKick();
    }
  }

  function bannerReason() {
    const lvl = state.overall;
    if (lvl === NONE) return mode === "live" ? "No gas sensors on the rover yet: air quality unknown" : "waiting for data";
    if (lvl === SAFE) return "All gases within limits";
    const parts = [];
    for (const g of C.gases) { const s = state.gas[g.key]; if (s.level === lvl) parts.push(reason(g, s.value, lvl)); }
    return parts.join(" · ");
  }

  /* ---------- rover pose, speed, distance ---------- */
  function processPose(x, y, hd, tSec, wallMs) {
    const R = state.rover;
    R.x = x; R.y = y; R.hd = ((hd % 360) + 360) % 360; R.has = true;
    if (R.t0 == null) R.t0 = tSec;
    R.tNow = tSec;
    if (R.lastT != null) {
      const dt = tSec - R.lastT;
      if (dt <= 0) return;
      const d = Math.hypot(x - R.lastX, y - R.lastY);
      if (dt > 5) {
        R.speed = 0;                                  // long gap: start measuring again
      } else if (d / dt > C.maxSpeedMps) {
        if (wallMs - R.glitchLogged > 10000) { R.glitchLogged = wallMs; log(tSec * 1000, `tracking jump ignored: ${d.toFixed(1)} m in ${dt.toFixed(1)} s`, "ev-info"); }
      } else {
        R.dist += d;
        R.speed += C.speedSmoothing * (d / dt - R.speed);
      }
    }
    R.lastX = x; R.lastY = y; R.lastT = tSec; R.lastWall = wallMs;
    const last = state.path[state.path.length - 1];
    if (!last || Math.hypot(x - last.x, y - last.y) >= 0.25 || last.lvl !== state.overall) {
      state.path.push({ x, y, lvl: state.overall });
      if (state.path.length > 40000) state.path.splice(0, 10000);
    }
  }

  /* ---------- DEMO ---------- */
  let sim = null, demoTimer = null, simWall0 = 0, lastReal = 0, gridCv = null, gridCtx = null, gridImg = null;
  const simMs = () => simWall0 + sim.t * 1000;

  function newGridLayer() {
    gridCv = document.createElement("canvas");
    gridCv.width = sim.w; gridCv.height = sim.h;
    gridCtx = gridCv.getContext("2d");
    gridImg = gridCtx.createImageData(sim.w, sim.h);
    state.bounds = null;
  }
  function applyMapChanges() {
    const ch = sim.changed;
    if (!ch.length) return;
    const W = sim.w, H = sim.h, px = gridImg.data;
    let b = state.bounds || { i0: 1e9, i1: -1e9, j0: 1e9, j1: -1e9 };
    for (let n = 0; n < ch.length; n++) {
      const idx = ch[n], i = idx % W, j = (idx / W) | 0, o = ((H - 1 - j) * W + i) * 4, v = sim.known[idx];
      if (v === 1) { px[o] = 36; px[o + 1] = 44; px[o + 2] = 56; px[o + 3] = 255; }
      else if (v === 2) { px[o] = 200; px[o + 1] = 179; px[o + 2] = 138; px[o + 3] = 255; }
      if (i < b.i0) b.i0 = i; if (i > b.i1) b.i1 = i; if (j < b.j0) b.j0 = j; if (j > b.j1) b.j1 = j;
    }
    state.bounds = b;
    ch.length = 0;
    gridCtx.putImageData(gridImg, 0, 0);
    mapDirty = true;
  }

  function startDemo() {
    sim = new window.MZSim(store.get("demoSeed", 7));
    simWall0 = Date.now();
    newGridLayer();
    lastReal = performance.now();
    log(Date.now(), "DEMO mode: simulated cave, rover and gas data", "ev-info");
    demoTick();
    demoTimer = setInterval(demoTick, 100);
  }
  function stopDemo() { clearInterval(demoTimer); demoTimer = null; }

  function demoTick() {
    const now = performance.now();
    let rem = (Math.min(now - lastReal, 500) / 1000) * simSpeed;
    lastReal = now;
    while (rem > 1e-6) { const d = Math.min(0.1, rem); sim.step(d); rem -= d; }
    const tMs = simMs();
    for (const e of sim.events.splice(0)) {
      if (e.type === "newcave") {
        resetState();
        newGridLayer();
        simWall0 = Date.now() - sim.t * 1000;
        log(Date.now(), `DEMO: new cave generated (seed ${e.seed}), exploring again`, "ev-info");
        view.follow = true; setFollowBtn();
      } else if (e.type === "person") {
        const p = e.person, t = simWall0 + p.tFound * 1000, dE = Math.hypot(p.x, p.y);
        state.people.push({ id: p.id, x: p.x, y: p.y, tMs: t, lvl: state.overall, dE });
        log(t, `PERSON ${p.id} found at ${xy(p.x, p.y)}, ${dE.toFixed(0)} m from entrance, air ${LVL_NAME[state.overall]}`, "ev-person");
        renderPeople();
      } else if (e.type === "phase") {
        log(tMs, `rover: ${e.text}`, "ev-info");
      } else if (e.type === "done") {
        log(tMs, `rover: exploration complete, ${state.rover.dist.toFixed(0)} m driven, ${state.people.length} people found`, "ev-info");
      }
    }
    for (const g of C.gases) setGas(g, sim.gas[g.key], tMs);
    computeOverall(tMs);
    processPose(sim.rover.x, sim.rover.y, sim.rover.headingDeg, sim.t, now);
    state.statusText = sim.phase;
    applyMapChanges();
    mapDirty = true;
    renderPanels();
  }

  /* ---------- LIVE ---------- */
  let liveTimer = null, liveBusy = false, liveOk = null, liveImg = null, liveImgBusy = false, liveImgOk = null, livePeopleSeen = new Set();
  const base = () => piUrl.replace(/\/+$/, "");

  function startLive() {
    liveOk = null; liveImg = null; liveImgOk = null; livePeopleSeen = new Set(); liveView.fitted = false;
    log(Date.now(), `LIVE mode: reading ${base()}/status.json every ${C.pollMs} ms`, "ev-info");
    setLiveBadge();
    liveTick();
    liveTimer = setInterval(liveTick, C.pollMs);
  }
  function stopLive() { clearInterval(liveTimer); liveTimer = null; }

  function setLiveBadge() {
    const b = $("liveBadge");
    b.className = "pill " + (liveOk ? "pill-ok" : "pill-off");
    b.textContent = liveOk == null ? "LIVE: connecting…" : liveOk ? "LIVE: connected" : "LIVE: rover not answering";
  }

  function liveTick() {
    pollImage();
    if (liveBusy) return;
    liveBusy = true;
    const ac = new AbortController(), to = setTimeout(() => ac.abort(), 2500);
    fetch(`${base()}/status.json?t=${Date.now()}`, { cache: "no-store", signal: ac.signal })
      .then((r) => { if (!r.ok) throw new Error("HTTP " + r.status); return r.json(); })
      .then((s) => { if (mode === "live") onStatus(s || {}); })
      .catch((err) => {
        if (mode !== "live") return;
        if (liveOk !== false) log(Date.now(), `LIVE: no answer from ${base()} (${err.name === "AbortError" ? "timeout" : err.message})`, "lvl-warn");
        liveOk = false; setLiveBadge();
        state.statusText = "rover not answering";
        renderPanels();
      })
      .finally(() => { clearTimeout(to); liveBusy = false; });
  }

  function onStatus(s) {
    const wall = Date.now();
    if (liveOk !== true) { log(wall, `LIVE: connected to ${base()}`, "lvl-safe"); }
    liveOk = true; setLiveBadge();
    const tSec = typeof s.time === "number" ? s.time : wall / 1000;
    const tMs = tSec * 1000;
    if (Array.isArray(s.pose) && s.pose.length >= 3 && s.pose.every((n) => typeof n === "number")) {
      processPose(s.pose[0], s.pose[1], s.pose[2], tSec, performance.now());
    }
    for (const g of C.gases) {
      const v = s[g.field];
      setGas(g, typeof v === "number" ? v : null, tMs);
    }
    computeOverall(tMs);
    if (Array.isArray(s.people)) {
      state.peopleAvailable = true;
      for (const p of s.people) {
        if (!p || p.id == null || livePeopleSeen.has(String(p.id))) continue;
        livePeopleSeen.add(String(p.id));
        const x = +p.x || 0, y = +p.y || 0, t = typeof p.t === "number" ? p.t * 1000 : wall;
        state.people.push({ id: p.id, x, y, tMs: t, lvl: state.overall, dE: Math.hypot(x, y) });
        log(t, `PERSON ${p.id} reported at ${xy(x, y)}, ${Math.hypot(x, y).toFixed(0)} m from entrance`, "ev-person");
      }
    } else state.peopleAvailable = false;
    state.battery = typeof s.battery === "number" ? s.battery : null;
    const age = wall / 1000 - tSec;
    const first = String(s.msg || s.status || "").split("\n")[0].slice(0, 90);
    state.statusText = (s.mission ? `MISSION: ${s.mission}` : "idle") + (first ? ` · ${first}` : "") +
      (age > 3 ? ` · status ${age.toFixed(0)} s old` : "") + (s.pose == null ? " · no position (tracking lost?)" : "");
    renderPanels();
    renderPeople();
  }

  function pollImage() {
    if (liveImgBusy) return;
    liveImgBusy = true;
    const im = new Image();
    im.onload = () => {
      liveImgBusy = false; if (mode !== "live") return;
      liveImg = im; liveImgOk = true; mapDirty = true;
      if (!liveView.fitted) fitLive();
      $("mapNote").hidden = true;
    };
    im.onerror = () => {
      liveImgBusy = false; if (mode !== "live") return;
      liveImgOk = false;
      $("mapNote").hidden = false;
      $("mapNote").textContent = `No map picture from ${base()}/view/lidar.jpg yet. Is start_pi.sh running?`;
    };
    im.src = `${base()}/view/lidar.jpg?t=${Date.now()}`;
  }

  /* ---------- panels ---------- */
  function renderPanels() {
    for (const g of C.gases) {
      const s = state.gas[g.key], c = cards[g.key];
      const cls = LVL_CLS[s.level];
      if (c.el.className !== "gas " + cls) c.el.className = "gas " + cls;
      c.badge.className = "badge " + cls;
      c.badge.textContent = LVL_NAME[s.level];
      c.val.innerHTML = (s.value == null ? "–" : fmtV(g, s.value)) + `<small>${esc(g.unit)}</small>`;
    }
    const b = $("banner"), lvl = state.overall;
    b.className = "banner " + LVL_CLS[lvl];
    $("bannerLevel").textContent = lvl === NONE ? "UNKNOWN" : LVL_NAME[lvl];
    $("bannerReason").textContent = bannerReason();

    const R = state.rover;
    if (mode === "live" && R.has && performance.now() - R.lastWall > 2500) R.speed = 0;
    $("spdMs").textContent = R.has ? R.speed.toFixed(2) : "–";
    $("spdKmh").textContent = R.has ? (R.speed * 3.6).toFixed(2) : "–";
    $("distT").textContent = R.has ? R.dist.toFixed(1) : "–";
    $("runT").textContent = R.t0 != null ? dur(R.tNow - R.t0) : "–";
    $("distE").textContent = R.has ? Math.hypot(R.x, R.y).toFixed(1) : "–";
    $("hdg").textContent = R.has ? `${Math.round(R.hd)}°` : "–";
    $("pos").textContent = R.has ? xy(R.x, R.y) : "–";
    $("batt").textContent = state.battery == null ? "no sensor" : `${Math.round(state.battery)} %`;
    $("roverState").textContent = state.statusText;
  }

  let peopleKey = "";
  function renderPeople() {
    const key = mode + state.peopleAvailable + state.people.length;
    if (key === peopleKey) return;
    peopleKey = key;
    const ul = $("people");
    ul.textContent = "";
    $("peopleCount").textContent = state.people.length;
    if (!state.people.length) {
      const li = document.createElement("li");
      li.className = "empty";
      li.textContent = !state.peopleAvailable ? "No person detector on the rover yet (status.json has no \"people\")."
        : mode === "demo" ? "No one found yet, searching the side chambers…" : "No one reported yet.";
      ul.appendChild(li);
      return;
    }
    for (const p of state.people) {
      const li = document.createElement("li");
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "person";
      btn.innerHTML = `<span class="p-top"><span>Person ${esc(p.id)}</span><span class="badge ${LVL_CLS[p.lvl]}">air ${p.lvl === NONE ? "unknown" : LVL_NAME[p.lvl]}</span></span>
        <span class="p-sub">${xy(p.x, p.y)} · ${p.dE.toFixed(0)} m from entrance · found ${hms(p.tMs)}</span>`;
      btn.title = mode === "demo" ? "Centre the map on this person" : "The live map is a picture from the Pi, so it cannot be centred on a position";
      btn.onclick = () => {
        if (mode !== "demo") return;
        view.cx = p.x; view.cy = p.y; view.scale = Math.max(view.scale, 18); view.follow = false; setFollowBtn(); mapDirty = true;
      };
      li.appendChild(btn);
      ul.appendChild(li);
    }
  }

  /* sparklines, twice a second */
  function drawSparks() {
    const dpr = window.devicePixelRatio || 1;
    for (const g of C.gases) {
      const s = state.gas[g.key], cv = cards[g.key].cv;
      const w = cv.clientWidth, h = cv.clientHeight;
      if (!w) continue;
      if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
      const ctx = cv.getContext("2d");
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      if (s.value == null || s.hist.length < 2) {
        ctx.fillStyle = "#4b5563"; ctx.font = "12px sans-serif";
        ctx.fillText(s.value == null ? "no data" : "collecting…", 2, h / 2 + 4);
        continue;
      }
      const tEnd = s.hist[s.hist.length - 1].t, tStart = tEnd - C.sparkSeconds * 1000;
      let lo = Infinity, hi = -Infinity;
      for (const p of s.hist) { lo = Math.min(lo, p.v); hi = Math.max(hi, p.v); }
      lo = Math.min(lo, g.warn); hi = Math.max(hi, g.warn);
      if (g.direction === "low") lo = Math.min(lo, g.danger);
      const span = hi - lo || 1; lo -= span * 0.1; hi += span * 0.1;
      const X = (t) => ((t - tStart) / (tEnd - tStart)) * (w - 2) + 1, Y = (v) => h - 2 - ((v - lo) / (hi - lo)) * (h - 4);
      ctx.setLineDash([3, 3]); ctx.lineWidth = 1;
      for (const [lim, col] of [[g.warn, "#f59e0b"], [g.danger, "#ef4444"]]) {
        if (lim < lo || lim > hi) continue;
        ctx.strokeStyle = col; ctx.globalAlpha = 0.6; ctx.beginPath(); ctx.moveTo(0, Y(lim)); ctx.lineTo(w, Y(lim)); ctx.stroke();
      }
      ctx.setLineDash([]); ctx.globalAlpha = 1;
      ctx.strokeStyle = LVL_COLOR[s.level]; ctx.lineWidth = 1.8; ctx.lineJoin = "round";
      ctx.beginPath();
      s.hist.forEach((p, i) => (i ? ctx.lineTo(X(p.t), Y(p.v)) : ctx.moveTo(X(p.t), Y(p.v))));
      ctx.stroke();
    }
  }
  setInterval(drawSparks, 500);

  /* ---------- map ---------- */
  const cv = $("map"), ctx = cv.getContext("2d");
  const view = { cx: 0, cy: 6, scale: 16, follow: true };          // demo: metres, scale = px per m
  const liveView = { cx: 0, cy: 0, scale: 1, fitted: false, follow: false }; // live: picture pixels
  let mapDirty = true, cssW = 0, cssH = 0;
  const V = () => (mode === "demo" ? view : liveView);

  function resizeMap() {
    const dpr = window.devicePixelRatio || 1;
    cssW = cv.clientWidth; cssH = cv.clientHeight;
    cv.width = Math.max(1, Math.round(cssW * dpr)); cv.height = Math.max(1, Math.round(cssH * dpr));
    mapDirty = true;
  }
  new ResizeObserver(resizeMap).observe(cv);
  resizeMap();

  const w2s = (v, x, y) => [cssW / 2 + (x - v.cx) * v.scale, cssH / 2 - (y - v.cy) * v.scale];
  const s2w = (v, sx, sy) => [v.cx + (sx - cssW / 2) / v.scale, v.cy - (sy - cssH / 2) / v.scale];

  function fitDemo() {
    const b = state.bounds;
    let x0, x1, y0, y1;
    if (b) { x0 = sim.x0 + b.i0 * 0.25; x1 = sim.x0 + (b.i1 + 1) * 0.25; y0 = sim.y0 + b.j0 * 0.25; y1 = sim.y0 + (b.j1 + 1) * 0.25; }
    else { x0 = -8; x1 = 8; y0 = -4; y1 = 12; }
    view.cx = (x0 + x1) / 2; view.cy = (y0 + y1) / 2;
    view.scale = Math.max(1.5, Math.min(60, Math.min((cssW - 40) / (x1 - x0), (cssH - 40) / (y1 - y0))));
    view.follow = false; setFollowBtn(); mapDirty = true;
  }
  function fitLive() {
    if (!liveImg) return;
    liveView.cx = 0; liveView.cy = 0;
    liveView.scale = Math.min(cssW / liveImg.naturalWidth, cssH / liveImg.naturalHeight) || 1;
    liveView.fitted = true; mapDirty = true;
  }
  function zoomAt(sx, sy, f) {
    const v = V(), [wx, wy] = s2w(v, sx, sy);
    const lim = mode === "demo" ? [1.2, 120] : [0.1, 20];
    v.scale = Math.max(lim[0], Math.min(lim[1], v.scale * f));
    if (v.follow) return;                       // following: stay centred on the rover
    v.cx = wx - (sx - cssW / 2) / v.scale; v.cy = wy + (sy - cssH / 2) / v.scale;
  }
  function setFollowBtn() { $("mapFollow").setAttribute("aria-pressed", String(view.follow)); }

  $("mapFollow").onclick = () => { view.follow = !view.follow; setFollowBtn(); mapDirty = true; };
  $("mapFit").onclick = () => (mode === "demo" ? fitDemo() : fitLive());
  $("mapZoomIn").onclick = () => { zoomAt(cssW / 2, cssH / 2, 1.4); mapDirty = true; };
  $("mapZoomOut").onclick = () => { zoomAt(cssW / 2, cssH / 2, 1 / 1.4); mapDirty = true; };

  // pan / zoom: mouse, wheel, touch (pointer events)
  const ptrs = new Map();
  let pinch = null;
  cv.addEventListener("pointerdown", (e) => {
    cv.setPointerCapture(e.pointerId);
    ptrs.set(e.pointerId, { x: e.offsetX, y: e.offsetY, x0: e.offsetX, y0: e.offsetY });
    cv.classList.add("dragging");
    pinch = null;
  });
  cv.addEventListener("pointermove", (e) => {
    const p = ptrs.get(e.pointerId);
    if (!p) return;
    const v = V();
    if (ptrs.size === 1) {
      const dx = e.offsetX - p.x, dy = e.offsetY - p.y;
      if (v.follow && Math.hypot(e.offsetX - p.x0, e.offsetY - p.y0) > 4) { v.follow = false; setFollowBtn(); }
      if (!v.follow) { v.cx -= dx / v.scale; v.cy += dy / v.scale; }
    }
    p.x = e.offsetX; p.y = e.offsetY;
    if (ptrs.size === 2) {
      const [a, b] = [...ptrs.values()];
      const d = Math.hypot(a.x - b.x, a.y - b.y), mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
      if (pinch) {
        if (v.follow) { v.follow = false; setFollowBtn(); }
        v.cx -= (mx - pinch.mx) / v.scale; v.cy += (my - pinch.my) / v.scale;
        if (pinch.d > 0) zoomAt(mx, my, d / pinch.d);
      }
      pinch = { d, mx, my };
    }
    mapDirty = true;
  });
  const up = (e) => { ptrs.delete(e.pointerId); pinch = null; if (!ptrs.size) cv.classList.remove("dragging"); };
  cv.addEventListener("pointerup", up);
  cv.addEventListener("pointercancel", up);
  cv.addEventListener("wheel", (e) => { e.preventDefault(); zoomAt(e.offsetX, e.offsetY, Math.exp(-e.deltaY * 0.0015)); mapDirty = true; }, { passive: false });

  function label(x, y, text, color) {
    ctx.font = "600 12px -apple-system, Segoe UI, Roboto, sans-serif";
    const w = ctx.measureText(text).width + 10;
    let lx = x + 10, ly = y - 24;
    if (lx + w > cssW - 4) lx = x - 10 - w;
    if (ly < 4) ly = y + 10;
    ctx.fillStyle = "rgba(9,11,14,0.88)"; ctx.strokeStyle = color; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.rect(lx, ly, w, 18); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#f3f4f6"; ctx.fillText(text, lx + 5, ly + 13);
  }

  function drawScaleBar(v) {
    const target = 110 / v.scale;
    const p = Math.pow(10, Math.floor(Math.log10(target)));
    const m = [5, 2, 1].map((k) => k * p).find((n) => n <= target) || p;
    const px = m * v.scale, x = 14, y = cssH - 16;
    ctx.fillStyle = "rgba(9,11,14,0.75)"; ctx.fillRect(x - 6, y - 20, px + 12, 28);
    ctx.strokeStyle = "#e5e7eb"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(x, y - 5); ctx.lineTo(x, y); ctx.lineTo(x + px, y); ctx.lineTo(x + px, y - 5); ctx.stroke();
    ctx.fillStyle = "#e5e7eb"; ctx.font = "12px sans-serif";
    ctx.fillText(`${m >= 1 ? m : m.toFixed(1)} m`, x + 2, y - 8);
  }

  function drawDemoMap() {
    const v = view, R = state.rover;
    if (v.follow && R.has) { v.cx += (R.x - v.cx) * 0.25; v.cy += (R.y - v.cy) * 0.25; }
    // explored cave
    if (gridCv) {
      const [sx, sy] = w2s(v, sim.x0, sim.y0 + sim.h * 0.25);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(gridCv, sx, sy, sim.w * 0.25 * v.scale, sim.h * 0.25 * v.scale);
    }
    // entrance
    const [ex, ey] = w2s(v, 0, 0);
    ctx.fillStyle = "#38bdf8"; ctx.strokeStyle = "#04121c"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(ex, ey - 11); ctx.lineTo(ex + 10, ey - 2); ctx.lineTo(ex + 7, ey - 2); ctx.lineTo(ex + 7, ey + 8);
    ctx.lineTo(ex - 7, ey + 8); ctx.lineTo(ex - 7, ey - 2); ctx.lineTo(ex - 10, ey - 2); ctx.closePath(); ctx.fill(); ctx.stroke();
    label(ex, ey + 30, "ENTRANCE / HOME", "#38bdf8");
    // path, coloured by the air at each point
    const P = state.path;
    if (P.length > 1) {
      ctx.lineWidth = Math.max(2.5, Math.min(6, 0.25 * v.scale)); ctx.lineCap = "round"; ctx.lineJoin = "round";
      let i = 0;
      while (i < P.length - 1) {
        const lvl = P[i + 1].lvl;
        ctx.strokeStyle = LVL_COLOR[lvl];
        ctx.beginPath();
        let [sx, sy] = w2s(v, P[i].x, P[i].y); ctx.moveTo(sx, sy);
        while (i < P.length - 1 && P[i + 1].lvl === lvl) { i++; [sx, sy] = w2s(v, P[i].x, P[i].y); ctx.lineTo(sx, sy); }
        ctx.stroke();
      }
    }
    // people
    for (const p of state.people) {
      const [sx, sy] = w2s(v, p.x, p.y);
      ctx.fillStyle = "#f472b6"; ctx.strokeStyle = "#fff"; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(sx, sy, 7, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(sx - 3.5, sy); ctx.lineTo(sx + 3.5, sy); ctx.moveTo(sx, sy - 3.5); ctx.lineTo(sx, sy + 3.5); ctx.stroke();
      label(sx, sy, `Person ${p.id}, ${p.dE.toFixed(0)} m from entrance, detected ${hm(p.tMs)}`, "#f472b6");
    }
    // rover
    if (R.has) {
      const [sx, sy] = w2s(v, R.x, R.y), a = (R.hd * Math.PI) / 180, s = Math.max(9, 0.5 * v.scale);
      const dx = Math.sin(a), dy = -Math.cos(a);
      ctx.fillStyle = "#38bdf8"; ctx.strokeStyle = "#04121c"; ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(sx + dx * s * 1.3, sy + dy * s * 1.3);
      ctx.lineTo(sx - dx * s * 0.8 - dy * s * 0.8, sy - dy * s * 0.8 + dx * s * 0.8);
      ctx.lineTo(sx - dx * s * 0.4, sy - dy * s * 0.4);
      ctx.lineTo(sx - dx * s * 0.8 + dy * s * 0.8, sy - dy * s * 0.8 - dx * s * 0.8);
      ctx.closePath(); ctx.fill(); ctx.stroke();
    }
    drawScaleBar(v);
  }

  function drawLiveMap() {
    const v = liveView;
    if (!liveImg) {
      ctx.fillStyle = "#6b7280"; ctx.font = "14px sans-serif"; ctx.textAlign = "center";
      ctx.fillText(liveImgOk === false ? "no map picture from the rover" : "waiting for the rover's map…", cssW / 2, cssH / 2);
      ctx.textAlign = "start";
      return;
    }
    const iw = liveImg.naturalWidth, ih = liveImg.naturalHeight, [sx, sy] = w2s(v, -iw / 2, ih / 2);
    ctx.imageSmoothingEnabled = true;
    ctx.drawImage(liveImg, sx, sy, iw * v.scale, ih * v.scale);
  }

  function frame() {
    if (mapDirty) {
      mapDirty = mode === "demo" && view.follow;   // keep easing towards the rover
      const dpr = window.devicePixelRatio || 1;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.fillStyle = "#07090c"; ctx.fillRect(0, 0, cssW, cssH);
      if (mode === "demo" && sim) drawDemoMap(); else if (mode === "live") drawLiveMap();
    }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  /* ---------- alarm (Web Audio, no files) ---------- */
  let audio = null, alarmTimer = null;
  function unlockAudio() {
    if (!audio) { try { audio = new (window.AudioContext || window.webkitAudioContext)(); } catch (e) { audio = null; } }
    if (audio && audio.state === "suspended") audio.resume().catch(() => {});
  }
  window.addEventListener("pointerdown", unlockAudio, { passive: true });
  window.addEventListener("keydown", unlockAudio);
  function beep() {
    if (!audio || audio.state !== "running") return;
    const t = audio.currentTime;
    [[880, 0], [660, 0.22], [880, 0.44]].forEach(([f, d]) => {
      const o = audio.createOscillator(), g = audio.createGain();
      o.type = "square"; o.frequency.value = f;
      g.gain.setValueAtTime(0.0001, t + d); g.gain.exponentialRampToValueAtTime(0.12, t + d + 0.02);
      g.gain.exponentialRampToValueAtTime(0.0001, t + d + 0.18);
      o.connect(g).connect(audio.destination); o.start(t + d); o.stop(t + d + 0.2);
    });
  }
  function alarmKick() {
    if (alarmTimer) return;
    const loop = () => {
      if (state.overall !== DANGER) { clearInterval(alarmTimer); alarmTimer = null; return; }
      if (alarmOn) beep();
    };
    loop();
    alarmTimer = setInterval(loop, 1500);
  }
  function setAlarmBtn() {
    const b = $("alarmBtn");
    b.textContent = alarmOn ? "Alarm: ON" : "Alarm: OFF";
    b.classList.toggle("alarm-off", !alarmOn);
    b.setAttribute("aria-pressed", String(alarmOn));
    b.title = "Beep while the air is DANGER. Browsers only allow sound after you click or tap the page once.";
  }
  $("alarmBtn").onclick = () => { alarmOn = !alarmOn; store.set("alarm", alarmOn); setAlarmBtn(); unlockAudio(); };
  setAlarmBtn();

  /* ---------- header: mode, speed, settings ---------- */
  function applyModeUI() {
    $("modeDemo").classList.toggle("on", mode === "demo");
    $("modeLive").classList.toggle("on", mode === "live");
    $("modeDemo").setAttribute("aria-pressed", String(mode === "demo"));
    $("modeLive").setAttribute("aria-pressed", String(mode === "live"));
    $("demoBadge").hidden = mode !== "demo";
    $("liveBadge").hidden = mode !== "live";
    $("speedWrap").hidden = mode !== "demo";
    $("mapFollow").hidden = mode !== "demo";
    $("mapLegend").hidden = mode !== "demo";
    $("mapTitle").textContent = mode === "demo" ? "Cave map (simulated)" : "Live map from the rover (view/lidar.jpg)";
    $("mapNote").hidden = true;
  }
  function setMode(m) {
    if (m === mode && (demoTimer || liveTimer)) return;
    stopDemo(); stopLive();
    mode = m; store.set("mode", m);
    resetState(); peopleKey = "";
    logEl.textContent = ""; logLines.length = 0;     // never mix simulated and real events
    applyModeUI();
    if (m === "demo") { view.follow = true; setFollowBtn(); startDemo(); } else { sim = null; gridCv = null; startLive(); }
    renderPanels(); renderPeople(); mapDirty = true;
  }
  $("modeDemo").onclick = () => setMode("demo");
  $("modeLive").onclick = () => setMode("live");

  const sel = $("simSpeed");
  if (![...sel.options].some((o) => +o.value === simSpeed)) simSpeed = 5;
  sel.value = String(simSpeed);
  sel.onchange = () => { simSpeed = +sel.value; store.set("simSpeed", simSpeed); };

  $("pollMs").textContent = C.pollMs;
  $("piUrl").value = piUrl;
  $("settingsBtn").onclick = () => {
    const s = $("settings"); s.hidden = !s.hidden; $("settingsBtn").setAttribute("aria-expanded", String(!s.hidden));
  };
  function savePi(u) {
    u = (u || "").trim();
    if (!/^https?:\/\/[^\s/]+/i.test(u)) { $("piUrl").setCustomValidity("Use a full address like http://raspberrypi.local:8080"); $("piUrl").reportValidity(); return; }
    $("piUrl").setCustomValidity("");
    piUrl = u.replace(/\/+$/, ""); $("piUrl").value = piUrl; store.set("piUrl", piUrl);
    log(Date.now(), `Pi address set to ${piUrl}`, "ev-info");
    if (mode === "live") { stopLive(); resetState(); peopleKey = ""; renderPeople(); startLive(); }
  }
  $("piSave").onclick = () => savePi($("piUrl").value);
  $("piUrl").addEventListener("keydown", (e) => { if (e.key === "Enter") savePi($("piUrl").value); });
  $("piReset").onclick = () => savePi(C.piUrl);

  /* ---------- go ---------- */
  applyModeUI();
  setFollowBtn();
  if (mode === "demo") startDemo(); else startLive();
  renderPanels(); renderPeople();

  // for debugging in the browser console and for the automated check
  window.MZ = { state, log: logLines, get sim() { return sim; }, get mode() { return mode; } };
})();

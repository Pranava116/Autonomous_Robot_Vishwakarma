/*
 * sim.js : DEMO data. A made-up cave, a rover that explores it, gas that changes with position,
 * and people waiting in side chambers. Nothing here is real sensor data.
 *
 * Coordinates match the rover's status.json: x right, y forward from the start, metres.
 * heading_deg: 0 = the start direction (+y), 90 = +x (clockwise), same as rover_brain.py.
 *
 *   const sim = new MZSim(seed); sim.step(dt_seconds); sim.rover, sim.gas, sim.known, sim.events ...
 */
(function () {
  "use strict";

  function mulberry32(a) {
    return function () {
      a |= 0; a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  const DEG = Math.PI / 180;
  const dirOf = (hdDeg) => [Math.sin(hdDeg * DEG), Math.cos(hdDeg * DEG)];
  const gauss = (d, s) => Math.exp(-(d * d) / (2 * s * s));
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const smooth01 = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
  const angDiff = (a, b) => ((((a - b) % 360) + 540) % 360) - 180;

  const RES = 0.25;          // map cell size, metres
  const SENSOR_RANGE = 7.0;  // how far the rover "sees" walls
  const VMAX = 0.6;          // cruise speed, m/s (a real small rover)
  const ACCEL = 0.35;        // m/s^2

  class MZSim {
    constructor(seed) { this.reset(seed == null ? 7 : seed); }

    reset(seed) {
      this.seed = seed;
      this.rng = mulberry32(seed * 7919 + 13);
      this.t = 0;
      this.events = [];
      this.changed = [];         // known-map cells that changed since the app last looked
      this.done = false;
      this.doneT = 0;
      this.generate();
      this.buildRoute();
      this.rover = { x: 0, y: 0, headingDeg: 0, speed: 0, s: 0 };
      this.pauseLeft = 0;
      this.pausedAt = -1;
      this.revealT = 0;
      this.gas = {};
      const g0 = this.gasTruth(0, 0);
      for (const k in g0) this.gas[k] = g0[k];
      this.reveal();
      this.phase = "leaving the entrance";
    }

    /* ---------- cave ---------- */
    generate() {
      const R = this.rng, rnd = (a, b) => a + (b - a) * R();
      // main tunnel: a smooth random walk, roughly "forward" (+y)
      const main = [];
      let x = 0, y = -2.5, hd = 0, target = 0, nextTurn = 4;
      const L = 132, ph = rnd(0, 6);
      for (let s = 0; s <= L; s += 0.5) {
        if (s >= nextTurn) { target = clamp(rnd(-60, 60), -70, 70); nextTurn = s + rnd(7, 13); }
        hd += clamp(angDiff(target, hd), -3, 3);
        const r = 1.75 + 0.35 * Math.sin(s / 6.5 + ph) + 0.2 * Math.sin(s / 2.1 + 2 * ph);
        main.push({ x, y, hd, r, s });
        const d = dirOf(hd); x += d[0] * 0.5; y += d[1] * 0.5;
      }
      this.main = main;
      this.mainLen = L;

      // side chambers on short branch tunnels
      const chambers = [];
      const wanted = [13, 34, 56, 79, 104, 122, 90, 45];
      let side = R() < 0.5 ? -1 : 1;
      for (const s0 of wanted) {
        if (chambers.length >= 5) break;
        let ok = null;
        for (let attempt = 0; attempt < 10 && !ok; attempt++) {
          const sj = clamp(s0 + rnd(-3, 3), 8, L - 6);
          const j = main[Math.round(sj / 0.5)];
          const sd = attempt % 2 === 0 ? side : -side;
          const bhd = j.hd + sd * rnd(65, 100);
          const blen = rnd(6, 9);
          const pts = [];
          let bx = j.x, by = j.y, h = bhd;
          for (let s = 0; s <= blen; s += 0.5) {
            pts.push({ x: bx, y: by, r: 1.35 + 0.15 * Math.sin(s * 1.3) });
            h += rnd(-6, 6);
            const d = dirOf(h); bx += d[0] * 0.5; by += d[1] * 0.5;
          }
          const d = dirOf(h);
          const cr = rnd(4.3, 5.4);
          const c = { x: bx + d[0] * (cr - 0.8), y: by + d[1] * (cr - 0.8), r: cr };
          if (this.chamberFits(c, j.s, chambers)) ok = { junctionS: j.s, junctionI: Math.round(j.s / 0.5), branch: pts, c, entryHd: h };
        }
        if (ok) { chambers.push(ok); side = -side; }
      }
      chambers.sort((a, b) => a.junctionS - b.junctionS);
      // chamber blobs: one big circle in the middle + a few lumps
      for (const ch of chambers) {
        ch.blobs = [{ x: ch.c.x, y: ch.c.y, r: ch.c.r }];
        const n = 3 + Math.floor(R() * 3);
        for (let i = 0; i < n; i++) {
          const a = R() * 360, off = rnd(1.5, ch.c.r - 1.2), d = dirOf(a);
          ch.blobs.push({ x: ch.c.x + d[0] * off, y: ch.c.y + d[1] * off, r: rnd(2.0, 3.2) });
        }
      }
      this.chambers = chambers;

      // what is in which chamber (by order from the entrance)
      const roles = ["co", "plain", "h2s", "blackdamp", "deep"];
      chambers.forEach((ch, i) => { ch.role = roles[i] || "plain"; ch.id = i + 1; });
      this.people = [];
      const personIn = chambers.filter((c) => c.role === "co" || c.role === "h2s" || c.role === "deep");
      personIn.forEach((ch, i) => {
        const a = R() * 360, d = dirOf(a);
        ch.personAngle = a;
        this.people.push({ id: i + 1, x: ch.c.x + d[0] * 2.7, y: ch.c.y + d[1] * 2.7, found: false, tFound: null, chamber: ch.id });
      });

      // carve the true occupancy grid
      let minx = 1e9, miny = 1e9, maxx = -1e9, maxy = -1e9;
      const grow = (p, r) => { minx = Math.min(minx, p.x - r); maxx = Math.max(maxx, p.x + r); miny = Math.min(miny, p.y - r); maxy = Math.max(maxy, p.y + r); };
      main.forEach((p) => grow(p, p.r));
      chambers.forEach((ch) => { ch.branch.forEach((p) => grow(p, p.r)); ch.blobs.forEach((b) => grow(b, b.r)); });
      const M = 3;
      this.x0 = Math.floor((minx - M) / RES) * RES;
      this.y0 = Math.floor((miny - M) / RES) * RES;
      this.w = Math.ceil((maxx + M - this.x0) / RES);
      this.h = Math.ceil((maxy + M - this.y0) / RES);
      this.truth = new Uint8Array(this.w * this.h);   // 1 = open air
      this.known = new Uint8Array(this.w * this.h);   // 0 unknown, 1 free, 2 wall
      const carve = (p, r) => {
        const ci = Math.round((p.x - this.x0) / RES), cj = Math.round((p.y - this.y0) / RES), rc = Math.ceil(r / RES);
        for (let j = cj - rc; j <= cj + rc; j++) for (let i = ci - rc; i <= ci + rc; i++) {
          if (i < 0 || j < 0 || i >= this.w || j >= this.h) continue;
          const dx = (i - ci) * RES, dy = (j - cj) * RES;
          if (dx * dx + dy * dy <= r * r) this.truth[j * this.w + i] = 1;
        }
      };
      main.forEach((p) => carve(p, p.r));
      carve({ x: 0, y: -2.5 }, 2.4);                 // the entrance area
      chambers.forEach((ch) => { ch.branch.forEach((p) => carve(p, p.r)); ch.blobs.forEach((b) => carve(b, b.r)); });
    }

    chamberFits(c, js, chambers) {
      for (const p of this.main) {
        if (Math.abs(p.s - js) < 4) continue;
        if (Math.hypot(p.x - c.x, p.y - c.y) < c.r + p.r + 4) return false;
      }
      if (Math.hypot(c.x, c.y) < c.r + 6) return false;
      for (const o of chambers) {
        if (Math.hypot(o.c.x - c.x, o.c.y - c.y) < o.c.r + c.r + 5) return false;
        for (const p of o.branch) if (Math.hypot(p.x - c.x, p.y - c.y) < c.r + 3.5) return false;
      }
      return true;
    }

    /* ---------- route the rover will drive ---------- */
    buildRoute() {
      const pts = [];
      const add = (x, y, tag) => pts.push({ x, y, tag: tag || null });
      const byJ = new Map(this.chambers.map((c) => [c.junctionI, c]));
      add(0, 0);
      for (let i = 6; i < this.main.length; i++) {      // i=6 -> y about 0.5
        const p = this.main[i];
        add(p.x, p.y);
        const ch = byJ.get(i);
        if (!ch) continue;
        ch.branch.forEach((b, k) => add(b.x, b.y, k === 1 ? "enter:" + ch.id : null));
        add(ch.c.x, ch.c.y, "scan:" + ch.id);
        // a loop around the chamber that passes the person
        const a0 = Math.atan2(ch.branch[ch.branch.length - 1].x - ch.c.x, ch.branch[ch.branch.length - 1].y - ch.c.y) / DEG;
        const rr = 2.3;
        for (let k = 0; k <= 16; k++) { const d = dirOf(a0 + k * 22.5); add(ch.c.x + d[0] * rr, ch.c.y + d[1] * rr); }
        for (let k = ch.branch.length - 1; k >= 0; k--) add(ch.branch[k].x, ch.branch[k].y, k === ch.branch.length - 2 ? "leave:" + ch.id : null);
      }
      add(this.main[this.main.length - 1].x, this.main[this.main.length - 1].y, "end");
      for (let i = this.main.length - 1; i >= 6; i--) add(this.main[i].x, this.main[i].y);
      add(0, 0, "home");

      // resample every 0.25 m, then smooth so the rover takes curves, not corners
      const rs = [];
      for (let i = 0; i < pts.length - 1; i++) {
        const a = pts[i], b = pts[i + 1], d = Math.hypot(b.x - a.x, b.y - a.y), n = Math.max(1, Math.round(d / 0.25));
        for (let k = 0; k < n; k++) rs.push({ x: a.x + (b.x - a.x) * k / n, y: a.y + (b.y - a.y) * k / n, tag: k === 0 ? a.tag : null });
      }
      rs.push(pts[pts.length - 1]);
      const W = 6, sm = rs.map((p, i) => {
        let sx = 0, sy = 0, n = 0;
        for (let k = Math.max(0, i - W); k <= Math.min(rs.length - 1, i + W); k++) { sx += rs[k].x; sy += rs[k].y; n++; }
        return { x: sx / n, y: sy / n, tag: p.tag };
      });
      sm[0] = { x: 0, y: 0, tag: null }; sm[sm.length - 1] = { x: 0, y: 0, tag: "home" };
      let s = 0;
      sm.forEach((p, i) => { if (i) s += Math.hypot(p.x - sm[i - 1].x, p.y - sm[i - 1].y); p.s = s; });
      // speed limit from how much the path turns over the next 1.5 m
      sm.forEach((p, i) => {
        const a = sm[Math.max(0, i - 3)], b = sm[i], c = sm[Math.min(sm.length - 1, i + 6)];
        const h1 = Math.atan2(b.x - a.x, b.y - a.y), h2 = Math.atan2(c.x - b.x, c.y - b.y);
        const turn = Math.abs(angDiff(h2 / DEG, h1 / DEG)) * DEG;
        p.vmax = clamp(VMAX / (1 + 2.5 * turn), 0.18, VMAX);
      });
      this.route = sm;
      this.routeLen = s;
    }

    routeAt(s) {
      const r = this.route;
      let lo = 0, hi = r.length - 1;
      while (hi - lo > 1) { const m = (lo + hi) >> 1; if (r[m].s <= s) lo = m; else hi = m; }
      const a = r[lo], b = r[hi], f = b.s > a.s ? clamp((s - a.s) / (b.s - a.s), 0, 1) : 0;
      return { x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f, i: lo, vmax: Math.min(a.vmax, b.vmax) };
    }

    /* ---------- gas: what a sensor at (x, y) would read, before sensor lag ---------- */
    nearestMainS(x, y) {
      let best = 1e9, bs = 0;
      for (let i = 0; i < this.main.length; i += 2) {
        const p = this.main[i], d = (p.x - x) ** 2 + (p.y - y) ** 2;
        if (d < best) { best = d; bs = p.s; }
      }
      return bs;
    }

    gasTruth(x, y) {
      const t = this.t, ch = (role) => this.chambers.find((c) => c.role === role);
      const dist = (c) => (c ? Math.hypot(x - c.c.x, y - c.c.y) : 1e9);
      const depth = this.nearestMainS(x, y) / this.mainLen;        // 0 at the entrance, 1 at the far end
      const wob = (p) => 1 + 0.08 * Math.sin(t / p);
      const co = 1.5 + 82 * gauss(dist(ch("co")), 5.5) * wob(23);
      const h2s = 0.2 + 34 * gauss(dist(ch("h2s")), 4.6) * wob(31);
      const dB = dist(ch("blackdamp"));
      const co2 = 430 + 900 * depth + 34000 * gauss(dB, 5.2) * wob(41);
      // methane builds up deeper in, and slowly rises over time
      const ch4 = 0.04 + 1.5 * smooth01(0.55, 1.0, depth) * (1 + t / 2400) + 0.35 * gauss(dist(ch("deep")), 6);
      // blackdamp chamber is short of oxygen; CO2 and CH4 also displace air
      const o2 = (20.9 - 3.6 * gauss(dB, 5.8)) * (1 - (co2 - 430) / 1e6 - ch4 / 100);
      return { ch4, co, co2, h2s, o2 };
    }

    /* ---------- one time step ---------- */
    step(dt) {
      if (dt <= 0) return;
      this.t += dt;
      const rv = this.rover;
      if (this.done) {
        rv.speed = 0;
        if (this.t - this.doneT > 10) {
          const next = this.seed + 1;
          this.reset(next);
          this.events.push({ type: "newcave", seed: next });
        }
        this.updateGas(dt);
        return;
      }
      if (this.pauseLeft > 0) {
        this.pauseLeft -= dt;
        rv.speed = Math.max(0, rv.speed - ACCEL * 2 * dt);
      } else {
        const ahead = this.routeAt(rv.s + 0.6);
        const want = ahead.vmax;
        rv.speed += clamp(want - rv.speed, -ACCEL * 1.6 * dt, ACCEL * dt);
        rv.speed = Math.max(0, rv.speed);
        const s0 = rv.s;
        rv.s = Math.min(this.routeLen, rv.s + rv.speed * dt);
        // tags we drove over
        const i0 = this.routeAt(s0).i, i1 = this.routeAt(rv.s).i;
        for (let i = i0 + 1; i <= i1; i++) this.onTag(this.route[i].tag);
      }
      const p = this.routeAt(rv.s), q = this.routeAt(Math.min(this.routeLen, rv.s + 0.5));
      rv.x = p.x; rv.y = p.y;
      if (Math.hypot(q.x - p.x, q.y - p.y) > 0.05) {
        const want = Math.atan2(q.x - p.x, q.y - p.y) / DEG;
        rv.headingDeg = (rv.headingDeg + clamp(angDiff(want, rv.headingDeg), -90 * dt, 90 * dt) + 360) % 360;
      }
      this.revealT += dt;
      if (this.revealT >= 0.25) { this.revealT = 0; this.reveal(); }
      for (const pp of this.people) {
        if (!pp.found && Math.hypot(pp.x - rv.x, pp.y - rv.y) <= (window.MZ_CONFIG ? window.MZ_CONFIG.personFoundRadiusM : 2)) {
          pp.found = true; pp.tFound = this.t;
          this.events.push({ type: "person", person: pp });
        }
      }
      this.updateGas(dt);
      if (rv.s >= this.routeLen - 0.01 && !this.done) {
        this.done = true; this.doneT = this.t; rv.speed = 0;
        this.phase = "exploration complete, back at the entrance";
        this.events.push({ type: "done" });
      }
    }

    onTag(tag) {
      if (!tag) return;
      const [kind, id] = tag.split(":");
      if (kind === "enter") this.phase = `entering side chamber ${id}`;
      if (kind === "scan") { this.phase = `scanning side chamber ${id}`; this.pauseLeft = 4; }
      if (kind === "leave") this.phase = "back to the main tunnel, exploring";
      if (kind === "end") this.phase = "end of the tunnel, returning to the entrance";
      if (kind === "home") this.phase = "arriving at the entrance";
      if (kind === "scan" || kind === "enter") this.events.push({ type: "phase", text: this.phase });
      if (kind === "end") this.events.push({ type: "phase", text: this.phase });
    }

    updateGas(dt) {
      const tr = this.gasTruth(this.rover.x, this.rover.y);
      const k = 1 - Math.exp(-dt / 4);                  // sensors take a few seconds to respond
      const noise = { ch4: 0.008, co: 0.4, co2: 20, h2s: 0.15, o2: 0.02 };
      this._g = this._g || Object.assign({}, tr);
      for (const key in tr) {
        this._g[key] += (tr[key] - this._g[key]) * k;
        const n = (this.rng() + this.rng() + this.rng() - 1.5) * noise[key];
        this.gas[key] = Math.max(0, this._g[key] + n);
      }
    }

    /* ---------- the rover's own map: what its sensors have seen ---------- */
    reveal() {
      const rv = this.rover, W = this.w, H = this.h;
      const mark = (idx, v) => { if (this.known[idx] !== v && !(this.known[idx] === 2 && v === 1)) { this.known[idx] = v; this.changed.push(idx); } };
      for (let a = 0; a < 360; a += 3) {
        const d = dirOf(a);
        for (let r = 0; r <= SENSOR_RANGE; r += RES * 0.6) {
          const i = Math.floor((rv.x + d[0] * r - this.x0) / RES), j = Math.floor((rv.y + d[1] * r - this.y0) / RES);
          if (i < 0 || j < 0 || i >= W || j >= H) break;
          const idx = j * W + i;
          if (this.truth[idx]) mark(idx, 1);
          else { mark(idx, 2); break; }
        }
      }
    }
  }

  window.MZSim = MZSim;
})();

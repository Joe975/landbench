const G = 9.81, FULL = 2450000, GMAX = 0.2617;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sc = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = a => Math.hypot(a[0], a[1], a[2]);
const unit = a => { const l = len(a); return l > 1e-9 ? sc(a, 1 / l) : [0, 1, 0]; };

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.booster = vehicle.stage === "booster";
    this.n = vehicle.engines.length;
    this.phase = this.booster ? "coast" : "belly";
    this.cmd = new Array(this.n).fill(false);
    this.onT = new Array(this.n).fill(0);
    this.dead = new Array(this.n).fill(false);
    this.armH = vehicle.catch_height + vehicle.pins;
    this.integ = 0;
    this.phaseT = 0;
    this.committed = false;
    this.holdT = 0;
    this.abort = false;
    this.landing = false;
    this.zone = null;
    this.single = null;
    this.heading = null;
    this.done = false;
    if (this.booster) {
      this.P = { hc: 8, vc: 2.8, a3: 3.5, vb: 28, a2: 9, reserve: 7000 };
    } else {
      this.P = { hc: 8, vc: 2.8, a3: 3.0, vb: 22, a2: 11, reserve: 4000 };
    }
  }

  setPhase(p) {
    this.phase = p;
    this.phaseT = 0;
    this.integ = 0;
  }

  profile(h, hc, vc) {
    const P = this.P;
    const hb = hc + (P.vb * P.vb - vc * vc) / (2 * P.a3);
    if (h <= hc) return { v: vc, a: 0 };
    if (h <= hb) return { v: Math.sqrt(vc * vc + 2 * P.a3 * (h - hc)), a: P.a3 };
    return { v: Math.sqrt(P.vb * P.vb + 2 * P.a2 * (h - hb)), a: P.a2 };
  }

  step(s) {
    const V = this.v, P = this.P, dt = V.step || 0.02;
    const p = s.position, vel = s.velocity, w = s.spin;
    const X = s.attitude.x, Y = s.attitude.y, Z = s.attitude.z;
    const m = s.mass;
    this.phaseT += dt;

    // engine health
    let Tm = 0;
    for (let i = 0; i < this.n; i++) {
      const th = s.engines[i].thrust;
      Tm += th;
      this.onT[i] = this.cmd[i] ? this.onT[i] + dt : 0;
      if (this.onT[i] > 0.85 && th < 5e4 && s.fuel > 300) this.dead[i] = true;
      if (th > 3e5 && this.cmd[i] && this.onT[i] > 0.85) this.dead[i] = false;
    }

    // air
    const rho = Math.min(1.225, 1.3 * Math.exp(-p[1] / 7500));
    const va = s.airspeed, Va = len(va);
    const vbody = [dot(va, X), dot(va, Y), dot(va, Z)];
    const Fab = [0, 1, 2].map(i => -0.5 * rho * Va * vbody[i] * V.drag[i]);
    const Fa = add(add(sc(X, Fab[0]), sc(Y, Fab[1])), sc(Z, Fab[2]));
    const q = 0.5 * rho * Va * Va;

    // heights
    const pinOff = V.pins - V.com;
    let hArm;
    if (Y[1] > 0.97) {
      hArm = s.above_arms;
      this.armH = p[1] + Y[1] * pinOff - s.above_arms;
    } else {
      hArm = p[1] - (this.armH - pinOff);
    }
    const hg = p[1] - V.com * Math.max(0, Y[1]);
    const vd = -vel[1];

    if (!s.tower_go && !this.abort) {
      this.abort = true;
      const zs = V.zones;
      if (hg < 220) {
        this.zone = zs[0];
      } else {
        let best = 1e18;
        for (const z of zs) {
          const d = Math.hypot(p[0] + 5 * vel[0] - z.at[0], p[2] + 5 * vel[2] - z.at[1]);
          if (d < best) { best = d; this.zone = z; }
        }
      }
    }

    // control point: the point the gimbal side force does not move
    const dperc = V.gyration2 / V.com;
    const dp = dperc * clamp((Y[1] - 0.7) / 0.3, 0, 1);
    const arm = sc(Y, dp);
    const cp = add(p, arm);
    const cv = add(vel, cross(w, arm));
    const vh = Math.hypot(cv[0], cv[2]);

    let h = this.abort ? hg - 45 : hArm;
    let hc = P.hc, vc = P.vc;
    if (this.abort) {
      const dist = Math.hypot(cp[0] - this.zone.at[0], cp[2] - this.zone.at[1]);
      let inKeep = false;
      for (const k of V.keep_out) if (Math.hypot(p[0] - k.at[0], p[2] - k.at[1]) < k.radius + 5) inKeep = true;
      const low = s.fuel < P.reserve * 1.1;
      if (!this.landing && this.phase === "final" && ((dist < 45 && vh < 4) || (low && !inKeep) || s.fuel < P.reserve * 0.5))
        this.landing = true;
      if (this.landing) { h = hg; hc = 4; vc = 2.0; }
    }

    // phase changes
    const hb = hc + (P.vb * P.vb - vc * vc) / (2 * P.a3);
    const v2 = 70;
    const h2 = hb + (v2 * v2 - P.vb * P.vb) / (2 * P.a2);
    const req = (vd * vd - vc * vc) / (2 * Math.max(h - hc, 3));
    if (this.booster) {
      if (this.phase === "coast") {
        const he = h - vd * 0.8;
        if (he - h2 <= 30 || (vd * vd - v2 * v2) / (2 * (he - h2)) >= 52) this.setPhase("brake13");
      } else if (this.phase === "brake13") {
        if (this.phaseT > 1.0 && vd <= v2 + 12) this.setPhase("brake3");
      } else if (this.phase === "brake3") {
        if ((vd <= P.vb + 3 && (req < 5.5 || vd < 14)) || vd < 8) this.setPhase("final");
      }
    } else {
      if (this.phase === "belly") {
        const hig = vd * 3.0 + Math.max(0, vd * vd - P.vb * P.vb) / (2 * P.a2) + hb;
        if (h <= hig) this.setPhase("flip");
      } else if (this.phase === "brake") {
        if ((vd <= P.vb + 4 && (req < 4 || vd < 12)) || vd < 8) this.setPhase("final");
      }
    }

    // engine selection
    const on = new Array(this.n).fill(false);
    const alive = i => !this.dead[i];
    const centre = [0, 1, 2].filter(alive);
    if (this.phase === "brake13" || this.phase === "flip" || this.phase === "brake") {
      on.fill(true);
    } else if (this.phase === "brake3") {
      for (const i of centre) on[i] = true;
      if (centre.length < 3) { on[5] = true; on[10] = true; }
    } else if (this.phase === "final") {
      if (this.booster) {
        let set;
        if (centre.includes(0) && centre.includes(2)) set = [0, 2];
        else if (centre.length >= 2) set = [centre[0], centre[1]];
        else set = [5, 10];
        for (const i of set) on[i] = true;
      } else {
        if (this.single === null || this.dead[this.single]) {
          let best = -1e9;
          for (const i of centre) {
            const e = V.engines[i];
            const off = add(sc(X, e[0]), sc(Z, e[1]));
            const sco = off[0] * Y[0] + off[2] * Y[2];
            if (sco > best) { best = sco; this.single = i; }
          }
        }
        if (this.single !== null) on[this.single] = true;
      }
    }

    if (!this.abort && this.phase === "final" && s.above_arms <= 0 && Y[1] > 0.9) this.done = true;
    if (this.abort && hg <= 0.15 && this.phase === "final") this.done = true;
    if (this.done) {
      this.cmd = new Array(this.n).fill(false);
      return { engines: this.cmd.slice(), throttle: 0.4, gimbal: [0, 0], fins: [0, 0, 0] };
    }

    let nOn = 0;
    for (let i = 0; i < this.n; i++) if (on[i] && !this.dead[i]) nOn++;

    // commit to the catch
    const pinArm = sc(Y, pinOff);
    const pp = add(p, pinArm);
    const pv = add(vel, cross(w, pinArm));
    const os = V.open_side;
    const ol = Math.hypot(os[0], os[2]) || 1;
    const ox = os[0] / ol, oz = os[2] / ol;
    if (!this.abort && (this.phase === "final" || this.phase === "brake3" || this.phase === "brake") && h < 30) {
      const along = pp[0] * ox + pp[2] * oz;
      const across = -pp[0] * oz + pp[2] * ox;
      const lean = Math.acos(clamp(Y[1], -1, 1));
      const rate = Math.hypot(dot(w, X), dot(w, Z));
      if (!this.committed) {
        if (Math.abs(along) < 2 && Math.abs(across) < 1.2 && Math.hypot(pv[0], pv[2]) < 0.7 && lean < 0.055 && rate < 0.04)
          this.committed = true;
        if (s.fuel < P.reserve || this.holdT > 10) this.committed = true;
        if (h < 16) this.holdT += dt;
      } else if (h > 9 && (Math.abs(across) > 2.2 || Math.abs(along) > 3.5) && s.fuel > P.reserve * 1.3 && this.holdT <= 10) {
        this.committed = false;
      }
    }

    // vertical
    let ay = 0, vref = 0;
    if (this.phase === "brake13") {
      ay = Math.max(0, vd * vd - v2 * v2) / (2 * Math.max(h - h2, 25));
    } else if (this.phase !== "coast" && this.phase !== "belly") {
      const hp = h - vd * 0.2;
      const pr = this.profile(hp, hc, vc);
      vref = pr.v;
      let aff = pr.a * clamp(vd / Math.max(pr.v, 1), 0, 1.3);
      if (!this.abort && !this.committed && h < 30) {
        const lim = Math.max(-1.2, (h - 10) * 0.45);
        if (lim < vref) { vref = lim; aff = 0.45 * clamp(vd, 0, 10); }
      }
      if (this.abort && !this.landing) {
        const lim = Math.max(-4, h * 0.3);
        if (lim < vref) { vref = lim; aff = 0.3 * clamp(vd, 0, 20); }
      }
      const K = this.phase === "final" ? 2.0 : 1.5;
      if (this.phase === "final") this.integ = clamp(this.integ + 0.6 * clamp(vd - vref, -2, 2) * dt, -1.5, 1.5);
      ay = aff + K * (vd - vref) + this.integ;
    }

    const g0 = s.gimbal;
    const tb = unit([Math.sin(g0[0]), Math.cos(g0[0]) * Math.cos(g0[1]), Math.sin(g0[1])]);
    const tdy = X[1] * tb[0] + Y[1] * tb[1] + Z[1] * tb[2];
    let Treq = 0, thr = 0.7;
    if (nOn > 0) {
      Treq = Math.max(0, (m * (ay + G) - Fa[1]) / Math.max(0.6, tdy));
      thr = clamp(Treq / (nOn * FULL), 0.4, 1);
      if (this.phase === "flip") thr = Y[1] < 0.8 ? 0.7 : Math.max(thr, 0.5);
    }

    // lateral guidance
    let extra = 0;
    if (this.phase === "coast" || this.phase === "belly") extra = 3;
    else if (this.phase === "brake13") extra = Math.max(0, vd - v2) / 50 + 2;
    const tgo = Math.max(0, Math.min(vd, 110) - P.vb) / P.a2 + clamp(vd, 0, P.vb) / P.a3 + Math.min(Math.max(h, 0), hc) / vc + extra;
    const Th = clamp(0.6 * tgo, 4.8, 11);
    const kr = 6 / (Th * Th), kv = 4 / Th;

    // static gimbal trim needed against offset engines and air
    const tauA = [V.pressure_centre * Fab[2], 0, -V.pressure_centre * Fab[0]];
    const tauO = [0, 0, 0];
    for (let i = 0; i < this.n; i++) {
      const th = s.engines[i].thrust;
      tauO[0] += -V.engines[i][1] * th;
      tauO[2] += V.engines[i][0] * th;
    }
    const finK = Math.min(q, 60000) * V.fins;
    const thrExp = nOn * FULL * thr;
    const Tg = Math.max(Tm, 0.6 * thrExp, 3e5);
    let sgx = 0, sgz = 0;
    if (nOn > 0) {
      const res = d => Math.sign(d) * Math.max(0, Math.abs(d) - finK);
      sgx = clamp(-res(tauA[2] + tauO[2]) / (V.com * Tg), -0.12, 0.12);
      sgz = clamp(res(tauA[0] + tauO[0]) / (V.com * Tg), -0.12, 0.12);
    }
    const trim = add(sc(X, -sgx), sc(Z, -sgz));

    let ax = 0, az = 0, tiltMax;
    if (this.abort) {
      const rx = cp[0] - this.zone.at[0], rz = cp[2] - this.zone.at[1];
      const dist = Math.hypot(rx, rz);
      const sp = Math.min(22, 0.25 * dist, Math.sqrt(2 * 1.0 * dist));
      const ux = dist > 0.01 ? rx / dist : 0, uz = dist > 0.01 ? rz / dist : 0;
      ax = 0.7 * (-ux * sp - cv[0]);
      az = 0.7 * (-uz * sp - cv[2]);
      const am = Math.hypot(ax, az);
      if (am > 4) { ax *= 4 / am; az *= 4 / am; }
      tiltMax = hg > 30 ? 0.22 : hg > 10 ? 0.1 : 0.05;
      if (this.phase === "flip") tiltMax = 0.45;
    } else {
      const bias = 4 * clamp((h - 25) / 50, 0, 1);
      let tx = ox * bias, tz = oz * bias;
      if (this.phase === "final") {
        tx -= trim[0] * (pinOff - dperc);
        tz -= trim[2] * (pinOff - dperc);
      }
      const rx = cp[0] - tx, rz = cp[2] - tz;
      let vx = -rx * kr / kv, vz = -rz * kr / kv;
      const vmax = h > 200 ? 30 : h > 60 ? 16 : 7;
      const vm = Math.hypot(vx, vz);
      if (vm > vmax) { vx *= vmax / vm; vz *= vmax / vm; }
      ax = kv * (vx - cv[0]);
      az = kv * (vz - cv[2]);
      const am = Math.hypot(ax, az);
      if (am > 9) { ax *= 9 / am; az *= 9 / am; }
      if (this.booster) {
        tiltMax = h > 350 ? 0.22 : h > 120 ? 0.16 : h > 50 ? 0.11 : h > 20 ? 0.075 : h > 7 ? 0.05 : 0.035;
      } else {
        tiltMax = h > 160 ? 0.42 : h > 90 ? 0.25 : h > 45 ? 0.15 : h > 20 ? 0.09 : h > 7 ? 0.06 : 0.04;
        if (this.phase === "flip") tiltMax = 0.45;
      }
    }

    // desired nose direction
    let nd;
    if (this.phase === "belly") {
      let hx = Y[0], hz = Y[2];
      const hl = Math.hypot(hx, hz);
      if (!this.heading) this.heading = hl > 0.1 ? [hx / hl, hz / hl] : [1, 0];
      const a = this.heading;
      const tx = this.abort ? this.zone.at[0] : 0, tz = this.abort ? this.zone.at[1] : 0;
      const ral = (p[0] - tx) * a[0] + (p[2] - tz) * a[1];
      const val = vel[0] * a[0] + vel[2] * a[1];
      const acc = -(0.04 * (ral + 25) + 0.35 * val);
      const th = clamp(-m * acc / Math.max(q * 285, 1e5), -0.15, 0.15);
      nd = [a[0] * Math.cos(th), Math.sin(th), a[1] * Math.cos(th)];
    } else {
      const k = 0.5 * rho * Va;
      const Dl = this.booster ? V.drag[0] : 0.5 * (V.drag[0] + V.drag[2]);
      const Tt = nOn > 0 ? Math.max(Treq, nOn * FULL * 0.4) : 0;
      let Teff = Tt - k * Math.max(0, -va[1]) * (Dl - V.drag[1]);
      const floor = 0.25 * m * G;
      if (nOn > 0) Teff = Math.max(Teff, floor);
      else Teff = Math.min(Teff, -floor);
      let lx = (m * ax + k * Dl * va[0]) / Teff;
      let lz = (m * az + k * Dl * va[2]) / Teff;
      const lim = Math.tan(nOn > 0 ? tiltMax : 0.09);
      const l = Math.hypot(lx, lz);
      if (l > lim) { lx *= lim / l; lz *= lim / l; }
      nd = unit(add(unit([lx, 1, lz]), trim));
      if (!this.abort && h < 8 && this.phase === "final") {
        const nl = Math.hypot(nd[0], nd[2]);
        if (nl > 0.052) nd = unit([nd[0] * 0.052 / nl, nd[1], nd[2] * 0.052 / nl]);
      }
    }

    // attitude control
    const e = cross(Y, nd);
    const sn = len(e);
    const ang = Math.atan2(sn, dot(Y, nd));
    const axis = sn > 1e-6 ? sc(e, 1 / sn) : X;
    const I = m * V.gyration2;
    const alphaAv = ((nOn > 0 ? V.com * Math.max(Tm, 0.8 * thrExp) * 0.25 : 0) + finK) / I;
    const flipping = this.phase === "flip";
    const Ka = flipping ? 2.8 : 1.8, Kw = flipping ? 4.5 : 3.8;
    const wm = Math.min(Ka * ang, Math.sqrt(2 * 0.45 * alphaAv * ang), flipping ? 1.4 : 0.8);
    const wd = sc(axis, wm);
    const alx = Kw * (dot(wd, X) - dot(w, X));
    const alz = Kw * (dot(wd, Z) - dot(w, Z));
    const tx = I * alx - tauA[0] - tauO[0];
    const tz = I * alz - tauA[2] - tauO[2];
    const fx = finK > 1e3 ? clamp(tx / finK, -1, 1) : 0;
    const fz = finK > 1e3 ? clamp(tz / finK, -1, 1) : 0;
    const rollAuth = 0.3 * finK + 0.05 * Tm;
    const fy = clamp(-1.5 * dot(w, Y) * m * V.roll_gyration2 / Math.max(rollAuth, 1e4), -1, 1);
    let gx = 0, gz = 0;
    if (nOn > 0) {
      gz = Math.asin(clamp(-(tx - fx * finK) / (V.com * Tg), -0.259, 0.259));
      gx = Math.asin(clamp((tz - fz * finK) / (V.com * Tg), -0.259, 0.259));
      const gm = Math.hypot(gx, gz);
      if (gm > GMAX) { gx *= GMAX / gm; gz *= GMAX / gm; }
    }

    if (this.phase === "flip" && Y[1] > 0.85 && ang < 0.3 && Tm > 1e6) this.setPhase("brake");

    this.cmd = on;
    return { engines: on.slice(), throttle: thr, gimbal: [gx, gz], fins: [fx, fy, fz] };
  }
}
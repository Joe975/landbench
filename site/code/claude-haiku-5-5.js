// Flight controller for the booster and the ship: tower catch, with abort to a set-down zone.
// Vertical: sink profile over height, free fall when slower than the profile, a hover gate while
//           lateral error is large near the arms, and engine count with hysteresis.
// Lateral:  linear position/velocity PD with a height-dependent speed cap, tilt caps that tighten
//           near the arms, integral trim, and a keep-out ring around the tower.
// Attitude: PD on body tilt, engine-offset torque cancelled from measured per-engine thrust,
//           small integral term, torque shared between fins (dynamic pressure) and gimbal (thrust).

const G = 9.81;
const AP = 8.0;          // profile deceleration high up (m/s^2)
const VF = 1.5;          // sink floor near the arms (m/s)
const KP_LAT = 0.12;     // lateral position -> velocity command (1/s)
const KD_LAT = 0.6;      // lateral velocity -> acceleration (1/s)
const KI_LAT = 0.012;    // lateral integral gain (near the arms)
const KPA = 1.2;         // attitude proportional gain (1/s^2 per rad)
const KDA = 1.6;         // attitude rate gain (1/s)
const KIA = 0.05;        // attitude integral gain
const KDY = 1.0;         // roll-rate damping (1/s)
const KYAW = 0.6;        // ship yaw alignment gain (1/s^2 per rad)
const RING = 15;         // keep-out radius around the tower centre (m)
const TOWER_TOP = 160;   // tower ring is active below this bottom height (m)
const AMAX_UP = 35;      // cap on upward demand (m/s^2)

function num(x) { return (typeof x === 'number' && isFinite(x)) ? x : 0; }
function V3(a) {
  if (Array.isArray(a)) return [num(a[0]), num(a[1]), num(a[2])];
  if (a && typeof a === 'object') return [num(a.x), num(a.y), num(a.z)];
  return [0, 0, 0];
}
function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function sc(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
function nrm(a) { return Math.sqrt(dot(a, a)); }
function unit(a) { const n = nrm(a); return n > 1e-9 ? sc(a, 1 / n) : [0, 1, 0]; }
function clamp(x, a, b) { return x < a ? a : (x > b ? b : x); }

// Desired sink speed w(x) for height x above the arms, and its slope dw/dx.
function profile(x) {
  if (!(x > 0)) return [VF, 0];
  const s = Math.sqrt(2 * AP * x);
  const l = VF + 0.8 * x;
  if (s < l) return s <= VF ? [VF, 0] : [s, AP / s];
  return [l, 0.8];
}

// Upward acceleration demand. s = sink speed (positive when falling).
// f < 1 scales the sink target down (hover gate); the feedforward is then dropped.
function vertCmd(x, vy, f) {
  const s = -vy;
  let [w, dw] = profile(x);
  if (f < 1) { w = w * f; dw = 0; }
  const fade = w > 1e-3 ? clamp(s / w, 0, 1) : 0;
  const aUp = dw * w * fade + (s - w);
  return clamp(aUp, -G, AMAX_UP);
}

export class Controller {
  constructor(vehicle) {
    const vh = this.vh = vehicle || {};
    this.isBooster = vh.stage === 'booster';
    this.nE = (Array.isArray(vh.engines) && vh.engines.length) ? vh.engines.length : (this.isBooster ? 13 : 3);
    this.P = (vh.engine && num(vh.engine.thrust)) || 2.45e6;
    this.gMax = ((vh.engine && num(vh.engine.gimbal)) || 0.2618) * 0.97;
    this.com = num(vh.com);
    this.Lp = num(vh.pins) - this.com;
    const os = vh.open_side || [0.7071, 0, 0.7071];
    const on = Math.hypot(num(os[0]), num(os[2])) || 1;
    this.openDir = [num(os[0]) / on, num(os[2]) / on];

    let prio = this.isBooster ? [1, 2, 0, 4, 6, 8, 10, 12, 3, 5, 7, 9, 11] : [0, 1, 2];
    prio = prio.filter(i => i < this.nE);
    for (let i = 0; i < this.nE; i++) if (!prio.includes(i)) prio.push(i);
    this.prio = prio;

    this.dead = new Array(this.nE).fill(false);
    this.cmdOn = new Array(this.nE).fill(false);
    this.onSince = new Array(this.nE).fill(null);
    this.deadCount = 0;
    this.maxDead = this.isBooster ? 4 : 2;

    // tower centre (x, z) for the keep-out ring
    let tw = null;
    for (const so of (vh.solids || [])) {
      const nm = String(so.name || '');
      if (/tower/i.test(nm) && !/other/i.test(nm) && Array.isArray(so.at)) { tw = so.at; break; }
    }
    this.tower = tw ? [num(tw[0]), num(tw.length === 3 ? tw[2] : tw[1])] : [-16.2635, -16.2635];

    this.lit = false;
    this.nCur = 0;
    this.lastDown = -10;
    this.abort = false;
    this.target = [0, 0];
    this.Iacc = [0, 0];
    this.Ia = [0, 0];
    this.tPrev = null;
    this.last = null;
  }

  _safe() {
    return { engines: new Array(this.nE).fill(false), throttle: 0.4, gimbal: [0, 0], fins: [0, 0, 0] };
  }

  step(sensors) {
    let out;
    try {
      out = this._step(sensors || {});
    } catch (e) {
      out = this.last || this._safe();
    }
    this.last = out;
    return out;
  }

  _step(s) {
    const vh = this.vh, nE = this.nE, P = this.P, com = this.com, Lp = this.Lp;

    // ---- time
    const t = typeof s.time === 'number' ? s.time : (this.tPrev == null ? 0 : this.tPrev + 0.02);
    const dt = this.tPrev == null ? 0.02 : clamp(t - this.tPrev, 0.001, 0.1);
    this.tPrev = t;

    // ---- state
    const p = V3(s.position), v = V3(s.velocity), air = V3(s.airspeed), w = V3(s.spin);
    const att = s.attitude || {};
    const bx = V3(att.x), by = V3(att.y), bz = V3(att.z);
    const m = Math.max(1000, num(s.mass) || (num(vh.dry) + num(s.fuel)));
    const engs = Array.isArray(s.engines) ? s.engines : [];
    const thr = (i) => Math.max(0, num(engs[i] && engs[i].thrust));
    let Tact = 0;
    for (let i = 0; i < nE; i++) Tact += thr(i);

    // ---- dead engine detection: commanded on, but no thrust while the others produce
    const tSince = (i) => (this.onSince[i] == null ? -1 : t - this.onSince[i]);
    for (let i = 0; i < nE; i++) {
      if (!this.cmdOn[i] || this.dead[i]) continue;
      const age = tSince(i);
      if (age < 1.2) continue;
      let sum = 0, cnt = 0;
      for (let j = 0; j < nE; j++) {
        if (j !== i && this.cmdOn[j] && !this.dead[j] && tSince(j) > 1.2) {
          sum += thr(j);
          cnt++;
        }
      }
      const ti = thr(i);
      const isDead = cnt > 0 ? (ti < 0.15 * (sum / cnt)) : (age > 1.5 && ti < 0.02 * P);
      if (isDead && this.deadCount < this.maxDead) {
        this.dead[i] = true;
        this.deadCount++;
      }
    }

    // ---- abort latch: nearest set-down zone
    if (s.tower_go === false && !this.abort) {
      this.abort = true;
      let best = null, bd = Infinity;
      for (const z of (vh.zones || [])) {
        const at = Array.isArray(z.at)
          ? (z.at.length === 3 ? [num(z.at[0]), num(z.at[2])] : [num(z.at[0]), num(z.at[1])])
          : [0, 0];
        const d = Math.hypot(at[0] - p[0], at[1] - p[2]);
        if (d < bd) { bd = d; best = at; }
      }
      this.target = best || [0, 0];
    }
    const abort = this.abort;

    // ---- heights
    const hBottom = Math.max(0, p[1] - com * by[1]);
    const hA = typeof s.above_arms === 'number' ? s.above_arms : hBottom;
    const hh = abort ? hBottom : hA;
    const vy = v[1];

    // ---- pins position and velocity, lateral target and error
    const Lpe = abort ? 0 : Lp;
    const pinX = p[0] + Lpe * by[0];
    const pinZ = p[2] + Lpe * by[2];
    const pv = add(v, sc(cross(w, by), Lpe));
    let tgt;
    if (abort) tgt = this.target;
    else {
      const u = clamp(0.1 * hh, 0, 8);
      tgt = [this.openDir[0] * u, this.openDir[1] * u];
    }
    const e = [pinX - tgt[0], pinZ - tgt[1]];
    const en = Math.hypot(e[0], e[1]);
    const vl = Math.hypot(pv[0], pv[2]);

    // ---- ignition: light when the demand one engine-lag ahead needs thrust
    const lead = 0.8;
    const vp = vy - G * lead;
    const hp = hh + vy * lead - 0.5 * G * lead * lead;
    const Tpred = m * (G + vertCmd(Math.max(hp, 0), vp, 1));
    const stopDist = vy * vy / 24 + 20;
    const uprightOK = by[1] > 0.5;
    if (!this.lit && ((Tpred > 0.2 * P && uprightOK) || hh < stopDist)) this.lit = true;

    // ---- hover gate: do not descend through the arms while lateral error or drift is large
    let f = 1;
    if (!abort && this.lit && hh > 0 && hh < 20) {
      f = clamp(1 - Math.max(0, en - 0.8) / 2 - Math.max(0, vl - 0.6) / 2, 0, 1);
    }

    // ---- vertical demand
    const aUp = vertCmd(hh, vy, f);
    const Ay = Math.max(G + aUp, 0.3 * G);

    // ---- translational demand A (site axes): thrust direction and magnitude
    let A;
    if (!this.lit) {
      A = [0, G, 0];
      this.Iacc = [0, 0];
    } else {
      // integral trim near the arms
      if (!abort && hh < 40 && en < 6) {
        this.Iacc[0] = clamp(this.Iacc[0] + e[0] * dt, -40, 40);
        this.Iacc[1] = clamp(this.Iacc[1] + e[1] * dt, -40, 40);
      } else {
        this.Iacc[0] *= (1 - 0.5 * dt);
        this.Iacc[1] *= (1 - 0.5 * dt);
      }

      // linear position law with a speed cap that shrinks toward the arms
      const vmax = clamp(0.35 * hh, 0.4, 22);
      let vd = [-KP_LAT * e[0], -KP_LAT * e[1]];
      const vdn = Math.hypot(vd[0], vd[1]);
      if (vdn > vmax) vd = [vd[0] * vmax / vdn, vd[1] * vmax / vdn];

      // tower keep-out ring (centre of mass), active low down
      const rT = [p[0] - this.tower[0], p[2] - this.tower[1]];
      const rTn = Math.hypot(rT[0], rT[1]);
      let nR = null;
      if (hBottom < TOWER_TOP && rTn < RING && rTn > 1e-3) {
        nR = [rT[0] / rTn, rT[1] / rTn];
        const vr = vd[0] * nR[0] + vd[1] * nR[1];
        if (vr < 0) vd = [vd[0] - vr * nR[0], vd[1] - vr * nR[1]];
      }

      let a2 = [
        KD_LAT * (vd[0] - pv[0]) - KI_LAT * this.Iacc[0],
        KD_LAT * (vd[1] - pv[2]) - KI_LAT * this.Iacc[1],
      ];
      if (nR) {
        const push = Math.min(4, 2 * (RING - rTn));
        a2 = [a2[0] + push * nR[0], a2[1] + push * nR[1]];
      }

      // tilt caps: generous high up, tight at the catch (lean limit)
      const maxTilt = hh > 12 ? 0.2 : hh > 4 ? 0.12 : 0.07;
      const lim = Math.min(8, Math.tan(maxTilt) * Ay);
      const an = Math.hypot(a2[0], a2[1]);
      if (an > lim) a2 = [a2[0] * lim / an, a2[1] * lim / an];

      A = [a2[0], Ay, a2[1]];
    }

    // ---- engine count (window keeps throttle roughly within 0.4..0.9)
    let nAlive = 0;
    for (let i = 0; i < nE; i++) if (!this.dead[i]) nAlive++;
    nAlive = Math.max(1, nAlive);
    const Treq = m * nrm(A);
    let throttle = 0.4;
    if (this.lit) {
      const nLow = Math.max(1, Math.ceil(Treq / (0.9 * P)));
      const nHigh = Math.max(1, Math.floor(Treq / (0.4 * P)));
      if (this.nCur === 0) this.nCur = Math.min(nLow, nAlive);
      else if (this.nCur < nLow) this.nCur = nLow;
      else if (this.nCur > nHigh && t - this.lastDown > 0.2) {
        this.nCur = nHigh;
        this.lastDown = t;
      }
      this.nCur = clamp(this.nCur, 1, nAlive);
      throttle = clamp(Treq / (this.nCur * P), 0.4, 1.0);
    } else {
      this.nCur = 0;
    }

    // ---- engine set: first nCur alive engines in priority order
    const set = new Set();
    for (const i of this.prio) {
      if (set.size >= this.nCur) break;
      if (!this.dead[i]) set.add(i);
    }
    const cmd = [];
    for (let i = 0; i < nE; i++) {
      const want = set.has(i);
      if (want && !this.cmdOn[i]) { this.cmdOn[i] = true; this.onSince[i] = t; }
      else if (!want && this.cmdOn[i]) { this.cmdOn[i] = false; this.onSince[i] = null; }
      cmd.push(this.cmdOn[i]);
    }

    // ---- attitude: body y toward the demanded thrust direction
    const dvec = unit(A);
    const db = [dot(dvec, bx), dot(dvec, by), dot(dvec, bz)];
    const wb = [dot(w, bx), dot(w, by), dot(w, bz)];
    const eb = [db[2], 0, -db[0]];

    if (this.lit && Math.abs(eb[0]) < 0.25 && Math.abs(eb[2]) < 0.25) {
      this.Ia[0] = clamp(this.Ia[0] + eb[0] * dt, -2, 2);
      this.Ia[1] = clamp(this.Ia[1] + eb[2] * dt, -2, 2);
    } else {
      this.Ia = [0, 0];
    }

    const alphaX = KPA * eb[0] - KDA * wb[0] + KIA * this.Ia[0];
    const alphaZ = KPA * eb[2] - KDA * wb[2] + KIA * this.Ia[1];
    let alphaY = -KDY * wb[1];

    // ship: turn the narrow side (body z) to face the wind (less lateral drag)
    if (!this.isBooster && this.lit && by[1] > 0.8) {
      const wind = sub(v, air);
      const wn = Math.hypot(wind[0], wind[2]);
      if (wn > 1.5) {
        const phi = dot([wind[0] / wn, 0, wind[2] / wn], bx);
        alphaY += KYAW * phi;
      }
    }

    const Ixz = m * num(vh.gyration2);
    const Iy = m * num(vh.roll_gyration2);
    const tauDes = [Ixz * alphaX, Iy * alphaY, Ixz * alphaZ];

    // engine-offset torque: each engine at [ex, ez] twists by [-ez, 0, ex] * its thrust
    const off = [0, 0, 0];
    const eng = Array.isArray(vh.engines) ? vh.engines : [];
    for (let i = 0; i < nE; i++) {
      const pos = eng[i];
      if (!pos) continue;
      const Ti = thr(i);
      off[0] += -num(pos[1]) * Ti;
      off[2] += num(pos[0]) * Ti;
    }
    const tau = [tauDes[0] - off[0], tauDes[1], tauDes[2] - off[2]];

    // ---- torque allocation: fins (dynamic pressure) first, gimbal takes the rest
    const rho = Math.min(1.225, 1.3 * Math.exp(-Math.max(p[1], 0) / 7500));
    const sp = nrm(air);
    const q = 0.5 * rho * sp * sp;
    const qc = Math.min(q, 60000);
    const qF = num(vh.fins) * qc;
    const Fy = 0.3 * qF + 0.05 * Tact;
    const sG = Math.sin(this.gMax);
    const Gauth = com * Tact * sG;
    const Aax = qF + Gauth + 1;
    const fx = clamp(tau[0] / Aax, -1, 1);
    const fz = clamp(tau[2] / Aax, -1, 1);
    const fy = clamp(tau[1] / (Fy + 1), -1, 1);
    const remX = tau[0] - fx * qF;
    const remZ = tau[2] - fz * qF;

    let gx = 0, gz = 0;
    if (Tact > 2e5) {
      const sx = clamp(remZ / (com * Tact), -sG, sG);    // torque_z = com T sin(gx)
      const sz = clamp(-remX / (com * Tact), -sG, sG);   // torque_x = -com T sin(gz)
      gx = Math.asin(sx);
      gz = Math.asin(sz);
      const gn = Math.hypot(gx, gz);
      if (gn > this.gMax) { gx *= this.gMax / gn; gz *= this.gMax / gn; }
    }

    return {
      engines: cmd,
      throttle,
      gimbal: [gx, gz],
      fins: [fx, fy, fz],
    };
  }
}
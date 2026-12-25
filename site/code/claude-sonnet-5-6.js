const G = 9.81;
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = a => Math.hypot(a[0], a[1], a[2]);
const unit = a => { const l = len(a); return l > 1e-9 ? mul(a, 1 / l) : [0, 1, 0]; };
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const limit = (a, m) => { const l = len(a); return l > m ? mul(a, m / l) : a; };
const rhoAt = h => Math.min(1.225, 1.3 * Math.exp(-h / 7500));
const leanLimit = (u, max) => {
  const uh = Math.hypot(u[0], u[2]);
  if (uh <= Math.sin(max) && u[1] > 0) return u;
  if (uh < 1e-9) return [0, 1, 0];
  const k = Math.sin(max) / uh;
  return [u[0] * k, Math.cos(max), u[2] * k];
};

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.booster = vehicle.stage === 'booster';
    this.N = vehicle.engines.length;
    this.Tmax = vehicle.engine.thrust;
    this.dead = new Array(this.N).fill(false);
    this.onTime = new Array(this.N).fill(0);
    this.cmd = new Array(this.N).fill(false);
    this.phase = 'coast';
    this.abort = false;
    this.zone = null;
    this.landed = false;
    this.single = false;
    this.integ = 0;
    this.igTime = 0;
    this.open = unit(vehicle.open_side || [0.7071, 0, 0.7071]);
    this.vf = this.booster ? 1.9 : 2.2;
    this.a2 = 4;
    this.hs = this.booster ? 250 : 170;
    this.vs = Math.sqrt(this.vf * this.vf + 2 * this.a2 * this.hs);
  }

  // Booster main burn: predicted height when the sink speed reaches the handover speed
  predict(h, s, u, n, since, T0, mass, cy) {
    let m = mass, T = T0, t = 0;
    const dt = 0.05, Tss = u * n * this.Tmax, k = 1 - Math.exp(-dt / 0.22);
    const stop = this.vs + 5;
    while (t < 25) {
      const goal = (since + t >= 0.55) ? Tss : 0;
      T += (goal - T) * k;
      const D = 0.5 * rhoAt(h + this.v.catch_height) * s * s * this.v.drag[1];
      s -= ((T * cy + D) / m - G) * dt;
      h -= s * dt;
      m -= T / this.v.engine.exhaust * dt;
      t += dt;
      if (s <= stop && since + t > 0.8) return h;
      if (h < -400) return h - s;
    }
    return h;
  }

  pick(order, count) {
    const out = [];
    for (const i of order) {
      if (out.length >= count) break;
      if (i < this.N && !this.dead[i]) out.push(i);
    }
    return out;
  }

  step(s) {
    const V = this.v, dt = V.step || 0.02;
    const p = s.position, vel = s.velocity;
    const bx = s.attitude.x, by = s.attitude.y, bz = s.attitude.z;
    const w = s.spin;
    const m = s.mass;
    const com = V.com;

    // Engine health and thrust
    let Tn = 0;
    for (let i = 0; i < this.N; i++) {
      const e = s.engines[i];
      const th = e ? e.thrust : 0;
      Tn += th;
      if (this.cmd[i]) {
        this.onTime[i] += dt;
        if (this.onTime[i] > 1.1 && th < 1.5e5 && s.fuel > 200) this.dead[i] = true;
      } else this.onTime[i] = 0;
    }

    // Air
    const va = s.airspeed;
    const speed = len(va);
    const rho = rhoAt(Math.max(p[1], 0));
    const vb = [dot(va, bx), dot(va, by), dot(va, bz)];
    const Fb = [0, 1, 2].map(i => -0.5 * rho * speed * vb[i] * V.drag[i]);
    const Fa = add(add(mul(bx, Fb[0]), mul(by, Fb[1])), mul(bz, Fb[2]));
    const Ma = [V.pressure_centre * Fb[2], 0, -V.pressure_centre * Fb[0]];
    const q = 0.5 * rho * speed * speed;
    const finK = Math.min(q, 60000) * V.fins;

    if (s.tower_go === false && !this.abort) {
      this.abort = true;
      this.integ = 0;
      const zs = V.zones || [];
      if (zs.length) {
        const d = z => Math.hypot(z.at[0] - p[0], z.at[1] - p[2]);
        let best = zs[0];
        for (const z of zs) if (d(z) + 80 < d(best)) best = z;
        this.zone = best;
      } else this.zone = { at: [190, 200] };
    }

    const sink = -vel[1];
    const dc = V.gyration2 / com;
    const dp = V.pins - com;
    const cp = add(p, mul(by, dc));
    const vcp = add(vel, mul(cross(w, by), dc));
    const vh = [vel[0], 0, vel[2]];

    // Height to go
    let h = s.above_arms;
    const hg = p[1] - com;
    let far = false;
    if (this.abort) {
      const zoneDist = Math.hypot(this.zone.at[0] - p[0], this.zone.at[1] - p[2]);
      far = zoneDist > 55 || (len(vh) > 2.5 && hg > 15);
      const lowFuel = s.fuel < (this.booster ? 9000 : 5000);
      if (lowFuel) {
        const bad = (V.keep_out || []).some(k => Math.hypot(k.at[0] - p[0], k.at[1] - p[2]) < k.radius + 8);
        if (!bad) far = false;
      }
      h = hg - (far ? 80 : 0);
    }

    // Phase changes
    if (this.phase === 'coast') {
      if (this.booster) {
        const he = this.predict(h, sink, 0.7, 7, 0, 0, m, 0.99);
        if (he <= this.hs + 50 || h < this.hs + 100) { this.phase = 'burn'; this.igTime = 0; }
      } else {
        const trig = 3.4 * sink + Math.max(0, sink * sink - this.vs * this.vs) / (2 * 12) + this.hs + 30;
        if (h <= trig) { this.phase = 'burn'; this.igTime = 0; }
      }
    } else if (this.phase === 'burn') {
      this.igTime += dt;
      const upright = by[1] > (this.booster ? 0.9 : 0.85);
      const slow = this.booster ? sink <= this.vs + 8 : sink <= this.vs + 4;
      const low = h <= this.hs * (this.booster ? 0.8 : 1.03) && sink * sink / (2 * Math.max(h, 1)) < 7;
      if (this.igTime > 1.2 && upright && (slow || low)) this.phase = 'land';
    }

    // Engine selection
    let want = [];
    if (this.phase === 'burn') {
      want = this.booster ? this.pick([0, 1, 2, 5, 10, 3, 8], 7) : this.pick([0, 1, 2], 3);
    } else if (this.phase === 'land') {
      if (!this.booster) {
        const T2min = 2 * 0.4 * this.Tmax;
        if (this.abort && sink < 16) this.single = true;
        if (sink < 0.6 && s.above_arms > 0.3 && T2min > m * G) this.single = true;
      }
      if (this.booster) want = this.pick([0, 2, 1, 5, 10, 3, 8], 2);
      else want = this.pick([1, 2, 0], this.single ? 1 : 2);
    }

    // Touchdown
    if (!this.abort && s.above_arms <= 0.02 && Math.hypot(p[0], p[2]) < 12) this.landed = true;
    if (this.abort && hg <= 0.25 && this.phase === 'land') this.landed = true;
    if (this.landed) want = [];

    const engines = new Array(this.N).fill(false);
    for (const i of want) engines[i] = true;
    const nEng = Math.max(1, want.length);

    // Engine centroid, for gimbal trim
    let ex = 0, ez = 0;
    for (const i of want) { ex += V.engines[i][0] / nEng; ez += V.engines[i][1] / nEng; }
    const offTrim = add(mul(bx, ex / com), mul(bz, ez / com));

    // Time to go
    let tgo;
    if (this.phase === 'land') tgo = 2 * Math.max(h, 0) / (Math.max(sink, 0) + this.vf);
    else {
      tgo = 2 * Math.max(h - this.hs, 0) / (Math.max(sink, 0) + this.vs) + 2 * this.hs / (this.vs + this.vf);
      if (!this.booster) tgo += this.phase === 'coast' ? 2.5 : Math.max(0, 2.5 - this.igTime);
    }
    tgo = clamp(tgo, 0, 35);

    // Vertical command for landing phase
    let aCmd = 0, vref = 0;
    if (this.phase === 'land') {
      const hp = h - Math.max(sink, 0) * (this.booster ? 0.2 : 0.13);
      let aff = 0;
      if (!this.abort) {
        vref = Math.sqrt(this.vf * this.vf + 2 * this.a2 * Math.max(hp, 0));
        aff = hp > 0 ? this.a2 : 0;
        // Arms still open: ease off a little
        const arms = Array.isArray(s.arms) ? Math.max(...s.arms.map(Math.abs)) : Math.abs(s.arms || 0);
        if (this.booster && arms > 0.05 && h < 5 && h > 0.5) {
          const vs2 = 1.2 + 0.45 * h;
          if (vs2 < vref) { vref = vs2; aff = 0.45 * vref; }
        }
        // Badly lined up: hold off above the arms
        if (this.booster && s.above_arms < 60 && s.above_arms > 3 && s.fuel > 7000) {
          const pp = add(p, mul(by, dp));
          const err = Math.hypot(pp[0], pp[2]);
          if (err > 3 + 0.22 * (h - 3) || len(vh) > 2.2 + 0.16 * (h - 3)) {
            const hold = clamp((h - 10) * 0.25, -1.5, 6);
            if (hold < vref) { vref = hold; aff = 0; }
          }
        }
      } else {
        if (far) {
          if (h > 0) { vref = Math.min(Math.sqrt(4 + 2 * 3 * h), 45); aff = vref < 45 ? 3 : 0; }
          else vref = Math.max(-7, 0.35 * h);
        } else {
          const a = Math.sqrt(2.25 + 6 * Math.max(hp, 0));
          const b = 1.8 + 0.3 * Math.max(hp, 0);
          vref = Math.min(a, b);
          aff = a < b ? 3 : 0.3 * vref;
        }
      }
      const err = sink - vref;
      if (Math.abs(err) < 3) this.integ = clamp(this.integ + err * dt * 0.6, -1.2, 1.2);
      aCmd = clamp(aff + 1.6 * err + this.integ, -5, 25);
    }

    // Horizontal guidance
    let trim = [0, 0, 0];
    if (this.phase === 'land') {
      const Fv = Math.max(m * G, nEng * 0.4 * this.Tmax);
      trim = add(mul([Fa[0], 0, Fa[2]], -1 / Fv), [offTrim[0], 0, offTrim[2]]);
      trim = limit(trim, this.booster ? 0.045 : 0.038);
    }
    const tauMin = this.booster ? 3.8 : 3.3;
    const lead = this.phase !== 'land' ? 3.5 : (this.booster ? 2.5 : 3.5);
    const tau = Math.max(tgo - lead, tauMin);
    let ah;
    if (!this.abort) {
      const off = clamp((h - 25) * 0.05, 0, 8);
      let target = mul(this.open, off);
      if (this.phase === 'land') target = sub(target, mul(trim, dp - dc));
      const r = [cp[0] - target[0], 0, cp[2] - target[2]];
      const vc = [vcp[0], 0, vcp[2]];
      ah = add(mul(r, -6 / (tau * tau)), mul(vc, -4 / tau));
      // Keep clear of the tower
      const tw = (V.solids || [])[0];
      if (tw && hg < tw.top + 25) {
        const d = [p[0] - tw.at[0], 0, p[2] - tw.at[1]];
        const dist = len(d);
        if (dist < 18) ah = add(ah, mul(unit(d), (18 - dist) * 0.6));
      }
    } else {
      let goal = [this.zone.at[0], 0, this.zone.at[1]];
      const along = p[0] * this.open[0] + p[2] * this.open[2];
      if (Math.hypot(p[0], p[2]) < 60 && along < 35 && hg < 170) goal = mul(this.open, 130);
      const d = [goal[0] - cp[0], 0, goal[2] - cp[2]];
      const dist = len(d);
      const vmag = Math.min(this.booster ? 28 : 32, Math.sqrt(2 * (this.booster ? 1.6 : 2.2) * dist), 0.4 * dist);
      const vdes = dist > 0.1 ? mul(d, vmag / dist) : [0, 0, 0];
      ah = mul(sub(vdes, [vcp[0], 0, vcp[2]]), 0.8);
    }
    ah = limit(ah, this.phase === 'coast' ? 5 : 11);

    const fins = [0, 0, 0];
    const Ixz = m * V.gyration2, Iy = m * V.roll_gyration2;
    const rollDen = 0.3 * finK + 0.05 * Tn + 1;

    // Ship belly flop: hold attitude with fins
    if (!this.booster && this.phase === 'coast') {
      const c = m / Math.max(0.5 * rho * speed * speed * (V.drag[0] - V.drag[1]), 3e5);
      const lean = limit(mul(ah, c), 0.18);
      const n = unit([-lean[0], -1, -lean[2]]);
      const sx = bx[1] <= 0 ? 1 : -1;
      const aim = this.abort
        ? [this.zone.at[0] - p[0], 0, this.zone.at[1] - p[2]]
        : [-(p[0] + 6 * vel[0]), 0, -(p[2] + 6 * vel[2])];
      let yd = len(aim) > 25 ? unit(aim) : unit([by[0], 0, by[2]]);
      yd = unit(sub(yd, mul(n, dot(yd, n))));
      const xd = mul(n, sx);
      const zd = cross(xd, yd);
      let err = mul(add(add(cross(bx, xd), cross(by, yd)), cross(bz, zd)), 0.5);
      if (dot(by, yd) < -0.9) err = add(err, mul(n, 0.4));
      const wd = limit(mul(err, 1.5), 0.6);
      const al = mul(sub(wd, w), 3);
      const tx = Ixz * dot(al, bx) - Ma[0];
      const tz = Ixz * dot(al, bz) - Ma[2];
      fins[0] = clamp(tx / (finK + 1), -1, 1);
      fins[1] = clamp(Iy * dot(al, by) / rollDen, -1, 1);
      fins[2] = clamp(tz / (finK + 1), -1, 1);
      this.cmd = engines;
      return { engines, throttle: 0.5, gimbal: [0, 0], fins };
    }

    // Desired nose direction and thrust
    let u, throttle = 0.7, Tplan = 0;
    if (this.phase === 'coast' || (this.phase === 'burn' && this.booster)) {
      if (this.phase === 'burn') {
        const n = Math.max(1, want.length);
        const cy = clamp(by[1], 0.8, 1);
        const f = x => this.predict(h, sink, x, n, this.igTime, Tn, m, cy);
        const tgt = this.hs;
        let lo = 0.4, hi = 1;
        if (f(hi) <= tgt) lo = hi;
        else if (f(lo) >= tgt) hi = lo;
        else for (let k = 0; k < 7; k++) {
          const mid = (lo + hi) / 2;
          if (f(mid) < tgt) lo = mid; else hi = mid;
        }
        throttle = (lo + hi) / 2;
        Tplan = throttle * n * this.Tmax;
      }
      if (speed > 70) {
        const r = mul(va, -1 / speed);
        const D = q * V.drag[1];
        const L = q * (V.drag[0] - V.drag[1]);
        const K = Tn - L;
        const Fh = sub(mul(ah, m), mul([r[0], 0, r[2]], Tn + D));
        const eps = 0.3 * m * G;
        const delta = limit(mul(Fh, K / (K * K + eps * eps)), this.phase === 'coast' ? 0.17 : 0.22);
        u = unit(add(r, delta));
      } else {
        const Tdir = Math.max(Tn, m * G);
        const Fh = limit([m * ah[0] - Fa[0], 0, m * ah[2] - Fa[2]], Math.tan(0.3) * Tdir);
        u = unit([Fh[0], Tdir, Fh[2]]);
      }
      // Never lean far from vertical
      u = leanLimit(u, 0.45);
    } else if (this.phase === 'burn') {
      // Ship flip and braking
      const aReq = clamp((sink * sink - this.vs * this.vs) / (2 * Math.max(h - this.hs, 25)), 0, 25);
      const Fv = Math.max(m * (G + aReq) - (by[1] > 0.8 ? Fa[1] : 0), m * G * 1.2);
      const ff = clamp((by[1] - 0.7) / 0.2, 0, 1);
      const nAlive = Math.max(1, want.length);
      const Tav = nAlive * this.Tmax * 0.96;
      // Lean is worked out from the thrust that will really be there
      const Tdir = clamp(Fv, nAlive * 0.4 * this.Tmax, Tav);
      const room = Math.sqrt(Math.max(0, Tav * Tav - Math.min(Fv, Tav) ** 2));
      const maxH = Math.min(Math.tan(0.52) * Tdir, Math.max(room, 0.2 * Tdir));
      const Fh = limit([m * ah[0] - ff * Fa[0], 0, m * ah[2] - ff * Fa[2]], maxH);
      u = unit([Fh[0], Tdir, Fh[2]]);
      let T = Fv / clamp(by[1], 0.75, 1);
      if (by[1] < 0.85) T = 3.7e6;
      throttle = T / (nAlive * this.Tmax);
      Tplan = clamp(T, nAlive * 0.4 * this.Tmax, nAlive * this.Tmax);
    } else {
      const T = (m * (G + aCmd) - Fa[1]) / clamp(by[1], 0.7, 1);
      throttle = T / (nEng * this.Tmax);
      Tplan = clamp(T, nEng * 0.4 * this.Tmax, nEng * this.Tmax);
      const Tdir = Math.max(Tplan, 0.75 * m * G);
      let maxLean;
      if (this.abort) maxLean = clamp(0.08 + hg * 0.006, 0.08, this.booster ? 0.27 : 0.36);
      else if (this.booster) maxLean = clamp(0.046 + (h - 3) * 0.0045, 0.046, 0.27);
      else maxLean = clamp(0.038 + (h - 3) * 0.0042, this.single ? 0.05 : 0.038, 0.45);
      const Fh = limit([m * ah[0] - Fa[0], 0, m * ah[2] - Fa[2]], Math.tan(maxLean) * Tdir);
      u = unit([Fh[0], Tdir, Fh[2]]);
      // The total lean, engine offset included, stays inside the limit
      u = leanLimit(unit(add(u, [offTrim[0], 0, offTrim[2]])), maxLean);
    }
    throttle = clamp(throttle, 0.4, 1);

    // Attitude control
    const Tg = Math.max(Tn, 0.6 * Tplan);
    const axis = cross(by, u);
    const sn = len(axis);
    const angle = Math.atan2(sn, dot(by, u));
    const ax = sn > 1e-6 ? mul(axis, 1 / sn) : bz;
    const amax = (Tg * 0.22 * com + finK * 0.8) / Ixz;
    const kA = this.booster ? 1.6 : 2.0;
    const kW = this.booster ? 3.2 : 3.8;
    const wmax = this.booster ? 0.5 : 1.0;
    const rate = Math.min(wmax, kA * angle, Math.sqrt(2 * amax * 0.5 * angle));
    const wp = sub(w, mul(by, dot(w, by)));
    const al = mul(sub(mul(ax, rate), wp), kW);

    let offX = 0, offZ = 0;
    for (let i = 0; i < this.N; i++) {
      const th = s.engines[i] ? s.engines[i].thrust : 0;
      offX += -V.engines[i][1] * th;
      offZ += V.engines[i][0] * th;
    }
    let tx = Ixz * dot(al, bx) - Ma[0] - offX;
    let tz = Ixz * dot(al, bz) - Ma[2] - offZ;
    if (finK > 2e5) {
      fins[0] = clamp(tx / finK, -1, 1);
      fins[2] = clamp(tz / finK, -1, 1);
      tx -= fins[0] * finK;
      tz -= fins[2] * finK;
    }
    fins[1] = clamp(-Iy * 1.5 * dot(w, by) / rollDen, -1, 1);

    let gx = 0, gz = 0;
    if (Tg > 2e5) {
      const M = Math.max(Tg, 8e5) * com;
      gx = Math.asin(clamp(tz / M, -0.26, 0.26));
      gz = Math.asin(clamp(-tx / M, -0.26, 0.26));
      const g = Math.hypot(gx, gz);
      if (g > 0.2615) { gx *= 0.2615 / g; gz *= 0.2615 / g; }
    }

    this.cmd = engines;
    return { engines, throttle, gimbal: [gx, gz], fins };
  }
}
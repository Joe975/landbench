const G = 9.81;
const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const len = (a) => Math.sqrt(dot(a, a));
const lerp = (x, x0, y0, x1, y1) => y0 + (y1 - y0) * clamp((x - x0) / (x1 - x0), 0, 1);

// distance from point c to the segment a-b, all [x, z]
function segDist(a, b, c) {
  const dx = b[0] - a[0], dz = b[1] - a[1];
  const l2 = dx * dx + dz * dz;
  const t = l2 > 1e-6 ? clamp(((c[0] - a[0]) * dx + (c[1] - a[1]) * dz) / l2, 0, 1) : 0;
  return Math.hypot(a[0] + dx * t - c[0], a[1] + dz * t - c[1]);
}

export class Controller {
  constructor(vehicle) {
    const v = (this.v = vehicle);
    this.ship = v.stage === 'ship';
    this.N = v.engines.length;
    this.Tmax = v.engine.thrust;
    this.cmdOn = new Array(this.N).fill(false);
    this.onT = new Array(this.N).fill(0);
    this.dead = new Array(this.N).fill(false);
    this.set = null;
    this.setKey = '';
    this.n = 0;
    this.loT = 0;
    this.hiT = 0;
    this.eff = 1;
    this.thr = 0.6;
    this.thrF = 0.6;
    this.arm = v.pins - v.com;                 // pins above the centre of mass
    this.L = v.gyration2 / v.com;              // centre of percussion above it
    const top = v.solids && v.solids[0] ? v.solids[0].top : 146;
    // catch_height is the height of the bottom of the hull at the catch
    this.hs = top + 15 - v.catch_height;       // above_arms that clears the tower
    this.Hg = top + v.com + 45 - v.catch_height;
    this.hi = true;      // the big braking burn (and the coast before it)
    this.lit = false;
    this.flip = !this.ship;
    this.A = this.ship ? 11 : 36;
    this.abort = false;
    this.goal = null;
    this.trim = [0, 0];
    this.lpLean = [0, 0];
    this.int = [0, 0];
    this.armOpen = null;
    this.armRate = 0;
    this.tPrev = null;
    this.last = {
      engines: new Array(this.N).fill(false), throttle: 0.6, gimbal: [0, 0], fins: [0, 0, 0],
    };
  }

  step(sensors) {
    try {
      const out = this.run(sensors);
      const nums = [out.throttle, ...out.gimbal, ...out.fins];
      if (nums.every((x) => Number.isFinite(x))) this.last = out;
    } catch (e) {
      // keep the last good commands
    }
    return this.last;
  }

  pickSet(n, wl) {
    const E = this.v.engines, N = this.N;
    let best = null, bestCost = Infinity;
    for (let mask = 1; mask < 1 << N; mask++) {
      let k = 0, ox = 0, oz = 0, r = 0, cold = 0, ok = true;
      for (let i = 0; i < N; i++) {
        if (!(mask & (1 << i))) continue;
        if (this.dead[i] || ++k > n) { ok = false; break; }
        ox += E[i][0];
        oz += E[i][1];
        r += Math.hypot(E[i][0], E[i][1]);
        if (!this.cmdOn[i]) cold++;
      }
      if (!ok || k !== n) continue;
      const cost = Math.hypot(wl[0] * this.v.com + ox / n, wl[1] * this.v.com + oz / n)
        + 0.04 * r / n + 0.5 * cold;
      if (cost < bestCost) { bestCost = cost; best = mask; }
    }
    const out = new Array(N).fill(false);
    if (best !== null) for (let i = 0; i < N; i++) out[i] = !!(best & (1 << i));
    return out;
  }

  openGround() {
    const o = this.v.open_side;
    return [o[0] * 92, o[2] * 92];
  }

  chooseGoal(p, V, h, fuelT) {
    const v = this.v, o = v.open_side;
    const here = [p[0] + 3 * V[0], p[2] + 3 * V[2]];
    let best = null, bc = Infinity;
    for (const z of v.zones || []) {
      const dx = here[0] - z.at[0], dz = here[1] - z.at[1];
      const d = Math.hypot(dx, dz);
      const k = d > 1 ? Math.min(0.4 * z.radius, d) / d : 0;
      const g = [z.at[0] + dx * k, z.at[1] + dz * k];
      let cost = Math.hypot(here[0] - g[0], here[1] - g[1]);
      // low down beside the tower: leave through the open side
      if (h < this.hs + 20) {
        const l = Math.hypot(z.at[0], z.at[1]) || 1;
        cost += 150 * (1 - (z.at[0] * o[0] + z.at[1] * o[2]) / l);
      }
      if (cost < bc) { bc = cost; best = g; }
    }
    if (!best) return this.openGround();
    const d = Math.hypot(here[0] - best[0], here[1] - best[1]);
    if (!this.hi && 2 * Math.sqrt(d / 2.5) + 2 > fuelT) return this.openGround();
    return best;
  }

  run(s) {
    const v = this.v, p = s.position, V = s.velocity, va = s.airspeed, w = s.spin;
    const X = s.attitude.x, Y = s.attitude.y, Z = s.attitude.z, m = s.mass;
    const N = this.N, Tmax = this.Tmax;
    let dt = this.tPrev === null ? 0.02 : s.time - this.tPrev;
    if (!(dt > 0 && dt < 0.2)) dt = 0.02;
    this.tPrev = s.time;

    // ---------- air ----------
    const rho = Math.min(1.225, 1.3 * Math.exp(-p[1] / 7500));
    const spd = len(va), q = 0.5 * rho * spd * spd, c = 0.5 * rho * spd;
    const vb = [dot(va, X), dot(va, Y), dot(va, Z)];
    const fb = [-c * vb[0] * v.drag[0], -c * vb[1] * v.drag[1], -c * vb[2] * v.drag[2]];
    const faY = fb[0] * X[1] + fb[1] * Y[1] + fb[2] * Z[1];
    const finA = Math.max(1, Math.min(q, 60000) * v.fins);

    // ---------- engines: what they really do ----------
    let T = 0, te0 = 0, te2 = 0, nProd = 0, sumS = 0, cntS = 0, newDead = false;
    for (let i = 0; i < N; i++) {
      const th = s.engines[i].thrust || 0;
      T += th;
      te0 += -v.engines[i][1] * th;
      te2 += v.engines[i][0] * th;
      this.onT[i] = this.cmdOn[i] ? this.onT[i] + dt : 0;
      if (th > 0.4e6 && this.cmdOn[i]) nProd++;
      if (this.onT[i] > 1.8 && th > 0.8e6) { sumS += th; cntS++; }
      const low = this.onT[i] > 1.8 ? 0.75e6 : 0.45e6;
      if (!this.dead[i] && this.cmdOn[i] && this.onT[i] > 1.0 && th < low && s.fuel > 50) {
        this.dead[i] = true;
        newDead = true;
      } else if (this.dead[i] && this.cmdOn[i] && th > 0.85e6) {
        this.dead[i] = false;
      }
    }
    if (cntS > 0) {
      const ratio = clamp(sumS / (cntS * Tmax * this.thrF), 0.6, 1.06);
      this.eff += (ratio - this.eff) * dt / 0.5;
    }
    let hc = 0;
    for (let i = 0; i < N; i++) if (!this.dead[i]) hc++;
    if (hc === 0) { this.dead.fill(false); hc = N; this.setKey = ''; }
    const E = Tmax * this.eff;

    // ---------- where we are ----------
    const lean = Math.acos(clamp(Y[1], -1, 1));
    const sink = -V[1];
    const hb = p[1] - v.com * Math.max(Y[1], 0);
    const fuelT = s.fuel * v.engine.exhaust / (m * G);
    if (s.tower_go === false && !this.abort) {
      this.abort = true;
      this.goal = this.chooseGoal(p, V, s.above_arms, fuelT);
      this.int = [0, 0];
    }
    const o = v.open_side;

    // the point that the gimbal cannot push the wrong way
    const gA = T * v.com * 0.2588;
    const Le = this.L * gA / (gA + finA);
    const wy = cross(w, Y);
    const P = [p[0] + Le * Y[0], p[2] + Le * Y[2]];
    const VP = [V[0] + Le * wy[0], V[2] + Le * wy[2]];

    // cannot get lined up and the fuel is going: put it down on open ground
    if (!this.abort && !this.hi && fuelT < 20 && s.above_arms > 4.5
      && Math.hypot(P[0], P[1]) > 6) {
      this.abort = true;
      this.goal = this.openGround();
      this.int = [0, 0];
    }
    const ab = this.abort;
    const h = ab ? hb : s.above_arms;
    for (let k = 0; k < 2; k++) {
      this.lpLean[k] += ((k ? Y[2] : Y[0]) - this.lpLean[k]) * dt / 2;
    }

    // ---------- lateral target ----------
    let tgt, tv = [0, 0];
    if (ab) {
      tgt = [this.goal[0], this.goal[1]];
    } else {
      const off = 4 * clamp((h - 25) / 75, 0, 1);
      tgt = [o[0] * off, o[2] * off];
      if (h > 25 && h < 100) {
        const r = -4 / 75 * clamp(sink, 0, 20);
        tv = [o[0] * r, o[2] * r];
      }
      if (h < 50 && !this.hi) {
        tgt[0] -= (this.arm - Le) * this.lpLean[0];
        tgt[1] -= (this.arm - Le) * this.lpLean[1];
      }
    }
    const ex = tgt[0] - P[0], ez = tgt[1] - P[1];
    const err = Math.hypot(ex, ez);
    const drift = Math.hypot(V[0], V[2]);

    // ---------- may we go down? ----------
    let lined, floor, posOk = true;
    if (ab) {
      lined = (err < 30 + 0.25 * hb && drift < (hb < 15 ? 2 : 10)) || hb < 4 || fuelT < 6;
      floor = clamp(0.4 * (err - 35), 12, 80);
      for (const so of v.solids || []) {
        const r = Math.hypot(so.half[0], so.half[1]) + 15;
        if (segDist([p[0], p[2]], tgt, so.at) < r) {
          floor = Math.max(floor, so.top + 12);
          if (hb > so.top) lined = false;
        }
      }
      if (fuelT < 6) lined = true;
    } else {
      const s0 = p[0] * o[0] + p[2] * o[2];
      const px = p[0] + Y[0] * this.arm, pz = p[2] + Y[2] * this.arm;
      const al = Math.abs(px * o[0] + pz * o[2]);
      const ac = Math.abs(-px * o[2] + pz * o[0]);
      if (h > 14) {
        lined = err < 3 + 0.12 * h && s0 > -5;
        floor = err > 15 || s0 < -6 ? this.hs : clamp(14 + 3 * (err - 5), 14, 45);
      } else if (h > 4.5) {
        lined = ac < 1.4 && al < 2.7 && drift < 1.2;
        posOk = lined;
        floor = 6;
      } else {
        posOk = ac < 1.8 && al < 3.2 && drift < 1.6;
        lined = posOk && (lean < 0.064 || h > 2);
        floor = 1.5;
      }
      if (fuelT < 6) lined = true;
    }

    // ---------- vertical ----------
    const vT = ab ? 1.3 : 2.2, aL = ab ? 1.5 : 1.2, kv = 1.2;
    const vlow = (x) => Math.min(25, Math.sqrt(vT * vT + 2 * aL * Math.max(x, 0)));

    if (!this.flip) {
      const v2 = Math.max(sink, 60) + 22;
      const need = (v2 * v2 - 316) / 22 + this.Hg + 0.75 * v2 + 4.7 * 1.08 * Math.max(sink, 60);
      if (h <= need) this.flip = true;
    }

    let az = 0;
    if (this.hi) {
      const Hg = ab ? Math.max(70, floor + 30) : this.Hg;
      const vg = vlow(Hg);
      const dh = h - (this.lit ? 0 : 0.75 * Math.max(sink, 0)) - Hg;
      const areq = dh > 5 ? (sink * sink - vg * vg) / (2 * dh) : (sink > vg ? 99 : 1);
      if (areq > (this.ship ? 14 : 42) && this.Hg > 60 && this.flip && lean < 0.8) this.Hg -= 1;
      if (!this.lit) {
        this.A = clamp(areq, 1, 60);
        if (this.ship) {
          if (this.flip && ((areq >= 11 && lean < 0.7) || areq > 18)) this.lit = true;
        } else if (areq >= 36) {
          this.lit = true;
        }
      } else if (dh > 40) {
        this.A = clamp(areq, 1, 60);
      }
      const sd = dh > 40 ? sink : Math.sqrt(vg * vg + 2 * this.A * Math.max(dh, 0));
      az = this.A + kv * (sink - sd);
      if (this.lit && (h <= Hg || sink < vlow(h))) this.hi = false;
    }
    if (!this.hi) {
      let sd, aff;
      if (lined) {
        sd = vlow(h);
        aff = aL * clamp(sink / sd, 0, 1);
      } else {
        const d = h - floor;
        if (d > 0) {
          const a1 = Math.sqrt(2 * 2.5 * d), a2 = 0.5 * d;
          sd = Math.min(a1, a2, 25);
          aff = a2 < a1 ? 0.5 * clamp(sink, 0, 5) : 2.5 * clamp(sink / sd, 0, 1);
        } else {
          sd = 0;
          aff = 0;
          if (!ab && h > 14 && p[0] * o[0] + p[2] * o[2] < -8) sd = -clamp(-0.3 * d, 0, 4);
        }
      }
      if (!ab) {
        const armsRaw = s.arms;
        let open = 0;
        if (typeof armsRaw === 'number') open = armsRaw;
        else if (armsRaw) for (const a of Object.values(armsRaw)) open = Math.max(open, Math.abs(+a || 0));
        if (this.armOpen !== null) {
          this.armRate += ((this.armOpen - open) / dt - this.armRate) * dt / 0.2;
        }
        this.armOpen = open;
        const lim = (v.catch && v.catch.arms) || 0.0524;
        if (h < 25 && open > 0.9 * lim && fuelT > 6) {
          const vmax = this.armRate > 0.005
            ? h / ((open - 0.8 * lim) / this.armRate + 0.3)
            : 0.8 + 0.25 * h;
          const vm = Math.max(0.6, vmax);
          if (vm < sd) { sd = vm; aff = Math.min(aff, 0.3); }
        }
      }
      az = clamp(aff + kv * (sink - sd), -3.5, 60);
    }
    const Treq = Math.max(0, m * (G + az) - faY) / Math.max(Y[1], 0.5);

    // ---------- how many engines, and which ----------
    let engines = new Array(N).fill(false);
    let thr = this.thr;
    if (this.lit) {
      const plan = this.hi ? Math.max(Treq, m * (G + this.A)) : Treq;
      if (!this.n) this.n = clamp(Math.ceil(plan / (0.72 * E)), 1, hc);
      // lost one while hanging on a few: light one more than needed to catch the fall
      if (newDead && !this.hi) this.n += 1;
      if (this.n > hc) this.n = hc;
      const nmin = clamp(Math.ceil(m * G / (0.95 * E)), 1, hc);
      if (this.n < nmin) this.n = nmin;
      let starting = !this.set;
      if (this.set) {
        for (let i = 0; i < N; i++) if (this.set[i] && this.onT[i] < 0.95) starting = true;
      }
      if (!starting && Treq < 0.41 * this.n * E && this.n > nmin) this.loT += dt;
      else this.loT = 0;
      if (!starting && Treq > 0.96 * this.n * E && this.n < hc) this.hiT += dt;
      else this.hiT = 0;
      if (this.loT > 0.1) {
        const want = this.hi ? Math.ceil(plan / (0.8 * E)) : Math.ceil(Treq / (0.72 * E));
        this.n = Math.max(nmin, Math.min(this.n - 1, want));
        this.loT = 0;
      } else if (this.hiT > 0.2) {
        this.n = Math.min(hc, Math.max(this.n + 1, Math.ceil(Treq / (0.85 * E))));
        this.hiT = 0;
      }
      const key = this.n + ':' + this.dead.map((d) => (d ? 1 : 0)).join('');
      if (key !== this.setKey || !this.set) {
        const wl = this.hi ? [0, 0]
          : [clamp(-fb[0] / (m * G), -0.1, 0.1), clamp(-fb[2] / (m * G), -0.1, 0.1)];
        this.set = this.pickSet(this.n, wl);
        this.setKey = key;
      }
      engines = this.set.slice();
      if (plan > 0.97 * hc * E) for (let i = 0; i < N; i++) if (this.dead[i]) engines[i] = true;
      thr = clamp(Treq / ((nProd > 0 ? nProd : this.n) * E), 0.4, 1);
      if (lean > 0.8) thr = 0.6;
      if (ab && hb < 0.15 && sink < 1.5) engines.fill(false);
    }

    // ---------- steady torques and the gimbal that holds them ----------
    const pc = v.pressure_centre;
    const td0 = te0 + pc * fb[2], td2 = te2 - pc * fb[0];
    let g0 = 0, g1 = 0;
    if (T > 0.5e6) {
      const rx = -td0 - clamp(-td0, -finA, finA);
      const rz = -td2 - clamp(-td2, -finA, finA);
      g0 = clamp(rz / (T * v.com), -0.15, 0.15);
      g1 = clamp(-rx / (T * v.com), -0.15, 0.15);
    }
    this.trim[0] += (g0 - this.trim[0]) * dt / 0.3;
    this.trim[1] += (g1 - this.trim[1]) * dt / 0.3;

    // ---------- where the nose should point ----------
    let yd = [0, 1, 0];
    if (!this.flip) {
      const l = Math.hypot(Y[0], Y[2]) || 1;
      yd = [Y[0] / l, 0, Y[2] / l];
    } else if (lean < 0.6) {
      const kd = 0.57, kr = 0.239;
      const aLat = this.hi ? (this.ship ? 2 : 4) : ab ? 1.8 : 1.2;
      const cap = this.hi ? (this.ship && !ab ? 18 : 28) : ab ? 25 : 18;
      const sp = Math.min(kr * err, Math.sqrt(2 * aLat * err), cap);
      const ux = err > 1e-6 ? ex / err : 0, uz = err > 1e-6 ? ez / err : 0;
      if (!this.hi && !ab && h < 80 && err < 6) {
        this.int[0] = clamp(this.int[0] + 0.02 * ex * dt, -0.25, 0.25);
        this.int[1] = clamp(this.int[1] + 0.02 * ez * dt, -0.25, 0.25);
      }
      const ax = kd * (ux * sp + tv[0] - VP[0]) + this.int[0];
      const azz = kd * (uz * sp + tv[1] - VP[1]) + this.int[1];

      const nx = Math.hypot(X[0], X[2]) || 1;
      const e1 = [X[0] / nx, X[2] / nx], e2 = [-e1[1], e1[0]];
      const vd = Math.max(0, -va[1]);
      const solve = (e, D, g) => {
        const a = ax * e[0] + azz * e[1];
        const u = va[0] * e[0] + va[2] * e[1];
        const Ka = c * vd * (D - v.drag[1]);
        const K = T - Ka;
        const eps = 0.5 * Math.abs(Ka) + 1e4;
        return (m * a + c * u * D - T * Math.sin(g)) * K / (K * K + eps * eps);
      };
      const t1 = solve(e1, v.drag[0], this.trim[0]);
      const t2 = solve(e2, v.drag[2], this.trim[1]);
      let lx = t1 * e1[0] + t2 * e2[0], lz = t1 * e1[1] + t2 * e2[1];

      // limD: how far from the hover lean; limT: how far from upright
      let limD, limT = 0.3;
      if (!this.lit) limD = 0.16;
      else if (this.hi) limD = 0.25;
      else if (ab) {
        limD = lerp(hb, 6, 0.08, 35, 0.3);
        limT = lerp(hb, 4, 0.12, 20, 0.35);
      } else {
        limD = lerp(h, 8, 0.08, 40, 0.2);
        if (!posOk) limD = Math.max(limD, 0.1);
        limT = posOk ? lerp(h, 3, 0.058, 8, 0.16) : lerp(h, 2, 0.1, 6, 0.16);
        if (h > 14) limT = 0.25;
      }
      let bx = 0, bz = 0;
      if (this.lit && !this.hi) {
        bx = -(this.trim[0] * e1[0] + this.trim[1] * e2[0]);
        bz = -(this.trim[0] * e1[1] + this.trim[1] * e2[1]);
      }
      const dl = Math.hypot(lx - bx, lz - bz);
      if (dl > limD) {
        lx = bx + (lx - bx) * limD / dl;
        lz = bz + (lz - bz) * limD / dl;
      }
      const l = Math.hypot(lx, lz);
      if (l > limT) { lx *= limT / l; lz *= limT / l; }
      yd = [lx, Math.sqrt(Math.max(0, 1 - lx * lx - lz * lz)), lz];
    }

    // ---------- attitude ----------
    const I = m * v.gyration2;
    const cr = cross(Y, yd), sn = len(cr);
    const ang = Math.atan2(sn, dot(Y, yd));
    const axis = sn > 1e-6 ? [cr[0] / sn, cr[1] / sn, cr[2] / sn] : [0, 0, 0];
    const auth = 0.85 * gA + 0.9 * finA;
    const am = Math.max(0.04, (auth - Math.hypot(td0, td2)) / I);
    const rate = Math.min(1.28 * ang, Math.sqrt(2 * 0.65 * am * ang), 0.9);
    const wd = [axis[0] * rate, axis[1] * rate, axis[2] * rate];
    const dw = [wd[0] - w[0], wd[1] - w[1], wd[2] - w[2]];
    const tx = I * 3 * dot(dw, X) - td0;
    const tz = I * 3 * dot(dw, Z) - td2;
    const fx = clamp(tx / finA, -1, 1), fz = clamp(tz / finA, -1, 1);
    let gx = 0, gz = 0;
    if (T > 0.2e6) {
      const Tu = Math.max(T, 1e6) * v.com;
      gx = Math.asin(clamp((tz - fz * finA) / Tu, -0.2588, 0.2588));
      gz = Math.asin(clamp(-(tx - fx * finA) / Tu, -0.2588, 0.2588));
      const gl = Math.hypot(gx, gz), gm = v.engine.gimbal * 0.999;
      if (gl > gm) { gx *= gm / gl; gz *= gm / gl; }
    }

    // ---------- roll: damp it; turn the ship's narrow side to a steady wind ----------
    const Ir = m * v.roll_gyration2;
    const rollA = Math.max(1, 0.3 * finA + 0.05 * T);
    let wr = 0;
    if (this.ship && this.flip && lean < 0.3) {
      const wind = [V[0] - va[0], 0, V[2] - va[2]];
      if (Math.hypot(wind[0], wind[2]) > 4) {
        const wx = dot(wind, X), wz = dot(wind, Z);
        const psi = Math.atan(wx / (Math.abs(wz) > 1e-3 ? wz : 1e-3));
        if (Math.abs(psi) < 1.5) {
          const r = Math.min(0.5 * Math.abs(psi), Math.sqrt(rollA / Ir * Math.abs(psi)), 0.3);
          wr = Math.sign(psi) * r;
        }
      }
    }
    const fy = clamp(Ir * 2 * (wr - dot(w, Y)) / rollA, -1, 1);

    // ---------- out ----------
    this.thr = thr;
    this.thrF += (thr - this.thrF) * dt / v.engine.spool;
    this.cmdOn = engines.slice();
    return { engines, throttle: thr, gimbal: [gx, gz], fins: [fx, fy, fz] };
  }
}
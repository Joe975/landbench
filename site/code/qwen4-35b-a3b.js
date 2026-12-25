export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.n = vehicle.engines.length;
    this.dead = new Array(this.n).fill(false);
    this.cmdEngines = new Array(this.n).fill(false);
    this.firstOn = new Array(this.n).fill(null);
    this.lit = false;
    this.lastMask = -1;
    this.wind = [0, 0, 0];
    this.precomputeMasks();
  }

  precomputeMasks() {
    this.maskList = [];
    const lim = this.n <= 18 ? (1 << this.n) : 0;
    for (let mask = 1; mask < lim; mask++) {
      let count = 0, sx = 0, sz = 0;
      const idx = [];
      for (let i = 0; i < this.n; i++) {
        if (mask & (1 << i)) {
          count++;
          sx += this.v.engines[i][0];
          sz += this.v.engines[i][1];
          idx.push(i);
        }
      }
      this.maskList.push({ mask, count, sx, sz, idx, offset: Math.hypot(sx, sz) });
    }
  }

  step(sensors) {
    try {
      return this.control(sensors);
    } catch (e) {
      return {
        engines: new Array(this.n).fill(false),
        throttle: this.v.engine.min_throttle,
        gimbal: [0, 0],
        fins: [0, 0, 0]
      };
    }
  }

  control(s) {
    const v = this.v;
    const pos = s.position || [0, 0, 0];
    const vel = s.velocity || [0, 0, 0];
    const att = s.attitude || { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
    const X = unit(att.x) || [1, 0, 0];
    const Y = unit(att.y) || [0, 1, 0];
    const Z = unit(att.z) || [0, 0, 1];
    const spin = s.spin || [0, 0, 0];
    const air = s.airspeed || vel;
    const fuel = typeof s.fuel === "number" ? s.fuel : (v.full_fuel || 0);
    const mass = typeof s.mass === "number" && s.mass > 0 ? s.mass : (v.dry + fuel);
    const now = typeof s.time === "number" ? s.time : 0;
    const dt = v.step || 0.02;
    const unitThrust = v.engine.thrust;
    const minTh = v.engine.min_throttle;
    const minUnit = unitThrust * minTh;
    const gLim = v.engine.gimbal;
    const com = v.com;

    const engS = s.engines || [];
    for (let i = 0; i < this.n; i++) {
      const on = engS[i] && engS[i].on;
      if (this.cmdEngines[i] && on) {
        if (this.firstOn[i] === null) this.firstOn[i] = now;
        if (now - this.firstOn[i] > 1.4 && (engS[i].thrust || 0) < 0.02 * unitThrust) {
          this.dead[i] = true;
        }
      } else {
        this.firstOn[i] = null;
      }
    }

    const abort = s.tower_go === false;
    const side = unit([v.open_side[0], 0, v.open_side[2]]) || [0.7071, 0, 0.7071];
    const healthyCount = this.dead.reduce((a, b) => a + (b ? 0 : 1), 0);

    let targetX = 0;
    let targetZ = 0;
    let h;
    if (abort) {
      let zone = null;
      let bd = Infinity;
      for (const z of (v.zones || [])) {
        const d = Math.hypot(z.at[0] - pos[0], z.at[2] - pos[2]);
        if (d < bd) { bd = d; zone = z; }
      }
      if (zone) { targetX = zone.at[0]; targetZ = zone.at[1]; }
      h = Math.max(0, pos[1] - com);
      this.lit = fuel > 0;
    } else {
      h = typeof s.above_arms === "number" && isFinite(s.above_arms)
        ? Math.max(0, s.above_arms)
        : Math.max(0, pos[1] - (v.catch_height || 0));
      const standOff = h < 28 ? 0 : Math.min(10, (h - 28) * 0.055);
      targetX = side[0] * standOff;
      targetZ = side[2] * standOff;
      let awayX = 0, awayZ = 0;
      if (pos.y < 185) {
        for (const solid of (v.solids || [])) {
          if (solid.top < pos.y - 8) continue;
          const dx = pos[0] - solid.at[0];
          const dz = pos[2] - solid.at[2];
          const d = Math.hypot(dx, dz);
          const rad = (solid.half[0] + solid.half[1]) * 0.5 + 16;
          if (d > 0.1 && d < rad) {
            const push = (rad - d) / rad;
            awayX += (dx / d) * push * 24;
            awayZ += (dz / d) * push * 24;
          }
        }
      }
      targetX += awayX;
      targetZ += awayZ;
      if (v.stage === "booster") this.lit = fuel > 0;
    }

    const vd = Math.max(0, -vel[1]);
    let vDes;
    if (abort) {
      vDes = Math.min(2.5, Math.sqrt(1.1 * h) + 0.25);
      if (h < 8) vDes = Math.min(vDes, 0.5 + 0.22 * h);
    } else {
      let aPlan = 5.5;
      if (h < 420) aPlan = 3.4;
      if (h < 130) aPlan = 2.0;
      if (h < 45) aPlan = 1.05;
      if (h < 14) aPlan = 0.55;
      vDes = Math.sqrt(2 * aPlan * h);
      const cap = v.stage === "booster" ? 72 : 48;
      vDes = Math.min(vDes, cap);
      if (h < 22) vDes = Math.min(vDes, 1.1 + 0.24 * h);
      if (h < 6) vDes = Math.min(vDes, 0.35 + 0.17 * h);
    }
    vDes = clamp(vDes, 0, 90);
    let aV = clamp(1.25 * (vd - vDes), -7, 26);
    if (!abort && h < 35 && vd > vDes + 1.2) aV = Math.max(aV, 7.0);
    if (!abort && h < 12 && vd > 3.5) aV = Math.max(aV, 10.0);

    const ex = targetX - pos[0];
    const ez = targetZ - pos[2];
    const tGo = clamp(h / Math.max(3.0, vd), 0.45, 80);
    const vHMax = abort ? 4.5 : (h > 220 ? 14 : (h > 60 ? 7.0 : 2.4));
    let vdx = clamp(ex / tGo, -vHMax, vHMax);
    let vdz = clamp(ez / tGo, -vHMax, vHMax);
    if (h < 25) {
      vdx = clamp(ex * 0.32, -1.6, 1.6);
      vdz = clamp(ez * 0.32, -1.6, 1.6);
    }
    const windX = vel[0] - air[0];
    const windZ = vel[2] - air[2];
    this.wind[0] = this.wind[0] * 0.9 + windX * 0.1;
    this.wind[2] = this.wind[2] * 0.9 + windZ * 0.1;
    const maxTilt = abort ? 0.13 : (v.stage === "ship" ? 0.24 : 0.28);
    const aHMax = clamp(Math.tan(maxTilt) * (Math.abs(aV) + 9.81) + 0.6, 0.8, abort ? 5.0 : 10.0);
    let aX = clamp(1.25 * (vdx - vel[0]) - 0.025 * this.wind[0], -aHMax, aHMax);
    let aZ = clamp(1.25 * (vdz - vel[2]) - 0.025 * this.wind[2], -aHMax, aHMax);

    const rho = Math.min(1.225, 1.3 * Math.exp(-Math.max(0, pos[1]) / 7500));
    const vb = [dot(air, X), dot(air, Y), dot(air, Z)];
    const airSpeed = Math.hypot(vb[0], vb[1], vb[2]);
    const dragB = [
      -0.5 * rho * airSpeed * vb[0] * v.drag[0],
      -0.5 * rho * airSpeed * vb[1] * v.drag[1],
      -0.5 * rho * airSpeed * vb[2] * v.drag[2]
    ];
    const drag = [
      dragB[0] * X[0] + dragB[1] * Y[0] + dragB[2] * Z[0],
      dragB[0] * X[1] + dragB[1] * Y[1] + dragB[2] * Z[1],
      dragB[0] * X[2] + dragB[1] * Y[2] + dragB[2] * Z[2]
    ];

    let Fx = mass * aX - drag[0];
    let Fy = mass * (aV + 9.81) - drag[1];
    let Fz = mass * aZ - drag[2];

    if (v.stage === "ship" && !this.lit) {
      const yUp = dot(Y, [0, 1, 0]);
      if (yUp > 0.52 || (h < 720 && yUp > 0.25) || h < 360) {
        this.lit = true;
      }
    }
    if (!abort && v.stage === "booster") this.lit = fuel > 0;
    if (abort) this.lit = fuel > 0;

    let Treq = 0;
    if (this.lit && fuel > 0) {
      Treq = Math.hypot(Fx, Math.max(0, Fy), Fz);
      if (v.stage === "booster" && healthyCount > 0) {
        const k = Math.min(3, healthyCount);
        Treq = Math.max(Treq, k * minUnit * 0.9);
      }
      if (v.stage === "ship" && healthyCount >= 2 && h < 170) {
        Treq = Math.max(Treq, 2 * minUnit * 0.95);
      }
      if (Treq < 0.45 * minUnit) Treq = 0;
    }

    const sel = this.selectEngines(Treq);
    const engines = sel.engines;
    this.cmdEngines = engines.slice();
    const Tuse = sel.T;

    let yDes = [0, 1, 0];
    if (this.lit && (Treq > 1e3 || Tuse > 1e3)) {
      let fx = Fx, fz = Fz;
      let fy = Math.max(Fy, 0.25 * Math.hypot(Fx, Fy, Fz), 1.0);
      const hm = Math.hypot(fx, fz);
      const maxH = fy * Math.tan(maxTilt);
      if (hm > maxH && hm > 1e-9) {
        const sc = maxH / hm;
        fx *= sc;
        fz *= sc;
      }
      yDes = unit([fx, fy, fz]) || [0, 1, 0];
    }

    const e = cross(Y, yDes);
    const w = [dot(spin, X), dot(spin, Y), dot(spin, Z)];
    const wMax = v.stage === "ship" ? 1.45 : 0.65;
    const kpW = v.stage === "ship" ? 2.4 : 1.8;
    const wDes = [
      clamp(kpW * e[0], -wMax, wMax),
      0,
      clamp(kpW * e[2], -wMax, wMax)
    ];
    const alphaMax = v.stage === "ship" ? 1.8 : 1.0;
    const alphaSite = [
      clamp(2.2 * (wDes[0] - w[0]), -alphaMax, alphaMax),
      clamp(-1.4 * w[1], -1.0, 1.0),
      clamp(2.2 * (wDes[2] - w[2]), -alphaMax, alphaMax)
    ];
    const alphaBody = [dot(alphaSite, X), dot(alphaSite, Y), dot(alphaSite, Z)];
    const Ix = mass * v.gyration2;
    const Iy = mass * v.roll_gyration2;
    const Iz = mass * v.gyration2;
    const tauDes = [Ix * alphaBody[0], Iy * alphaBody[1], Iz * alphaBody[2]];

    const pc = v.pressure_centre || 0;
    const rAero = [Y[0] * pc, Y[1] * pc, Y[2] * pc];
    const tauAeroSite = cross(rAero, drag);
    const tauAero = [dot(tauAeroSite, X), dot(tauAeroSite, Y), dot(tauAeroSite, Z)];

    let gx = 0, gz = 0;
    let tauGimbal = [0, 0, 0];
    let tauOffset = [0, 0, 0];
    if (Tuse > 1e3) {
      const db = [dot(yDes, X), dot(yDes, Y), dot(yDes, Z)];
      gx = Math.asin(clamp(db[0], -1, 1));
      gz = Math.asin(clamp(db[2] / Math.max(0.25, Math.cos(gx)), -1, 1));
      gx = clamp(gx, -gLim, gLim);
      gz = clamp(gz, -gLim, gLim);
      tauGimbal = [-Tuse * com * Math.sin(gz), 0, Tuse * com * Math.sin(gx)];
      const Tp = Tuse / Math.max(1, sel.count);
      tauOffset = [-sel.sz * Tp, 0, sel.sx * Tp];
    }

    const q = 0.5 * rho * airSpeed * airSpeed;
    const authXZ = Math.min(q, 60000) * v.fins;
    const authY = 0.3 * authXZ + 0.05 * Tuse;
    const tauNeed = [
      tauDes[0] - tauAero[0] - tauGimbal[0] - tauOffset[0],
      tauDes[1] - tauAero[1] - tauGimbal[1] - tauOffset[1],
      tauDes[2] - tauAero[2] - tauGimbal[2] - tauOffset[2]
    ];
    let fins = [0, 0, 0];
    if (authXZ > 1e-6) {
      fins[0] = clamp(tauNeed[0] / authXZ, -1, 1);
      fins[2] = clamp(tauNeed[2] / authXZ, -1, 1);
    }
    if (authY > 1e-6) fins[1] = clamp(tauNeed[1] / authY, -1, 1);
    const tauFins = [fins[0] * authXZ, fins[1] * authY, fins[2] * authXZ];
    const tauRes = [
      tauNeed[0] - tauFins[0],
      tauNeed[1] - tauFins[1],
      tauNeed[2] - tauFins[2]
    ];
    if (Tuse > 1e4) {
      const dgx = clamp(tauRes[2] / (Tuse * com), -0.075, 0.075);
      const dgz = clamp(-tauRes[0] / (Tuse * com), -0.075, 0.075);
      gx += dgx;
      gz += dgz;
    }
    gx = clamp(gx, -gLim, gLim);
    gz = clamp(gz, -gLim, gLim);
    if (s.gimbal) {
      const mg = v.engine.gimbal_rate * dt;
      gx = clamp(gx, s.gimbal[0] - mg, s.gimbal[0] + mg);
      gz = clamp(gz, s.gimbal[1] - mg, s.gimbal[1] + mg);
    }

    return {
      engines,
      throttle: sel.throttle,
      gimbal: [isFinite(gx) ? gx : 0, isFinite(gz) ? gz : 0],
      fins: [
        isFinite(fins[0]) ? fins[0] : 0,
        isFinite(fins[1]) ? fins[1] : 0,
        isFinite(fins[2]) ? fins[2] : 0
      ]
    };
  }

  selectEngines(Treq) {
    const v = this.v;
    const n = this.n;
    const off = new Array(n).fill(false);
    const unitThrust = v.engine.thrust;
    const minTh = v.engine.min_throttle;
    const minUnit = unitThrust * minTh;
    if (!(Treq > 0)) {
      return { engines: off, throttle: minTh, count: 0, sx: 0, sz: 0, T: 0 };
    }

    let deadMask = 0;
    let healthyCount = 0;
    for (let i = 0; i < n; i++) {
      if (this.dead[i]) deadMask |= (1 << i);
      else healthyCount++;
    }
    if (healthyCount === 0) {
      return { engines: off, throttle: minTh, count: 0, sx: 0, sz: 0, T: 0 };
    }

    if (Treq >= healthyCount * unitThrust * 0.98) {
      const engines = new Array(n).fill(false);
      let sx = 0, sz = 0, count = 0;
      for (let i = 0; i < n; i++) {
        if (!this.dead[i]) {
          engines[i] = true;
          count++;
          sx += v.engines[i][0];
          sz += v.engines[i][1];
        }
      }
      const th = clamp(Treq / Math.max(1, count * unitThrust), minTh, 1);
      this.lastMask = -2;
      return { engines, throttle: th, count, sx, sz, T: th * count * unitThrust };
    }

    const finalMin = v.stage === "booster" ? 3 : 2;
    let best = null;
    let bestScore = Infinity;
    for (const m of this.maskList) {
      if (m.mask & deadMask) continue;
      const maxT = m.count * unitThrust * 1.05;
      if (maxT < Treq) continue;
      const minT = m.count * minUnit * 0.95;
      const th = clamp(Treq / (m.count * unitThrust), minTh, 1);
      if (minT > Treq * 1.18 && th > minTh + 0.005) continue;
      let score = m.offset * 2600 + Math.abs(th - 0.72) * 260 + m.count * 0.6;
      if (m.count < finalMin) score += 420;
      if (m.mask === this.lastMask) score -= 90;
      if (score < bestScore) {
        bestScore = score;
        best = { m, th };
      }
    }

    if (!best) {
      let fallback = null;
      let fs = Infinity;
      for (const m of this.maskList) {
        if (m.mask & deadMask) continue;
        if (m.count * minUnit > Treq * 1.25) continue;
        const score = m.count * 120 + m.offset * 25;
        if (score < fs) { fs = score; fallback = m; }
      }
      if (!fallback) {
        return { engines: off, throttle: minTh, count: 0, sx: 0, sz: 0, T: 0 };
      }
      best = { m: fallback, th: minTh };
    }

    const engines = new Array(n).fill(false);
    let sx = 0, sz = 0, count = 0;
    for (const i of best.m.idx) {
      if (!this.dead[i]) {
        engines[i] = true;
        count++;
        sx += v.engines[i][0];
        sz += v.engines[i][1];
      }
    }
    if (count === 0) {
      return { engines: off, throttle: minTh, count: 0, sx: 0, sz: 0, T: 0 };
    }
    const th = clamp(Treq / (count * unitThrust), minTh, 1);
    this.lastMask = best.m.mask;
    return { engines, throttle: th, count, sx, sz, T: th * count * unitThrust };
  }
}

function clamp(x, lo, hi) {
  if (!isFinite(x)) return lo;
  return Math.max(lo, Math.min(hi, x));
}

function dot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
}

function unit(a) {
  const n = Math.hypot(a[0], a[1], a[2]);
  if (!isFinite(n) || n < 1e-9) return null;
  return [a[0] / n, a[1] / n, a[2] / n];
}
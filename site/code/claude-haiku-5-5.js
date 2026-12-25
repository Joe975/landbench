// Flight controller for the booster and the ship.
// Vertical: energy profile v^2 = 2G(h) with aerodynamic feedforward from the airspeed sensor,
//           plus a catch gate that holds just above the arms until the lateral state is settled.
// Lateral:  the centre of mass is steered (not the pins). Stopping-distance speed profile toward
//           the catch point, limited by what the thrust tilt can do. Waypoint routing around the
//           tower's shadow; repulsion from the tower column below the tower top.
// Divert:   if the catch cannot be made, land upright on open ground at the nearest safe spot
//           (outside keep-out circles and clear of solids). Tower abort goes to a zone.
// Attitude: sqrt-P rate reference. Fins take the torque first (no sideways thrust); the gimbal
//           takes only the residual, with its deflection capped so its sideways thrust stays
//           within a few m/s^2 of the stage's mass.
// Engines:  a count plus one shared throttle.

const G = 9.81;

function clamp(x, a, b) { return x < a ? a : (x > b ? b : x); }
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function crs(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function scl(a, k) { return [a[0] * k, a[1] * k, a[2] * k]; }
function nrm(a) { return Math.sqrt(dot(a, a)); }
function unit(a) {
  const n = nrm(a);
  return n > 1e-9 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 1, 0];
}
function V3(v) {
  if (!v) return [0, 0, 0];
  if (Array.isArray(v) || ArrayBuffer.isView(v)) return [Number(v[0]) || 0, Number(v[1]) || 0, Number(v[2]) || 0];
  return [Number(v.x) || 0, Number(v.y) || 0, Number(v.z) || 0];
}
function axesOf(att) {
  if (!att) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  if (Array.isArray(att)) return [V3(att[0]), V3(att[1]), V3(att[2])];
  return [V3(att.x), V3(att.y), V3(att.z)];
}

export class Controller {
  constructor(vehicle) {
    this.veh = vehicle;
    this.isBooster = vehicle.stage === 'booster';
    this.n = vehicle.engines.length;
    this.Fe = vehicle.engine.thrust;
    this.com = vehicle.com;
    this.dPins = vehicle.pins - vehicle.com;
    this.Ig = vehicle.gyration2;
    this.Ir = vehicle.roll_gyration2;
    this.K = vehicle.fins;
    this.drag = vehicle.drag;

    // Engine preference: centre engines first (short lever arm), then the outer ring.
    const pref = this.isBooster ? [1, 0, 2, 5, 10, 3, 12, 7, 8, 6, 9, 4, 11] : [0, 1, 2];
    this.order = pref.filter(i => i < this.n);
    this.dead = new Array(this.n).fill(false);
    this.cmdOn = new Array(this.n).fill(false);
    this.onSince = new Array(this.n).fill(0);
    this.nCur = 0;
    this.intV = 0;
    this.holdT = 0;
    this.lastAccelUp = G;
    this.tPrev = null;
    this.t = 0;
    this.aborted = false;
    this.towerAbort = false;
    this.divert = false;
    this.divertSpot = null;
    this.zone = null;
    this.openSide = unit(vehicle.open_side || [0.7071, 0, 0.7071]);
    this.zones = (vehicle.zones || []).map(z => ({ x: z.at[0], z: z.at[1], r: z.radius }));
    this.keepOut = (vehicle.keep_out || []).map(k => ({ x: k.at[0], z: k.at[1], r: k.radius }));
    this.solids = (vehicle.solids || []).map(so => ({
      x: so.at[0], z: so.at[1], hx: so.half[0], hz: so.half[1], yaw: so.yaw || 0,
    }));

    // The tower: the tall solid nearest the catch point.
    let tw = null;
    for (const so of (vehicle.solids || [])) {
      if (!so || !so.at || !(so.top >= 100)) continue;
      const d = Math.hypot(so.at[0], so.at[1]);
      if (d < 60 && (!tw || d < tw.d)) tw = { x: so.at[0], z: so.at[1], d: d };
    }
    this.tower = tw || { x: -16.2635, z: -16.2635, d: 23 };

    this.last = {
      engines: new Array(this.n).fill(false),
      throttle: 0.4,
      gimbal: [0, 0],
      fins: [0, 0, 0],
    };
  }

  // Number of engines for a thrust demand F, reusing the current count when possible.
  pickN(F, nH, cur) {
    const Fe = this.Fe;
    if (cur >= 1 && cur <= nH) {
      const th = F / (cur * Fe);
      if (th >= 0.45 && th <= 0.97) return cur;
    }
    let best = 0, bestS = Infinity;
    for (let N = 1; N <= nH; N++) {
      const th = F / (N * Fe);
      if (th < 0.4 || th > 1.0) continue;
      const sc = Math.abs(th - 0.7);
      if (sc < bestS) { bestS = sc; best = N; }
    }
    if (best === 0) best = (F < 0.4 * Fe) ? 1 : nH;
    return best;
  }

  // Thrust tilt allowed from vertical, by height above the target.
  tiltMax(h, setdown) {
    const top = this.isBooster ? 0.25 : 0.2;
    let v = (h >= 30) ? top : 0.25;
    if (setdown && h < 10) v = Math.max(v, 0.15);
    return v;
  }

  // A landing spot is safe if it is clear of the keep-out circles and of the solids.
  isSafe(x, z) {
    for (const k of this.keepOut) {
      if (Math.hypot(x - k.x, z - k.z) < k.r + 8) return false;
    }
    for (const so of this.solids) {
      const dx = x - so.x, dz = z - so.z;
      const c = Math.cos(so.yaw), sn = Math.sin(so.yaw);
      const lx = dx * c + dz * sn, lz = -dx * sn + dz * c;
      if (Math.abs(lx) < so.hx + 8 && Math.abs(lz) < so.hz + 8) return false;
    }
    return true;
  }

  // Nearest safe landing point to (x, z): the point itself if it is already safe.
  findSafe(x, z) {
    if (this.isSafe(x, z)) return [x, z];
    let best = null, bd = Infinity;
    for (const R of [72, 84, 96]) {
      for (let k = 0; k < 24; k++) {
        const a = k * Math.PI / 12;
        const px = R * Math.cos(a), pz = R * Math.sin(a);
        if (!this.isSafe(px, pz)) continue;
        const d = Math.hypot(px - x, pz - z);
        if (d < bd) { bd = d; best = [px, pz]; }
      }
    }
    return best || [x, z];
  }

  step(sensors) {
    try {
      const out = this.compute(sensors || {});
      this.last = out;
      return out;
    } catch (e) {
      return this.last;
    }
  }

  compute(s) {
    // ---- time ----
    const t = (typeof s.time === 'number') ? s.time : (this.t + 0.02);
    const dt = this.tPrev == null ? 0.02 : clamp(t - this.tPrev, 0.001, 0.2);
    this.tPrev = t;
    this.t = t;

    // ---- state ----
    const P = V3(s.position !== undefined ? s.position : (s.pos !== undefined ? s.pos : s.com));
    const Vel = V3(s.velocity !== undefined ? s.velocity : s.vel);
    const Om = V3(s.spin !== undefined ? s.spin : (s.omega !== undefined ? s.omega : s.angular_velocity));
    const Va = V3(s.airspeed);
    const [X, Y, Z] = axesOf(s.attitude);
    const engs = Array.isArray(s.engines) ? s.engines : [];
    const mass = (typeof s.mass === 'number' && s.mass > 0) ? s.mass : (this.veh.dry + (s.fuel || 0));
    const aboveArms = (typeof s.above_arms === 'number') ? s.above_arms : 1e3;
    const com = this.com;

    // ---- atmosphere and aerodynamic force (site axes) ----
    const h = P[1];
    const rho = Math.min(1.225, 1.3 * Math.exp(-Math.max(h, 0) / 7500));
    const spd = nrm(Va);
    const q = 0.5 * rho * spd * spd;
    const qc = Math.min(q, 60000);
    const qcEff = Math.max(qc, 50);
    const vb = [dot(Va, X), dot(Va, Y), dot(Va, Z)];
    const Fb = [
      -0.5 * rho * spd * vb[0] * this.drag[0],
      -0.5 * rho * spd * vb[1] * this.drag[1],
      -0.5 * rho * spd * vb[2] * this.drag[2],
    ];
    const Fa = add(add(scl(X, Fb[0]), scl(Y, Fb[1])), scl(Z, Fb[2]));

    // ---- engine health and thrust ----
    let Ttot = 0;
    const th = new Array(this.n).fill(0);
    for (let i = 0; i < this.n; i++) {
      const e = engs[i] || { on: false, thrust: 0 };
      th[i] = Number(e.thrust) || 0;
      Ttot += th[i];
      if (this.cmdOn[i] && e.on && (t - this.onSince[i]) > 1.3 && th[i] < 2e5) {
        this.dead[i] = true;
      }
    }
    const healthy = this.order.filter(i => !this.dead[i]);
    const nH = healthy.length;

    // Torque offsets from engine positions (body x, z), from actual thrusts.
    let tOffX = 0, tOffZ = 0;
    for (let i = 0; i < this.n; i++) {
      const engX = this.veh.engines[i][0], engZ = this.veh.engines[i][1];
      tOffX += -engZ * th[i];
      tOffZ += engX * th[i];
    }

    // ---- mode: tower abort, or a missed catch ----
    if (s.tower_go === false) { this.aborted = true; this.towerAbort = true; }
    if (aboveArms < -3.0) this.aborted = true;
    const bottomY = P[1] - com * Y[1];

    // Open-side coordinates: u along the open side, w across it (catch point at origin).
    const oX = this.openSide[0], oZ = this.openSide[2];
    const pX = oZ, pZ = -oX;
    const uC = P[0] * oX + P[2] * oZ;
    const wC = P[0] * pX + P[2] * pZ;

    // Catch-mode quantities (pins are what the sim checks; the centre of mass is what we steer).
    const Pp = add(P, scl(Y, this.dPins));
    const Vp = add(Vel, scl(crs(Om, Y), this.dPins));
    const pinsXZ = [Pp[0], Pp[2]];
    const pinsVXZ = [Vp[0], Vp[2]];
    const hCatch = Math.max(aboveArms, 0);

    // ---- divert: give up the catch if the lateral error will not close in time ----
    if (!this.aborted && !this.divert && hCatch < 120) {
      const pinsErr = Math.hypot(pinsXZ[0], pinsXZ[1]);
      const pinsVel = Math.hypot(pinsVXZ[0], pinsVXZ[1]);
      if (pinsErr > 8 || (hCatch < 60 && pinsVel > 8)) this.divert = true;
    }
    const setdown = this.aborted || this.divert;
    if (setdown && !this.towerAbort && !this.divertSpot) {
      this.divertSpot = this.findSafe(P[0], P[2]);
    }

    // ---- lateral targets ----
    const ctrlXZ = [P[0], P[2]];
    const ctrlVXZ = [Vel[0], Vel[2]];
    let hAlt, tgt;
    if (!setdown) {
      hAlt = hCatch;
      tgt = [0, 0];
      // Behind the tower line: fly to a waypoint on the open-side line 40 m across, then in.
      if (uC < -5 && Math.abs(wC) < 60) {
        const sg = wC >= 0 ? 1 : -1;
        tgt = [pX * 40 * sg, pZ * 40 * sg];
      }
    } else {
      hAlt = Math.max(bottomY, 0);
      if (this.towerAbort) {
        if (!this.zone) {
          let best = null, bd = Infinity;
          for (const z of this.zones) {
            const d = Math.hypot(P[0] - z.x, P[2] - z.z);
            if (d < bd) { bd = d; best = z; }
          }
          this.zone = best || { x: 0, z: 0, r: 0 };
        }
        tgt = [this.zone.x, this.zone.z];
      } else {
        tgt = this.divertSpot || [P[0], P[2]];
      }
    }

    // ---- lateral acceleration: stopping-distance speed profile ----
    const tmax = this.tiltMax(hAlt, setdown);
    const accelUp = Math.max(this.lastAccelUp, 4);
    const amax = clamp(0.8 * tmax * accelUp, 0.5, 4);
    const vcap = clamp(0.05 * hAlt + 2, 2, 12);
    const ldx = ctrlXZ[0] - tgt[0], ldz = ctrlXZ[1] - tgt[1];
    const dist = Math.hypot(ldx, ldz);
    const vmag = Math.min(0.6 * Math.sqrt(2 * amax * dist), dist / 2, vcap);
    const vd0 = dist > 1e-6 ? -ldx / dist * vmag : 0;
    const vd2 = dist > 1e-6 ? -ldz / dist * vmag : 0;
    let ax = 0.6 * (vd0 - ctrlVXZ[0]);
    let az = 0.6 * (vd2 - ctrlVXZ[1]);
    const amL = Math.hypot(ax, az);
    const amMax = 1.5 * amax;
    if (amL > amMax) { ax *= amMax / amL; az *= amMax / amL; }

    // Keep clear of the tower column while the stage is below the tower top.
    if (bottomY < 200) {
      const rx = P[0] - this.tower.x, rz = P[2] - this.tower.z;
      const d = Math.hypot(rx, rz);
      if (d < 26 && d > 1e-3) {
        const k = Math.min(10, 2 * (26 - d) + 1);
        ax += rx / d * k;
        az += rz / d * k;
      }
    }

    // ---- catch gate: hold just above the arms until lateral state is settled ----
    const leanAng = Math.acos(clamp(Y[1], -1, 1));
    let hold = false;
    if (!setdown && hAlt < 3.0) {
      const comErr = Math.hypot(P[0], P[2]);
      const comVel = Math.hypot(Vel[0], Vel[2]);
      const pinsErr = Math.hypot(pinsXZ[0], pinsXZ[1]);
      const ready = comErr < 1.0 && comVel < 0.8 && pinsErr < 2.0 && leanAng < 0.04;
      if (ready) this.holdT = 0;
      else if (this.holdT < 15) { hold = true; this.holdT += dt; }
    }

    // ---- vertical profile: v^2 = 2G(h), decel A(h) ----
    let A = 0.5 * (nH * this.Fe / mass - G);
    A = clamp(A, 3, 50);
    if (nH === 0) A = 3;
    const Aend = 3, h1 = 20;
    let Gh, Ah;
    if (hAlt <= h1) {
      Gh = Aend * hAlt + (A - Aend) * hAlt * hAlt / (2 * h1);
      Ah = Aend + (A - Aend) * hAlt / h1;
    } else {
      Gh = h1 * (A + Aend) / 2 + A * (hAlt - h1);
      Ah = A;
    }
    const vSq = Math.sqrt(2 * Math.max(Gh, 0));
    const vFloor = 0.7;
    let vDes, aFF;
    if (hold) {
      vDes = clamp(-0.6 * (hAlt - 0.8), -0.4, 0.4);
      aFF = 0;
    } else if (vSq > vFloor) {
      vDes = -vSq;
      aFF = clamp(Ah * Vel[1] / vDes, -5, 80);
    } else {
      vDes = -vFloor;
      aFF = 0;
    }
    const vErr = vDes - Vel[1];
    if (this.nCur > 0) this.intV = clamp(this.intV + 0.15 * vErr * dt, -2, 2);
    else this.intV = 0;
    const aUp = aFF + 1.2 * vErr + this.intV;

    // ---- required thrust vector (site): m(a + g) - aerodynamic force ----
    let Fx = mass * ax - Fa[0];
    let Fy = mass * (aUp + G) - Fa[1];
    let Fz = mass * az - Fa[2];

    if (Fy > 0) {
      const lat = Math.hypot(Fx, Fz);
      const lim = tmax * Fy;
      if (lat > lim && lat > 1e-9) {
        const k = lim / lat;
        Fx *= k; Fz *= k;
      }
    }
    const Fmag = Math.hypot(Fx, Fy, Fz);
    this.lastAccelUp = Fy / mass;

    let noseDes = [0, 1, 0];
    if (Fy > 0 && Fmag > 1e5) noseDes = unit([Fx, Fy, Fz]);

    // ---- engine selection ----
    const wantOn = (Fy > 0) && (this.nCur > 0 ? Fmag > 0.4e6 : Fmag > 0.6e6);
    const N = (wantOn && nH > 0) ? this.pickN(Fmag, nH, this.nCur) : 0;
    const chosen = healthy.slice(0, N);
    const cmd = new Array(this.n).fill(false);
    for (const i of chosen) cmd[i] = true;
    for (let i = 0; i < this.n; i++) {
      if (cmd[i] && !this.cmdOn[i]) this.onSince[i] = t;
      this.cmdOn[i] = cmd[i];
    }
    this.nCur = N;
    const throttle = N > 0 ? clamp(Fmag / (N * this.Fe), 0.4, 1.0) : 0.4;

    // ---- attitude: desired angular acceleration (body x, z) ----
    const e = crs(Y, noseDes);
    const eb0 = dot(e, X), eb2 = dot(e, Z);
    const emag = Math.hypot(eb0, eb2);
    const ob0 = dot(Om, X), ob1 = dot(Om, Y), ob2 = dot(Om, Z);
    const aLim = 0.3;
    const wref = Math.min(Math.sqrt(2 * aLim * emag), emag);
    const ref0 = emag > 1e-6 ? eb0 / emag * wref : 0;
    const ref2 = emag > 1e-6 ? eb2 / emag * wref : 0;
    let al0 = 2.5 * (ref0 - ob0);
    let al2 = 2.5 * (ref2 - ob2);
    const alM = Math.hypot(al0, al2);
    if (alM > 0.8) { al0 *= 0.8 / alM; al2 *= 0.8 / alM; }

    const Ix = mass * this.Ig;
    const tauX = Ix * al0;
    const tauZ = Ix * al2;

    // ---- torque allocation: fins first, gimbal takes the residual ----
    const needX = tauX - tOffX;
    const needZ = tauZ - tOffZ;
    const qF = qcEff * this.K;
    const finX = clamp(needX / qF, -1, 1);
    const finZ = clamp(needZ / qF, -1, 1);
    const resX = needX - finX * qF;
    const resZ = needZ - finZ * qF;

    let gx = 0, gz = 0;
    if (Ttot > 3e5) {
      // Gimbal sideways thrust limited to about 4 m/s^2 of the stage's mass.
      const gmax = Math.min(0.2618, 4.0 * mass / Ttot);
      const sm = Math.sin(gmax);
      let sz = -resX / (com * Ttot);
      let sx = resZ / (com * Ttot);
      const sMag = Math.hypot(sx, sz);
      if (sMag > sm) { sx *= sm / sMag; sz *= sm / sMag; }
      sz = clamp(sz, -sm, sm);
      sx = clamp(sx, -sm, sm);
      gz = Math.asin(sz);
      gx = Math.asin(sx);
    }

    // Roll damping with fins[1].
    const tauY = mass * this.Ir * (-2.0 * ob1);
    const gainY = 0.3 * qcEff * this.K + 0.05 * Ttot;
    const finY = clamp(tauY / gainY, -1, 1);

    return {
      engines: cmd,
      throttle: throttle,
      gimbal: [clamp(gx, -0.2618, 0.2618), clamp(gz, -0.2618, 0.2618)],
      fins: [finX, finY, finZ],
    };
  }
}
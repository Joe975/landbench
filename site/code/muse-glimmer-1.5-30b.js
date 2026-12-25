function clamp(x, a, b) { return x < a ? a : (x > b ? b : x); }
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
function toVec(v) {
  if (Array.isArray(v)) return [v[0] || 0, v[1] || 0, v[2] || 0];
  if (v && typeof v.x === 'number') return [v.x, v.y, v.z];
  return [0, 0, 0];
}
function normalize3(v) {
  const n = Math.hypot(v[0], v[1], v[2]);
  if (n < 1e-12) return [0, 1, 0];
  return [v[0] / n, v[1] / n, v[2] / n];
}
// Rotation vector of Q = Rd * R^T (site frame): the rotation that
// takes the current orientation to the desired one. Rd and R are the
// column vectors (body axes in site axes).
function rotationVectorFromFrames(Rd, R) {
  const M = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let k = 0; k < 3; k++) s += Rd[k][i] * R[k][j];
      M[i][j] = s;
    }
  }
  const trace = M[0][0] + M[1][1] + M[2][2];
  const angle = Math.acos(clamp((trace - 1) / 2, -1, 1));
  if (angle < 1e-9) return { w: [0, 0, 0], angle: 0 };
  if (angle > Math.PI - 1e-4) {
    let axis = [
      Math.sqrt(Math.max(0, (M[0][0] + 1) / 2)),
      Math.sqrt(Math.max(0, (M[1][1] + 1) / 2)),
      Math.sqrt(Math.max(0, (M[2][2] + 1) / 2))
    ];
    if (M[1][2] < M[2][1]) axis[0] = -axis[0];
    if (M[2][0] < M[0][2]) axis[1] = -axis[1];
    if (M[0][1] < M[1][0]) axis[2] = -axis[2];
    const n = Math.hypot(axis[0], axis[1], axis[2]);
    if (n < 1e-9) return { w: [0, 0, 0], angle };
    return { w: axis.map(x => x / n * angle), angle };
  }
  const s = Math.sin(angle);
  const axis = [
    (M[2][1] - M[1][2]) / (2 * s),
    (M[0][2] - M[2][0]) / (2 * s),
    (M[1][0] - M[0][1]) / (2 * s)
  ];
  return { w: axis.map(x => x * angle), angle };
}

export class Controller {
  constructor(vehicle) {
    this.vehicle = vehicle;
    this.dead = new Set();
    this.sel = [];
    this.selTime = -10;
    this.prevEng = vehicle.engines.map(() => false);
    this.onSince = vehicle.engines.map(() => null);
    this.prevGimbal = [0, 0];
    this.prevCmdThrust = 0;
    this.abort = false;
    this.abortTarget = null;
    this.towerDivert = null;
    this.flipping = false;
    this.YdPrev = null;
    this.lastCmd = null;
  }

  step(s) {
    try {
      const cmd = this._step(s);
      this.lastCmd = cmd;
      return cmd;
    } catch (e) {
      if (this.lastCmd) return this.lastCmd;
      return {
        engines: this.vehicle.engines.map(() => false),
        throttle: 0.7, gimbal: [0, 0], fins: [0, 0, 0]
      };
    }
  }

  // Subset of `alive` of size n whose engine offsets best cancel
  // (least residual offset torque).
  chooseSubset(n, alive) {
    if (!alive.length) return [];
    n = clamp(Math.round(n), 1, alive.length);
    let best = null;
    let bestCost = Infinity;
    const m = alive.length;
    const total = 1 << m;
    for (let mask = 0; mask < total; mask++) {
      let cnt = 0, sumEx = 0, sumEz = 0;
      const set = [];
      for (let k = 0; k < m; k++) {
        if (mask & (1 << k)) {
          cnt++;
          const idx = alive[k];
          set.push(idx);
          const e = this.vehicle.engines[idx];
          sumEx += e[0]; sumEz += e[1];
        }
      }
      if (cnt !== n) continue;
      const cost = sumEx * sumEx + sumEz * sumEz;
      if (cost < bestCost - 1e-9) { bestCost = cost; best = set; }
    }
    return best || alive.slice(0, n);
  }

  _step(s) {
    const v = this.vehicle;
    const t = (typeof s.time === 'number') ? s.time : 0;
    const pos = toVec(s.position);
    const vel = toVec(s.velocity);
    const air = toVec(s.airspeed);
    const spin = toVec(s.spin);
    const att = s.attitude || {};
    let bx = toVec(att.x), by = toVec(att.y), bz = toVec(att.z);
    if (Math.hypot(bx[0], bx[1], bx[2]) < 0.5) bx = [1, 0, 0];
    if (Math.hypot(by[0], by[1], by[2]) < 0.5) by = [0, 1, 0];
    if (Math.hypot(bz[0], bz[1], bz[2]) < 0.5) bz = [0, 0, 1];
    const mass = (typeof s.mass === 'number' && s.mass > 0) ? s.mass : (v.dry + v.full_fuel);
    const A = (typeof s.above_arms === 'number') ? s.above_arms : 9999;
    const engSensors = Array.isArray(s.engines) ? s.engines : [];
    const engThrust = v.engine.thrust;
    const isShip = (v.stage === 'ship');
    const fuelFrac = (typeof s.fuel === 'number' && v.full_fuel > 0) ? s.fuel / v.full_fuel : 1;

    let sensorThrustTotal = 0;
    for (const e of engSensors) sensorThrustTotal += (e && e.thrust) || 0;
    // Thrust estimate used for torque calculations: prefer the
    // measured total, fall back to the previous command.
    const TEst = sensorThrustTotal > 200000 ? sensorThrustTotal : this.prevCmdThrust;

    // Dead-engine detection: commanded on for >1.4 s, total thrust
    // clearly present (sensors sane), but this engine gives ~nothing.
    if (sensorThrustTotal > 0.4 * engThrust) {
      for (let i = 0; i < v.engines.length; i++) {
        if (this.prevEng[i] && this.onSince[i] !== null && (t - this.onSince[i] > 1.4)) {
          const th = engSensors[i] ? (engSensors[i].thrust || 0) : 0;
          if (th < 0.10 * engThrust) this.dead.add(i);
        }
      }
    }
    if (s.tower_go === false) this.abort = true;

    // Aerodynamics (model given in the specification).
    const h = Math.max(0, pos[1]);
    const rho = Math.min(1.225, 1.3 * Math.exp(-h / 7500));
    const vaBody = [dot(bx, air), dot(by, air), dot(bz, air)];
    const vaSpeed = Math.hypot(vaBody[0], vaBody[1], vaBody[2]);
    const q = 0.5 * rho * vaSpeed * vaSpeed;
    const FaeBody = vaBody.map((vi, idx) => -0.5 * rho * vaSpeed * vi * v.drag[idx]);
    const FaeSite = [
      bx[0] * FaeBody[0] + by[0] * FaeBody[1] + bz[0] * FaeBody[2],
      bx[1] * FaeBody[0] + by[1] * FaeBody[1] + bz[1] * FaeBody[2],
      bx[2] * FaeBody[0] + by[2] * FaeBody[1] + bz[2] * FaeBody[2]
    ];
    const tauAero = [v.pressure_centre * FaeBody[2], 0, -v.pressure_centre * FaeBody[0]];
    const finAuth = Math.min(q, 60000) * v.fins;

    // Attitude error with respect to straight up.
    const vert = rotationVectorFromFrames(
      [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [bx, by, bz]);
    const errAngle = vert.angle;

    // Ship flip latch: only for the initial large-error belly flop,
    // never for small errors near the ground.
    if (isShip && !this.flipping && errAngle > 1.2 && vaSpeed > 40) this.flipping = true;
    if (this.flipping && errAngle < 0.9) { this.flipping = false; this.sel = []; this.selTime = -10; this.YdPrev = null; }
    const flipMode = this.flipping;

    // Open-side unit vector (horizontal).
    const openRaw = Array.isArray(v.open_side) ? v.open_side : [0.7071, 0, 0.7071];
    const openLen = Math.hypot(openRaw[0], openRaw[2]) || 1;
    const open = [openRaw[0] / openLen, openRaw[2] / openLen];

    let targetH = [0, 0];
    let lowAlt = A;
    let tiltLimit;

    if (this.abort) {
      if (!this.abortTarget && Array.isArray(v.zones) && v.zones.length) {
        let best = null, bestD = Infinity;
        for (const z of v.zones) {
          const d = Math.hypot(z.at[0] - pos[0], z.at[1] - pos[2]);
          if (d < bestD) { bestD = d; best = z.at; }
        }
        this.abortTarget = best ? [best[0], best[1]] : [0, 0];
      }
      targetH = this.abortTarget || [0, 0];
      lowAlt = Math.max(0, pos[1] - v.com);
      tiltLimit = lowAlt < 6 ? 0.10 : lowAlt < 15 ? 0.15 : lowAlt < 40 ? 0.20 : 0.28;
    } else {
      // Tower avoidance: keep the tower behind us on approach.
      // While still high, hold a staging point on the open side;
      // only close on the origin once low.  If we get close to the
      // tower itself, divert to a point beside it on the open side.
      let tower = null, towerD = Infinity;
      if (Array.isArray(v.solids)) {
        for (const sd of v.solids) {
          if (sd.top > 100 && sd.at) {
            const d = Math.hypot(sd.at[0], sd.at[1]);
            if (d < towerD) { towerD = d; tower = sd.at; }
          }
        }
      }
      if (A > 25) targetH = [open[0] * 20, open[1] * 20];
      if (tower && pos[1] < 200) {
        const rel = [pos[0] - tower[0], pos[2] - tower[1]];
        const d = Math.hypot(rel[0], rel[1]);
        const dotOpen = rel[0] * open[0] + rel[1] * open[1];
        if (d < 28 && dotOpen < 18) {
          if (!this.towerDivert) {
            const perpBase = [-open[1], open[0]];
            const side = (rel[0] * perpBase[0] + rel[1] * perpBase[1] >= 0) ? 1 : -1;
            this.towerDivert = [
              tower[0] + open[0] * 35 + perpBase[0] * side * 14,
              tower[1] + open[1] * 35 + perpBase[1] * side * 14
            ];
          }
          targetH = this.towerDivert;
        } else if (d > 40) {
          this.towerDivert = null;
        }
      }
      tiltLimit = A < 2 ? 0.055 : A < 5 ? 0.10 : A < 12 ? 0.16 : A < 30 ? 0.22 :
                  A < 70 ? 0.28 : A < 200 ? 0.38 : 0.46;
    }
    if (vaSpeed > 250) tiltLimit = Math.min(tiltLimit, 0.28);
    else if (vaSpeed > 180) tiltLimit = Math.min(tiltLimit, 0.34);

    // ---- Vertical guidance: square-root braking profile with
    // feedforward.  Thrust is NOT floored to hover: when the demand
    // falls below what the current engine set can produce at minimum
    // throttle, the engine count drops (see below), so the vehicle
    // can actually descend at the profile rate.
    const altV = this.abort ? lowAlt : A;
    const aDecV = this.abort ? 3.0 : (isShip ? 4.5 : 5.5);
    const capV = this.abort ? (isShip ? 55 : 100) : (isShip ? 55 : 110);
    const offV = 8;
    const vMinV = fuelFrac < 0.10 && altV > 12 ? 3.5 : 1.6;
    let vDesY, aFeedY;
    if (altV <= offV) { vDesY = -vMinV; aFeedY = 0; }
    else {
      const sq = Math.sqrt(2 * aDecV * (altV - offV));
      if (vMinV + sq >= capV) { vDesY = -capV; aFeedY = 0; }
      else { vDesY = -(vMinV + sq); aFeedY = aDecV; }
    }
    if (flipMode) vDesY = Math.max(vDesY, -35);

    // ---- Horizontal guidance: square-root braking profile in
    // distance, using only part of the lateral acceleration the
    // tilt limit actually allows.
    const dxH = targetH[0] - pos[0];
    const dzH = targetH[1] - pos[2];
    const distH = Math.hypot(dxH, dzH);
    const ux = distH > 1e-6 ? dxH / distH : 0;
    const uz = distH > 1e-6 ? dzH / distH : 0;
    const aLatAllowed = 9.81 * Math.tan(tiltLimit);
    const aLatUsed = aLatAllowed * 0.5;
    const vmaxCap = lowAlt < 2 ? 1.0 : lowAlt < 5 ? 1.6 : lowAlt < 12 ? 2.6 :
                    lowAlt < 30 ? 4.5 : lowAlt < 70 ? 8 : (isShip ? 18 : 26);
    const vMagH = Math.min(vmaxCap, Math.sqrt(2 * aLatUsed * distH));
    const aFeedH = (distH > 1e-6 && Math.sqrt(2 * aLatUsed * distH) < vmaxCap) ? aLatUsed : 0;
    const vDesH = [ux * vMagH, uz * vMagH];

    const horizOff = flipMode || errAngle > 0.5;
    const KpVel = 0.9;
    let aDes = [
      horizOff ? 0 : (ux * aFeedH + KpVel * (vDesH[0] - vel[0])),
      aFeedY + KpVel * (vDesY - vel[1]),
      horizOff ? 0 : (uz * aFeedH + KpVel * (vDesH[1] - vel[2]))
    ];
    aDes[1] = clamp(aDes[1], -7.5, 30);

    // Desired thrust: gravity + acceleration - aerodynamic force.
    // Floor the vertical component (keeping the horizontal part)
    // instead of resetting to vertical hover, which used to wipe
    // out all lateral demand whenever the profile asked to descend
    // faster than the current sink rate.
    let Fdes = [
      mass * aDes[0] - FaeSite[0],
      mass * (aDes[1] + 9.81) - FaeSite[1],
      mass * aDes[2] - FaeSite[2]
    ];
    if (Fdes[1] < 0.08 * mass * 9.81) Fdes[1] = 0.08 * mass * 9.81;
    {
      const fh = Math.hypot(Fdes[0], Fdes[2]);
      if (fh > 1e-9 && Fdes[1] > 1e-9) {
        const tilt = Math.atan2(fh, Fdes[1]);
        if (tilt > tiltLimit) {
          const sc = Math.tan(tiltLimit) * Fdes[1] / fh;
          Fdes[0] *= sc; Fdes[2] *= sc;
        }
      }
    }
    const Fmag = Math.hypot(Fdes[0], Fdes[1], Fdes[2]);
    let YdRaw = normalize3(Fdes);

    // ---- Engine selection.  The count follows the thrust demand:
    // at hover the booster wants 2 engines (~0.7 throttle) and the
    // ship wants 1 (~0.65).  Forcing more engines than needed pins
    // the throttle at its 0.4 floor above hover thrust and makes
    // the vehicle climb and burn fuel forever.
    const alive = [];
    for (let i = 0; i < v.engines.length; i++) if (!this.dead.has(i)) alive.push(i);

    let selArr, throttle;
    if (flipMode) {
      // One engine at moderate throttle: enough gimbal torque for
      // the flip (fins help while fast), little side thrust.
      selArr = alive.length ? [alive[0]] : [];
      throttle = 0.55;
      this.sel = selArr.slice();
      this.selTime = t;
    } else if (!alive.length) {
      selArr = [];
      throttle = 0.4;
    } else {
      let nDes = clamp(Math.round(Fmag / (0.68 * engThrust)), 1, alive.length);
      let thr = Fmag / (nDes * engThrust);
      while (nDes > 1 && thr < 0.45) { nDes--; thr = Fmag / (nDes * engThrust); }
      while (nDes < alive.length && thr > 0.95) { nDes++; thr = Fmag / (nDes * engThrust); }

      const validSel = this.sel.length > 0 && this.sel.every(i => !this.dead.has(i));
      const curThr = validSel ? Fmag / (this.sel.length * engThrust) : -1;
      let needSwitch = !validSel;
      if (validSel && (curThr < 0.44 || curThr > 0.96)) needSwitch = true;
      // Only switch on a sustained excursion, so the 0.55 s start
      // delay and spool-up do not thrash the set.
      if (validSel && (t - this.selTime > 1.0) && (curThr < 0.50 || curThr > 0.90)) needSwitch = true;
      if (needSwitch) {
        selArr = this.chooseSubset(nDes, alive);
        this.sel = selArr;
        this.selTime = t;
      } else {
        selArr = this.sel;
      }
      throttle = clamp(Fmag / (Math.max(1, selArr.length) * engThrust), 0.4, 1.0);
    }

    // Offset torque of the selected engines about the centre of
    // mass: an engine at [ex, ez] twists by [-ez, 0, ex] times its
    // own thrust.  This was previously ignored, so with few engines
    // (e.g. one ship engine at hover) the attitude loop settled at
    // a constant lean bias instead of reaching the desired tilt.
    let tauOff = [0, 0, 0];
    for (const idx of selArr) {
      const sens = engSensors[idx];
      const thE = (sens && sens.thrust > 10000) ? sens.thrust : throttle * engThrust;
      const e = v.engines[idx];
      tauOff[0] += -e[1] * thE;
      tauOff[2] += e[0] * thE;
    }

    // ---- Desired thrust direction, rate-limited.  The attitude
    // loop is deliberately slower than the guidance can ask for,
    // so Yd must move at a pace the available torque can follow;
    // otherwise the error grows, the gimbal saturates, and the
    // vehicle tumbles.
    const ydRate = flipMode ? 0.35 : 0.15;
    let Yd;
    if (!this.YdPrev) {
      Yd = YdRaw.slice();
      this.YdPrev = Yd.slice();
    } else {
      const cosA = clamp(dot(this.YdPrev, YdRaw), -1, 1);
      const angle = Math.acos(cosA);
      const maxStep = ydRate * 0.02;
      if (angle <= maxStep || angle < 1e-9) {
        Yd = YdRaw.slice();
      } else {
        const f = maxStep / angle;
        Yd = normalize3([
          this.YdPrev[0] + (YdRaw[0] - this.YdPrev[0]) * f,
          this.YdPrev[1] + (YdRaw[1] - this.YdPrev[1]) * f,
          this.YdPrev[2] + (YdRaw[2] - this.YdPrev[2]) * f
        ]);
      }
      this.YdPrev = Yd.slice();
    }

    // ---- Attitude control: gentle, authority-capped PD on the
    // rotation vector w of Rd * R^T.
    let seed = Math.abs(Yd[0]) < 0.9 ? [1, 0, 0] : [0, 0, 1];
    let Xd = [
      seed[0] - Yd[0] * dot(seed, Yd),
      seed[1] - Yd[1] * dot(seed, Yd),
      seed[2] - Yd[2] * dot(seed, Yd)
    ];
    Xd = normalize3(Xd);
    const Zd = cross(Xd, Yd);
    const rot = rotationVectorFromFrames([Xd, Yd, Zd], [bx, by, bz]);
    const wBody = [dot(bx, rot.w), dot(by, rot.w), dot(bz, rot.w)];
    const omegaBody = [dot(bx, spin), dot(by, spin), dot(bz, spin)];

    const KpAng = 1.0;
    const KdAng = 1.8;
    const alphaMax = (TEst * v.com * 0.2618 + finAuth) / Math.max(1, mass * v.gyration2);
    let omegaMax = flipMode ? clamp(0.5 * Math.sqrt(alphaMax / 0.45), 0.15, 0.60)
                            : clamp(0.35 * Math.sqrt(alphaMax / 0.5), 0.08, 0.35);
    if (!flipMode) {
      if (lowAlt < 10) omegaMax = Math.min(omegaMax, 0.15);
      else if (lowAlt < 30) omegaMax = Math.min(omegaMax, 0.25);
    }
    let omegaDes = wBody.map(x => KpAng * x);
    {
      const m = Math.hypot(omegaDes[0], omegaDes[1], omegaDes[2]);
      if (m > omegaMax) omegaDes = omegaDes.map(x => x * omegaMax / m);
    }
    const alphaDes = omegaDes.map((od, i) => clamp(KdAng * (od - omegaBody[i]), -0.85 * alphaMax, 0.85 * alphaMax));
    const tauPd = [
      alphaDes[0] * mass * v.gyration2,
      alphaDes[1] * mass * v.roll_gyration2,
      alphaDes[2] * mass * v.gyration2
    ];
    // Desired total torque, minus the aero torque and the engine
    // offset torque (both already acting on the vehicle).
    const tauAct = [
      tauPd[0] - tauAero[0] - tauOff[0],
      tauPd[1] - tauAero[1] - tauOff[1],
      tauPd[2] - tauAero[2] - tauOff[2]
    ];

    // Gimbal is used ONLY for attitude torque, not to point the
    // thrust at Yd.  Pointing the thrust at Yd creates a large
    // base torque that weak low-altitude fins would have to
    // cancel; with torque-only gimbaling the thrust stays within
    // 15 deg of the body axis and guidance feedback absorbs the
    // difference.
    let gx = 0, gz = 0;
    if (TEst > 200000) {
      gx = Math.asin(clamp(tauAct[2] / (TEst * v.com), -1, 1));
      gz = Math.asin(clamp(-tauAct[0] / (TEst * v.com), -1, 1));
      const gm = Math.hypot(gx, gz);
      if (gm > 0.2618) { gx *= 0.2618 / gm; gz *= 0.2618 / gm; }
    }
    // Rate-limit the commanded gimbal to the actuator rate (0.9 rad/s).
    gx = this.prevGimbal[0] + clamp(gx - this.prevGimbal[0], -0.018, 0.018);
    gz = this.prevGimbal[1] + clamp(gz - this.prevGimbal[1], -0.018, 0.018);
    this.prevGimbal = [gx, gz];

    // Fins take only the residual torque the gimbal cannot deliver.
    const tauGimbX = -TEst * Math.sin(gz) * v.com;
    const tauGimbZ = TEst * Math.sin(gx) * v.com;
    const finX = finAuth > 10 ? clamp((tauAct[0] - tauGimbX) / finAuth, -1, 1) : 0;
    const finZ = finAuth > 10 ? clamp((tauAct[2] - tauGimbZ) / finAuth, -1, 1) : 0;
    const finAuthRoll = 0.3 * Math.min(q, 60000) * v.fins + 0.05 * TEst;
    const finY = finAuthRoll > 10 ? clamp(tauAct[1] / finAuthRoll, -1, 1) : 0;

    const engines = v.engines.map((_, i) => selArr.indexOf(i) !== -1);
    const cmd = {
      engines,
      throttle: clamp(throttle, 0.4, 1.0),
      gimbal: [gx, gz],
      fins: [clamp(finX, -1, 1), clamp(finY, -1, 1), clamp(finZ, -1, 1)]
    };
    this.prevCmdThrust = selArr.length * cmd.throttle * engThrust;
    for (let i = 0; i < v.engines.length; i++) {
      if (cmd.engines[i] && !this.prevEng[i]) this.onSince[i] = t;
      if (!cmd.engines[i]) this.onSince[i] = null;
    }
    this.prevEng = cmd.engines.slice();
    return cmd;
  }
}
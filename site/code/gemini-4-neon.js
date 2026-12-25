export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.isShip = vehicle.stage === 'ship';
    this.nEngines = vehicle.engines.length;
    this.engSpec = vehicle.engine;
    this.pinOffset = vehicle.pins - vehicle.com;
    // Center of Percussion above CoM: gimbal tail-kick cancels identically here (no RHP zero!)
    this.lPerc = vehicle.gyration2 / vehicle.com;

    const os = vehicle.open_side || [0.7071, 0, 0.7071];
    const osMag = Math.hypot(os[0], os[2]) || 1;
    this.uOpen = [os[0] / osMag, os[2] / osMag];
    this.uAcross = [-this.uOpen[1], this.uOpen[0]];

    this.g = 9.81;
    this.dtNominal = vehicle.step || 0.02;

    // Flight phase: 'COAST', 'PRE_FLIP' (ship), 'FLIP' (ship), 'POWERED'
    this.phase = 'COAST';
    this.stepCount = 0;
    this.prevTime = null;
    this.phaseStartTime = 0;

    // Catch geometry calibration (determined on step 0)
    this.armHeightMode = 'pin';
    this.armHeight = vehicle.catch_height + vehicle.pins;
    this.targetComY = vehicle.catch_height + vehicle.com;

    // Ship belly-flop orientation sign
    this.bellySign = 1;

    // Engine health & command tracking
    this.engCmd = new Array(this.nEngines).fill(false);
    this.cmdOnTime = new Array(this.nEngines).fill(0);
    this.engDead = new Array(this.nEngines).fill(false);
    this.lastEngChangeTime = -10;
    this.burnStartTime = -10;

    // Filtered states & integrators
    this.windTrimFilt = [0, 0];
    this.intAy = 0;
    this.prevArmOpen = null;
    this.armCloseRate = 0;
    this.holdTime = 0;
    this.gateHoldActive = false;
    this.hasHeld = false;

    // Abort state
    this.abortTarget = null;
    this.abortInZone = false;
    this.abortReevalTime = -10;

    // Last valid output for safety fallback
    this.lastOut = {
      engines: new Array(this.nEngines).fill(false),
      throttle: this.engSpec.min_throttle,
      gimbal: [0, 0],
      fins: [0, 0, 0]
    };
  }

  // --- Vector math helpers ---
  _clamp(x, lo, hi) {
    return x < lo ? lo : (x > hi ? hi : x);
  }

  _dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  _cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }

  _norm(a) {
    return Math.hypot(a[0], a[1], a[2]);
  }

  _normalize(a, fallback) {
    const n = Math.hypot(a[0], a[1], a[2]);
    if (n > 1e-9) return [a[0] / n, a[1] / n, a[2] / n];
    return fallback ? [fallback[0], fallback[1], fallback[2]] : [0, 1, 0];
  }

  _toBody(v, att) {
    return [this._dot(v, att.x), this._dot(v, att.y), this._dot(v, att.z)];
  }

  _toSite(vb, att) {
    return [
      vb[0] * att.x[0] + vb[1] * att.y[0] + vb[2] * att.z[0],
      vb[0] * att.x[1] + vb[1] * att.y[1] + vb[2] * att.z[1],
      vb[0] * att.x[2] + vb[1] * att.y[2] + vb[2] * att.z[2]
    ];
  }

  _getMaxArmOpen(arms) {
    if (Array.isArray(arms)) {
      let m = 0;
      for (let i = 0; i < arms.length; i++) {
        const a = Math.abs(arms[i]);
        if (a > m) m = a;
      }
      return m;
    }
    return Math.abs(arms || 0);
  }

  // --- Aerodynamics model (exact match to simulator physics) ---
  _computeAero(h, airspeed, att) {
    const rho = Math.min(1.225, 1.3 * Math.exp(-Math.max(0, h) / 7500));
    const vMag = this._norm(airspeed);
    const q = 0.5 * rho * vMag * vMag;
    const vb = this._toBody(airspeed, att);
    const drag = this.v.drag;
    const fAeroB = [
      -0.5 * rho * vMag * vb[0] * drag[0],
      -0.5 * rho * vMag * vb[1] * drag[1],
      -0.5 * rho * vMag * vb[2] * drag[2]
    ];
    const fAeroSite = this._toSite(fAeroB, att);
    const cp = this.v.pressure_centre;
    const tauAeroB = [cp * fAeroB[2], 0, -cp * fAeroB[0]];
    return { rho, vMag, q, vb, fAeroB, fAeroSite, tauAeroB };
  }

  // --- Dead engine detection ---
  _updateEngineHealth(s, dt) {
    const fuelOk = s.fuel > 50;
    for (let i = 0; i < this.nEngines; i++) {
      const e = s.engines[i];
      const thrust = e ? e.thrust : 0;
      if (thrust > 100000) {
        this.engDead[i] = false;
      }
      if (this.engCmd[i]) {
        this.cmdOnTime[i] += dt;
        if (fuelOk && this.cmdOnTime[i] > this.engSpec.start_delay + 0.16 && thrust < 60000) {
          this.engDead[i] = true;
        }
      } else {
        this.cmdOnTime[i] = 0;
      }
    }
  }

  // --- Optimal balanced engine subset selector ---
  _selectEngineSubset(nTarget) {
    const healthy = [];
    for (let i = 0; i < this.nEngines; i++) {
      if (!this.engDead[i]) healthy.push(i);
    }
    const n = Math.min(nTarget, healthy.length);
    const res = new Array(this.nEngines).fill(false);
    if (n <= 0) return res;
    if (n === healthy.length) {
      for (const idx of healthy) res[idx] = true;
      return res;
    }

    const engPos = this.v.engines;
    const curCmd = this.engCmd;
    const isBooster = !this.isShip;

    let bestCost = Infinity;
    let bestMask = 0;
    const totalH = healthy.length;

    const dfs = (start, left, mask, sumX, sumZ, cold, outerPairsCount) => {
      if (left === 0) {
        const offset = Math.hypot(sumX, sumZ) / n;
        let cost = offset * 12.0 + cold * 18.0;
        if (isBooster && n >= 4) {
          cost -= outerPairsCount * 0.05;
        }
        if (cost < bestCost) {
          bestCost = cost;
          bestMask = mask;
        }
        return;
      }
      const limit = totalH - left;
      for (let i = start; i <= limit; i++) {
        const idx = healthy[i];
        const pos = engPos[idx];
        const isCold = curCmd[idx] ? 0 : 1;
        let pairBonus = 0;
        if (isBooster && idx >= 8 && idx <= 12) {
          const oppH = healthy.indexOf(idx - 5);
          if (oppH >= 0 && (mask & (1 << oppH))) pairBonus = 1;
        }
        dfs(
          i + 1,
          left - 1,
          mask | (1 << i),
          sumX + pos[0],
          sumZ + pos[1],
          cold + isCold,
          outerPairsCount + pairBonus
        );
      }
    };

    dfs(0, n, 0, 0, 0, 0, 0);
    for (let i = 0; i < totalH; i++) {
      if (bestMask & (1 << i)) res[healthy[i]] = true;
    }
    return res;
  }

  // --- Abort landing target & obstacle clearance ---
  _isPointSafe(x, z, extraMargin = 0) {
    const hull = this.v.hull || 4.5;
    for (const ko of this.v.keep_out || []) {
      const r = ko.radius + hull + 10 + extraMargin;
      if (Math.hypot(x - ko.at[0], z - ko.at[1]) < r) return false;
    }
    for (const sol of this.v.solids || []) {
      const r = Math.hypot(sol.half[0], sol.half[1]) + hull + 12 + extraMargin;
      if (Math.hypot(x - sol.at[0], z - sol.at[1]) < r) return false;
    }
    return true;
  }

  _estimateDivertFuel(dist, vAlong, mass) {
    const vCruise = this._clamp(Math.sqrt(Math.max(0, dist) * 2.5), 10, 32);
    const effDist = Math.max(0, dist - Math.max(0, vAlong) * 2.0);
    const tDivert = effDist / vCruise + vCruise / 3.2 + 5.0;
    return (1.18 * mass * this.g / this.engSpec.exhaust) * tDivert;
  }

  _chooseAbortTarget(s) {
    const px = s.position[0];
    const pz = s.position[2];
    const vx = s.velocity[0];
    const vz = s.velocity[2];

    let bestZonePt = null;
    let bestZoneCost = Infinity;
    let bestZoneDist = Infinity;
    let bestZoneValong = 0;

    for (const zone of this.v.zones || []) {
      const zx = zone.at[0];
      const zz = zone.at[1];
      const rSafe = Math.max(10, zone.radius - 20);

      const candidates = [[zx, zz]];
      const dx0 = px - zx;
      const dz0 = pz - zz;
      const d0 = Math.hypot(dx0, dz0);
      if (d0 > 1) {
        const clampedR = Math.min(d0, rSafe);
        candidates.push([zx + (dx0 / d0) * clampedR, zz + (dz0 / d0) * clampedR]);
      }
      for (let k = 0; k < 12; k++) {
        const ang = (k / 12) * Math.PI * 2;
        candidates.push([zx + rSafe * Math.cos(ang), zz + rSafe * Math.sin(ang)]);
        candidates.push([zx + 0.5 * rSafe * Math.cos(ang), zz + 0.5 * rSafe * Math.sin(ang)]);
      }

      for (const pt of candidates) {
        if (!this._isPointSafe(pt[0], pt[1], 2)) continue;
        const dx = pt[0] - px;
        const dz = pt[1] - pz;
        const dist = Math.hypot(dx, dz);
        const vAlong = dist > 1 ? (vx * dx + vz * dz) / dist : 0;
        const cost = dist - 2.5 * vAlong;
        if (cost < bestZoneCost) {
          bestZoneCost = cost;
          bestZonePt = pt;
          bestZoneDist = dist;
          bestZoneValong = vAlong;
        }
      }
    }

    if (bestZonePt) {
      const estFuel = this._estimateDivertFuel(bestZoneDist, bestZoneValong, s.mass);
      if (estFuel < s.fuel * 1.15 || this.phase === 'COAST' || this.phase === 'PRE_FLIP') {
        this.abortTarget = bestZonePt;
        this.abortInZone = true;
        return;
      }
    }

    let bestOpen = [px, pz];
    if (!this._isPointSafe(px, pz, 0)) {
      let bestDist = Infinity;
      for (let r = 75; r <= 180; r += 15) {
        for (let k = 0; k < 24; k++) {
          const ang = (k / 24) * Math.PI * 2;
          const cx = r * Math.cos(ang);
          const cz = r * Math.sin(ang);
          if (!this._isPointSafe(cx, cz, 4)) continue;
          const d = Math.hypot(cx - px, cz - pz);
          if (d < bestDist) {
            bestDist = d;
            bestOpen = [cx, cz];
          }
        }
        if (bestDist < Infinity) break;
      }
    }
    this.abortTarget = bestOpen;
    this.abortInZone = false;
  }

  _avoidSolids(posH, targetH, bottomY) {
    const dx = targetH[0] - posH[0];
    const dz = targetH[1] - posH[1];
    const segLen = Math.hypot(dx, dz);
    if (segLen < 1) return targetH;
    const ux = dx / segLen;
    const uz = dz / segLen;
    const hull = this.v.hull || 4.5;

    for (const sol of this.v.solids || []) {
      if (bottomY > sol.top + 18) continue;
      const rClear = Math.hypot(sol.half[0], sol.half[1]) + hull + 12;
      const sx = sol.at[0] - posH[0];
      const sz = sol.at[1] - posH[1];
      const proj = sx * ux + sz * uz;
      if (proj < -rClear || proj > segLen) continue;
      const perp = sx * (-uz) + sz * ux;
      if (Math.abs(perp) < rClear) {
        let side = perp >= 0 ? -1 : 1;
        if (sol.name === 'the tower') {
          const dotOpenSide = (-uz) * this.uOpen[0] + ux * this.uOpen[1];
          side = dotOpenSide >= 0 ? 1 : -1;
        }
        const wpDist = Math.max(20, Math.min(segLen, proj + 10));
        return [
          posH[0] + ux * wpDist + side * (-uz) * (rClear + 10),
          posH[1] + uz * wpDist + side * ux * (rClear + 10)
        ];
      }
    }
    return targetH;
  }

  // --- Smooth two-segment vertical braking profile ---
  _verticalProfile(hErr, vTouch, isAbort) {
    const h = Math.max(0, hErr);
    const hFlat = isAbort ? 1.5 : 2.0;
    const hLow = this.isShip ? 45.0 : 55.0;
    const hRamp = this.isShip ? 140.0 : 155.0;
    const aLow = this.isShip ? 1.0 : 1.1;
    const aHigh = this.isShip ? 7.0 : 32.0;

    let v2 = vTouch * vTouch;
    let aProf = 0;

    if (h <= hFlat) {
      aProf = 0;
    } else if (h <= hLow) {
      v2 += 2 * aLow * (h - hFlat);
      aProf = aLow;
    } else if (h <= hRamp) {
      v2 += 2 * aLow * (hLow - hFlat);
      const s = h - hLow;
      const L = hRamp - hLow;
      const aAtH = aLow + (aHigh - aLow) * (s / L);
      v2 += 2 * (0.5 * (aLow + aAtH) * s);
      aProf = aAtH;
    } else {
      v2 += 2 * aLow * (hLow - hFlat);
      v2 += 2 * (0.5 * (aLow + aHigh) * (hRamp - hLow));
      v2 += 2 * aHigh * (h - hRamp);
      aProf = aHigh;
    }

    return { vDes: -Math.sqrt(v2), aProf };
  }

  // --- Attitude controller with Gimbal-Lag Prediction + Exact Torque Allocation ---
  _computeAttitudeControls(s, aero, yDes, xDes, rollWeight, tActual, tExpected, mode) {
    const att = s.attitude;
    const mass = s.mass;
    const Ixz = mass * this.v.gyration2;
    const Iy = mass * this.v.roll_gyration2;
    const wb = this._toBody(s.spin, att);

    // 1. Pointing error: rotate att.y -> yDes
    const c = this._clamp(this._dot(att.y, yDes), -1, 1);
    const axisSite = this._cross(att.y, yDes);
    const sMag = this._norm(axisSite);
    const angle = Math.atan2(sMag, c);
    let rotSite;
    if (sMag > 1e-6) {
      const k = angle / sMag;
      rotSite = [axisSite[0] * k, axisSite[1] * k, axisSite[2] * k];
    } else if (c < 0) {
      const fb = (this.phase === 'COAST' && this.isShip) ? att.x : att.z;
      rotSite = [fb[0] * Math.PI, fb[1] * Math.PI, fb[2] * Math.PI];
    } else {
      rotSite = [0, 0, 0];
    }

    const errX = this._dot(rotSite, att.x);
    const errZ = this._dot(rotSite, att.z);

    // 2. Roll error around att.y
    let errY = 0;
    if (xDes && rollWeight > 0) {
      const d = this._dot(xDes, att.y);
      const xp = [xDes[0] - d * att.y[0], xDes[1] - d * att.y[1], xDes[2] - d * att.y[2]];
      const xpn = this._norm(xp);
      if (xpn > 1e-4) {
        const xpu = [xp[0] / xpn, xp[1] / xpn, xp[2] / xpn];
        const cr = this._cross(att.x, xpu);
        errY = Math.atan2(this._dot(cr, att.y), this._dot(att.x, xpu)) * rollWeight;
      }
    }

    // 3. Disturbance torques (aero + exact measured engine-offset)
    let tauEngX = 0;
    let tauEngZ = 0;
    const engPos = this.v.engines;
    if (tActual > 10000) {
      for (let i = 0; i < this.nEngines; i++) {
        const ti = s.engines[i] ? s.engines[i].thrust : 0;
        if (ti > 0) {
          tauEngX += -engPos[i][1] * ti;
          tauEngZ += engPos[i][0] * ti;
        }
      }
    } else if (tExpected > 10000) {
      let nCmd = 0;
      for (let i = 0; i < this.nEngines; i++) if (this.engCmd[i]) nCmd++;
      const tEach = nCmd > 0 ? tExpected / nCmd : 0;
      for (let i = 0; i < this.nEngines; i++) {
        if (this.engCmd[i]) {
          tauEngX += -engPos[i][1] * tEach;
          tauEngZ += engPos[i][0] * tEach;
        }
      }
    }

    const qEff = Math.min(aero.q, 60000);
    const finMax = qEff * this.v.fins;
    const finRollMax = 0.3 * finMax + 0.05 * tActual;
    const maxGim = this.engSpec.gimbal;
    const gimRate = this.engSpec.gimbal_rate;

    // Steady trim gimbal needed to cancel disturbances exceeding fin capacity
    const gAct = s.gimbal || [0, 0];
    const tauGimActX = -tActual * Math.sin(gAct[1]) * this.v.com;
    const tauGimActZ = tActual * Math.sin(gAct[0]) * this.v.com;

    const tauDistNeedX = -(aero.tauAeroB[0] + tauEngX);
    const tauDistNeedZ = -(aero.tauAeroB[2] + tauEngZ);
    const tauDistGimX = tauDistNeedX - this._clamp(tauDistNeedX, -finMax, finMax);
    const tauDistGimZ = tauDistNeedZ - this._clamp(tauDistNeedZ, -finMax, finMax);

    let gTrimX = 0;
    let gTrimZ = 0;
    if (tActual > 50000) {
      const denomAct = tActual * this.v.com;
      gTrimX = Math.asin(this._clamp(tauDistGimZ / denomAct, -0.9, 0.9));
      gTrimZ = Math.asin(this._clamp(-tauDistGimX / denomAct, -0.9, 0.9));
    }

    // Predict angular rate & error after transient maneuvering gimbal unwinds
    const tauManX = tauGimActX - tauDistGimX;
    const tauManZ = tauGimActZ - tauDistGimZ;
    const tLeadX = tActual > 50000 ? Math.min(0.28, Math.abs(gAct[1] - gTrimZ) / gimRate) : 0;
    const tLeadZ = tActual > 50000 ? Math.min(0.28, Math.abs(gAct[0] - gTrimX) / gimRate) : 0;

    const wxPred = wb[0] + 0.55 * (tauManX / Ixz) * tLeadX;
    const wzPred = wb[2] + 0.55 * (tauManZ / Ixz) * tLeadZ;
    const errXPred = errX - wb[0] * (0.45 * tLeadX);
    const errZPred = errZ - wb[2] * (0.45 * tLeadZ);

    // 4. Cascade rate-limited controller (wn_att ~ 2.4 rad/s, zeta ~ 0.67)
    const gimMax = Math.max(tActual, tExpected * 0.35) * Math.sin(maxGim) * this.v.com;
    const tauAvailXZ = Math.max(finMax + gimMax, 0.05 * Ixz);
    const alphaMaxXZ = tauAvailXZ / Ixz;

    let kpAngle = 1.80;
    let kRate = 3.20;
    let brakeFrac = 0.38;
    let wMax = 0.72;
    if (mode === 'FLIP') {
      kpAngle = 2.4;
      kRate = 3.6;
      brakeFrac = 0.42;
      wMax = 1.25;
    } else if (mode === 'BELLY') {
      kpAngle = 2.1;
      kRate = 3.2;
      brakeFrac = 0.45;
      wMax = 1.15;
    }

    const rateTarget = (err) => {
      const wLin = kpAngle * err;
      const wBrk = Math.sign(err) * Math.sqrt(2 * brakeFrac * alphaMaxXZ * Math.abs(err));
      const w = Math.abs(wLin) < Math.abs(wBrk) ? wLin : wBrk;
      return this._clamp(w, -wMax, wMax);
    };

    const wxDes = rateTarget(errXPred);
    const wzDes = rateTarget(errZPred);
    const wyDes = this._clamp(1.6 * errY, -0.75, 0.75);

    const tauNetX = Ixz * kRate * (wxDes - wxPred);
    const tauNetZ = Ixz * kRate * (wzDes - wzPred);
    const tauNetY = Iy * 3.4 * (wyDes - wb[1]);

    // Gyroscopic coupling w x (I*w)
    const Lx = Ixz * wb[0];
    const Ly = Iy * wb[1];
    const Lz = Ixz * wb[2];
    const tauGyroX = wb[1] * Lz - wb[2] * Ly;
    const tauGyroY = wb[2] * Lx - wb[0] * Lz;
    const tauGyroZ = wb[0] * Ly - wb[1] * Lx;

    // Total control torque required from fins + gimbal
    const tauCtrlX = tauNetX + tauGyroX - aero.tauAeroB[0] - tauEngX;
    const tauCtrlY = tauNetY + tauGyroY;
    const tauCtrlZ = tauNetZ + tauGyroZ - aero.tauAeroB[2] - tauEngZ;

    // 5. Allocate between fins (instantaneous, zero tail kick) and gimbal
    const tauFinSteadyX = this._clamp(tauCtrlX, -finMax, finMax);
    const tauFinSteadyZ = this._clamp(tauCtrlZ, -finMax, finMax);
    const tauGimDesX = tauCtrlX - tauFinSteadyX;
    const tauGimDesZ = tauCtrlZ - tauFinSteadyZ;

    let gx = 0;
    let gz = 0;
    const tForGim = tActual > 50000 ? tActual : (tExpected > 50000 ? tExpected : 0);
    if (tForGim > 50000) {
      const denom = tForGim * this.v.com;
      // tau_x = -T * sin(gz) * com  => sin(gz) = -tau_x / (T * com)
      // tau_z = +T * sin(gx) * com  => sin(gx) = +tau_z / (T * com)
      const sinGz = this._clamp(-tauGimDesX / denom, -0.95, 0.95);
      const sinGx = this._clamp(tauGimDesZ / denom, -0.95, 0.95);
      gx = Math.asin(sinGx);
      gz = Math.asin(sinGz);
      const gMag = Math.hypot(gx, gz);
      if (gMag > maxGim) {
        const sc = maxGim / gMag;
        gx *= sc;
        gz *= sc;
      }
    }

    let finX = 0;
    let finY = 0;
    let finZ = 0;
    if (finMax > 10) {
      finX = this._clamp((tauCtrlX - tauGimActX) / finMax, -1, 1);
      finZ = this._clamp((tauCtrlZ - tauGimActZ) / finMax, -1, 1);
    }
    if (finRollMax > 10) {
      finY = this._clamp(tauCtrlY / finRollMax, -1, 1);
    }

    return {
      gimbal: [gx, gz],
      fins: [finX, finY, finZ],
      wb
    };
  }

  // --- Main control step (50 Hz) ---
  step(sensors) {
    try {
      return this._stepSafe(sensors);
    } catch (_err) {
      return this.lastOut;
    }
  }

  _stepSafe(s) {
    const t = s.time;
    const dt = this.prevTime !== null ? this._clamp(t - this.prevTime, 0.005, 0.1) : this.dtNominal;
    this.prevTime = t;

    const pos = s.position;
    const vel = s.velocity;
    const att = s.attitude;

    // Step 0 calibration
    if (this.stepCount === 0) {
      const armCand = pos[1] + this.pinOffset * att.y[1] - s.above_arms;
      const expectedArm = this.v.catch_height + this.v.pins;
      if (Math.abs(armCand - expectedArm) < 12) {
        this.armHeightMode = 'pin';
        this.armHeight = armCand;
        this.targetComY = armCand - this.pinOffset;
      } else {
        this.armHeightMode = 'direct';
        this.targetComY = pos[1] - s.above_arms;
      }
      if (this.isShip) {
        this.bellySign = att.x[1] >= 0 ? 1 : -1;
      }
      this.phaseStartTime = t;
    }
    this.stepCount++;

    // Exact upright altitude above catch
    let hAboveCatch;
    if (att.y[1] > 0.97) {
      hAboveCatch = s.above_arms;
    } else if (this.armHeightMode === 'pin') {
      hAboveCatch = pos[1] - this.targetComY;
    } else {
      hAboveCatch = s.above_arms;
    }
    const bottomY = pos[1] - this.v.com;

    // Arms closing rate tracking
    const maxArmOpen = this._getMaxArmOpen(s.arms);
    if (this.prevArmOpen !== null) {
      const rateInst = (maxArmOpen - this.prevArmOpen) / dt;
      this.armCloseRate = 0.7 * this.armCloseRate + 0.3 * rateInst;
    }
    this.prevArmOpen = maxArmOpen;

    // Aerodynamics & wind
    const aero = this._computeAero(pos[1], s.airspeed, att);
    const windH = [vel[0] - s.airspeed[0], vel[2] - s.airspeed[2]];
    const windSpeed = Math.hypot(windH[0], windH[1]);

    // Update engine health & measure actual thrust
    this._updateEngineHealth(s, dt);
    let tActual = 0;
    let nHealthy = 0;
    let nCmdHealthy = 0;
    for (let i = 0; i < this.nEngines; i++) {
      const ti = s.engines[i] ? s.engines[i].thrust : 0;
      tActual += ti;
      if (!this.engDead[i]) nHealthy++;
      if (this.engCmd[i] && !this.engDead[i]) nCmdHealthy++;
    }

    // Abort handling
    const isAbort = !s.tower_go;
    if (isAbort) {
      if (!this.abortTarget || (t - this.abortReevalTime > 2.5 && bottomY > 35)) {
        this._chooseAbortTarget(s);
        this.abortReevalTime = t;
      }
    } else {
      this.abortTarget = null;
    }

    // Horizontal target point
    const posH = [pos[0], pos[2]];
    const velH = [vel[0], vel[2]];
    let targetPinH;
    let targetVelH = [0, 0];
    let hErr;

    if (isAbort) {
      const rawTarget = this.abortTarget || [pos[0], pos[2]];
      targetPinH = this._avoidSolids(posH, rawTarget, bottomY);
      hErr = bottomY;
    } else {
      // Gentle open-side approach corridor: +18 m above 90 m, smoothly reaching 0 by 18 m
      const openOff = this._clamp((hAboveCatch - 18) * (18 / 72), 0, 18);
      targetPinH = [openOff * this.uOpen[0], openOff * this.uOpen[1]];
      if (hAboveCatch > 18 && hAboveCatch < 90 && vel[1] < 0) {
        const dOffDt = (18 / 72) * vel[1];
        targetVelH = [0.75 * dOffDt * this.uOpen[0], 0.75 * dOffDt * this.uOpen[1]];
      }
      hErr = hAboveCatch;
    }

    const horizDist = Math.hypot(targetPinH[0] - posH[0], targetPinH[1] - posH[1]);

    // =========================================================================
    // PHASE TRANSITIONS
    // =========================================================================
    if (this.phase === 'COAST') {
      if (this.isShip) {
        const vyDown = Math.max(0, -vel[1]);
        const abortExtra = isAbort ? Math.min(260, horizDist * 0.85) : 0;
        const dhPreFlip = vyDown * 3.7 + Math.max(0, vyDown * vyDown - 225) / 24.0 + 135 + abortExtra;
        const hCheck = isAbort ? bottomY : hAboveCatch;
        if (hCheck <= Math.max(720, dhPreFlip)) {
          this.phase = 'PRE_FLIP';
          this.phaseStartTime = t;
        }
      } else {
        const hCheck = isAbort ? bottomY : hAboveCatch;
        const hHandoff = 60;
        const tDelay = this.engSpec.start_delay + 0.75 * this.engSpec.spool;
        const aCoastY = aero.fAeroSite[1] / s.mass - this.g;
        const vyAfter = vel[1] + aCoastY * tDelay;
        const dhDelay = -0.5 * (vel[1] + vyAfter) * tDelay;

        const nBurnInit = Math.min(vel[1] < -295 ? 11 : 9, nHealthy);
        const tNom = nBurnInit * 0.72 * this.engSpec.thrust;
        const mAvg = Math.max(this.v.dry, s.mass * 0.93);
        const dragAvg = 0.30 * Math.max(0, aero.fAeroSite[1]);
        const aNetNom = Math.max(15, (tNom + dragAvg) / mAvg - this.g);
        const vBrake = Math.max(0, -vyAfter);
        const dhBrake = Math.max(0, vBrake * vBrake - 225) / (2 * aNetNom);
        const abortExtra = isAbort ? Math.min(220, horizDist * 0.5) : 0;

        if (hCheck - hHandoff <= dhDelay + dhBrake + abortExtra || hCheck < 540) {
          this.phase = 'POWERED';
          this.phaseStartTime = t;
          this.burnStartTime = t;
          this.engCmd = this._selectEngineSubset(nBurnInit);
          this.lastEngChangeTime = t;
        }
      }
    } else if (this.phase === 'PRE_FLIP') {
      const preElapsed = t - this.phaseStartTime;
      const hCheck = isAbort ? bottomY : hAboveCatch;
      if (preElapsed >= 0.92 || att.y[1] > 0.32 || hCheck < 740) {
        this.phase = 'FLIP';
        this.phaseStartTime = t;
        this.burnStartTime = t;
        this.engCmd = this._selectEngineSubset(nHealthy);
        this.lastEngChangeTime = t;
      }
    } else if (this.phase === 'FLIP') {
      const wbNow = this._toBody(s.spin, att);
      const flipElapsed = t - this.phaseStartTime;
      if ((att.y[1] > 0.90 && Math.hypot(wbNow[0], wbNow[2]) < 0.65) ||
          (flipElapsed > 4.0 && att.y[1] > 0.72)) {
        this.phase = 'POWERED';
        this.phaseStartTime = t;
      }
    }

    // =========================================================================
    // PHASE EXECUTION
    // =========================================================================

    // --- 1. SHIP BELLY-FLOP COAST ---
    if (this.phase === 'COAST' && this.isShip) {
      this.engCmd.fill(false);

      const ep = [targetPinH[0] - posH[0], targetPinH[1] - posH[1]];
      const vhDesX = this._clamp(0.42 * ep[0], -18, 18);
      const vhDesZ = this._clamp(0.42 * ep[1], -18, 18);
      const ahDesX = 0.85 * (vhDesX - velH[0]);
      const ahDesZ = 0.85 * (vhDesZ - velH[1]);

      const fBelly = Math.max(0.5e6, Math.abs(aero.fAeroSite[1]));
      let tiltX = (s.mass * ahDesX) / fBelly;
      let tiltZ = (s.mass * ahDesZ) / fBelly;
      const tiltMag = Math.hypot(tiltX, tiltZ);
      const maxGlideTilt = 0.18;
      if (tiltMag > maxGlideTilt) {
        tiltX *= maxGlideTilt / tiltMag;
        tiltZ *= maxGlideTilt / tiltMag;
      }
      const nDes = this._normalize([tiltX, Math.sqrt(Math.max(0.1, 1 - tiltX * tiltX - tiltZ * tiltZ)), tiltZ], [0, 1, 0]);

      let aimX = ep[0];
      let aimZ = ep[1];
      if (!isAbort && horizDist < 28) {
        aimX = this.uOpen[0];
        aimZ = this.uOpen[1];
      }
      const aimMag = Math.hypot(aimX, aimZ);
      let hDes = aimMag > 1e-3 ? [aimX / aimMag, 0, aimZ / aimMag] : [this.uOpen[0], 0, this.uOpen[1]];

      const curNoseH = [att.y[0], 0, att.y[2]];
      const curNoseMag = Math.hypot(curNoseH[0], curNoseH[2]);
      if (curNoseMag > 0.2) {
        const cn = [curNoseH[0] / curNoseMag, 0, curNoseH[2] / curNoseMag];
        const dotH = this._clamp(cn[0] * hDes[0] + cn[2] * hDes[2], -1, 1);
        const angH = Math.acos(dotH);
        if (angH > 1.8) {
          const crossY = cn[2] * hDes[0] - cn[0] * hDes[2];
          const sgn = crossY >= 0 ? 1 : -1;
          const ca = Math.cos(1.8);
          const sa = Math.sin(1.8) * sgn;
          hDes = [cn[0] * ca + cn[2] * sa, 0, -cn[0] * sa + cn[2] * ca];
        }
      }

      const dn = this._dot(hDes, nDes);
      const yDes = this._normalize([hDes[0] - dn * nDes[0], hDes[1] - dn * nDes[1], hDes[2] - dn * nDes[2]], [1, 0, 0]);
      const xDes = [this.bellySign * nDes[0], this.bellySign * nDes[1], this.bellySign * nDes[2]];

      const attOut = this._computeAttitudeControls(s, aero, yDes, xDes, 1.0, 0, 0, 'BELLY');
      return this._finalizeOutput(this.engCmd, this.engSpec.min_throttle, attOut.gimbal, attOut.fins);
    }

    // --- 1b. SHIP PRE-FLIP (FINS-ONLY PITCH UP, ENGINES OFF) ---
    if (this.phase === 'PRE_FLIP') {
      this.engCmd.fill(false);
      const attOut = this._computeAttitudeControls(s, aero, [0, 1, 0], null, 0, 0, 0, 'FLIP');
      return this._finalizeOutput(this.engCmd, this.engSpec.min_throttle, attOut.gimbal, attOut.fins);
    }

    // --- 2. SHIP POWERED FLIP ---
    if (this.phase === 'FLIP') {
      let needReplace = false;
      for (let i = 0; i < this.nEngines; i++) {
        if (this.engCmd[i] && this.engDead[i]) needReplace = true;
      }
      if (needReplace || nCmdHealthy < nHealthy) {
        this.engCmd = this._selectEngineSubset(nHealthy);
        this.lastEngChangeTime = t;
      }

      const upFrac = Math.max(0, att.y[1]);
      let throttle;
      if (nHealthy >= 3) {
        throttle = upFrac < 0.70 ? 0.40 : this._clamp(0.40 + (upFrac - 0.70) * 1.8, 0.40, 0.85);
      } else if (nHealthy === 2) {
        throttle = upFrac < 0.70 ? 0.60 : this._clamp(0.60 + (upFrac - 0.70) * 1.5, 0.60, 1.0);
      } else {
        throttle = 1.0;
      }

      const tExpected = nHealthy * throttle * this.engSpec.thrust;
      const attOut = this._computeAttitudeControls(s, aero, [0, 1, 0], null, 0, tActual, tExpected, 'FLIP');
      return this._finalizeOutput(this.engCmd, throttle, attOut.gimbal, attOut.fins);
    }

    // --- 3. BOOSTER COAST (AERODYNAMIC GLIDE) ---
    if (this.phase === 'COAST' && !this.isShip) {
      this.engCmd.fill(false);

      const epX = targetPinH[0] - posH[0];
      const epZ = targetPinH[1] - posH[1];
      const epMag = Math.hypot(epX, epZ);
      const vSpeedDes = Math.min(0.45 * epMag, Math.sqrt(2 * 1.8 * epMag), 28);
      const vhDesX = epMag > 1e-3 ? (epX / epMag) * vSpeedDes : 0;
      const vhDesZ = epMag > 1e-3 ? (epZ / epMag) * vSpeedDes : 0;
      const ahDesX = 1.0 * (vhDesX - velH[0]);
      const ahDesZ = 1.0 * (vhDesZ - velH[1]);

      const dragSide = this.v.drag[0];
      const dragAxial = this.v.drag[1];
      const vDotY = this._dot(s.airspeed, att.y);
      const fAxialEff = 0.5 * aero.rho * aero.vMag * (dragSide - dragAxial) * vDotY;

      const fNeededX = s.mass * ahDesX + 0.5 * aero.rho * aero.vMag * dragSide * s.airspeed[0];
      const fNeededZ = s.mass * ahDesZ + 0.5 * aero.rho * aero.vMag * dragSide * s.airspeed[2];

      let uyX = 0;
      let uyZ = 0;
      const fAbs = Math.abs(fAxialEff);
      if (fAbs > 1.5e6) {
        const fSgn = fAxialEff >= 0 ? 1 : -1;
        const blend = this._clamp((fAbs - 1.5e6) / 3.0e6, 0, 1);
        uyX = (fNeededX / (fSgn * Math.max(fAbs, 3.0e6))) * blend;
        uyZ = (fNeededZ / (fSgn * Math.max(fAbs, 3.0e6))) * blend;
      }

      const maxCoastTilt = 0.22;
      const uMag = Math.hypot(uyX, uyZ);
      if (uMag > maxCoastTilt) {
        uyX *= maxCoastTilt / uMag;
        uyZ *= maxCoastTilt / uMag;
      }
      const yDes = this._normalize([uyX, Math.sqrt(Math.max(0.2, 1 - uyX * uyX - uyZ * uyZ)), uyZ], [0, 1, 0]);

      const attOut = this._computeAttitudeControls(s, aero, yDes, null, 0, 0, 0, 'NORM');
      return this._finalizeOutput(this.engCmd, this.engSpec.min_throttle, attOut.gimbal, attOut.fins);
    }

    // --- 4. POWERED DESCENT, APPROACH, CATCH & ABORT SET-DOWN (BOTH STAGES) ---

    // Touchdown shutdown for ground set-down
    if (isAbort && bottomY <= 0.45 && Math.abs(vel[1]) < 1.2) {
      this.engCmd.fill(false);
      return this._finalizeOutput(this.engCmd, this.engSpec.min_throttle, [0, 0], [0, 0, 0]);
    }

    // Steady wind trim lean (filtered with 3.2s tau: exact in steady wind, smooth in sudden gusts)
    const tHover = Math.max(1.0e6, s.mass * this.g);
    const rawTrimX = this._clamp(-aero.fAeroSite[0] / tHover, -0.055, 0.055);
    const rawTrimZ = this._clamp(-aero.fAeroSite[2] / tHover, -0.055, 0.055);
    const filtAlpha = dt / (3.2 + dt);
    this.windTrimFilt[0] += filtAlpha * (rawTrimX - this.windTrimFilt[0]);
    this.windTrimFilt[1] += filtAlpha * (rawTrimZ - this.windTrimFilt[1]);

    // Center of Percussion position & velocity (eliminates gimbal tail-kick RHP zero!)
    const spinCrossY = this._cross(s.spin, att.y);
    const percH = [pos[0] + this.lPerc * att.y[0], pos[2] + this.lPerc * att.y[2]];
    const percVelH = [vel[0] + this.lPerc * spinCrossY[0], vel[2] + this.lPerc * spinCrossY[2]];

    // Pin-offset Center-of-Percussion target adjustment near catch:
    // pinH = percH + (pinOffset - lPerc) * att.y_h
    const targetPercH = [targetPinH[0], targetPinH[1]];
    if (!isAbort && hAboveCatch < 35) {
      const pinWeight = this._clamp((35 - hAboveCatch) / 20, 0, 1);
      const pinAbovePerc = this.pinOffset - this.lPerc;
      targetPercH[0] -= pinWeight * pinAbovePerc * this.windTrimFilt[0];
      targetPercH[1] -= pinWeight * pinAbovePerc * this.windTrimFilt[1];
    }

    // Current pin catch metrics
    const pinH = [pos[0] + this.pinOffset * att.y[0], pos[2] + this.pinOffset * att.y[2]];
    const pinVelH = [vel[0] + this.pinOffset * spinCrossY[0], vel[2] + this.pinOffset * spinCrossY[2]];
    const pinAlong = pinH[0] * this.uOpen[0] + pinH[1] * this.uOpen[1];
    const pinAcross = pinH[0] * this.uAcross[0] + pinH[1] * this.uAcross[1];
    const driftSpeed = Math.hypot(velH[0], velH[1]);
    const pinDriftSpeed = Math.hypot(pinVelH[0], pinVelH[1]);
    const leanAngle = Math.acos(this._clamp(att.y[1], -1, 1));

    const comAlong = posH[0] * this.uOpen[0] + posH[1] * this.uOpen[1];
    const comAcross = posH[0] * this.uAcross[0] + posH[1] * this.uAcross[1];

    // Vertical guidance
    const vTouch = isAbort ? 2.2 : (windSpeed > 14 ? 2.6 : 2.0);
    const hVert = hErr;

    let abortDivertHold = false;
    if (isAbort && horizDist > 22) {
      const safeFloor = Math.min(75, Math.max(35, horizDist * 0.25));
      if (bottomY < safeFloor + 15) {
        abortDivertHold = true;
      }
    }

    let vYDes;
    let aYff;
    if (abortDivertHold) {
      const safeFloor = Math.min(75, Math.max(38, horizDist * 0.25));
      vYDes = this._clamp(0.45 * (safeFloor - bottomY), -4.0, 5.0);
      aYff = 0;
    } else {
      const prof = this._verticalProfile(hVert, vTouch, isAbort);
      vYDes = prof.vDes;
      // After exiting a hold, keep descent gentle so thrust doesn't dip and weaken gimbal authority
      if (this.hasHeld && !isAbort && hAboveCatch < 14 && windSpeed < 14) {
        vYDes = Math.max(vYDes, -2.5);
      }
      const vRatio = vYDes < -0.5 ? this._clamp(vel[1] / vYDes, 0, 1.8) : 0;
      aYff = prof.aProf * vRatio * vRatio;
    }

    // Tower top clearance guard (if still behind tower while descending past 165 m)
    if (!isAbort && comAlong < 2 && Math.abs(comAcross) < 16 && bottomY < 168 && bottomY > 138) {
      vYDes = Math.max(vYDes, -1.5);
      aYff = 0;
    }

    // Staging gate at hAboveCatch ~ 9.5 m: hold altitude only if not yet centered/settled
    const fuelReserve = this.isShip ? 2500 : 5000;
    const armLimit = this.v.catch.arms;
    const armsOpen = maxArmOpen > armLimit * 0.92;

    if (!isAbort && hAboveCatch < 14 && hAboveCatch > 0.2 && s.fuel > fuelReserve) {
      const needCenter =
        Math.abs(pinAlong) > 1.7 ||
        Math.abs(pinAcross) > 1.05 ||
        driftSpeed > 1.15 ||
        pinDriftSpeed > 1.35 ||
        leanAngle > 0.056;
      const wellCentered =
        Math.abs(pinAlong) < 1.1 &&
        Math.abs(pinAcross) < 0.70 &&
        driftSpeed < 0.65 &&
        pinDriftSpeed < 0.85 &&
        leanAngle < 0.045;

      if (needCenter && windSpeed < 14 && this.holdTime < 12.0 && hAboveCatch <= 10.5) {
        this.gateHoldActive = true;
        this.hasHeld = true;
      }
      if (wellCentered || windSpeed >= 14 || this.holdTime >= 12.0) {
        this.gateHoldActive = false;
      }

      if (this.gateHoldActive) {
        this.holdTime += dt;
        const holdH = Math.max(8.5, Math.min(10.5, hAboveCatch > 8.5 ? hAboveCatch : 9.0));
        vYDes = this._clamp(0.75 * (holdH - hAboveCatch), -1.2, 2.0);
        aYff = 0;
      } else if (armsOpen) {
        let tArms = 2.0;
        if (this.armCloseRate < -0.008) {
          tArms = (maxArmOpen - armLimit * 0.75) / (-this.armCloseRate);
        }
        const vMaxForArms = this._clamp((hAboveCatch - 2.0) / Math.max(0.6, tArms + 0.35), 0.0, 3.0);
        if (hAboveCatch <= 2.4 && this.holdTime < 12.0) {
          this.holdTime += dt;
          this.hasHeld = true;
          vYDes = this._clamp(0.8 * (2.4 - hAboveCatch), -0.4, 1.5);
          aYff = 0;
        } else {
          vYDes = Math.max(vYDes, -Math.max(0.4, vMaxForArms));
          aYff = Math.min(aYff, 0.5);
        }
      }
    } else {
      this.gateHoldActive = false;
    }

    // Vertical acceleration command + clamped integral trim
    const vYErr = vYDes - vel[1];
    if (hVert < 70 && !abortDivertHold) {
      this.intAy = this._clamp(this.intAy + 0.45 * vYErr * dt, -1.6, 1.6);
    } else {
      this.intAy *= 0.95;
    }
    const kvY = hVert < 40 ? 2.2 : 1.85;
    const aYCmd = aYff + kvY * vYErr + this.intAy;

    const fYNeeded = s.mass * (aYCmd + this.g) - aero.fAeroSite[1];
    const cosLean = Math.max(0.45, att.y[1]);
    const tDes = Math.max(0, fYNeeded / cosLean);

    // --- Engine Count & Throttle Management ---
    const f1 = this.engSpec.thrust;
    const minTh = this.engSpec.min_throttle;
    const nMinHover = this.isShip ? 1 : 2;

    let nFloor = nMinHover;
    if (this.isShip) {
      if (hVert > 80 || vel[1] < -20 || driftSpeed > 12) {
        nFloor = Math.min(2, nHealthy);
      }
    } else {
      if (hVert > 120 && vel[1] < -28) {
        nFloor = Math.min(4, nHealthy);
      }
    }

    const sinceBurnStart = t - this.burnStartTime;
    const sinceEngChange = t - this.lastEngChangeTime;

    let hasDeadCmd = false;
    for (let i = 0; i < this.nEngines; i++) {
      if (this.engCmd[i] && this.engDead[i]) hasDeadCmd = true;
    }

    if (hasDeadCmd) {
      const nNeed = this._clamp(Math.ceil(tDes / (0.82 * f1)), nFloor, nHealthy);
      const nTarget = Math.max(nFloor, Math.min(nHealthy, Math.max(nCmdHealthy, nNeed)));
      this.engCmd = this._selectEngineSubset(nTarget);
      this.lastEngChangeTime = t;
    } else if (sinceBurnStart > 1.10) {
      if (tDes > nCmdHealthy * 0.95 * f1 && nCmdHealthy < nHealthy && sinceEngChange > 0.30) {
        const nTarget = this._clamp(Math.ceil(tDes / (0.76 * f1)), nCmdHealthy + 1, nHealthy);
        this.engCmd = this._selectEngineSubset(nTarget);
        this.lastEngChangeTime = t;
      } else if (tDes < nCmdHealthy * (minTh + 0.05) * f1 && nCmdHealthy > nFloor && sinceEngChange > 0.65) {
        let nTarget = this._clamp(Math.round(tDes / (0.66 * f1)), nFloor, nCmdHealthy - 1);
        while (nTarget < nCmdHealthy - 1 && tDes > nTarget * 0.86 * f1) nTarget++;
        this.engCmd = this._selectEngineSubset(nTarget);
        this.lastEngChangeTime = t;
      }
    }

    // Recompute active/burning engine counts
    let nCmdFinal = 0;
    let nBurnFinal = 0;
    for (let i = 0; i < this.nEngines; i++) {
      if (this.engCmd[i] && !this.engDead[i]) {
        nCmdFinal++;
        const ti = s.engines[i] ? s.engines[i].thrust : 0;
        if (ti > 20000 || this.cmdOnTime[i] > this.engSpec.start_delay) nBurnFinal++;
      }
    }
    const nForThrottle = nBurnFinal > 0 ? nBurnFinal : Math.max(1, nCmdFinal);
    const throttle = this._clamp(tDes / (nForThrottle * f1), minTh, 1.0);
    const tExpected = nCmdFinal * throttle * f1;

    // --- Minimum-Phase Horizontal Control on Center of Percussion (percH, percVelH) ---
    const epX = targetPercH[0] - percH[0];
    const epZ = targetPercH[1] - percH[1];
    const epMag = Math.hypot(epX, epZ);

    // Geometric max lean angle
    let maxLean;
    if (isAbort) {
      maxLean = hVert > 30 ? 0.38 : (hVert > 8 ? 0.20 : 0.12);
    } else if (this.gateHoldActive) {
      maxLean = this._clamp(0.06 + epMag * 0.012, 0.06, 0.12);
    } else if (hAboveCatch > 110) {
      maxLean = 0.28;
    } else if (hAboveCatch > 14) {
      maxLean = 0.085 + ((hAboveCatch - 14) / 96) * 0.195;
    } else if (hAboveCatch > 4) {
      maxLean = 0.056 + ((hAboveCatch - 4) / 10) * 0.029;
    } else {
      maxLean = 0.056; // 3.2 deg, safely inside 0.0698 rad (4.0 deg) catch limit
    }

    // Recovery exception if far off-centre or pushed toward the tower while above 3.5 m
    if (!isAbort && hAboveCatch > 3.5) {
      if (epMag > 6) {
        maxLean = Math.max(maxLean, Math.min(0.22, 0.056 + (epMag - 6) * 0.012));
      }
      if (comAlong < -5 && Math.abs(comAcross) < 14) {
        maxLean = Math.max(maxLean, 0.14);
      }
    }

    // Cap horizontal acceleration during high-thrust braking
    const tEff = tActual > 100000 ? tActual : tExpected;
    const aHorizCap = isAbort ? 7.5 : (hVert > 120 ? 5.5 : 3.8);
    const sinLeanFromCap = aHorizCap / Math.max(tEff / s.mass, 5.0);
    const sinLeanMax = Math.max(
      Math.sin(Math.min(maxLean, 0.056)),
      Math.min(Math.sin(maxLean), sinLeanFromCap)
    );

    // Conservative horizontal braking deceleration
    const aNow = (Math.max(tEff, s.mass * this.g) / s.mass) * sinLeanMax;
    let aBrakeH;
    if (isAbort) {
      aBrakeH = Math.min(0.45 * aNow, 2.2);
    } else {
      const aFutureCap = this._clamp(0.36 + 0.020 * Math.max(0, hAboveCatch - 10), 0.36, 2.2);
      aBrakeH = Math.min(0.42 * aNow, aFutureCap);
    }

    // High-phase-margin cascade gains on minimum-phase Center of Percussion (+41 deg PM!)
    const kpPos = 0.34;
    const kvPos = 0.84;
    let vhMax;
    if (isAbort) {
      vhMax = this._clamp(Math.sqrt(epMag * 3.0) + 2, 4, 32);
    } else if (hVert > 150) {
      vhMax = 24;
    } else if (hVert > 20) {
      vhMax = this._clamp(hVert * 0.16, 4, 20);
    } else {
      vhMax = this._clamp(hVert * 0.18 + 1.2, 1.8, 5.0);
    }

    const vLin = kpPos * epMag;
    const vBrk = Math.sqrt(2 * Math.max(0.25, aBrakeH) * epMag);
    const vSpeedDes = Math.min(vLin, vBrk, vhMax);

    let vhDesX = epMag > 1e-3 ? (epX / epMag) * vSpeedDes : 0;
    let vhDesZ = epMag > 1e-3 ? (epZ / epMag) * vSpeedDes : 0;
    if (epMag < 12) {
      vhDesX += targetVelH[0];
      vhDesZ += targetVelH[1];
    }

    const ahDesX = kvPos * (vhDesX - percVelH[0]);
    const ahDesZ = kvPos * (vhDesZ - percVelH[1]);

    // Convert desired horizontal acceleration to desired nose tilt (with exact aero feedforward)
    let uyX = 0;
    let uyZ = 0;

    if (!this.isShip) {
      const dragSide = this.v.drag[0];
      const dragAxial = this.v.drag[1];
      const vDotY = this._dot(s.airspeed, att.y);
      const fAxialEff = tActual + 0.5 * aero.rho * aero.vMag * (dragSide - dragAxial) * vDotY;
      const fNeededX = s.mass * ahDesX + 0.5 * aero.rho * aero.vMag * dragSide * s.airspeed[0];
      const fNeededZ = s.mass * ahDesZ + 0.5 * aero.rho * aero.vMag * dragSide * s.airspeed[2];

      const fAbs = Math.abs(fAxialEff);
      const fSgn = fAxialEff >= 0 ? 1 : -1;
      const blend = this._clamp((fAbs - 0.8e6) / 2.2e6, 0, 1);
      uyX = (fNeededX / (fSgn * Math.max(fAbs, 2.0e6))) * blend;
      uyZ = (fNeededZ / (fSgn * Math.max(fAbs, 2.0e6))) * blend;
    } else {
      const fNeededX = s.mass * ahDesX - aero.fAeroSite[0];
      const fNeededZ = s.mass * ahDesZ - aero.fAeroSite[2];
      const denom = Math.max(tActual > 100000 ? tActual : tExpected, 1.0e6);
      uyX = fNeededX / denom;
      uyZ = fNeededZ / denom;
    }

    const uMag = Math.hypot(uyX, uyZ);
    if (uMag > sinLeanMax) {
      uyX *= sinLeanMax / uMag;
      uyZ *= sinLeanMax / uMag;
    }
    const yDes = this._normalize([uyX, Math.sqrt(Math.max(0.1, 1 - uyX * uyX - uyZ * uyZ)), uyZ], [0, 1, 0]);

    // Ship roll alignment in strong wind: align low-drag body z with true wind direction
    let xDes = null;
    let rollWeight = 0;
    if (this.isShip && windSpeed > 6.0) {
      const ux = windH[0] / windSpeed;
      const uz = windH[1] / windSpeed;
      const cand1 = [-uz, 0, ux];
      const cand2 = [uz, 0, -ux];
      xDes = this._dot(att.x, cand1) >= 0 ? cand1 : cand2;
      rollWeight = 1.0;
    }

    const attOut = this._computeAttitudeControls(s, aero, yDes, xDes, rollWeight, tActual, tExpected, 'NORM');
    return this._finalizeOutput(this.engCmd, throttle, attOut.gimbal, attOut.fins);
  }

  _finalizeOutput(engines, throttle, gimbal, fins) {
    const outEngines = new Array(this.nEngines);
    for (let i = 0; i < this.nEngines; i++) {
      outEngines[i] = Boolean(engines[i]);
    }
    const th = Number.isFinite(throttle)
      ? this._clamp(throttle, this.engSpec.min_throttle, 1.0)
      : this.engSpec.min_throttle;

    let gx = Number.isFinite(gimbal[0]) ? gimbal[0] : 0;
    let gz = Number.isFinite(gimbal[1]) ? gimbal[1] : 0;
    const gMag = Math.hypot(gx, gz);
    if (gMag > this.engSpec.gimbal) {
      const sc = this.engSpec.gimbal / gMag;
      gx *= sc;
      gz *= sc;
    }

    const outFins = [
      Number.isFinite(fins[0]) ? this._clamp(fins[0], -1, 1) : 0,
      Number.isFinite(fins[1]) ? this._clamp(fins[1], -1, 1) : 0,
      Number.isFinite(fins[2]) ? this._clamp(fins[2], -1, 1) : 0
    ];

    this.lastOut = {
      engines: outEngines,
      throttle: th,
      gimbal: [gx, gz],
      fins: outFins
    };
    return this.lastOut;
  }
}
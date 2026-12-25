export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.isShip = vehicle.stage === 'ship';
    this.nEng = vehicle.engines.length;
    this.dt = vehicle.step || 0.02;
    this.g = 9.81;

    // Normalized open-side (along arms) and across-arms horizontal unit vectors
    const os = vehicle.open_side || [0.7071, 0, 0.7071];
    const osLen = Math.hypot(os[0], os[2]) || 1;
    this.uAlong = [os[0] / osLen, 0, os[2] / osLen];
    this.uAcross = [this.uAlong[2], 0, -this.uAlong[0]];

    // Geometry:
    // catch_height is bottom-of-hull height at catch (~63.7 booster, ~89.9 ship)
    // CoM height at catch = catch_height + com; pin height = catch_height + pins (~128 m)
    // Center of percussion above CoM: lPerc = gyration2 / com (eliminates gimbal RHP zero!)
    this.lPin = vehicle.pins - vehicle.com;
    this.lPerc = vehicle.gyration2 / vehicle.com;
    this.catchComY = vehicle.catch_height + vehicle.com;
    this.armY = vehicle.catch_height + vehicle.pins;

    // Identify main tower (closest tall solid to origin)
    this.tower = null;
    if (vehicle.solids && vehicle.solids.length > 0) {
      let bestD = Infinity;
      for (const sol of vehicle.solids) {
        if (sol.top > 50) {
          const d = Math.hypot(sol.at[0], sol.at[1]);
          if (d < bestD) {
            bestD = d;
            this.tower = sol;
          }
        }
      }
    }

    // Opposite outer pairs for Booster (zero net torque offset)
    this.outerPairs = [];
    if (!this.isShip && this.nEng >= 13) {
      for (let i = 3; i < this.nEng; i++) {
        for (let j = i + 1; j < this.nEng; j++) {
          const sx = vehicle.engines[i][0] + vehicle.engines[j][0];
          const sz = vehicle.engines[i][1] + vehicle.engines[j][1];
          if (Math.hypot(sx, sz) < 0.05) {
            this.outerPairs.push([i, j]);
          }
        }
      }
    }

    // Phase & state memory
    this.initialized = false;
    this.phase = this.isShip ? 'BELLY_COAST' : 'COAST';
    this.phaseStartTime = 0;
    this.bellySign = 1;

    // Engine tracking & health
    this.dead = new Array(this.nEng).fill(false);
    this.cmdEngines = new Array(this.nEng).fill(false);
    this.cmdOnSince = new Array(this.nEng).fill(null);
    this.prevThrust = new Array(this.nEng).fill(0);
    this.flameoutTimer = new Array(this.nEng).fill(0);
    this.activeSet = [];
    this.handoff = null;
    this.lastHandoffTime = -10;
    this.burnStartTime = -10;

    // Vertical acceleration integral (cancels mass / thrust tolerance)
    this.ayInt = 0;

    // Abort state
    this.abortTarget = null;

    // Fallback last valid command
    this.lastCmd = {
      engines: new Array(this.nEng).fill(false),
      throttle: vehicle.engine.min_throttle || 0.4,
      gimbal: [0, 0],
      fins: [0, 0, 0]
    };
  }

  // --- Vector math helpers ---
  static dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  static cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }
  static norm(a) { return Math.hypot(a[0], a[1], a[2]); }
  static normalize(a, fallback = [0, 1, 0]) {
    const n = Math.hypot(a[0], a[1], a[2]);
    return n > 1e-9 ? [a[0] / n, a[1] / n, a[2] / n] : fallback.slice();
  }
  static clamp(x, lo, hi) { return x < lo ? lo : (x > hi ? hi : x); }
  static siteToBody(v, att) {
    return [
      v[0] * att.x[0] + v[1] * att.x[1] + v[2] * att.x[2],
      v[0] * att.y[0] + v[1] * att.y[1] + v[2] * att.y[2],
      v[0] * att.z[0] + v[1] * att.z[1] + v[2] * att.z[2]
    ];
  }
  static bodyToSite(v, att) {
    return [
      v[0] * att.x[0] + v[1] * att.y[0] + v[2] * att.z[0],
      v[0] * att.x[1] + v[1] * att.y[1] + v[2] * att.z[1],
      v[0] * att.x[2] + v[1] * att.y[2] + v[2] * att.z[2]
    ];
  }

  // Exact rotation error vector in body axes to rotate `att` -> `{x, y, z}`
  static attitudeErrorBody(att, des) {
    const bx = [att.x, att.y, att.z];
    const dx = [des.x, des.y, des.z];
    const R = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < 3; i++) {
      for (let j = 0; j < 3; j++) {
        R[i][j] = Controller.dot(bx[i], dx[j]);
      }
    }
    const trace = R[0][0] + R[1][1] + R[2][2];
    const cosTh = Controller.clamp(0.5 * (trace - 1), -1, 1);
    const th = Math.acos(cosTh);
    const s = [
      R[2][1] - R[1][2],
      R[0][2] - R[2][0],
      R[1][0] - R[0][1]
    ];
    const sNorm = Math.hypot(s[0], s[1], s[2]);
    if (th < 1e-4) {
      return [0.5 * s[0], 0.5 * s[1], 0.5 * s[2]];
    }
    if (sNorm > 1e-5) {
      const k = th / sNorm;
      return [k * s[0], k * s[1], k * s[2]];
    }
    let idx = 0;
    if (R[1][1] > R[idx][idx]) idx = 1;
    if (R[2][2] > R[idx][idx]) idx = 2;
    const axis = [0, 0, 0];
    axis[idx] = Math.sqrt(Math.max(0, 0.5 * (R[idx][idx] + 1)));
    const denom = 2 * axis[idx] || 1;
    for (let j = 0; j < 3; j++) {
      if (j !== idx) axis[j] = R[idx][j] / denom;
    }
    const aN = Controller.normalize(axis, [0, 0, 1]);
    return [th * aN[0], th * aN[1], th * aN[2]];
  }

  // Build desired orthonormal frame from yDes and preferred roll axis
  static frameFromY(yDes, att, zHint = null) {
    const y = Controller.normalize(yDes, [0, 1, 0]);
    let z = null;
    if (zHint) {
      const zp = [
        zHint[0] - Controller.dot(zHint, y) * y[0],
        zHint[1] - Controller.dot(zHint, y) * y[1],
        zHint[2] - Controller.dot(zHint, y) * y[2]
      ];
      if (Controller.norm(zp) > 0.15) z = Controller.normalize(zp);
    }
    if (!z) {
      const zp = [
        att.z[0] - Controller.dot(att.z, y) * y[0],
        att.z[1] - Controller.dot(att.z, y) * y[1],
        att.z[2] - Controller.dot(att.z, y) * y[2]
      ];
      if (Controller.norm(zp) > 0.15) {
        z = Controller.normalize(zp);
      } else {
        const xp = [
          att.x[0] - Controller.dot(att.x, y) * y[0],
          att.x[1] - Controller.dot(att.x, y) * y[1],
          att.x[2] - Controller.dot(att.x, y) * y[2]
        ];
        const x = Controller.normalize(xp, [1, 0, 0]);
        z = Controller.normalize(Controller.cross(x, y));
      }
    }
    const x = Controller.normalize(Controller.cross(y, z));
    z = Controller.normalize(Controller.cross(x, y));
    return { x, y, z };
  }

  static clampLean(y, maxRad) {
    const u = Controller.normalize(y, [0, 1, 0]);
    const h = Math.hypot(u[0], u[2]);
    const ang = Math.atan2(h, u[1]);
    if (ang <= maxRad || h < 1e-9) return u;
    const s = Math.sin(maxRad) / h;
    return [u[0] * s, Math.cos(maxRad), u[2] * s];
  }

  // Center-of-percussion position & velocity in site axes:
  // p_perc = pos + lPerc * att.y,  v_perc = vel + lPerc * (spin x att.y)
  percussionState(s) {
    const pos = s.position;
    const vel = s.velocity;
    const att = s.attitude;
    const yDot = Controller.cross(s.spin, att.y);
    const L = this.lPerc;
    return {
      p: [pos[0] + L * att.y[0], pos[1] + L * att.y[1], pos[2] + L * att.y[2]],
      v: [vel[0] + L * yDot[0], vel[1] + L * yDot[1], vel[2] + L * yDot[2]]
    };
  }

  updateEngineHealth(s) {
    const t = s.time;
    const hasFuel = (s.fuel == null || s.fuel > 50);
    for (let i = 0; i < this.nEng; i++) {
      const th = (s.engines[i] && s.engines[i].thrust) || 0;
      if (th > 80000) {
        this.dead[i] = false;
        this.flameoutTimer[i] = 0;
      } else if (hasFuel && this.cmdOnSince[i] !== null) {
        const onDur = t - this.cmdOnSince[i];
        if (onDur > (this.v.engine.start_delay + 0.18) && th < 50000) {
          this.dead[i] = true;
        }
        if (this.prevThrust[i] > 200000 && th < 25000) {
          this.flameoutTimer[i] += this.dt;
          if (this.flameoutTimer[i] > 0.22) {
            this.dead[i] = true;
          }
        }
      } else {
        this.flameoutTimer[i] = 0;
      }
      this.prevThrust[i] = th;
    }
  }

  healthyList() {
    const res = [];
    for (let i = 0; i < this.nEng; i++) {
      if (!this.dead[i]) res.push(i);
    }
    return res;
  }

  selectBestEngines(count, s, preferWindVec = null) {
    const healthy = this.healthyList();
    if (healthy.length <= count) return healthy;
    const isRunning = (i) => ((s.engines[i] && s.engines[i].thrust) || 0) > 50000 || this.cmdEngines[i];

    if (!this.isShip) {
      if (count === 2) {
        let bestPair = null;
        let bestScore = -Infinity;
        for (const [a, b] of this.outerPairs) {
          if (!this.dead[a] && !this.dead[b]) {
            const score = (isRunning(a) ? 2 : 0) + (isRunning(b) ? 2 : 0);
            if (score > bestScore) {
              bestScore = score;
              bestPair = [a, b];
            }
          }
        }
        if (bestPair) return bestPair;
        let minOff = Infinity;
        for (let a = 0; a < healthy.length; a++) {
          for (let b = a + 1; b < healthy.length; b++) {
            const ia = healthy[a], ib = healthy[b];
            const off = Math.hypot(
              this.v.engines[ia][0] + this.v.engines[ib][0],
              this.v.engines[ia][1] + this.v.engines[ib][1]
            ) - 0.1 * ((isRunning(ia) ? 1 : 0) + (isRunning(ib) ? 1 : 0));
            if (off < minOff) {
              minOff = off;
              bestPair = [ia, ib];
            }
          }
        }
        return bestPair || healthy.slice(0, 2);
      }

      if (count === 4) {
        const availPairs = this.outerPairs.filter(([a, b]) => !this.dead[a] && !this.dead[b]);
        if (availPairs.length >= 2) {
          availPairs.sort((p1, p2) => {
            const s1 = (isRunning(p1[0]) ? 1 : 0) + (isRunning(p1[1]) ? 1 : 0);
            const s2 = (isRunning(p2[0]) ? 1 : 0) + (isRunning(p2[1]) ? 1 : 0);
            return s2 - s1;
          });
          const p0 = availPairs[0];
          const v0 = this.v.engines[p0[0]];
          let p1 = availPairs[1];
          let bestOrtho = Infinity;
          for (let k = 1; k < availPairs.length; k++) {
            const vk = this.v.engines[availPairs[k][0]];
            const ortho = Math.abs(v0[0] * vk[0] + v0[1] * vk[1]);
            if (ortho < bestOrtho) {
              bestOrtho = ortho;
              p1 = availPairs[k];
            }
          }
          return [p0[0], p0[1], p1[0], p1[1]];
        }
      }
      return healthy.slice(0, count);
    }

    if (count === 1) {
      if (preferWindVec) {
        let bestIdx = healthy[0];
        let bestScore = -Infinity;
        for (const i of healthy) {
          const e = this.v.engines[i];
          const rSite = Controller.bodyToSite([e[0], 0, e[1]], s.attitude);
          const score = rSite[0] * preferWindVec[0] + rSite[2] * preferWindVec[2]
            + (isRunning(i) ? 0.05 * Math.hypot(preferWindVec[0], preferWindVec[2]) : 0);
          if (score > bestScore) {
            bestScore = score;
            bestIdx = i;
          }
        }
        return [bestIdx];
      }
      for (const i of healthy) {
        if (isRunning(i)) return [i];
      }
      return [healthy[0]];
    }

    return healthy.slice(0, count);
  }

  chooseAbortTarget(s) {
    const pos = s.position;
    const vel = s.velocity;
    const zones = this.v.zones || [];
    const keepOuts = this.v.keep_out || [];
    const solids = this.v.solids || [];
    const agl = pos[1] - this.v.com;

    const isSafePt = (x, z, extraMargin = 18) => {
      for (const ko of keepOuts) {
        if (Math.hypot(x - ko.at[0], z - ko.at[1]) < ko.radius + extraMargin) return false;
      }
      for (const sol of solids) {
        const rSol = Math.hypot(sol.half[0], sol.half[1]) + this.v.hull + 10;
        if (Math.hypot(x - sol.at[0], z - sol.at[1]) < rSol) return false;
      }
      return true;
    };

    let bestTarget = null;
    let bestCost = Infinity;

    for (let zi = 0; zi < zones.length; zi++) {
      const z = zones[zi];
      const dx = pos[0] - z.at[0];
      const dz = pos[2] - z.at[1];
      const dCenter = Math.hypot(dx, dz) || 1;
      const pull = Math.min(Math.max(0, z.radius - 28), Math.max(0, dCenter - 10));
      let tx = z.at[0] + (dx / dCenter) * pull;
      let tz = z.at[1] + (dz / dCenter) * pull;

      if (!isSafePt(tx, tz, 22)) {
        tx = z.at[0];
        tz = z.at[1];
      }

      const dist = Math.hypot(tx - pos[0], tz - pos[2]);
      const dirX = (tx - pos[0]) / (dist || 1);
      const dirZ = (tz - pos[2]) / (dist || 1);
      const closingV = vel[0] * dirX + vel[2] * dirZ;
      let cost = dist - 1.2 * closingV;

      if (this.tower && agl < this.tower.top + 15) {
        const toTx = this.tower.at[0] - pos[0];
        const toTz = this.tower.at[1] - pos[2];
        const proj = toTx * dirX + toTz * dirZ;
        if (proj > 0 && proj < dist) {
          const perp = Math.abs(toTx * dirZ - toTz * dirX);
          if (perp < 22) cost += 200;
        }
      }

      if (cost < bestCost) {
        bestCost = cost;
        bestTarget = { x: tx, z: tz, zone: z, idx: zi, isZone: true };
      }
    }

    if (bestTarget && s.fuel != null) {
      const dist = Math.hypot(bestTarget.x - pos[0], bestTarget.z - pos[2]);
      const hoverRate = (s.mass * this.g) / this.v.engine.exhaust;
      const estTime = dist / 24 + Math.max(0, agl) / 14 + 5;
      const fuelNeed = estTime * hoverRate;
      if (s.fuel < fuelNeed * 0.72 && dist > 95) {
        let fbBest = null;
        let fbDist = Infinity;
        for (let a = 0; a < 24; a++) {
          const ang = (a / 24) * Math.PI * 2;
          for (let r = 20; r <= 180; r += 20) {
            const cx = pos[0] + Math.cos(ang) * r;
            const cz = pos[2] + Math.sin(ang) * r;
            if (isSafePt(cx, cz, 14)) {
              if (r < fbDist) {
                fbDist = r;
                fbBest = { x: cx, z: cz, zone: null, idx: -1, isZone: false };
              }
              break;
            }
          }
        }
        if (fbBest && fbDist < dist - 40) {
          return fbBest;
        }
      }
    }

    return bestTarget || { x: 190, z: 200, zone: null, idx: -1, isZone: false };
  }

  // Attitude & rate controller with gimbal-slew lead compensation (zero overshoot!)
  computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, preGimbal = null, mode = 'NORMAL') {
    const att = s.attitude;
    const omegaBody = Controller.siteToBody(s.spin, att);
    const eBody = Controller.attitudeErrorBody(att, desFrame);

    const Ixz = mass * this.v.gyration2;
    const Iy = mass * this.v.roll_gyration2;
    const I = [Ixz, Iy, Ixz];

    const com = this.v.com;
    const maxG = this.v.engine.gimbal;
    const curG = s.gimbal || [0, 0];
    const tauFinMax = aero.qFin * this.v.fins;
    const tauFinYMax = 0.3 * tauFinMax + 0.05 * T_act;
    const tauGimMax = T_act * com * Math.sin(maxG * 0.85);

    const alphaMaxXZ = Math.max(0.08, (tauGimMax + tauFinMax) / Ixz);
    const alphaMaxY = Math.max(0.15, tauFinYMax / Iy);
    const alphaBrakeXZ = (mode === 'FLIP' ? 0.65 : 0.45) * alphaMaxXZ;
    const alphaBrakeY = 0.55 * alphaMaxY;

    const kpAtt = mode === 'FLIP' ? [2.5, 1.5, 2.5] : (mode === 'COAST' ? [1.6, 1.8, 1.6] : [1.7, 1.4, 1.7]);
    const kdRate = mode === 'FLIP' ? [5.2, 4.0, 5.2] : (mode === 'COAST' ? [4.0, 4.0, 4.0] : [4.2, 3.8, 4.2]);
    const maxRate = mode === 'FLIP' ? [1.4, 0.8, 1.4] : [0.7, 0.7, 0.7];

    // Gimbal-slew lead compensation: account for current gimbal torque over ~0.12s slew window
    let omegaLead = [omegaBody[0], omegaBody[1], omegaBody[2]];
    let eLead = [eBody[0], eBody[1], eBody[2]];
    if (mode !== 'COAST' && T_act > 100000) {
      const tLead = mode === 'FLIP' ? 0.08 : 0.13;
      const alphaCurX = (-T_act * Math.sin(curG[1]) * com + tauEngOff[0] + aero.tauBody[0]) / Ixz;
      const alphaCurZ = (T_act * Math.sin(curG[0]) * com + tauEngOff[2] + aero.tauBody[2]) / Ixz;
      omegaLead = [
        omegaBody[0] + tLead * alphaCurX,
        omegaBody[1],
        omegaBody[2] + tLead * alphaCurZ
      ];
      eLead = [
        eBody[0] - 0.5 * tLead * omegaBody[0],
        eBody[1],
        eBody[2] - 0.5 * tLead * omegaBody[2]
      ];
    }

    const alphaCmd = [0, 0, 0];
    for (let k = 0; k < 3; k++) {
      const ab = (k === 1) ? alphaBrakeY : alphaBrakeXZ;
      const mag = Math.abs(eLead[k]);
      const wLin = kpAtt[k] * mag;
      const wSqrt = Math.sqrt(2 * ab * mag);
      const wDes = Math.sign(eLead[k]) * Math.min(maxRate[k], wLin, wSqrt);
      alphaCmd[k] = kdRate[k] * (wDes - omegaLead[k]);
    }

    const Iw = [I[0] * omegaBody[0], I[1] * omegaBody[1], I[2] * omegaBody[2]];
    const tauGyro = Controller.cross(omegaBody, Iw);

    const tauAct = [
      I[0] * alphaCmd[0] + tauGyro[0] - aero.tauBody[0] - tauEngOff[0],
      I[1] * alphaCmd[1] + tauGyro[1] - aero.tauBody[1] - tauEngOff[1],
      I[2] * alphaCmd[2] + tauGyro[2] - aero.tauBody[2] - tauEngOff[2]
    ];

    const finY = tauFinYMax > 1 ? Controller.clamp(tauAct[1] / tauFinYMax, -1, 1) : 0;

    let gxCmd = 0;
    let gzCmd = 0;
    let tauGimDelivX = 0;
    let tauGimDelivZ = 0;

    if (T_act > 80000) {
      const denom = T_act * com;
      const sinGx = Controller.clamp(tauAct[2] / denom, -0.99, 0.99);
      const sinGz = Controller.clamp(-tauAct[0] / denom, -0.99, 0.99);
      gxCmd = Math.asin(sinGx);
      gzCmd = Math.asin(sinGz);
      const gMag = Math.hypot(gxCmd, gzCmd);
      if (gMag > maxG) {
        gxCmd *= maxG / gMag;
        gzCmd *= maxG / gMag;
      }

      const maxStep = this.v.engine.gimbal_rate * this.dt;
      const dgx = gxCmd - curG[0];
      const dgz = gzCmd - curG[1];
      const dg = Math.hypot(dgx, dgz);
      const gxEff = dg > maxStep ? curG[0] + dgx * (maxStep / dg) : gxCmd;
      const gzEff = dg > maxStep ? curG[1] + dgz * (maxStep / dg) : gzCmd;

      tauGimDelivX = -T_act * Math.sin(gzEff) * com;
      tauGimDelivZ = T_act * Math.sin(gxEff) * com;
    } else if (preGimbal) {
      gxCmd = preGimbal[0];
      gzCmd = preGimbal[1];
      const gMag = Math.hypot(gxCmd, gzCmd);
      if (gMag > maxG) {
        gxCmd *= maxG / gMag;
        gzCmd *= maxG / gMag;
      }
    }

    const tauResX = tauAct[0] - tauGimDelivX;
    const tauResZ = tauAct[2] - tauGimDelivZ;
    const finX = tauFinMax > 1 ? Controller.clamp(tauResX / tauFinMax, -1, 1) : 0;
    const finZ = tauFinMax > 1 ? Controller.clamp(tauResZ / tauFinMax, -1, 1) : 0;

    return {
      gimbal: [gxCmd, gzCmd],
      fins: [finX, finY, finZ]
    };
  }

  computeTrimThrustBody(T_eff, tauEngOff, tauAeroBody) {
    if (T_eff < 150000) return [0, 1, 0];
    const denom = T_eff * this.v.com;
    const sinGx = Controller.clamp(-(tauEngOff[2] + tauAeroBody[2]) / denom, -0.20, 0.20);
    const sinGz = Controller.clamp((tauEngOff[0] + tauAeroBody[0]) / denom, -0.20, 0.20);
    const cosY = Math.sqrt(Math.max(0.05, 1 - sinGx * sinGx - sinGz * sinGz));
    return [sinGx, cosY, sinGz];
  }

  yDesFromThrustDir(uTDes, uTBody, att, zHint = null) {
    const f0 = Controller.frameFromY(uTDes, att, zHint);
    const yRaw = [
      uTDes[0] - uTBody[0] * f0.x[0] - uTBody[2] * f0.z[0],
      uTDes[1] - uTBody[0] * f0.x[1] - uTBody[2] * f0.z[1],
      uTDes[2] - uTBody[0] * f0.x[2] - uTBody[2] * f0.z[2]
    ];
    return Controller.normalize(yRaw, uTDes);
  }

  setEngineCommandList(indices, t) {
    const next = new Array(this.nEng).fill(false);
    for (const i of indices) {
      if (i >= 0 && i < this.nEng && !this.dead[i]) {
        next[i] = true;
      }
    }
    for (let i = 0; i < this.nEng; i++) {
      if (next[i]) {
        if (this.cmdOnSince[i] === null) this.cmdOnSince[i] = t;
      } else {
        this.cmdOnSince[i] = null;
      }
    }
    this.cmdEngines = next;
    return next;
  }

  countReadyEngines(s) {
    let ready = 0;
    let cmdCount = 0;
    const delay = this.v.engine.start_delay - 0.02;
    for (let i = 0; i < this.nEng; i++) {
      if (this.cmdEngines[i] && !this.dead[i]) {
        cmdCount++;
        const th = (s.engines[i] && s.engines[i].thrust) || 0;
        const onDur = this.cmdOnSince[i] !== null ? (s.time - this.cmdOnSince[i]) : 0;
        if (th > 10000 || onDur >= delay) {
          ready++;
        }
      }
    }
    return Math.max(1, ready > 0 ? ready : cmdCount);
  }

  computeAero(s) {
    const h = Math.max(0, s.position[1]);
    const rho = Math.min(1.225, 1.3 * Math.exp(-h / 7500));
    const air = s.airspeed;
    const vMag = Math.hypot(air[0], air[1], air[2]);
    const q = 0.5 * rho * vMag * vMag;
    const qFin = Math.min(q, 60000);
    const vBody = Controller.siteToBody(air, s.attitude);
    const d = this.v.drag;
    const c = -0.5 * rho * vMag;
    const fBody = [c * vBody[0] * d[0], c * vBody[1] * d[1], c * vBody[2] * d[2]];
    const fSite = Controller.bodyToSite(fBody, s.attitude);
    const cp = this.v.pressure_centre;
    const tauBody = [cp * fBody[2], 0, -cp * fBody[0]];
    return { rho, vMag, q, qFin, vBody, fBody, fSite, tauBody };
  }

  // Gentle open-side approach corridor: 12m when aboveArms >= 85m, smoothly reaching 0m by aboveArms = 25m
  catchHorizontalRef(s, aboveArms) {
    const pos = s.position;
    const vel = s.velocity;
    const agl = pos[1] - this.v.com;

    let offset = 0;
    let dOffDh = 0;
    if (aboveArms > 85) {
      offset = 12;
      dOffDh = 0;
    } else if (aboveArms > 25) {
      offset = 12 * (aboveArms - 25) / (85 - 25);
      dOffDh = 12 / (85 - 25);
    }

    let tx = offset * this.uAlong[0];
    let tz = offset * this.uAlong[2];
    // Gentle feedforward velocity along ramp (clamped so it never kicks attitude)
    const vRamp = Controller.clamp(dOffDh * vel[1], -2.0, 0.5);
    let vffX = vRamp * this.uAlong[0];
    let vffZ = vRamp * this.uAlong[2];

    // Safety routing around tower if low and behind the tower
    if (this.tower && agl < this.tower.top + 18) {
      const alongPos = pos[0] * this.uAlong[0] + pos[2] * this.uAlong[2];
      const acrossPos = pos[0] * this.uAcross[0] + pos[2] * this.uAcross[2];
      const dTower = Math.hypot(pos[0] - this.tower.at[0], pos[2] - this.tower.at[1]);
      if (alongPos < -4 && dTower < 36) {
        const side = acrossPos >= 0 ? 1 : -1;
        tx += side * 28 * this.uAcross[0] + 22 * this.uAlong[0];
        tz += side * 28 * this.uAcross[2] + 22 * this.uAlong[2];
        vffX = 0;
        vffZ = 0;
      }
    }

    return { tx, tz, vffX, vffZ };
  }

  step(s) {
    try {
      return this.stepInternal(s);
    } catch (_err) {
      return this.lastCmd;
    }
  }

  stepInternal(s) {
    const pos = s.position;
    const vel = s.velocity;
    const att = s.attitude;
    const t = s.time;
    const mass = s.mass > 1000 ? s.mass : (this.v.dry + (s.fuel || 0));
    const agl = pos[1] - this.v.com;
    const abort = (s.tower_go === false);

    const pinPos = [
      pos[0] + this.lPin * att.y[0],
      pos[1] + this.lPin * att.y[1],
      pos[2] + this.lPin * att.y[2]
    ];
    const aboveArms = (s.above_arms != null && Number.isFinite(s.above_arms))
      ? s.above_arms
      : (pinPos[1] - this.armY);
    if (s.above_arms != null && Number.isFinite(s.above_arms)) {
      this.armY = pinPos[1] - s.above_arms;
    }

    if (!this.initialized) {
      this.initialized = true;
      this.phaseStartTime = t;
      if (this.isShip) {
        this.bellySign = att.x[1] >= 0 ? 1 : -1;
        if (att.y[1] > 0.75) {
          this.phase = 'SHIP_BRAKE';
        }
      } else {
        if (pos[1] < this.catchComY + 140 && vel[1] > -40) {
          this.phase = 'APPROACH';
          this.activeSet = this.selectBestEngines(2, s);
        }
      }
    }

    this.updateEngineHealth(s);
    let T_act = 0;
    const tauEngOff = [0, 0, 0];
    for (let i = 0; i < this.nEng; i++) {
      const th = (s.engines[i] && s.engines[i].thrust) || 0;
      T_act += th;
      if (th > 0) {
        tauEngOff[0] += -this.v.engines[i][1] * th;
        tauEngOff[2] += this.v.engines[i][0] * th;
      }
    }

    const aero = this.computeAero(s);
    const wind = [vel[0] - s.airspeed[0], vel[1] - s.airspeed[1], vel[2] - s.airspeed[2]];
    const windH = Math.hypot(wind[0], wind[2]);

    if (abort) {
      if (!this.abortTarget) {
        this.abortTarget = this.chooseAbortTarget(s);
      } else if (this.abortTarget.isZone && s.fuel != null) {
        const dH = Math.hypot(this.abortTarget.x - pos[0], this.abortTarget.z - pos[2]);
        const hoverRate = (mass * this.g) / this.v.engine.exhaust;
        if (dH > 100 && s.fuel < (dH / 26 + Math.max(0, agl) / 15 + 4) * hoverRate * 0.65) {
          this.abortTarget = this.chooseAbortTarget(s);
        }
      }
    } else {
      this.abortTarget = null;
    }

    const cmd = this.isShip
      ? this.stepShip(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH)
      : this.stepBooster(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH);

    const maxG = this.v.engine.gimbal;
    const minTh = this.v.engine.min_throttle;
    let gx = Number.isFinite(cmd.gimbal[0]) ? cmd.gimbal[0] : 0;
    let gz = Number.isFinite(cmd.gimbal[1]) ? cmd.gimbal[1] : 0;
    const gMag = Math.hypot(gx, gz);
    if (gMag > maxG) {
      gx *= maxG / gMag;
      gz *= maxG / gMag;
    }
    const cleanCmd = {
      engines: cmd.engines.map(Boolean),
      throttle: Controller.clamp(Number.isFinite(cmd.throttle) ? cmd.throttle : minTh, minTh, 1.0),
      gimbal: [gx, gz],
      fins: [
        Controller.clamp(Number.isFinite(cmd.fins[0]) ? cmd.fins[0] : 0, -1, 1),
        Controller.clamp(Number.isFinite(cmd.fins[1]) ? cmd.fins[1] : 0, -1, 1),
        Controller.clamp(Number.isFinite(cmd.fins[2]) ? cmd.fins[2] : 0, -1, 1)
      ]
    };
    this.lastCmd = cleanCmd;
    return cleanCmd;
  }

  // =========================================================================
  // BOOSTER CONTROLLER
  // =========================================================================
  stepBooster(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH) {
    const pos = s.position;
    const vel = s.velocity;
    const att = s.attitude;
    const t = s.time;
    const T_eng = this.v.engine.thrust;
    const hAim = abort ? 140 : (this.catchComY + 85);
    const tgtXZ = abort
      ? [this.abortTarget.x, this.abortTarget.z]
      : [12 * this.uAlong[0], 12 * this.uAlong[2]];

    // --- PHASE 1: BOOSTER COAST ---
    if (this.phase === 'COAST') {
      const nCons = Math.max(1, this.healthyList().length - 1);
      const T_avail = nCons * T_eng * 0.98;
      const aDragY = Math.max(0, aero.fSite[1] / mass);
      const aBurn = (0.72 * T_avail) / mass - this.g;
      const aEff = Math.max(25, aBurn + 0.25 * aDragY);
      const tLag = this.v.engine.start_delay + this.v.engine.spool;
      const aLag = aDragY - this.g;
      const vyLag = vel[1] + aLag * tLag;
      const dhLag = Math.max(0, -vel[1] * tLag - 0.5 * aLag * tLag * tLag);
      const vyAim = -12;
      const dBrake = vyLag < vyAim ? (vyLag * vyLag - vyAim * vyAim) / (2 * aEff) : 0;

      if ((pos[1] - hAim) <= (dhLag + dBrake) || pos[1] < hAim + 220) {
        this.phase = 'BURN';
        this.phaseStartTime = t;
        this.burnStartTime = t;
        this.activeSet = this.healthyList();
      } else {
        const engines = this.setEngineCommandList([], t);
        const tGo = Math.max(2.5, (pos[1] - hAim) / Math.max(30, -vel[1]));
        const vhDesX = Controller.clamp((tgtXZ[0] - pos[0]) / tGo, -45, 45);
        const vhDesZ = Controller.clamp((tgtXZ[1] - pos[2]) / tGo, -45, 45);
        const ahDesX = (vhDesX - vel[0]) * 0.55;
        const ahDesZ = (vhDesZ - vel[2]) * 0.55;

        const vAirDown = Math.max(25, -s.airspeed[1]);
        const dDiff = Math.max(20, this.v.drag[0] - this.v.drag[1]);
        const sens = 0.5 * aero.rho * aero.vMag * vAirDown * dDiff;
        const fUpX = -0.5 * aero.rho * aero.vMag * s.airspeed[0] * this.v.drag[0];
        const fUpZ = -0.5 * aero.rho * aero.vMag * s.airspeed[2] * this.v.drag[2];

        let leanX = 0, leanZ = 0;
        if (sens > 50000) {
          leanX = -(mass * ahDesX - fUpX) / sens;
          leanZ = -(mass * ahDesZ - fUpZ) / sens;
        }
        const yDes = Controller.clampLean([leanX, 1, leanZ], 0.23);
        const desFrame = Controller.frameFromY(yDes, att);
        const act = this.computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, [0, 0], 'COAST');
        return { engines, throttle: this.v.engine.min_throttle, gimbal: act.gimbal, fins: act.fins };
      }
    }

    // --- PHASE 2: BOOSTER MAIN BURN (13 -> 4 -> 2 engines) ---
    if (this.phase === 'BURN') {
      const burnDur = t - this.burnStartTime;
      const dh = Math.max(12, pos[1] - hAim);
      const vyAim = -11;

      let ayCmd;
      if (vel[1] < vyAim) {
        const aEnergy = (vel[1] * vel[1] - vyAim * vyAim) / (2 * dh);
        const vyProf = -Math.min(260, Math.sqrt(Math.max(0, 2 * 45 * Math.max(0, pos[1] - hAim)) + vyAim * vyAim));
        const aTrack = 1.4 * (vyProf - vel[1]);
        ayCmd = Math.max(aEnergy, aTrack);
      } else {
        ayCmd = 1.4 * (vyAim - vel[1]);
      }
      if (pos[1] < hAim + 60 && vel[1] < -25) {
        ayCmd = Math.max(ayCmd, (vel[1] * vel[1] - 64) / (2 * Math.max(12, pos[1] - (abort ? 55 : this.catchComY + 25))));
      }

      const TyReq = Math.max(0, mass * (ayCmd + this.g) - aero.fSite[1]);
      const TReqEst = TyReq / Math.max(0.75, att.y[1]);

      if (burnDur > 0.85) {
        this.activeSet = this.activeSet.filter(i => !this.dead[i]);
        if (this.activeSet.length > 4) {
          if ((vel[1] > -95 && TReqEst < 0.78 * 4 * T_eng) || (vel[1] > -125 && TReqEst < 0.43 * this.activeSet.length * T_eng)) {
            this.activeSet = this.selectBestEngines(4, s);
          }
        }
        if (this.activeSet.length <= 4 && this.activeSet.length > 2) {
          if ((vel[1] > -26 && TReqEst < 0.76 * 2 * T_eng) || (aboveArms < 85 && vel[1] > -30) || (vel[1] > -38 && TReqEst < 0.43 * this.activeSet.length * T_eng)) {
            this.activeSet = this.selectBestEngines(2, s);
            this.phase = 'APPROACH';
            this.phaseStartTime = t;
            this.ayInt = 0;
          }
        } else if (this.activeSet.length <= 2) {
          this.phase = 'APPROACH';
          this.phaseStartTime = t;
          this.ayInt = 0;
        }
      }

      if (this.phase === 'BURN') {
        const engines = this.setEngineCommandList(this.activeSet, t);
        const nReady = this.countReadyEngines(s);

        const perc = this.percussionState(s);
        const tGo = Math.max(3.0, 2 * dh / Math.max(20, -vel[1] + 10));
        const vhDesX = Controller.clamp((tgtXZ[0] - perc.p[0]) / tGo, -30, 30);
        const vhDesZ = Controller.clamp((tgtXZ[1] - perc.p[2]) / tGo, -30, 30);
        const ahDesX = Controller.clamp((vhDesX - perc.v[0]) * 0.50, -10, 10);
        const ahDesZ = Controller.clamp((vhDesZ - perc.v[2]) * 0.50, -10, 10);

        const aeroSens = 0.5 * aero.rho * aero.vMag * Math.max(15, -s.airspeed[1]) * (this.v.drag[0] - this.v.drag[1]);
        let yDes;
        if (T_act > 1.35 * aeroSens && T_act > 1.0e6) {
          const FReq = [
            mass * ahDesX - aero.fSite[0],
            Math.max(0.5 * mass * this.g, TyReq),
            mass * ahDesZ - aero.fSite[2]
          ];
          const uTDes = Controller.normalize(FReq, [0, 1, 0]);
          const uTBody = this.computeTrimThrustBody(T_act, tauEngOff, aero.tauBody);
          yDes = Controller.clampLean(this.yDesFromThrustDir(uTDes, uTBody, att), 0.25);
        } else if (T_act < 0.65 * aeroSens && aeroSens > 80000) {
          const fUpX = -0.5 * aero.rho * aero.vMag * s.airspeed[0] * this.v.drag[0];
          const fUpZ = -0.5 * aero.rho * aero.vMag * s.airspeed[2] * this.v.drag[2];
          yDes = Controller.clampLean([-(mass * ahDesX - fUpX) / aeroSens, 1, -(mass * ahDesZ - fUpZ) / aeroSens], 0.20);
        } else {
          yDes = [0, 1, 0];
        }

        const throttle = Controller.clamp(TReqEst / (nReady * T_eng), this.v.engine.min_throttle, 1.0);
        const desFrame = Controller.frameFromY(yDes, att);
        const act = this.computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, [0, 0], 'NORMAL');
        return { engines, throttle, gimbal: act.gimbal, fins: act.fins };
      }
    }

    // --- PHASE 3: BOOSTER TERMINAL APPROACH ---
    return this.stepTerminalApproach(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH);
  }

  // =========================================================================
  // SHIP CONTROLLER
  // =========================================================================
  stepShip(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH) {
    const pos = s.position;
    const vel = s.velocity;
    const att = s.attitude;
    const t = s.time;
    const T_eng = this.v.engine.thrust;
    const hAim = abort ? 145 : (this.catchComY + 85);
    const tgtXZ = abort
      ? [this.abortTarget.x, this.abortTarget.z]
      : [12 * this.uAlong[0], 12 * this.uAlong[2]];

    // --- PHASE 1: SHIP BELLY-FLOP COAST ---
    if (this.phase === 'BELLY_COAST') {
      const vy = vel[1];
      const tLag = this.v.engine.start_delay + this.v.engine.spool;
      const dhLag = Math.max(0, -vy * tLag);
      const dhFlip = Math.max(0, -vy * 2.2);
      const vyAfterFlip = Math.min(-12, vy + 22);
      const aBrake2 = Math.max(7.0, (0.75 * 2 * T_eng * 0.98) / mass - this.g);
      const dBrake = Math.max(0, (vyAfterFlip * vyAfterFlip - 100) / (2 * aBrake2));
      const abortBonus = abort ? Math.min(140, 0.4 * Math.hypot(tgtXZ[0] - pos[0], tgtXZ[1] - pos[2])) : 0;
      const dhTrig = dhLag + dhFlip + dBrake + 100 + abortBonus;

      if ((pos[1] - hAim) <= dhTrig || pos[1] < hAim + 430) {
        this.phase = 'FLIP';
        this.phaseStartTime = t;
        this.burnStartTime = t;
        this.activeSet = this.healthyList();
      } else {
        const engines = this.setEngineCommandList([], t);
        const tGo = Math.max(4.0, (pos[1] - hAim) / Math.max(30, -vy));
        const vhDesX = Controller.clamp((tgtXZ[0] - pos[0]) / tGo, -30, 30);
        const vhDesZ = Controller.clamp((tgtXZ[1] - pos[2]) / tGo, -30, 30);
        const ahDesX = Controller.clamp((vhDesX - vel[0]) * 0.55, -3.5, 3.5);
        const ahDesZ = Controller.clamp((vhDesZ - vel[2]) * 0.55, -3.5, 3.5);

        const vAirDown = Math.max(25, -s.airspeed[1]);
        const sens = 0.5 * aero.rho * aero.vMag * vAirDown * 240;
        let tiltX = 0, tiltZ = 0;
        if (sens > 20000) {
          tiltX = (mass * ahDesX) / sens;
          tiltZ = (mass * ahDesZ) / sens;
        }
        const uBellyDes = Controller.clampLean([tiltX, 1, tiltZ], 0.26);
        const xDes = [this.bellySign * uBellyDes[0], this.bellySign * uBellyDes[1], this.bellySign * uBellyDes[2]];

        const aimX = (tgtXZ[0] - pos[0]) - 2.5 * vel[0];
        const aimZ = (tgtXZ[1] - pos[2]) - 2.5 * vel[2];
        let noseH;
        if (Math.hypot(aimX, aimZ) > 12) {
          const n = Math.hypot(aimX, aimZ);
          noseH = [aimX / n, 0, aimZ / n];
        } else {
          const nh = Math.hypot(att.y[0], att.y[2]);
          noseH = nh > 0.1 ? [att.y[0] / nh, 0, att.y[2] / nh] : [1, 0, 0];
        }
        const dotNX = Controller.dot(noseH, xDes);
        const yDes = Controller.normalize([
          noseH[0] - dotNX * xDes[0],
          noseH[1] - dotNX * xDes[1],
          noseH[2] - dotNX * xDes[2]
        ], att.y);
        const zDes = Controller.normalize(Controller.cross(xDes, yDes));
        const desFrame = { x: xDes, y: yDes, z: zDes };

        let preG = [0, 0];
        if ((pos[1] - hAim) < dhTrig + 80) {
          const flipTorqueSite = Controller.cross(att.y, [0, 1, 0]);
          const flipTorqueBody = Controller.siteToBody(flipTorqueSite, att);
          preG = [
            Controller.clamp(flipTorqueBody[2] * 1.5, -0.26, 0.26),
            Controller.clamp(-flipTorqueBody[0] * 1.5, -0.26, 0.26)
          ];
        }

        const act = this.computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, preG, 'COAST');
        return { engines, throttle: this.v.engine.min_throttle, gimbal: act.gimbal, fins: act.fins };
      }
    }

    // --- PHASE 2: SHIP POWERED FLIP ---
    if (this.phase === 'FLIP') {
      const flipDur = t - this.phaseStartTime;
      const engines = this.setEngineCommandList(this.healthyList(), t);
      const nReady = this.countReadyEngines(s);

      let yDes = [0, 1, 0];
      if (att.y[1] > 0.7) {
        const perc = this.percussionState(s);
        const dx = tgtXZ[0] - perc.p[0];
        const dz = tgtXZ[1] - perc.p[2];
        const dH = Math.hypot(dx, dz);
        const vhDesX = dH > 1 ? Controller.clamp(dx * 0.20, -20, 20) : 0;
        const vhDesZ = dH > 1 ? Controller.clamp(dz * 0.20, -20, 20) : 0;
        const ax = Controller.clamp((vhDesX - perc.v[0]) * 0.45, -6, 6);
        const az = Controller.clamp((vhDesZ - perc.v[2]) * 0.45, -6, 6);
        yDes = Controller.clampLean([ax / 15, 1, az / 15], 0.24);
      }

      const desFrame = Controller.frameFromY(yDes, att);
      const flipTorqueSite = Controller.cross(att.y, yDes);
      const flipTorqueBody = Controller.siteToBody(flipTorqueSite, att);
      const preG = [
        Controller.clamp(flipTorqueBody[2] * 3.0, -0.26, 0.26),
        Controller.clamp(-flipTorqueBody[0] * 3.0, -0.26, 0.26)
      ];

      let throttle;
      if (att.y[1] < 0.45) {
        const toTx = tgtXZ[0] - pos[0];
        const toTz = tgtXZ[1] - pos[2];
        const dH = Math.hypot(toTx, toTz) || 1;
        const noseAlign = (att.y[0] * toTx + att.y[2] * toTz) / dH;
        const velToward = (vel[0] * toTx + vel[2] * toTz) / dH;
        if (noseAlign > 0.45 && dH > 35 && velToward < 22) {
          throttle = 0.65;
        } else {
          throttle = this.v.engine.min_throttle;
        }
      } else {
        const dh = Math.max(25, pos[1] - hAim);
        const aNeed = vel[1] < -10 ? (vel[1] * vel[1] - 100) / (2 * dh) : 0;
        const TReq = mass * (Math.max(4, aNeed) + this.g) - aero.fSite[1];
        throttle = Controller.clamp(TReq / (nReady * T_eng * Math.max(0.5, att.y[1])), this.v.engine.min_throttle, 1.0);
      }

      const act = this.computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, preG, 'FLIP');

      const spinMag = Controller.norm(s.spin);
      if ((att.y[1] > 0.90 && spinMag < 0.40 && flipDur > 1.0) || flipDur > 4.5) {
        this.phase = 'SHIP_BRAKE';
        this.phaseStartTime = t;
        this.activeSet = this.healthyList();
      }

      return { engines, throttle, gimbal: act.gimbal, fins: act.fins };
    }

    // --- PHASE 3: SHIP UPRIGHT BRAKING (3/2 engines -> 1 engine) ---
    if (this.phase === 'SHIP_BRAKE') {
      const burnDur = t - this.burnStartTime;
      const dh = Math.max(15, pos[1] - hAim);
      const vyAim = -9;
      let ayCmd;
      if (vel[1] < vyAim) {
        const aEnergy = (vel[1] * vel[1] - vyAim * vyAim) / (2 * dh);
        const vyProf = -Math.min(90, Math.sqrt(Math.max(0, 2 * 13 * Math.max(0, pos[1] - hAim)) + vyAim * vyAim));
        ayCmd = Math.max(aEnergy, 1.35 * (vyProf - vel[1]));
      } else {
        ayCmd = 1.35 * (vyAim - vel[1]);
      }
      if (aboveArms < 95 && vel[1] < -20) {
        ayCmd = Math.max(ayCmd, (vel[1] * vel[1] - 64) / (2 * Math.max(15, aboveArms - 25)));
      }

      const TyReq = Math.max(0, mass * (ayCmd + this.g) - aero.fSite[1]);
      const TReqEst = TyReq / Math.max(0.7, att.y[1]);

      if (burnDur > 0.90) {
        this.activeSet = this.activeSet.filter(i => !this.dead[i]);
        if (this.activeSet.length > 1) {
          const canStepDown = (vel[1] > -15 && TReqEst < 0.74 * T_eng)
            || (vel[1] > -20 && aboveArms > 45 && TReqEst < 0.43 * this.activeSet.length * T_eng)
            || (aboveArms < 60 && vel[1] > -14);
          if (canStepDown) {
            this.activeSet = this.selectBestEngines(1, s, windH > 3 ? aero.fSite : null);
            this.phase = 'APPROACH';
            this.phaseStartTime = t;
            this.ayInt = 0;
          }
        } else {
          this.phase = 'APPROACH';
          this.phaseStartTime = t;
          this.ayInt = 0;
        }
      }

      if (this.phase === 'SHIP_BRAKE') {
        const engines = this.setEngineCommandList(this.activeSet, t);
        const nReady = this.countReadyEngines(s);

        const perc = this.percussionState(s);
        const tGo = Math.max(3.2, 2 * dh / Math.max(15, -vel[1] + 8));
        const vhDesX = Controller.clamp((tgtXZ[0] - perc.p[0]) / tGo, -25, 25);
        const vhDesZ = Controller.clamp((tgtXZ[1] - perc.p[2]) / tGo, -25, 25);
        const ahDesX = Controller.clamp((vhDesX - perc.v[0]) * 0.55, -8, 8);
        const ahDesZ = Controller.clamp((vhDesZ - perc.v[2]) * 0.55, -8, 8);

        const FReq = [
          mass * ahDesX - aero.fSite[0],
          Math.max(0.5 * mass * this.g, TyReq),
          mass * ahDesZ - aero.fSite[2]
        ];
        const uTDes = Controller.normalize(FReq, [0, 1, 0]);
        const uTBody = this.computeTrimThrustBody(T_act, tauEngOff, aero.tauBody);
        const zHint = windH > 3.5 ? [wind[0], 0, wind[2]] : null;
        const yDes = Controller.clampLean(this.yDesFromThrustDir(uTDes, uTBody, att, zHint), 0.30);
        const throttle = Controller.clamp(Controller.norm(FReq) / (nReady * T_eng), this.v.engine.min_throttle, 1.0);
        const desFrame = Controller.frameFromY(yDes, att, zHint);
        const act = this.computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, [0, 0], 'NORMAL');
        return { engines, throttle, gimbal: act.gimbal, fins: act.fins };
      }
    }

    // --- PHASE 4: SHIP TERMINAL APPROACH ---
    return this.stepTerminalApproach(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH);
  }

  // =========================================================================
  // SHARED TERMINAL APPROACH & ABORT SET-DOWN CONTROLLER
  // Center-of-Percussion feedback + phase-margin-safe gains (65+ deg PM!)
  // =========================================================================
  stepTerminalApproach(s, mass, agl, aboveArms, abort, T_act, tauEngOff, aero, wind, windH) {
    const pos = s.position;
    const vel = s.velocity;
    const att = s.attitude;
    const t = s.time;
    const T_eng = this.v.engine.thrust;
    const nomCount = this.isShip ? 1 : 2;
    const perc = this.percussionState(s);

    // --- Engine management: failure recovery, sink arrest, Ship downwind handoff ---
    const aliveActive = this.activeSet.filter(i => !this.dead[i]);

    if (this.handoff) {
      const toReady = this.handoff.to.every(i => ((s.engines[i] && s.engines[i].thrust) || 0) > 50000);
      const toFailed = this.handoff.to.some(i => this.dead[i]) || (t - this.handoff.startTime > 0.82);
      if (toReady) {
        this.activeSet = this.handoff.to.slice();
        this.handoff = null;
        this.lastHandoffTime = t;
      } else if (toFailed) {
        for (const i of this.handoff.to) {
          if (((s.engines[i] && s.engines[i].thrust) || 0) < 50000) this.dead[i] = true;
        }
        this.activeSet = aliveActive.length > 0 ? aliveActive : this.selectBestEngines(nomCount, s);
        this.handoff = null;
        this.lastHandoffTime = t;
      }
    }

    if (!this.handoff && aliveActive.length < nomCount) {
      const replacement = this.selectBestEngines(nomCount, s, this.isShip && windH > 3 ? aero.fSite : null);
      if (aliveActive.length > 0 && replacement.some(i => !aliveActive.includes(i))) {
        this.handoff = { from: aliveActive, to: replacement, startTime: t };
      } else {
        this.activeSet = replacement;
      }
    }

    let boostSet = null;
    const dVertRem = abort ? agl : aboveArms;
    if (!this.handoff && vel[1] < -12) {
      if (!this.isShip && vel[1] < -28 && dVertRem < 65) {
        boostSet = this.selectBestEngines(4, s);
      } else if (this.isShip && vel[1] < -17 && (vel[1] * vel[1] / (2 * 2.8)) > Math.max(5, dVertRem - 8)) {
        boostSet = this.selectBestEngines(2, s);
      }
    }

    // Ship bumpless downwind engine handoff when strong wind/gust hits
    if (this.isShip && !this.handoff && !boostSet && windH > 5.5 && (t - this.lastHandoffTime) > 1.5 && (abort ? agl > 3 : aboveArms > 1.6)) {
      const curIdx = aliveActive[0];
      const fAeroMag = Math.hypot(aero.fSite[0], aero.fSite[2]);
      if (curIdx != null && fAeroMag > 8000) {
        const scoreOf = (idx) => {
          const e = this.v.engines[idx];
          const rSite = Controller.bodyToSite([e[0], 0, e[1]], att);
          return rSite[0] * aero.fSite[0] + rSite[2] * aero.fSite[2];
        };
        const curScore = scoreOf(curIdx);
        let bestIdx = curIdx;
        let bestScore = curScore;
        for (const i of this.healthyList()) {
          const sc = scoreOf(i);
          if (sc > bestScore) {
            bestScore = sc;
            bestIdx = i;
          }
        }
        if (bestIdx !== curIdx && (bestScore - curScore) > 0.35 * fAeroMag) {
          this.handoff = { from: [curIdx], to: [bestIdx], startTime: t };
        }
      }
    }

    let cmdList;
    if (boostSet) {
      cmdList = boostSet;
    } else if (this.handoff) {
      cmdList = Array.from(new Set([...this.handoff.from, ...this.handoff.to]));
    } else {
      cmdList = this.activeSet;
    }

    if (abort && agl <= 0.15 && Math.abs(vel[1]) < 1.5) {
      const engines = this.setEngineCommandList([], t);
      return { engines, throttle: this.v.engine.min_throttle, gimbal: [0, 0], fins: [0, 0, 0] };
    }

    const engines = this.setEngineCommandList(cmdList, t);
    const nReady = this.countReadyEngines(s);

    // --- Horizontal & vertical reference computation ---
    let pinTargetX, pinTargetZ, vffX = 0, vffZ = 0;
    let vyDes, ayFF = 0;
    let maxLean;
    let kpH, kdH, aBrakeH, vCapH;

    const pinPosX = pos[0] + this.lPin * att.y[0];
    const pinPosZ = pos[2] + this.lPin * att.y[2];
    const vPercH = Math.hypot(perc.v[0], perc.v[2]);

    if (abort) {
      pinTargetX = this.abortTarget.x;
      pinTargetZ = this.abortTarget.z;
      const dH = Math.hypot(pinTargetX - perc.p[0], pinTargetZ - perc.p[2]);

      if (dH > 32) {
        const aglRef = Controller.clamp(0.42 * dH + 45, 55, 130);
        vyDes = Controller.clamp((aglRef - agl) * 0.45, -14, 10);
        maxLean = 0.34;
        kpH = 0.12;
        kdH = 0.56;
        aBrakeH = 1.6;
        vCapH = 30;
      } else {
        if (agl > 18) {
          vyDes = -Controller.clamp(Math.sqrt(2 * 0.42 * (agl - 10)) + 2.4, 2.8, 15);
        } else {
          vyDes = -Controller.clamp(2.2 + 0.14 * agl, 2.2, 4.8);
        }
        maxLean = agl > 25 ? 0.20 : (agl > 8 ? 0.12 + 0.08 * (agl - 8) / 17 : 0.12);
        kpH = this.isShip ? 0.11 : 0.085;
        kdH = this.isShip ? 0.58 : 0.52;
        aBrakeH = 0.8;
        vCapH = 10;
      }
    } else {
      // --- NORMAL TOWER CATCH ---
      const ref = this.catchHorizontalRef(s, aboveArms);
      pinTargetX = ref.tx;
      pinTargetZ = ref.tz;
      vffX = ref.vffX;
      vffZ = ref.vffZ;

      const pinErrToCatch = Math.hypot(pinPosX, pinPosZ);
      const alongPos = perc.p[0] * this.uAlong[0] + perc.p[2] * this.uAlong[2];

      // Smooth vertical descent profile reaching -2.0 m/s at catch
      if (aboveArms > 18) {
        const sVal = Math.max(0, 2 * 0.38 * (aboveArms - 10));
        vyDes = -Controller.clamp(Math.sqrt(sVal) + 2.0, 2.5, 13.0);
        ayFF = sVal > 1 ? 0.38 * (Math.abs(vyDes) / Math.sqrt(sVal)) : 0;
      } else {
        vyDes = -Controller.clamp(2.0 + 0.15 * Math.max(0, aboveArms), 2.0, 4.7);
        ayFF = 0.15 * Math.abs(vyDes);
      }

      // Alignment Gate: pause gently around 15m if not yet aligned cleanly over [0, 0]
      const alignedForFinal = (pinErrToCatch < 1.8 && vPercH < 1.3 && alongPos > -1.5);
      if (aboveArms < 22 && aboveArms > 3.5 && !alignedForFinal && (s.fuel == null || s.fuel > 3500)) {
        vyDes = Controller.clamp(0.30 * (15 - aboveArms), -0.4, 2.0);
        ayFF = 0;
      }

      // If arms are not yet closed right before catch, slow descent gently
      const armsOpen = Array.isArray(s.arms)
        ? Math.max(...s.arms.map(a => Math.abs(a)))
        : Math.abs(s.arms || 0);
      if (aboveArms < 2.8 && aboveArms > 0.1 && armsOpen > this.v.catch.arms * 1.08 && (s.fuel == null || s.fuel > 2500)) {
        vyDes = Math.max(vyDes, -0.45);
        ayFF = 0;
      }

      // Tighten lean limit cleanly below catch.lean (0.0698 rad = 4.00 deg)
      const finalMaxLean = this.v.catch.lean * 0.83; // 0.058 rad (3.32 deg)
      if (aboveArms <= 5.0) {
        maxLean = finalMaxLean;
      } else if (aboveArms <= 11.0 && alignedForFinal) {
        maxLean = finalMaxLean + (0.14 - finalMaxLean) * (aboveArms - 5.0) / 6.0;
      } else if (aboveArms > 30) {
        maxLean = this.isShip ? 0.20 : 0.18;
      } else {
        maxLean = alignedForFinal ? 0.14 : (this.isShip ? 0.17 : 0.16);
      }

      // Phase-margin-safe gains accounting for attitude + gimbal slew dynamics (65+ deg PM!)
      if (this.isShip) {
        kpH = 0.11;
        kdH = 0.58;
      } else {
        kpH = 0.085;
        kdH = 0.52;
      }

      if (aboveArms > 35) {
        aBrakeH = this.isShip ? 0.85 : 0.70;
        vCapH = this.isShip ? 6.0 : 5.5;
      } else {
        aBrakeH = 0.45;
        vCapH = 3.5;
      }
    }

    // --- Vertical acceleration & integral trim ---
    const vyErr = vyDes - vel[1];
    if (att.y[1] > 0.85 && Math.abs(vyErr) < 6) {
      this.ayInt = Controller.clamp(this.ayInt + 0.35 * vyErr * this.dt, -1.5, 1.5);
    }
    const ayCmd = Controller.clamp(1.75 * vyErr + ayFF + this.ayInt, -4.5, 12.0);
    const TyReq = Math.max(0.25 * mass * this.g, mass * (ayCmd + this.g) - aero.fSite[1]);

    // --- Ship roll alignment: face low-drag z-axis into steady wind while above arms ---
    let zHint = null;
    if (this.isShip && windH > 3.5 && (abort ? agl > 12 : aboveArms > 10)) {
      zHint = [wind[0], 0, wind[2]];
    }

    // --- Exact equilibrium lean & percussion-point target ---
    const T_est = T_act > 200000 ? T_act : Math.max(TyReq, mass * this.g);
    const uTBody = this.computeTrimThrustBody(T_est, tauEngOff, aero.tauBody);
    const uTEq = Controller.normalize([-aero.fSite[0], TyReq, -aero.fSite[2]], [0, 1, 0]);
    const yEq = Controller.clampLean(this.yDesFromThrustDir(uTEq, uTBody, att, zHint), maxLean);

    // Offset percussion target so PINS sit dead-center on [0, 0] in steady wind & 1-engine trim
    const pinCompLen = abort ? 0 : (this.lPin - this.lPerc);
    const percTargetX = pinTargetX - pinCompLen * yEq[0];
    const percTargetZ = pinTargetZ - pinCompLen * yEq[2];

    const ex = percTargetX - perc.p[0];
    const ez = percTargetZ - perc.p[2];
    const dErr = Math.hypot(ex, ez);

    // Unified smooth linear-PD + sqrt-braking velocity command on percussion point
    const vLin = (kpH / kdH) * dErr;
    const vSqrt = Math.sqrt(2 * aBrakeH * dErr);
    const vDesMag = Math.min(vCapH, vLin, vSqrt);
    let vxDes = (dErr > 1e-4 ? (ex / dErr) * vDesMag : 0) + vffX;
    let vzDes = (dErr > 1e-4 ? (ez / dErr) * vDesMag : 0) + vffZ;

    // Hard tower-side approach speed guard (catch mode only)
    if (!abort) {
      const alongPos = perc.p[0] * this.uAlong[0] + perc.p[2] * this.uAlong[2];
      const alongDes = vxDes * this.uAlong[0] + vzDes * this.uAlong[2];
      const acrossDes = vxDes * this.uAcross[0] + vzDes * this.uAcross[2];
      const vSafeTowardTower = Math.sqrt(2 * 0.40 * Math.max(0, alongPos + 0.5));
      let alongClamped = alongDes;
      if (alongDes < -vSafeTowardTower) {
        alongClamped = -vSafeTowardTower;
      }
      if (alongPos < -1.5 && alongClamped < 0.8) {
        alongClamped = Math.min(2.2, 0.5 * (-alongPos));
      }
      vxDes = alongClamped * this.uAlong[0] + acrossDes * this.uAcross[0];
      vzDes = alongClamped * this.uAlong[2] + acrossDes * this.uAcross[2];
    }

    const ahCmdX = kdH * (vxDes - perc.v[0]);
    const ahCmdZ = kdH * (vzDes - perc.v[2]);

    const FReq = [
      mass * ahCmdX - aero.fSite[0],
      TyReq,
      mass * ahCmdZ - aero.fSite[2]
    ];
    const uTDes = Controller.normalize(FReq, [0, 1, 0]);
    const yDes = Controller.clampLean(this.yDesFromThrustDir(uTDes, uTBody, att, zHint), maxLean);

    const TReq = TyReq / Math.max(0.55, att.y[1]);
    const throttle = Controller.clamp(TReq / (nReady * T_eng), this.v.engine.min_throttle, 1.0);

    const desFrame = Controller.frameFromY(yDes, att, zHint);
    const act = this.computeActuators(s, desFrame, aero, mass, T_act, tauEngOff, [0, 0], 'NORMAL');
    return { engines, throttle, gimbal: act.gimbal, fins: act.fins };
  }
}
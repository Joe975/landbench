export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.N = vehicle.engines.length;
    this.E = vehicle.engine;

    this.allMask = (1 << this.N) - 1;
    this.sinGim = Math.sin(this.E.gimbal);
    this.gimRate = this.E.gimbal_rate;

    // All engine subsets, grouped by number of engines and sorted by offset sum magnitude.
    this.combos = [];
    for (let k = 0; k <= this.N; k++) this.combos.push([]);

    const gen = (i, mask, count, sx, sz) => {
      if (i === this.N) {
        if (count > 0) {
          this.combos[count].push({
            mask,
            sx,
            sz,
            offMag: Math.hypot(sx, sz)
          });
        }
        return;
      }

      gen(i + 1, mask, count, sx, sz);
      gen(
        i + 1,
        mask | (1 << i),
        count + 1,
        sx + this.v.engines[i][0],
        sz + this.v.engines[i][1]
      );
    };

    gen(0, 0, 0, 0, 0);

    for (let k = 1; k <= this.N; k++) {
      this.combos[k].sort((a, b) => a.offMag - b.offMag);
    }

    this.last = {
      engines: new Array(this.N).fill(false),
      throttle: this.E.min_throttle,
      gimbal: [0, 0],
      fins: [0, 0, 0]
    };

    this.engineMask = 0;
    this.deadMask = 0;
    this.engineOnTime = new Array(this.N).fill(0);

    this.throttle = this.E.min_throttle;
    this.gimbal = [0, 0];

    this.lastTime = 0;
    this.abortDecision = false;
    this.caught = false;

    this.open2 = normalize2([this.v.open_side[0], this.v.open_side[2]]);
    this.across2 = normalize2([-this.open2[1], this.open2[0]]);
  }

  step(sensors) {
    try {
      return this._step(sensors);
    } catch (e) {
      return this.last;
    }
  }

  _step(sensors) {
    const v = this.v;
    const E = this.E;
    const N = this.N;
    const g = 9.81;

    let dt = 0.02;
    if (isNum(sensors.time)) {
      if (this.lastTime > 0) dt = clamp(sensors.time - this.lastTime, 0.002, 0.25);
      this.lastTime = sensors.time;
    }

    const pos = safeVec(sensors.position, [0, 0, 0]);
    const vel = safeVec(sensors.velocity, [0, 0, 0]);
    const spin = safeVec(sensors.spin, [0, 0, 0]);
    const air = safeVec(sensors.airspeed, vel);

    let attX = normalize(safeVec(sensors.attitude && sensors.attitude.x, [1, 0, 0]));
    let attY = normalize(safeVec(sensors.attitude && sensors.attitude.y, [0, 1, 0]));
    let attZ = normalize(safeVec(sensors.attitude && sensors.attitude.z, [0, 0, 1]));

    // Keep attitude triad orthonormal enough for control math.
    attZ = normalize(cross(attX, attY));
    attX = normalize(cross(attY, attZ));

    let fuel = isNum(sensors.fuel) ? sensors.fuel : v.full_fuel;
    if (!isNum(fuel) || fuel < 0) fuel = 0;

    let mass = isNum(sensors.mass) ? sensors.mass : (v.dry + Math.max(0, fuel));
    if (!isNum(mass) || mass < 1000) mass = v.dry + v.full_fuel;

    const enginesActual = Array.isArray(sensors.engines) ? sensors.engines : [];

    // Engine failure detection.
    for (let i = 0; i < N; i++) {
      if (this.last.engines[i]) this.engineOnTime[i] += dt;
      else this.engineOnTime[i] = 0;

      if ((this.deadMask & (1 << i)) === 0 && this.engineOnTime[i] > 0.95) {
        const onFlag = enginesActual[i] && enginesActual[i].on;
        const thrust = enginesActual[i] && isNum(enginesActual[i].thrust)
          ? enginesActual[i].thrust
          : 0;

        if (onFlag && thrust < 0.12 * E.thrust) {
          this.deadMask |= (1 << i);
        }
      }
    }

    if (sensors.tower_go === false) this.abortDecision = true;

    let normal = !this.abortDecision && !this.caught;

    const spinBody = [dot(spin, attX), dot(spin, attY), dot(spin, attZ)];

    const pinOffset = v.pins - v.com;
    const spinCrossY = cross(spin, attY);

    const pinX = pos[0] + pinOffset * attY[0];
    const pinY = pos[1] + pinOffset * attY[1];
    const pinZ = pos[2] + pinOffset * attY[2];

    const pinVelX = vel[0] + spinCrossY[0];
    const pinVelY = vel[1] + spinCrossY[1];
    const pinVelZ = vel[2] + spinCrossY[2];

    const bottomY = pos[1] - v.com * attY[1];

    let h;
    if (normal) {
      if (isNum(sensors.above_arms)) h = Math.max(0, sensors.above_arms);
      else h = Math.max(0, v.catch_height - pinY);
    } else {
      h = Math.max(0, bottomY);
    }

    // If we are at the arms, decide caught or too late.
    if (normal && isNum(sensors.above_arms) && sensors.above_arms <= 0.08) {
      if (this.withinCatchLimits(pinX, pinZ, pinVelY, pinVelX, pinVelZ, attY)) {
        this.caught = true;
      } else {
        this.abortDecision = true;
        normal = false;
      }
    }

    if (this.caught) {
      this.last = {
        engines: new Array(N).fill(false),
        throttle: E.min_throttle,
        gimbal: [0, 0],
        fins: [0, 0, 0]
      };
      this.engineMask = 0;
      return this.last;
    }

    // ------------------------------------------------------------------
    // Aerodynamic force and torque.
    // ------------------------------------------------------------------
    const airMag = norm(air);
    const rho = Math.min(1.225, 1.3 * Math.exp(-Math.max(0, pos[1]) / 7500));
    const qFin = Math.min(0.5 * rho * airMag * airMag, 60000);
    const qForce = 0.5 * rho * airMag;

    const airBody = [dot(air, attX), dot(air, attY), dot(air, attZ)];

    const dragBody = [
      -qForce * airBody[0] * v.drag[0],
      -qForce * airBody[1] * v.drag[1],
      -qForce * airBody[2] * v.drag[2]
    ];

    const dragSite = [
      dragBody[0] * attX[0] + dragBody[1] * attY[0] + dragBody[2] * attZ[0],
      dragBody[0] * attX[1] + dragBody[1] * attY[1] + dragBody[2] * attZ[1],
      dragBody[0] * attX[2] + dragBody[1] * attY[2] + dragBody[2] * attZ[2]
    ];

    const aeroAcc = [
      clamp(dragSite[0] / mass, -60, 60),
      clamp(dragSite[1] / mass, -60, 60),
      clamp(dragSite[2] / mass, -60, 60)
    ];

    const tauAir = [v.pressure_centre * dragBody[2], 0, -v.pressure_centre * dragBody[0]];

    // ------------------------------------------------------------------
    // Engine capability.
    // ------------------------------------------------------------------
    const liveMask = this.allMask & ~this.deadMask;
    const liveCount = popcount(liveMask);

    let maxEngineAcc = 0;
    if (liveCount > 0 && fuel > 1) maxEngineAcc = liveCount * E.thrust / mass;
    if (!isNum(maxEngineAcc) || maxEngineAcc < 0) maxEngineAcc = 0;

    // ------------------------------------------------------------------
    // Time-to-go and vertical speed guidance.
    // ------------------------------------------------------------------
    const vDown = -vel[1];

    let targetSink;
    if (normal) {
      targetSink = clamp(3.25 + h * 0.0007, 3.25, 5.0);
    } else {
      targetSink = clamp(3.5 + h * 0.00025, 3.5, 4.8);
    }

    let T_h;
    if (h > 1.0) {
      T_h = h / Math.max(1.0, Math.abs(vDown) + targetSink);
    } else {
      T_h = Math.sqrt(Math.max(2.0 * h, 1.0) / g);
    }
    T_h = clamp(T_h, 0.7, 15.0);

    const maxNetUp = Math.max(0, maxEngineAcc - g);
    const safeH = Math.max(0, h - 1.2 * Math.max(0, vDown) - 5);
    const safeSpeed = Math.sqrt(targetSink * targetSink + 2 * maxNetUp * safeH);

    let aNetY;
    if (vDown < 0) {
      aNetY = -0.35 * g;
    } else if (vDown > safeSpeed + 1.0) {
      aNetY = maxNetUp;
    } else {
      aNetY = (vDown - targetSink) / T_h;
    }
    aNetY = clamp(aNetY, -0.95 * g, maxNetUp);

    const T_go = clamp(T_h * 0.65, 1.2, 8.0);

    // Internal abort if the predicted catch point is clearly impossible/dangerous.
    if (normal && h < 170) {
      const Tpred = clamp(T_h, 0.1, 4.0);
      const predX = pinX + pinVelX * Tpred;
      const predZ = pinZ + pinVelZ * Tpred;
      const predY = bottomY + vel[1] * Tpred;

      const alongOpen = predX * this.open2[0] + predZ * this.open2[1];
      const acrossOpen = predX * this.across2[0] + predZ * this.across2[1];

      if (
        alongOpen < -9.0 ||
        Math.abs(acrossOpen) > 24.0 ||
        this.predictedCollidesSolid(predX, predZ, predY)
      ) {
        this.abortDecision = true;
        normal = false;
        h = Math.max(0, bottomY);
      }
    }

    if (!normal) {
      // Abort guidance uses a lower sink target.
      targetSink = clamp(3.5 + h * 0.00025, 3.5, 4.8);
    }

    // ------------------------------------------------------------------
    // Lateral guidance.
    // ------------------------------------------------------------------
    let targetX, targetZ;

    if (normal) {
      const targetAlong = clamp(0.015 * h, 0, 12);
      targetX = this.open2[0] * targetAlong;
      targetZ = this.open2[1] * targetAlong;
    } else {
      const abortTarget = this.pickAbortTarget(pinX, pinZ, pinVelX, pinVelZ, h);
      targetX = abortTarget[0];
      targetZ = abortTarget[1];
    }

    let leanLimit;
    if (normal) {
      leanLimit = clamp(0.055 + h * 0.00045, 0.055, 0.55);
    } else {
      leanLimit = 0.18;
    }

    let latCap = maxEngineAcc * Math.sin(leanLimit + E.gimbal) * 0.8 + 1.0;
    latCap = clamp(latCap, 1.0, 35.0);

    const errX = targetX - pinX;
    const errZ = targetZ - pinZ;

    const vLimit = clamp(latCap * T_go, 2, 20);

    const vDesX = clamp(errX / T_go, -vLimit, vLimit);
    const vDesZ = clamp(errZ / T_go, -vLimit, vLimit);

    let latNetX = 1.8 * (vDesX - pinVelX) + 0.04 * errX;
    let latNetZ = 1.8 * (vDesZ - pinVelZ) + 0.04 * errZ;

    // Open-side guard: do not approach the catch point from behind the tower.
    if (normal) {
      const alongOpen = pinX * this.open2[0] + pinZ * this.open2[1];
      if (alongOpen < -2.5) {
        const push = clamp((-3.0 - alongOpen) * 2.2, 0, 14);
        latNetX += push * this.open2[0];
        latNetZ += push * this.open2[1];
      }
    }

    const avoid = this.avoidanceAccel(
      pinX, pinZ, bottomY, pinVelX, pinVelZ, T_go, normal
    );
    latNetX += avoid[0];
    latNetZ += avoid[1];

    latNetX = clamp(latNetX, -latCap, latCap);
    latNetZ = clamp(latNetZ, -latCap, latCap);

    // ------------------------------------------------------------------
    // Desired engine acceleration vector, site axes.
    // ------------------------------------------------------------------
    const engineAccSite = [
      latNetX - aeroAcc[0],
      aNetY + g - aeroAcc[1],
      latNetZ - aeroAcc[2]
    ];

    let T_req_acc = norm(engineAccSite);
    if (!isNum(T_req_acc) || T_req_acc < 0.1) T_req_acc = 0.1;

    // Compensate a little for engine startup/spooling if actual thrust lags.
    let actualThrust = 0;
    for (let i = 0; i < N; i++) {
      if (enginesActual[i] && isNum(enginesActual[i].thrust)) {
        actualThrust += enginesActual[i].thrust;
      }
    }

    const requiredThrust = mass * T_req_acc;
    if (actualThrust < requiredThrust * 0.72 && T_req_acc > 0.35 * g) {
      T_req_acc *= 1.18;
    }

    // ------------------------------------------------------------------
    // Desired attitude and attitude torque.
    // ------------------------------------------------------------------
    let dirY = [
      engineAccSite[0],
      Math.max(engineAccSite[1], 2.0),
      engineAccSite[2]
    ];

    const desiredY = limitTilt(dirY, leanLimit);
    const desiredAxes = this.makeDesiredAxes(attX, attY, attZ, desiredY);

    const tauAtt = this.attitudeTorque(
      attX, attY, attZ, spinBody, mass, desiredAxes, T_go
    );

    const tauEff = [
      tauAtt[0] - tauAir[0],
      tauAtt[1] - tauAir[1],
      tauAtt[2] - tauAir[2]
    ];

    for (let i = 0; i < 3; i++) {
      if (!isNum(tauEff[i])) tauEff[i] = 0;
    }

    // ------------------------------------------------------------------
    // Engine subset selection.
    // ------------------------------------------------------------------
    const reserveFuel = Math.min(2500, 0.06 * v.full_fuel);
    const fuelAvail = Math.max(0, fuel - reserveFuel);

    const selected = this.selectEngineMask({
      T_req_acc,
      tauEff,
      qFin,
      fuelAvail,
      fuelHorizon: clamp(T_h, 3.0, 12.0),
      mass,
      normal,
      h,
      targetSink,
      vDown
    });

    let throttleTarget = E.min_throttle;
    if (selected.count > 0) {
      throttleTarget = clamp(selected.throttleTarget, E.min_throttle, 1.0);

      if (
        actualThrust < requiredThrust * 0.72 &&
        normal &&
        h < 700
      ) {
        throttleTarget = clamp(throttleTarget * 1.12, E.min_throttle, 1.0);
      }

      this.throttle = clamp(this.throttle + 0.38 * (throttleTarget - this.throttle), E.min_throttle, 1.0);
    } else {
      this.throttle = E.min_throttle;
    }

    this.engineMask = selected.mask;

    const perEngine = this.throttle * E.thrust;
    const Tnom = selected.count * perEngine;

    // ------------------------------------------------------------------
    // Gimbal targets: torque plus residual lateral engine force.
    // ------------------------------------------------------------------
    let gxSin = 0;
    let gzSin = 0;

    if (selected.count > 0 && Tnom > 1000) {
      const offX = -perEngine * selected.sz;
      const offZ = perEngine * selected.sx;
      const denom = Math.max(1, Tnom * v.com);

      let gxAtt = (tauEff[2] - offZ) / denom;
      let gzAtt = (offX - tauEff[0]) / denom;

      gxAtt = clamp(gxAtt, -this.sinGim, this.sinGim);
      gzAtt = clamp(gzAtt, -this.sinGim, this.sinGim);

      let u = engineAccSite;
      if (norm(u) < 1.0) u = [0, 1, 0];
      else u = normalize(u);

      const nxLat = clamp(dot(u, desiredAxes.x), -this.sinGim, this.sinGim);
      const nzLat = clamp(dot(u, desiredAxes.z), -this.sinGim, this.sinGim);

      gxSin = clamp(0.80 * gxAtt + 0.20 * nxLat, -this.sinGim, this.sinGim);
      gzSin = clamp(0.80 * gzAtt + 0.20 * nzLat, -this.sinGim, this.sinGim);
    }

    const gxDes = Math.asin(clamp(gxSin, -1, 1));
    const gzDes = Math.asin(clamp(gzSin, -1, 1));

    const gimStep = this.gimRate * dt;
    this.gimbal[0] = moveToward(this.gimbal[0], gxDes, gimStep);
    this.gimbal[1] = moveToward(this.gimbal[1], gzDes, gimStep);

    const sinGx = Math.sin(this.gimbal[0]);
    const sinGz = Math.sin(this.gimbal[1]);

    const tauGimbalX = -Tnom * v.com * sinGz;
    const tauGimbalZ = Tnom * v.com * sinGx;

    const offXFinal = -perEngine * selected.sz;
    const offZFinal = perEngine * selected.sx;

    const residualX = tauEff[0] - offXFinal - tauGimbalX;
    const residualZ = tauEff[2] - offZFinal - tauGimbalZ;
    const residualY = tauEff[1];

    const finCapXZ = Math.max(1e6, qFin * v.fins);
    const finCapY = Math.max(1e6, 0.3 * qFin * v.fins + 0.05 * Tnom);

    let finX = clamp(residualX / finCapXZ, -1, 1);
    let finY = clamp(residualY / finCapY, -1, 1);
    let finZ = clamp(residualZ / finCapXZ, -1, 1);

    if (!isNum(finX)) finX = 0;
    if (!isNum(finY)) finY = 0;
    if (!isNum(finZ)) finZ = 0;

    const out = {
      engines: new Array(N).fill(false),
      throttle: clamp(this.throttle, E.min_throttle, 1.0),
      gimbal: [clamp(this.gimbal[0], -E.gimbal, E.gimbal), clamp(this.gimbal[1], -E.gimbal, E.gimbal)],
      fins: [finX, finY, finZ]
    };

    for (let i = 0; i < N; i++) {
      out.engines[i] = ((selected.mask & (1 << i)) !== 0);
    }

    this.last = out;
    return out;
  }

  selectEngineMask(params) {
    const {
      T_req_acc,
      tauEff,
      qFin,
      fuelAvail,
      fuelHorizon,
      mass,
      normal,
      h,
      targetSink,
      vDown
    } = params;

    const N = this.N;
    const E = this.E;
    const v = this.v;

    const liveMask = this.allMask & ~this.deadMask;
    const liveCount = popcount(liveMask);

    const finCap = Math.max(1e6, qFin * v.fins);
    const torqueDemand = Math.hypot(tauEff[0], tauEff[2]);

    let best = {
      mask: 0,
      count: 0,
      sx: 0,
      sz: 0,
      throttleTarget: E.min_throttle,
      score: 1e18
    };

    const g = 9.81;

    const evaluateMask = (k, mask, sx, sz) => {
      if (k === 0) mask = 0;

      if (mask & this.deadMask) return;
      if ((mask & ~liveMask) !== 0) return;

      let maxA = k * E.thrust / Math.max(1, mass);
      let th = E.min_throttle;

      let infeasibleFuel = false;

      if (k > 0) {
        let thRequired = T_req_acc / Math.max(1e-6, maxA);
        if (!isNum(thRequired)) thRequired = E.min_throttle;

        let thFuel = fuelAvail / (k * E.exhaust * Math.max(1.0, fuelHorizon));
        if (!isNum(thFuel)) thFuel = 1.0;

        if (thFuel < E.min_throttle) {
          infeasibleFuel = true;
          th = E.min_throttle;
        } else {
          th = clamp(Math.min(thRequired, Math.max(E.min_throttle, thFuel)), E.min_throttle, 1.0);
        }
      }

      let A_act = k > 0 ? maxA * th : 0.0;
      let Tnom = k * perEngineThrust(k, th);

      let score = 0;

      const req = Math.max(0.75, T_req_acc);
      const deficit = Math.max(0, req - A_act);
      const excess = Math.max(0, A_act - req);

      score += (deficit / req) * 4.5;
      score += (excess / req) * 1.05;

      // Torque residual after engine offset and gimbal.
      let residualTorque;
      if (k > 0 && Tnom > 1000) {
        const perEngine = th * E.thrust;
        const offX = -perEngine * sz;
        const offZ = perEngine * sx;
        const denom = Math.max(1, Tnom * v.com);

        let gxSin = clamp((tauEff[2] - offZ) / denom, -this.sinGim, this.sinGim);
        let gzSin = clamp((offX - tauEff[0]) / denom, -this.sinGim, this.sinGim);

        const tauGimX = -Tnom * v.com * gzSin;
        const tauGimZ = Tnom * v.com * gxSin;

        residualTorque = Math.hypot(
          tauEff[0] - offX - tauGimX,
          tauEff[2] - offZ - tauGimZ
        );
      } else {
        residualTorque = torqueDemand;
      }

      score += Math.min(8.0, residualTorque / finCap) * 2.0;

      // Fuel.
      if (k > 0) {
        const projected = k * th * E.exhaust * Math.max(1.0, fuelHorizon);

        if (infeasibleFuel) {
          score += 5.0 + Math.min(4.0, (1.0 - thFuelSafe(th)) * 3.0);
        } else if (projected > fuelAvail) {
          score += Math.min(8.0, (projected - fuelAvail) / Math.max(1000, fuelAvail) * 2.5);
        }

        score += k * 0.025;
      } else {
        // Engine-off preference when genuinely not needed.
        if (
          T_req_acc < 0.95 * g &&
          torqueDemand <= finCap * 1.8 &&
          (
            normal
              ? (h > 700 || vDown < targetSink + 1.0)
              : true
          )
        ) {
          score -= 3.25;
        } else {
          score -= 0.2;
        }

        if (fuelAvail < 2500) score -= 2.5;
      }

      // Hysteresis and engine-startup penalties.
      const old = this.engineMask;
      const newOn = popcount(mask & ~old);
      const newOff = popcount(old & ~mask);

      if (mask === old) {
        score -= 1.05;
      } else {
        if ((mask & old) === mask) score -= 0.75; // no new engines
        score += 0.28 * newOn + 0.10 * newOff;
      }

      if (score < best.score) {
        best.score = score;
        best.mask = mask;
        best.count = k;
        best.sx = sx;
        best.sz = sz;
        best.throttleTarget = th;
      }
    };

    evaluateMask(0, 0, 0, 0);

    for (let k = 1; k <= liveCount; k++) {
      if (this.combos[k].length === 0) continue;

      let evaluated = 0;

      // Include the current mask if it is a valid subset for this k.
      const cur = this.engineMask;
      if (popcount(cur) === k && (cur & ~this.deadMask) === cur) {
        const off = this.offsetForMask(cur);
        evaluateMask(k, cur, off.sx, off.sz);
        evaluated++;
      }

      // Evaluate low-offset live combinations first.
      const limit = 18;
      const arr = this.combos[k];

      for (let idx = 0; idx < arr.length && evaluated < limit; idx++) {
        const c = arr[idx];
        if (c.mask & this.deadMask) continue;
        if (c.mask === cur) continue;

        evaluateMask(k, c.mask, c.sx, c.sz);
        evaluated++;
      }

      // Fallback for heavily damaged engines: find any live combination.
      if (evaluated === 0) {
        for (let idx = 0; idx < arr.length; idx++) {
          const c = arr[idx];
          if ((c.mask & this.deadMask) === 0) {
            evaluateMask(k, c.mask, c.sx, c.sz);
            break;
          }
        }
      }
    }

    delete best.score;
    return best;
  }

  offsetForMask(mask) {
    let sx = 0, sz = 0;
    for (let i = 0; i < this.N; i++) {
      if (mask & (1 << i)) {
        sx += this.v.engines[i][0];
        sz += this.v.engines[i][1];
      }
    }
    return { sx, sz };
  }

  withinCatchLimits(x, z, vy, vx, vz, attY) {
    const c = this.v.catch || { along: 3.5, across: 2, sink: 4, drift: 1.8, lean: 0.0698 };

    const along = x * this.open2[0] + z * this.open2[1];
    const across = x * this.across2[0] + z * this.across2[1];

    const sink = Math.max(0, -vy);
    const drift = Math.hypot(vx, vz);
    const lean = Math.acos(clamp(attY[1], -1, 1));

    return (
      Math.abs(along) <= c.along + 0.35 &&
      Math.abs(across) <= c.across + 0.35 &&
      sink <= c.sink + 0.75 &&
      drift <= c.drift + 0.70 &&
      lean <= c.lean + 0.045
    );
  }

  makeDesiredAxes(attX, attY, attZ, desiredY) {
    const y = normalize(desiredY);

    const proj = (vec) => {
      const d = dot(vec, y);
      return [vec[0] - d * y[0], vec[1] - d * y[1], vec[2] - d * y[2]];
    };

    let px = proj(attX);
    let pz = proj(attZ);

    const nx = norm(px);
    const nz = norm(pz);

    let x, z;

    if (nx >= nz && nx > 1e-3) {
      x = normalize(px);
      z = cross(x, y);
    } else if (nz > 1e-3) {
      z = normalize(pz);
      x = cross(y, z);
    } else {
      const ref = Math.abs(y[1]) > 0.92 ? [1, 0, 0] : [0, 1, 0];
      x = normalize(proj(ref));
      z = cross(x, y);
    }

    x = normalize(x);
    z = normalize(cross(x, y));

    return { x, y, z };
  }

  attitudeTorque(attX, attY, attZ, spinBody, mass, desired, T_go) {
    const R00 = dot(attX, desired.x), R01 = dot(attY, desired.x), R02 = dot(attZ, desired.x);
    const R10 = dot(attX, desired.y), R11 = dot(attY, desired.y), R12 = dot(attZ, desired.y);
    const R20 = dot(attX, desired.z), R21 = dot(attY, desired.z), R22 = dot(attZ, desired.z);

    const trace = R00 + R11 + R22;

    let e0 = 0.5 * (R21 - R12);
    let e1 = 0.5 * (R02 - R20);
    let e2 = 0.5 * (R10 - R01);

    let angle = Math.acos(clamp((trace - 1.0) * 0.5, -1.0, 1.0));
    const sinHalf = Math.sin(0.5 * angle);

    if (angle > 1e-4 && sinHalf > 1e-4) {
      const scale = angle / sinHalf;
      e0 *= scale;
      e1 *= scale;
      e2 *= scale;
    } else {
      angle = Math.hypot(e0, e1, e2);
    }

    angle = clamp(angle, 0, 3.14);

    let dirX = 0, dirY = 0, dirZ = 0;
    if (angle > 1e-5) {
      dirX = e0 / angle;
      dirY = e1 / angle;
      dirZ = e2 / angle;
    }

    // Time-to-go attitude command, not a stiff instantaneous PD.
    const alignTime = clamp(Math.max(2.0, angle / 0.45, T_go * 0.5), 2.0, 5.0);
    const feed = 2.0 * angle / (alignTime * alignTime);

    const Kd = 1.35;

    let ax = dirX * feed - Kd * spinBody[0];
    let ay = dirY * feed - Kd * spinBody[1];
    let az = dirZ * feed - Kd * spinBody[2];

    ax = clamp(ax, -1.8, 1.8);
    ay = clamp(ay, -1.8, 1.8);
    az = clamp(az, -1.8, 1.8);

    const Ixz = mass * this.v.gyration2;
    const Iy = mass * this.v.roll_gyration2;

    return [
      clamp(Ixz * ax, -1.8e8, 1.8e8),
      clamp(Iy * ay, -1.8e8, 1.8e8),
      clamp(Ixz * az, -1.8e8, 1.8e8)
    ];
  }

  pickAbortTarget(pinX, pinZ, pinVelX, pinVelZ, hBottom) {
    const candidates = [];

    for (const z of this.v.zones) {
      candidates.push([z.at[0], z.at[1]]);
    }

    candidates.push([pinX, pinZ]);

    const away = [-this.open2[0], -this.open2[1]];
    candidates.push([pinX + 45 * away[0], pinZ + 45 * away[1]]);
    candidates.push([pinX - 45 * away[0], pinZ - 45 * away[1]]);

    for (const k of this.v.keep_out) {
      const r = k.radius + 35;
      candidates.push([k.at[0] + r, k.at[1]]);
      candidates.push([k.at[0] - r, k.at[1]]);
      candidates.push([k.at[0], k.at[1] + r]);
      candidates.push([k.at[0], k.at[1] - r]);
    }

    const timeToGround = Math.max(1.0, hBottom / Math.max(2.5, 3.6));
    const latCap = 18;

    let best = candidates[0];
    let bestCost = 1e18;

    for (const c of candidates) {
      const dx = c[0] - pinX;
      const dz = c[1] - pinZ;
      const dist = Math.hypot(dx, dz);

      let tLat = 0;
      if (dist > 0.1) {
        const vLat = Math.hypot(pinVelX, pinVelZ);
        tLat = (-vLat + Math.sqrt(vLat * vLat + 2 * latCap * dist)) / Math.max(1.0, latCap);
      }

      let cost = tLat / Math.max(1.0, timeToGround) * 12.0 + dist / 100.0;

      if (this.insideAnySolid2D(c[0], c[1])) cost += 900;

      for (const k of this.v.keep_out) {
        if (Math.hypot(c[0] - k.at[0], c[1] - k.at[1]) < k.radius + 10) {
          cost += 900;
        }
      }

      for (let s = 0; s <= 4; s++) {
        const f = s / 4;
        const px = pinX + dx * f;
        const pz = pinZ + dz * f;

        if (this.insideAnySolid2D(px, pz)) cost += 180;

        for (const k of this.v.keep_out) {
          if (Math.hypot(px - k.at[0], pz - k.at[1]) < k.radius + 8) {
            cost += 150;
          }
        }
      }

      for (const z of this.v.zones) {
        if (Math.hypot(c[0] - z.at[0], c[1] - z.at[1]) <= z.radius * 0.85) {
          cost -= 8.0;
          break;
        }
      }

      if (cost < bestCost) {
        bestCost = cost;
        best = c;
      }
    }

    return best;
  }

  insideAnySolid2D(x, z) {
    for (const s of this.v.solids) {
      const yaw = s.yaw || 0;
      const dx = x - s.at[0];
      const dz = z - s.at[1];

      const lx = dx * Math.cos(yaw) + dz * Math.sin(yaw);
      const lz = -dx * Math.sin(yaw) + dz * Math.cos(yaw);

      const hx = s.half[0] + this.v.hull + 2;
      const hz = s.half[1] + this.v.hull + 2;

      if (Math.abs(lx) < hx && Math.abs(lz) < hz) return true;
    }
    return false;
  }

  predictedCollidesSolid(x, z, bottomY) {
    const length = this.v.length;
    const topY = bottomY + length;

    const minY = Math.min(bottomY, topY);
    const maxY = Math.max(bottomY, topY);

    if (maxY < 0 || minY > 146) return false;

    return this.insideAnySolid2D(x, z);
  }

  avoidanceAccel(x, z, bottomY, vx, vz, T, normal) {
    const v = this.v;
    const Tpred = clamp(T, 0.25, 3.0);

    const px = x + vx * Tpred;
    const pz = z + vz * Tpred;

    const hull = v.hull;
    const topY = bottomY + v.length;
    const minY = Math.min(bottomY, topY);
    const maxY = Math.max(bottomY, topY);

    let ax = 0, az = 0;

    for (const s of v.solids) {
      if (maxY < -5 || minY > s.top) continue;

      const dx = px - s.at[0];
      const dz = pz - s.at[1];
      const yaw = s.yaw || 0;

      const lx = dx * Math.cos(yaw) + dz * Math.sin(yaw);
      const lz = -dx * Math.sin(yaw) + dz * Math.cos(yaw);

      const hx = s.half[0] + hull + 6;
      const hz = s.half[1] + hull + 6;

      const insideX = Math.abs(lx) < hx;
      const insideZ = Math.abs(lz) < hz;

      let pushLocalX = 0, pushLocalZ = 0, pushDist = 0;

      if (insideX || insideZ) {
        const penX = insideX ? hx - Math.abs(lx) : 1e9;
        const penZ = insideZ ? hz - Math.abs(lz) : 1e9;

        if (penX <= penZ) {
          pushLocalX = lx >= 0 ? 1 : -1;
          pushDist = penX;
        } else {
          pushLocalZ = lz >= 0 ? 1 : -1;
          pushDist = penZ;
        }
      } else {
        const ox = Math.abs(lx) - hx;
        const oz = Math.abs(lz) - hz;
        const dist = Math.hypot(Math.max(0, ox), Math.max(0, oz));

        if (dist > 12) continue;

        pushLocalX = lx - clamp(lx, -hx, hx);
        pushLocalZ = lz - clamp(lz, -hz, hz);
        pushDist = dist;
      }

      if (pushDist > 0) {
        let pn = Math.hypot(pushLocalX, pushLocalZ);
        if (pn < 1e-6) {
          pushLocalX = 1;
          pushLocalZ = 0;
          pn = 1;
        }

        pushLocalX /= pn;
        pushLocalZ /= pn;

        const wx = pushLocalX * Math.cos(yaw) - pushLocalZ * Math.sin(yaw);
        const wz = pushLocalX * Math.sin(yaw) + pushLocalZ * Math.cos(yaw);

        const a = clamp((pushDist + 7) / (Tpred * Tpred + 0.4), 1.5, 18);
        ax += wx * a;
        az += wz * a;
      }
    }

    if (!normal) {
      for (const k of v.keep_out) {
        const dx = px - k.at[0];
        const dz = pz - k.at[1];
        const d = Math.hypot(dx, dz);
        const limit = k.radius + hull + 14;

        if (d < limit) {
          let nx = 1, nz = 0;
          if (d > 1e-6) {
            nx = dx / d;
            nz = dz / d;
          }

          const a = clamp((limit - d + 9) / (Tpred * Tpred + 0.4), 1.5, 18);
          ax += nx * a;
          az += nz * a;
        }
      }
    }

    return [clamp(ax, -22, 22), clamp(az, -22, 22)];
  }
}

// ----------------------------------------------------------------------
// Small math helpers.
// ----------------------------------------------------------------------
function perEngineThrust(k, th) {
  return k * th * E_dummy_thrust();
}

// Avoid capturing `this.E` in a global helper; use a constant-safe trick.
function E_dummy_thrust() {
  return 2450000;
}

function isNum(x) {
  return typeof x === "number" && isFinite(x);
}

function safeVec(x, fallback) {
  if (!Array.isArray(x) || x.length < 3) return fallback.slice();
  return [
    isNum(x[0]) ? x[0] : fallback[0],
    isNum(x[1]) ? x[1] : fallback[1],
    isNum(x[2]) ? x[2] : fallback[2]
  ];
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

function norm(a) {
  return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
}

function normalize(a) {
  const n = norm(a);
  if (!isNum(n) || n < 1e-9) return [0, 1, 0];
  return [a[0] / n, a[1] / n, a[2] / n];
}

function normalize2(a) {
  const n = Math.hypot(a[0], a[1]);
  if (!isNum(n) || n < 1e-9) return [1, 0];
  return [a[0] / n, a[1] / n];
}

function clamp(x, lo, hi) {
  if (!isNum(x)) return lo;
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

function moveToward(cur, target, max) {
  const d = target - cur;
  if (Math.abs(d) <= max) return target;
  return cur + Math.sign(d) * max;
}

function popcount(x) {
  let c = 0;
  x &= 0xffff;
  while (x) {
    x &= x - 1;
    c++;
  }
  return c;
}

function limitTilt(vec, limit) {
  let n = norm(vec);
  if (!isNum(n) || n < 1e-6) return [0, 1, 0];

  let x = vec[0] / n;
  let y = vec[1] / n;
  let z = vec[2] / n;

  if (y < 0.05) return [0, 1, 0];

  const horiz = Math.hypot(x, z);
  if (horiz < 1e-8) return [x, y, z];

  const tilt = Math.atan2(horiz, y);
  if (tilt <= limit) return [x, y, z];

  const ux = x / horiz;
  const uz = z / horiz;
  const s = Math.sin(limit);
  const c = Math.cos(limit);

  return [ux * s, c, uz * s];
}
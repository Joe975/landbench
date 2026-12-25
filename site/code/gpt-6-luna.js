const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));

const vec3 = (v, fallback = [0, 0, 0]) => {
  if (!v || v.length < 3) return fallback.slice();
  return [
    Number.isFinite(v[0]) ? v[0] : fallback[0],
    Number.isFinite(v[1]) ? v[1] : fallback[1],
    Number.isFinite(v[2]) ? v[2] : fallback[2]
  ];
};

const plane = v => [
  v && Number.isFinite(v[0]) ? v[0] : 0,
  v && Number.isFinite(v[1]) ? v[1] : 0
];

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0]
];

const norm = a => Math.sqrt(dot(a, a));

const unit = (a, fallback = [0, 1, 0]) => {
  const n = norm(a);
  return n > 1e-9 ? a.map(x => x / n) : fallback.slice();
};

const popcount = value => {
  let n = 0;
  for (let x = value >>> 0; x; x &= x - 1) n++;
  return n;
};

export class Controller {
  constructor(vehicle) {
    this.v = vehicle || {};
    this.n = (this.v.engines || []).length;
    this.nominalThrust =
      (this.v.engine && this.v.engine.thrust) || 2450000;

    this.dead = new Array(this.n).fill(false);
    this.startedAt = new Array(this.n).fill(null);
    this.lastCommand = new Array(this.n).fill(false);
    this.lastMask = 0;

    this.abort = false;
    this.zoneIndex = null;
    this.landed = false;
    this.catchStable = 0;
    this.groundStable = 0;
    this.flipStable = 0;
    this.shipFlipped = this.v.stage !== "ship";

    this.configs = [];
    for (let mask = 0; mask < (1 << this.n); mask++) {
      let sx = 0;
      let sz = 0;

      for (let i = 0; i < this.n; i++) {
        if (mask & (1 << i)) {
          const p = (this.v.engines || [])[i] || [0, 0];
          sx += Number(p[0]) || 0;
          sz += Number(p[1]) || 0;
        }
      }

      this.configs.push({
        mask,
        count: popcount(mask),
        imbalance: Math.hypot(sx, sz) / Math.max(1, this.v.com || 1)
      });
    }
  }

  step(sensors) {
    const s = sensors || {};
    const v = this.v;
    const now = Number.isFinite(s.time) ? s.time : 0;
    const P = this.nominalThrust;
    const engineInfo = Array.isArray(s.engines) ? s.engines : [];
    const enginePositions = v.engines || [];

    const position = vec3(s.position);
    const velocity = vec3(s.velocity);
    const airspeed = vec3(s.airspeed, velocity);

    const attitude = s.attitude || {};
    const bx = unit(vec3(attitude.x, [1, 0, 0]), [1, 0, 0]);
    const by = unit(vec3(attitude.y, [0, 1, 0]), [0, 1, 0]);
    const bz = unit(vec3(attitude.z, [0, 0, 1]), [0, 0, 1]);
    const spin = vec3(s.spin);

    const mass = Math.max(
      1000,
      Number.isFinite(s.mass)
        ? s.mass
        : (Number(v.dry) || 0) + (Number(s.fuel) || 0)
    );
    const com = Number(v.com) || 1;

    for (let i = 0; i < this.n; i++) {
      const thrust = Number((engineInfo[i] || {}).thrust) || 0;
      if (
        this.lastCommand[i] &&
        this.startedAt[i] !== null &&
        now - this.startedAt[i] > 1.15 &&
        thrust < 0.035 * P
      ) {
        this.dead[i] = true;
      }
    }

    if (s.tower_go === false) this.abort = true;

    const currentTilt = Math.acos(clamp(by[1], -1, 1));
    const groundBottom = position[1] - com * by[1];
    const bottomSpin = cross(spin, by);
    const groundVerticalVelocity =
      velocity[1] - com * bottomSpin[1];

    const catchHeight = Number.isFinite(s.above_arms)
      ? s.above_arms
      : position[1] - (Number(v.catch_height) || 0);

    if (!this.abort && !this.landed) {
      const drift = Math.hypot(velocity[0], velocity[2]);
      const sink = Math.max(0, -velocity[1]);
      const centered = Math.hypot(position[0], position[2]) < 3.2;

      if (
        catchHeight < 0.45 &&
        centered &&
        currentTilt < 0.0698 &&
        sink < 4.0 &&
        drift < 1.8
      ) {
        this.catchStable++;
      } else {
        this.catchStable = 0;
      }

      if (this.catchStable >= 3) this.landed = true;
      if (catchHeight < -0.25 && !this.landed) this.abort = true;
    }

    if (this.abort && this.zoneIndex === null) {
      const zones = Array.isArray(v.zones) ? v.zones : [];
      let best = Infinity;

      for (let i = 0; i < zones.length; i++) {
        const at = plane(zones[i].at);
        let cost = Math.hypot(
          position[0] - at[0],
          position[2] - at[1]
        );

        const keepOut = Array.isArray(v.keep_out) ? v.keep_out : [];
        for (const circle of keepOut) {
          const c = plane(circle.at);
          if (
            Math.hypot(at[0] - c[0], at[1] - c[1]) <
            (Number(circle.radius) || 0) + 12
          ) {
            cost += 10000;
          }
        }

        if (cost < best) {
          best = cost;
          this.zoneIndex = i;
        }
      }
    }

    let targetX = 0;
    let targetZ = 0;
    let height;
    let verticalVelocity;

    if (this.abort) {
      const zones = Array.isArray(v.zones) ? v.zones : [];
      const zone = zones[this.zoneIndex] || null;
      const at = zone ? plane(zone.at) : [100, 100];

      targetX = at[0];
      targetZ = at[1];
      height = groundBottom;
      verticalVelocity = groundVerticalVelocity;

      if (!this.landed) {
        const drift = Math.hypot(velocity[0], velocity[2]);
        const inZone = zone
          ? Math.hypot(position[0] - targetX, position[2] - targetZ) <
            Math.max(10, (Number(zone.radius) || 30) - 8)
          : true;

        if (
          height < 0.3 &&
          inZone &&
          currentTilt < 0.2094 &&
          Math.max(0, -verticalVelocity) < 6 &&
          drift < 3
        ) {
          this.groundStable++;
        } else {
          this.groundStable = 0;
        }

        if (this.groundStable >= 3 || height < -0.25) this.landed = true;
      }
    } else {
      height = catchHeight;
      verticalVelocity = velocity[1];
    }

    const downSpeed = Math.max(0, -verticalVelocity);
    const terminalSink = this.abort ? 1.4 : 1.25;

    let actualThrust = 0;
    for (let i = 0; i < this.n; i++) {
      actualThrust += Math.max(
        0,
        Number((engineInfo[i] || {}).thrust) || 0
      );
    }

    let delay = 0.72;
    if (actualThrust > Math.max(1.2e6, mass * 3.0)) delay = 0.22;

    const usableHeight = Math.max(
      1,
      height - downSpeed * delay - 0.5 * 9.81 * delay * delay
    );

    let upwardAccel;
    if (verticalVelocity > 0.5) {
      upwardAccel = -8.5;
    } else if (downSpeed < terminalSink) {
      upwardAccel = -2.5;
    } else {
      upwardAccel =
        (downSpeed * downSpeed - terminalSink * terminalSink) /
        (2 * usableHeight);
    }
    upwardAccel = clamp(upwardAccel, -8.5, 80);

    let kp;
    let kd;
    if (height > 500) {
      kp = 0.12;
      kd = 0.65;
    } else if (height > 200) {
      kp = 0.20;
      kd = 0.65;
    } else if (height > 80) {
      kp = 0.26;
      kd = 0.78;
    } else if (height > 30) {
      kp = 0.28;
      kd = 0.90;
    } else {
      kp = 0.22;
      kd = 1.05;
    }

    let ax = kp * (targetX - position[0]) - kd * velocity[0];
    let az = kp * (targetZ - position[2]) - kd * velocity[2];

    let horizontalLimit;
    if (height > 500) horizontalLimit = 14;
    else if (height > 150) horizontalLimit = 10;
    else if (height > 50) horizontalLimit = 7;
    else if (height > 20) horizontalLimit = 5;
    else if (height > 8) horizontalLimit = 3;
    else if (height > 3) horizontalLimit = 1.8;
    else horizontalLimit = 0.8;

    let avoidX = 0;
    let avoidZ = 0;
    let avoidStrength = 0;
    const bottom = position[1] - com * by[1];
    const solids = Array.isArray(v.solids) ? v.solids : [];

    for (let si = 0; si < solids.length; si++) {
      const solid = solids[si];
      if (bottom >= (Number(solid.top) || 0) + 50) continue;

      const at = plane(solid.at);
      const half = plane(solid.half);
      const yaw = Number(solid.yaw) || 0;
      const c = Math.cos(yaw);
      const sn = Math.sin(yaw);
      const dx = position[0] - at[0];
      const dz = position[2] - at[1];
      const lx = c * dx + sn * dz;
      const lz = -sn * dx + c * dz;

      const margin = (Number(v.hull) || 4.5) + 8;
      const ex = Math.max(0, half[0]) + margin;
      const ez = Math.max(0, half[1]) + margin;
      const px = ex - Math.abs(lx);
      const pz = ez - Math.abs(lz);

      if (px > 0 && pz > 0) {
        let nx = 0;
        let nz = 0;
        let depth;

        if (si === 0) {
          nz = 1;
          depth = pz;
        } else if (px < pz) {
          nx = lx >= 0 ? 1 : -1;
          depth = px;
        } else {
          nz = lz >= 0 ? 1 : -1;
          depth = pz;
        }

        const wx = c * nx - sn * nz;
        const wz = sn * nx + c * nz;
        const strength = Math.min(20, 6 + 1.2 * depth);
        avoidX += wx * strength;
        avoidZ += wz * strength;
        avoidStrength += strength;
      }
    }

    if (this.abort) {
      const keepOut = Array.isArray(v.keep_out) ? v.keep_out : [];
      for (const circle of keepOut) {
        const at = plane(circle.at);
        const dx = position[0] - at[0];
        const dz = position[2] - at[1];
        const d = Math.hypot(dx, dz);
        const r =
          (Number(circle.radius) || 0) + (Number(v.hull) || 4.5) + 8;

        if (d < r) {
          const inv = d > 1e-6 ? 1 / d : 1;
          const strength = Math.min(12, 2 + 0.7 * (r - d));
          avoidX += dx * inv * strength;
          avoidZ += dz * inv * strength;
          avoidStrength += strength;
        }
      }
    }

    const normalMagnitude = Math.hypot(ax, az);
    if (normalMagnitude > horizontalLimit) {
      ax *= horizontalLimit / normalMagnitude;
      az *= horizontalLimit / normalMagnitude;
    }

    ax += avoidX;
    az += avoidZ;

    const totalHorizontal = Math.hypot(ax, az);
    const totalLimit =
      avoidStrength > 0
        ? Math.max(horizontalLimit, Math.min(20, avoidStrength + horizontalLimit))
        : horizontalLimit;

    if (totalHorizontal > totalLimit) {
      ax *= totalLimit / totalHorizontal;
      az *= totalLimit / totalHorizontal;
    }

    const timeToContact = height / Math.max(0.8, downSpeed);
    const timeLean =
      0.04 + 0.26 * clamp((timeToContact - 0.25) / 1.5, 0, 1);

    let heightLean;
    if (height > 300) heightLean = 0.50;
    else if (height > 150) heightLean = 0.40;
    else if (height > 50) heightLean = 0.31;
    else if (height > 20) heightLean = 0.25;
    else if (height > 8) heightLean = 0.18;
    else if (height > 3) heightLean = 0.10;
    else heightLean = 0.04;

    let maxLean = Math.min(timeLean, heightLean);
    if (avoidStrength > 0) maxLean = Math.max(maxLean, 0.30);

    const airBody = [
      dot(airspeed, bx),
      dot(airspeed, by),
      dot(airspeed, bz)
    ];
    const airSpeed = norm(airspeed);
    const rho = Math.min(
      1.225,
      1.3 * Math.exp(-Math.max(0, position[1]) / 7500)
    );
    const q = 0.5 * rho * airSpeed * airSpeed;
    const drag = vec3(v.drag, [330, 150, 330]);
    const dragBody = [0, 0, 0];

    for (let i = 0; i < 3; i++) {
      dragBody[i] =
        -0.5 * rho * airSpeed * airBody[i] * (Number(drag[i]) || 0);
    }

    const dragSite = [
      bx[0] * dragBody[0] + by[0] * dragBody[1] + bz[0] * dragBody[2],
      bx[1] * dragBody[0] + by[1] * dragBody[1] + bz[1] * dragBody[2],
      bx[2] * dragBody[0] + by[2] * dragBody[1] + bz[2] * dragBody[2]
    ];
    const dragAccel = dragSite.map(x => x / mass);
    const aeroMx = (Number(v.pressure_centre) || 0) * dragBody[2];
    const aeroMz = -(Number(v.pressure_centre) || 0) * dragBody[0];

    let reqX = ax - dragAccel[0];
    let reqY = Math.max(0, 9.81 + upwardAccel - dragAccel[1]);
    let reqZ = az - dragAccel[2];

    const verticalBaseline = 9.81 + Math.max(0, upwardAccel);
    reqY = Math.max(reqY, Math.min(10, 0.4 * verticalBaseline));

    const horizontalReq = Math.hypot(reqX, reqZ);
    const maxHorizontalReq = reqY * Math.tan(maxLean);
    if (horizontalReq > maxHorizontalReq && horizontalReq > 1e-8) {
      const scale = maxHorizontalReq / horizontalReq;
      reqX *= scale;
      reqZ *= scale;
    }

    const reqMagnitude = Math.hypot(reqX, reqY, reqZ);
    const requestedThrust = mass * reqMagnitude * 1.02;
    const desiredBodyY = unit([reqX, reqY, reqZ], [0, 1, 0]);

    if (v.stage === "ship" && !this.shipFlipped) {
      const rateAcross = Math.hypot(spin[0], spin[2]);
      if (by[1] > 0.985 && rateAcross < 0.28) {
        this.flipStable++;
      } else {
        this.flipStable = 0;
      }
      if (this.flipStable >= 8) this.shipFlipped = true;
    }

    const healthyMask = this.dead.reduce(
      (mask, dead, i) => dead ? mask : mask | (1 << i),
      0
    );

    let selectedMask = 0;
    let throttle = 0.4;

    if (!this.landed && healthyMask !== 0) {
      if (v.stage === "ship" && !this.shipFlipped) {
        let count = 0;
        for (let i = 0; i < this.n && count < 2; i++) {
          if (healthyMask & (1 << i)) {
            selectedMask |= 1 << i;
            count++;
          }
        }
        throttle = 0.4;
      } else {
        let bestCost = Infinity;
        let bestMask = 0;

        for (const config of this.configs) {
          const mask = config.mask;
          if (mask & ~healthyMask) continue;

          const count = config.count;
          if (count === 0) {
            const cost =
              requestedThrust / P +
              0.004 * popcount(mask ^ this.lastMask);
            if (cost < bestCost) {
              bestCost = cost;
              bestMask = 0;
            }
            continue;
          }

          const cmdThrottle = clamp(
            requestedThrust / (count * P),
            0.4,
            1
          );
          const predicted = count * P * cmdThrottle;
          const weight = predicted < requestedThrust ? 6.0 : 1.0;
          const error =
            Math.abs(predicted - requestedThrust) / P * weight;
          const switches = popcount(mask ^ this.lastMask);
          const cost =
            error +
            0.015 * count +
            0.04 * config.imbalance +
            0.004 * switches;

          if (cost < bestCost) {
            bestCost = cost;
            bestMask = mask;
          }
        }

        selectedMask = bestMask;
        const count = popcount(selectedMask);
        throttle = count
          ? clamp(requestedThrust / (count * P), 0.4, 1)
          : 0.4;
      }
    }

    const commandEngines = new Array(this.n).fill(false);
    for (let i = 0; i < this.n; i++) {
      commandEngines[i] =
        !this.landed &&
        !this.dead[i] &&
        Boolean(selectedMask & (1 << i));
    }

    for (let i = 0; i < this.n; i++) {
      if (commandEngines[i] && !this.lastCommand[i]) {
        this.startedAt[i] = now;
      } else if (!commandEngines[i]) {
        this.startedAt[i] = null;
      }
    }

    let errorAxis = cross(by, desiredBodyY);
    if (norm(errorAxis) < 1e-5 && dot(by, desiredBodyY) < -0.9) {
      errorAxis = bx.slice();
    }

    const spinAlongBodyY = dot(spin, by);
    const spinPerpendicular = [
      spin[0] - by[0] * spinAlongBodyY,
      spin[1] - by[1] * spinAlongBodyY,
      spin[2] - by[2] * spinAlongBodyY
    ];

    let alphaSite = [
      2.6 * errorAxis[0] - 2.5 * spinPerpendicular[0],
      2.6 * errorAxis[1] - 2.5 * spinPerpendicular[1],
      2.6 * errorAxis[2] - 2.5 * spinPerpendicular[2]
    ];

    const alphaMagnitude = norm(alphaSite);
    if (alphaMagnitude > 2.5) {
      alphaSite = alphaSite.map(x => x * 2.5 / alphaMagnitude);
    }

    const inertia = Math.max(
      1e6,
      mass * (Number(v.gyration2) || 100)
    );
    const desiredTorqueSite = alphaSite.map(x => x * inertia);
    const desiredTorqueX = dot(desiredTorqueSite, bx) - aeroMx;
    const desiredTorqueZ = dot(desiredTorqueSite, bz) - aeroMz;

    let actualMx = 0;
    let actualMz = 0;
    let predictedMx = 0;
    let predictedMz = 0;
    let predictedTotal = 0;

    for (let i = 0; i < this.n; i++) {
      const actual = Math.max(
        0,
        Number((engineInfo[i] || {}).thrust) || 0
      );
      const p = enginePositions[i] || [0, 0];

      actualMx -= (Number(p[1]) || 0) * actual;
      actualMz += (Number(p[0]) || 0) * actual;

      let estimate = actual;
      if (commandEngines[i] && !this.dead[i]) {
        estimate = Math.max(estimate, P * throttle);
      }

      predictedTotal += estimate;
      predictedMx -= (Number(p[1]) || 0) * estimate;
      predictedMz += (Number(p[0]) || 0) * estimate;
    }

    const gimbalLimit =
      (v.engine && Number(v.engine.gimbal)) || 0.2618;

    let gx = 0;
    let gz = 0;
    if (predictedTotal > 1e4) {
      const sinLimit = Math.sin(gimbalLimit);
      gx = Math.asin(
        clamp(
          (desiredTorqueZ - predictedMz) / (predictedTotal * com),
          -sinLimit,
          sinLimit
        )
      );
      gz = -Math.asin(
        clamp(
          (desiredTorqueX - predictedMx) / (predictedTotal * com),
          -sinLimit,
          sinLimit
        )
      );
    }

    const gimbalMagnitude = Math.hypot(gx, gz);
    if (gimbalMagnitude > gimbalLimit) {
      gx *= gimbalLimit / gimbalMagnitude;
      gz *= gimbalLimit / gimbalMagnitude;
    }

    const sensedGimbal = Array.isArray(s.gimbal) ? s.gimbal : [0, 0];
    const actualGx = Number(sensedGimbal[0]) || 0;
    const actualGz = Number(sensedGimbal[1]) || 0;
    const gimbalMx = -actualThrust * Math.sin(actualGz) * com;
    const gimbalMz = actualThrust * Math.sin(actualGx) * com;

    const finScale = Math.min(q, 60000) * (Number(v.fins) || 0);
    let finX = 0;
    let finZ = 0;

    if (finScale > 1) {
      finX = clamp(
        (desiredTorqueX - actualMx - gimbalMx) / finScale,
        -1,
        1
      );
      finZ = clamp(
        (desiredTorqueZ - actualMz - gimbalMz) / finScale,
        -1,
        1
      );
    }

    this.lastMask = selectedMask;
    this.lastCommand = commandEngines.slice();

    return {
      engines: commandEngines,
      throttle: clamp(throttle, 0.4, 1),
      gimbal: [gx, gz],
      fins: [finX, 0, finZ]
    };
  }
}
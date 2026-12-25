const G = 9.81;

function clamp(x, lo, hi) {
  return Math.max(lo, Math.min(hi, x));
}

function smooth(x) {
  x = clamp(x, 0, 1);
  return x * x * (3 - 2 * x);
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

function limit2(x, z, r) {
  const d = Math.hypot(x, z);
  if (d > r && d > 0) {
    const f = r / d;
    return [x * f, z * f];
  }
  return [x, z];
}

function stopSpeed(distance, acceleration, gain) {
  if (distance <= 0) return 0;
  const transition = acceleration / (gain * gain);
  if (distance < transition) return gain * distance;
  return Math.sqrt(
    2 * acceleration * distance -
    acceleration * acceleration / (gain * gain)
  );
}

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.ship = vehicle.stage === "ship";
    this.dt = vehicle.step || 0.02;
    this.n = vehicle.engines.length;

    this.started = false;
    this.burnTime = 0;
    this.elapsed = 0;
    this.abort = false;
    this.destination = [0, 0];

    this.enabled = Array(this.n).fill(false);
    this.dead = Array(this.n).fill(false);
    this.onTime = Array(this.n).fill(0);
    this.weakTime = Array(this.n).fill(0);

    this.group = this.ship ? 3 : 5;
    this.lastSwitch = -100;
    this.highDemand = 0;

    this.integral = 0;
    this.lastTilt = [0, 0];
    this.trim = [0, 0];
    this.wind = [0, 0];
    this.windInitialized = false;

    this.lastArms = null;
    this.armRate = 0;
    this.gust = false;
    this.alignmentDelay = 0;

    this.k = vehicle.gyration2 / vehicle.com;
    this.pin = vehicle.pins - vehicle.com;

    this.pairs = [
      [3, 8], [5, 10], [7, 12], [4, 9], [6, 11]
    ];
  }

  // Height here is remaining travel to the catch, not altitude
  // above ground. The low-speed portion is deliberately smooth.
  profile(h) {
    const slope = this.ship ? 0.19 : 0.23;
    const aMax = this.ship ? 8.45 : 46;
    const sink = this.abort ? 2.45 : 2.15;
    const start = 6;
    const width = 8;
    const kneeV = aMax / slope;
    const kneeH = start + width / 2 + (kneeV - sink) / slope;

    if (h <= start) {
      return { speed: sink, slope: 0 };
    }

    if (h < start + width) {
      const x = h - start;
      return {
        speed: sink + slope * x * x / (2 * width),
        slope: slope * x / width
      };
    }

    if (h < kneeH) {
      return {
        speed: sink + slope * (h - start - width / 2),
        slope
      };
    }

    const speed = Math.sqrt(
      kneeV * kneeV + 2 * aMax * (h - kneeH)
    );
    return { speed, slope: aMax / speed };
  }

  chooseZone(s) {
    const v = this.v;
    const p = s.position;
    const u = s.velocity;
    const high = p[1] > 230;
    const look = high ? 6 : 3;

    let bestScore = Infinity;
    let best = [155, 165];

    for (const zone of v.zones) {
      const dx = p[0] - zone.at[0];
      const dz = p[2] - zone.at[1];
      const d = Math.hypot(dx, dz);

      const r = Math.min(d, zone.radius * (high ? 0.60 : 0.68));
      const x = zone.at[0] + r * dx / Math.max(1, d);
      const z = zone.at[1] + r * dz / Math.max(1, d);

      let score = Math.hypot(
        x - p[0] - look * u[0],
        z - p[2] - look * u[2]
      );

      if (!high) {
        const ax = x - p[0];
        const az = z - p[2];
        const l2 = ax * ax + az * az + 0.01;

        for (const solid of v.solids) {
          if (solid.top + v.com + 25 < p[1] && solid.top < 100)
            continue;

          const sx = solid.at[0] - p[0];
          const sz = solid.at[1] - p[2];
          const t = clamp((sx * ax + sz * az) / l2, 0, 1);
          const clearance =
            Math.hypot(sx - t * ax, sz - t * az) -
            Math.hypot(solid.half[0], solid.half[1]) -
            v.hull;

          if (clearance < 8) {
            score += 500 + 20 * (8 - clearance);
          }
        }
      }

      for (const circle of v.keep_out) {
        const clearance = Math.hypot(
          x - circle.at[0], z - circle.at[1]
        ) - circle.radius;

        if (clearance < 15) score += 500;
      }

      if (score < bestScore) {
        bestScore = score;
        best = [x, z];
      }
    }

    this.destination = best;
  }

  monitorEngines(s) {
    const dt = this.dt;
    const F = this.v.engine.thrust;

    for (let i = 0; i < this.n; ++i) {
      const thrust = Math.max(0, s.engines[i].thrust || 0);

      if (this.enabled[i]) {
        this.onTime[i] += dt;

        if (this.onTime[i] > this.v.engine.start_delay + 0.13 &&
            thrust < 0.105 * F) {
          this.weakTime[i] += dt;
        } else {
          this.weakTime[i] = 0;
        }

        const confirmation = this.onTime[i] > 1.2 ? 0.055 : 0.12;
        if (this.weakTime[i] > confirmation) {
          this.dead[i] = true;
        }
      } else {
        this.onTime[i] = 0;
        this.weakTime[i] = 0;
      }
    }
  }

  shipSubset(count, bx, bz, windForceX, windForceZ) {
    const available = [];

    for (let i = 0; i < this.n; ++i) {
      if (!this.dead[i]) available.push(i);
    }

    if (available.length <= count) return available;

    let best = [];
    let bestCost = Infinity;

    for (let mask = 1; mask < (1 << this.n); ++mask) {
      let ex = 0, ez = 0;
      const indices = [];
      let starts = 0;
      let invalid = false;

      for (let i = 0; i < this.n; ++i) {
        if ((mask & (1 << i)) === 0) continue;

        if (this.dead[i]) {
          invalid = true;
          break;
        }

        indices.push(i);
        ex += this.v.engines[i][0];
        ez += this.v.engines[i][1];

        if (!this.enabled[i]) ++starts;
      }

      if (invalid || indices.length !== count) continue;

      ex /= count * this.v.com;
      ez /= count * this.v.com;

      const leanX = bx[0] * ex + bz[0] * ez - windForceX / G;
      const leanZ = bx[1] * ex + bz[1] * ez - windForceZ / G;

      const cost = leanX * leanX + leanZ * leanZ + 0.05 * starts;

      if (cost < bestCost) {
        bestCost = cost;
        best = indices;
      }
    }

    return best;
  }

  selectEngines(force, bx, bz, windForceX, windForceZ) {
    const result = Array(this.n).fill(false);
    if (!this.started) return result;

    const F = this.v.engine.thrust;
    const dt = this.dt;

    const canSwitch = this.burnTime > 0.98 &&
                      this.elapsed - this.lastSwitch > 0.50;

    const previousGroup = this.group;

    if (this.ship) {
      let healthy = 0;
      let running = 0;

      for (let i = 0; i < this.n; ++i) {
        if (!this.dead[i]) {
          ++healthy;
          if (this.enabled[i]) ++running;
        }
      }

      this.group = Math.min(this.group, healthy);

      if (canSwitch) {
        if (this.group === 3 && force < 1.73 * F) {
          this.group = 2;
        } else if (this.group === 2 && force < 0.885 * F) {
          this.group = 1;
        }

        if (force > this.group * F * 0.985 && this.group < healthy) {
          this.highDemand += dt;

          if (this.highDemand > 0.18 ||
              force > this.group * F * 1.4) {
            ++this.group;
            this.highDemand = 0;
          }
        } else {
          this.highDemand = 0;
        }
      }

      if (this.group === previousGroup &&
          running === this.group && this.group > 0) {
        for (let i = 0; i < this.n; ++i) {
          result[i] = this.enabled[i] && !this.dead[i];
        }
      } else {
        const selected = this.shipSubset(
          this.group, bx, bz, windForceX, windForceZ
        );
        for (const i of selected) result[i] = true;
      }
    } else {
      // Use matched opposite engines whenever possible.
      const pairs = this.pairs.filter(
        pair => !this.dead[pair[0]] && !this.dead[pair[1]]
      );

      pairs.sort((a, b) => {
        const aa = (this.enabled[a[0]] ? 1 : 0) +
                   (this.enabled[a[1]] ? 1 : 0);
        const bb = (this.enabled[b[0]] ? 1 : 0) +
                   (this.enabled[b[1]] ? 1 : 0);
        return bb - aa;
      });

      this.group = Math.min(this.group, pairs.length);

      if (canSwitch) {
        const down = [0, 0, 4.30e6, 6.65e6, 9.15e6, 11.65e6];

        if (this.group > 1 && force < down[this.group]) {
          --this.group;
        }

        if (force > 1.91 * F * this.group &&
            this.group < pairs.length) {
          this.highDemand += dt;

          if (this.highDemand > 0.12) {
            ++this.group;
            this.highDemand = 0;
          }
        } else {
          this.highDemand = 0;
        }
      }

      for (let j = 0; j < this.group; ++j) {
        result[pairs[j][0]] = true;
        result[pairs[j][1]] = true;
      }

      let count = 2 * this.group;

      if (count < 2 || force > count * F * 1.03) {
        const order = [0, 1, 2, 3, 8, 5, 10, 7, 12, 4, 9, 6, 11];

        for (const i of order) {
          if (result[i] || this.dead[i]) continue;

          result[i] = true;
          ++count;

          if (count >= 2 && count * F * 0.94 >= force) break;
        }
      }

      // Do not discard the surviving member of a failed pair
      // until replacement engines have completed ignition.
      let ready = 0;

      for (let i = 0; i < this.n; ++i) {
        if (result[i] && this.enabled[i] &&
            this.onTime[i] > this.v.engine.start_delay + 0.10) {
          ++ready;
        }
      }

      if (this.burnTime > 1.1 && ready < 2) {
        for (let i = 0; i < this.n; ++i) {
          if (this.enabled[i] && !this.dead[i] && !result[i] &&
              this.onTime[i] > this.v.engine.start_delay + 0.10) {
            result[i] = true;
            ++ready;
            if (ready >= 2) break;
          }
        }
      }
    }

    if (this.group !== previousGroup) {
      this.lastSwitch = this.elapsed;
      this.highDemand = 0;
    }

    return result;
  }

  step(s) {
    const v = this.v;
    const dt = this.dt;
    this.elapsed += dt;

    const p = s.position;
    const u = s.velocity;
    const air = s.airspeed;

    const X = s.attitude.x;
    const Y = s.attitude.y;
    const Z = s.attitude.z;

    const w = s.spin;
    const gy = s.gimbal || [0, 0];

    this.monitorEngines(s);

    if (s.tower_go === false && !this.abort) {
      this.abort = true;
      this.chooseZone(s);
      this.integral = 0;
      this.alignmentDelay = 0;
    }

    const nominalMass = v.dry + Math.max(0, s.fuel);
    const m = 0.87 * nominalMass + 0.13 * (s.mass || nominalMass);
    const I = m * v.gyration2;
    const Ir = m * v.roll_gyration2;

    const rho = Math.min(
      1.225, 1.3 * Math.exp(-Math.max(0, p[1]) / 7500)
    );

    const speed = Math.hypot(air[0], air[1], air[2]);
    const q = 0.5 * rho * speed * speed;
    const dragScale = 0.5 * rho * speed;

    const ax = dot(air, X);
    const ay = dot(air, Y);
    const az = dot(air, Z);

    const Fx = -dragScale * v.drag[0] * ax;
    const Fy = -dragScale * v.drag[1] * ay;
    const Fz = -dragScale * v.drag[2] * az;

    const airUp = (Fx * X[1] + Fy * Y[1] + Fz * Z[1]) / m;
    const finAuthority = Math.min(q, 60000) * v.fins;

    let T = 0, momentX = 0, momentZ = 0;

    for (let i = 0; i < this.n; ++i) {
      const f = Math.max(0, s.engines[i].thrust || 0);
      T += f;
      momentX += f * v.engines[i][0];
      momentZ += f * v.engines[i][1];
    }

    const windX = u[0] - air[0];
    const windZ = u[2] - air[2];

    if (!this.windInitialized) {
      this.wind = [windX, windZ];
      this.windInitialized = true;
    }

    const windAlpha = dt / (0.72 + dt);

    this.wind[0] += windAlpha * (windX - this.wind[0]);
    this.wind[1] += windAlpha * (windZ - this.wind[1]);

    // Horizontal projections of the roll-preserving body axes.
    const den = Math.max(0.08, 1 + Y[1]);

    let bx = [
      X[0] - X[1] * Y[0] / den,
      X[2] - X[1] * Y[2] / den
    ];

    let bz = [
      Z[0] - Z[1] * Y[0] / den,
      Z[2] - Z[1] * Y[2] / den
    ];

    const bxNorm = Math.hypot(bx[0], bx[1]);

    if (bxNorm > 0.01) {
      bx[0] /= bxNorm;
      bx[1] /= bxNorm;
    } else {
      bx = [1, 0];
    }

    const handedness = bx[0] * bz[1] - bx[1] * bz[0] >= 0 ? 1 : -1;
    bz = [-handedness * bx[1], handedness * bx[0]];

    const dY = cross(w, Y);
    const k = this.k;

    // The centre of percussion removes the initial wrong-way
    // acceleration that a gimbal command produces at the COM.
    const px = p[0] + k * Y[0];
    const pz = p[2] + k * Y[2];
    const vx = u[0] + k * dY[0];
    const vz = u[2] + k * dY[2];

    // catch_height is the altitude of the BOTTOM of the upright
    // hull at capture. The actual pins arrive at about 128 m.
    //
    // Use the upright reference during the flip and the directly
    // measured remaining pin travel for the terminal approach.
    const hGround = p[1] - v.com;
    const uprightCatch = hGround - v.catch_height;

    const measuredCatch = Number.isFinite(s.above_arms)
      ? s.above_arms
      : uprightCatch + this.pin * (Y[1] - 1);

    const heightBlend = smooth((180 - uprightCatch) / 120);

    const hCatch = uprightCatch +
      heightBlend * (measuredCatch - uprightCatch);

    const h = this.abort ? hGround : hCatch;
    const down = -u[1];

    // Predict the coast through ignition delay and thrust rise.
    if (!this.started) {
      const delay = v.engine.start_delay + v.engine.spool * 0.92;
      const coastA = airUp - G;

      const futureH = h - down * delay +
                      0.5 * coastA * delay * delay;

      const futureDown = down - coastA * delay;
      const intercept = this.profile(futureH).speed;

      const ready = !this.ship || Y[1] > 0.68 ||
                    this.elapsed > 3.85 || h < 750;

      if (ready &&
          (futureDown >= intercept - (this.ship ? 1.2 : 2.0) ||
           h < (this.ship ? 700 : 900))) {
        this.started = true;
        this.burnTime = 0;
        this.lastSwitch = this.elapsed;
      }
    }

    if (this.started) this.burnTime += dt;

    const prof = this.profile(h);
    let desiredDown = prof.speed;
    let slope = prof.slope;

    let destX = this.destination[0];
    let destZ = this.destination[1];

    if (!this.abort) {
      const standoff = 7 * smooth(
        Math.log(Math.max(38, h) / 38) / Math.log(205 / 38)
      );

      destX = v.open_side[0] * standoff;
      destZ = v.open_side[2] * standoff;

      // If lateral recovery is running substantially behind the
      // nominal approach, buy time above the catch envelope.
      const horizontalSpeed = Math.hypot(vx, vz);
      const horizontalDistance = Math.hypot(px, pz);

      if (h > 9 && h < 95 && this.started) {
        const positionLag = smooth(
          (horizontalDistance - 2.8 - 0.14 * h) / 8
        );

        const speedLag = smooth(
          (horizontalSpeed - 1.4 - 0.055 * h) / 3.5
        );

        const fuelTime = s.fuel * v.engine.exhaust / (m * G);
        const available = smooth(
          (fuelTime - (this.ship ? 9 : 12)) / 5
        );

        const requestedDelay =
          Math.max(positionLag, speedLag) * available;

        const tau = requestedDelay > this.alignmentDelay ? 0.28 : 0.75;

        this.alignmentDelay += dt / (tau + dt) *
          (requestedDelay - this.alignmentDelay);

        const reducedSpeed = Math.max(
          0.65, 0.15 * Math.max(0, h - 13)
        );

        if (reducedSpeed < desiredDown) {
          desiredDown += this.alignmentDelay *
            (reducedSpeed - desiredDown);

          slope += this.alignmentDelay * (0.15 - slope);
        }
      } else {
        this.alignmentDelay *= 0.96;
      }

      // Shorten exposure to the last-moment crosswind while
      // retaining substantial margin below the sink-rate limit.
      if (h < 6.5 && Math.hypot(windX, windZ) > 8) {
        this.gust = true;
      }

      if (this.gust) {
        desiredDown += 0.50 * smooth((6.5 - h) / 2.1);
      }

      let arms = null;

      if (typeof s.arms === "number") {
        arms = Math.abs(s.arms);
      } else if (Array.isArray(s.arms) && s.arms.length) {
        arms = 0;
        for (const a of s.arms) {
          if (typeof a === "number") {
            arms = Math.max(arms, Math.abs(a));
          }
        }
      }

      if (arms !== null) {
        if (this.lastArms !== null) {
          const rate = (this.lastArms - arms) / dt;
          this.armRate += 0.16 * (rate - this.armRate);
        }

        this.lastArms = arms;

        if (h < 7 && h > 0.25 &&
            arms > v.catch.arms + 0.012 && this.armRate > 0.025) {
          const remaining =
            (arms - v.catch.arms) / this.armRate + 0.22;

          if (remaining > 0.15) {
            desiredDown = Math.min(
              desiredDown, Math.max(0.85, h / remaining)
            );
          }
        }
      }
    }

    const toX = destX - px;
    const toZ = destZ - pz;
    const range = Math.hypot(toX, toZ);

    if (this.abort && h < 310 && this.started) {
      const along = (vx * toX + vz * toZ) / Math.max(1, range);
      const across = Math.abs(vx * toZ - vz * toX) /
                     Math.max(1, range);

      const a = this.ship ? 2.45 : 2.65;

      const maneuverTime = Math.max(
        0, (Math.sqrt(2 * along * along + 4 * a * range) - along) / a
      ) + 0.25 * across;

      const needsDivert = range > 19 || Math.hypot(vx, vz) > 5;

      if (needsDivert) {
        const time = Math.max(2, maneuverTime + 1.5);
        const safeSpeed = (h - 3) / time;

        if (safeSpeed < desiredDown) {
          desiredDown = Math.max(-3.5, safeSpeed);
          slope = 1 / time;
        }

        if (range > 65 && h < 15) {
          desiredDown = Math.min(
            desiredDown, Math.max(-3.5, 0.46 * (h - 12))
          );

          slope = 0.46;
        }
      }

      const fuelTime = s.fuel * v.engine.exhaust / (m * G);

      if (fuelTime < 6 && h > 4) {
        desiredDown = Math.max(
          desiredDown,
          Math.min(prof.speed, h / Math.max(1.5, fuelTime - 1))
        );
      }
    }

    const speedError = down - desiredDown;
    const verticalGain = h < 45 ? 1.85 : 1.48;

    if (this.started && this.burnTime > 2 && h < 65 &&
        Math.abs(speedError) < 1.5) {
      this.integral = clamp(
        this.integral + 0.57 * speedError * dt, -0.65, 0.65
      );
    } else {
      this.integral *= 0.994;
    }

    let verticalAccel =
      slope * down + verticalGain * speedError + this.integral;

    if (this.abort && h < 20 && range > 55) {
      verticalAccel = Math.max(
        verticalAccel,
        clamp(
          down * Math.max(0, down) / (2 * Math.max(1, h - 3)),
          0, 13
        )
      );
    }

    const directionUp =
      Y[1] * Math.cos(gy[0]) * Math.cos(gy[1]) +
      X[1] * Math.sin(gy[0]) +
      Z[1] * Math.sin(gy[1]);

    let forceRequest = m * (G + verticalAccel - airUp) /
                       Math.max(0.52, directionUp);

    forceRequest = Math.max(0, forceRequest);

    // Estimate steady crosswind loading for engine trim selection.
    const windScale = 1 + Math.max(0, p[1]) / v.wind_scale;

    const wx = this.wind[0] / windScale;
    const wz = this.wind[1] / windScale;

    const windSpeed = Math.hypot(wx, wz, 2.2);

    const wbx = wx * bx[0] + wz * bx[1];
    const wbz = wx * bz[0] + wz * bz[1];

    const windFactor = 0.5 * 1.225 * windSpeed *
                       (1 + v.pressure_centre / v.com) / m;

    const wxForce = windFactor *
      (v.drag[0] * wbx * bx[0] + v.drag[2] * wbz * bz[0]);

    const wzForce = windFactor *
      (v.drag[0] * wbx * bx[1] + v.drag[2] * wbz * bz[1]);

    const engines = this.selectEngines(
      forceRequest, bx, bz, wxForce, wzForce
    );

    let count = 0;
    let availableCount = 0;
    let ex = 0, ez = 0;

    for (let i = 0; i < this.n; ++i) {
      if (!engines[i]) continue;

      ++count;
      ex += v.engines[i][0];
      ez += v.engines[i][1];

      if (this.enabled[i] &&
          this.onTime[i] >= v.engine.start_delay - dt) {
        ++availableCount;
      }
    }

    if (count > 0) {
      ex /= count * v.com;
      ez /= count * v.com;
    }

    let throttleCount = count;

    if (availableCount > 0 && this.burnTime > 1) {
      throttleCount = availableCount;
    }

    const throttle = count > 0
      ? clamp(
          forceRequest /
          (Math.max(1, throttleCount) * v.engine.thrust),
          v.engine.min_throttle, 1
        )
      : 0.4;

    this.enabled = engines.slice();

    const trimAlpha = dt / (0.19 + dt);

    this.trim[0] += trimAlpha * (ex - this.trim[0]);
    this.trim[1] += trimAlpha * (ez - this.trim[1]);

    let tiltX = 0;
    let tiltZ = 0;

    // Steer with aerodynamic force during the booster coast.
    // The ship instead commands its initial rotation to upright.
    if (!this.ship) {
      const coastGoal = limit2(
        0.13 * (destX - p[0]),
        0.13 * (destZ - p[2]),
        19
      );

      const coastAX = 0.51 * (coastGoal[0] - u[0]);
      const coastAZ = 0.51 * (coastGoal[1] - u[2]);

      const b = dragScale * v.drag[0] / m;

      const lift = Math.max(
        4,
        dragScale * (v.drag[0] - v.drag[1]) *
        Math.max(0, -air[1]) / m
      );

      const coastTilt = limit2(
        -(coastAX + b * air[0]) / lift,
        -(coastAZ + b * air[2]) / lift,
        0.17
      );

      tiltX = coastTilt[0];
      tiltZ = coastTilt[1];
    }

    if (this.started) {
      const trimSiteX =
        this.trim[0] * bx[0] + this.trim[1] * bz[0];

      const trimSiteZ =
        this.trim[0] * bx[1] + this.trim[1] * bz[1];

      const trimPosition = !this.abort
        ? smooth((150 - h) / 90) * (this.pin - k)
        : 0;

      const errorX = destX - px - trimPosition * trimSiteX;
      const errorZ = destZ - pz - trimPosition * trimSiteZ;

      const distance = Math.hypot(errorX, errorZ);

      const stoppingA = this.abort
        ? 2.20
        : (this.ship ? 1.65 : 1.90);

      const positionGain = this.abort ? 0.34 : 0.325;

      const desiredSpeed = Math.min(
        this.abort ? 27 : 22,
        stopSpeed(distance, stoppingA, positionGain)
      );

      const velocityFactor = desiredSpeed /
                             Math.max(0.001, distance);

      let goalVX = errorX * velocityFactor;
      let goalVZ = errorZ * velocityFactor;

      if (!this.abort && h < 440) {
        const side = px * v.open_side[0] + pz * v.open_side[2];

        const approach =
          goalVX * v.open_side[0] + goalVZ * v.open_side[2];

        const safeApproach =
          -Math.sqrt(2 * 1.55 * Math.max(0, side + 3));

        if (approach < safeApproach) {
          goalVX += (safeApproach - approach) * v.open_side[0];
          goalVZ += (safeApproach - approach) * v.open_side[2];
        }
      }

      const velocityGain = this.abort ? 0.80 : 0.855;

      let accelX = velocityGain * (goalVX - vx);
      let accelZ = velocityGain * (goalVZ - vz);

      const accelLimit = this.abort
        ? 5.8
        : (this.ship ? 5.4 : 7.6);

      const accel = limit2(accelX, accelZ, accelLimit);

      accelX = accel[0];
      accelZ = accel[1];

      // Invert the local lateral aerodynamic model. Accounting for
      // the pressure-centre moment is important at high airspeed.
      const pressureFactor = 1 + v.pressure_centre / v.com;

      const bX = dragScale * v.drag[0] * pressureFactor / m;
      const bY = dragScale * v.drag[1] / m;
      const bZ = dragScale * v.drag[2] * pressureFactor / m;

      const horizontalAirX = air[0] * bx[0] + air[2] * bx[1];
      const horizontalAirZ = air[0] * bz[0] + air[2] * bz[1];

      const desiredAX = accelX * bx[0] + accelZ * bx[1];
      const desiredAZ = accelX * bz[0] + accelZ * bz[1];

      const plannedThrust = Math.max(
        7, G + prof.slope * prof.speed - airUp
      );

      const engineBlend = smooth((this.burnTime - 0.68) / 0.7);

      const thrustAccel = Math.max(
        6.8,
        plannedThrust * (1 - engineBlend) +
        engineBlend * (0.82 * T / m + 0.18 * plannedThrust)
      );

      const effX = Math.max(
        0.36 * thrustAccel,
        thrustAccel - (bX - bY) * Math.max(0, -air[1])
      );

      const effZ = Math.max(
        0.36 * thrustAccel,
        thrustAccel - (bZ - bY) * Math.max(0, -air[1])
      );

      const wantedX = (
        desiredAX + bX * horizontalAirX +
        thrustAccel * this.trim[0]
      ) / effX;

      const wantedZ = (
        desiredAZ + bZ * horizontalAirZ +
        thrustAccel * this.trim[1]
      ) / effZ;

      let poweredX = wantedX * bx[0] + wantedZ * bz[0];
      let poweredZ = wantedX * bx[1] + wantedZ * bz[1];

      let tiltLimit;

      if (this.abort) {
        const closing = smooth((range - 12) / 53);
        const heightAllowance = smooth((h - 3) / 23);

        tiltLimit = 0.115 +
          0.265 * Math.max(closing, heightAllowance);

        if (h < 5 && range < 30) tiltLimit = 0.13;
      } else {
        tiltLimit = 0.054 +
          0.078 * smooth((h - 7) / 19) +
          0.105 * smooth((h - 23) / 67) +
          0.073 * smooth((h - 85) / 180);
      }

      const limited = limit2(poweredX, poweredZ, tiltLimit);

      poweredX = limited[0];
      poweredZ = limited[1];

      const transition = this.ship
        ? smooth((this.burnTime - 0.04) / 0.85) *
          smooth((Y[1] - 0.55) / 0.37)
        : smooth((this.burnTime - 0.15) / 0.85);

      tiltX += transition * (poweredX - tiltX);
      tiltZ += transition * (poweredZ - tiltZ);

      // The final gust must not induce excessive angular velocity
      // at the catch pins, especially on the longer booster.
      if (!this.abort && h < 26) {
        const rate = 0.027 + 0.105 * smooth((h - 6) / 20);

        const delta = limit2(
          tiltX - this.lastTilt[0],
          tiltZ - this.lastTilt[1],
          rate * dt
        );

        tiltX = this.lastTilt[0] + delta[0];
        tiltZ = this.lastTilt[1] + delta[1];

        const absoluteLimit =
          0.055 + 0.10 * smooth((h - 5) / 21);

        const lastLimit = limit2(tiltX, tiltZ, absoluteLimit);

        tiltX = lastLimit[0];
        tiltZ = lastLimit[1];
      }
    }

    this.lastTilt = [tiltX, tiltZ];

    const horizontalTilt2 = tiltX * tiltX + tiltZ * tiltZ;

    const wantedY = [
      tiltX,
      Math.sqrt(Math.max(0.01, 1 - horizontalTilt2)),
      tiltZ
    ];

    // Tangent-plane attitude error, valid throughout the ship flip.
    const cosine = clamp(dot(Y, wantedY), -1, 1);
    const angle = Math.acos(cosine);
    const sine = Math.sqrt(Math.max(0, 1 - cosine * cosine));

    const angleScale = sine > 0.00001 ? angle / sine : 1;

    const errorX = dot(X, wantedY) * angleScale;
    const errorZ = dot(Z, wantedY) * angleScale;

    const spinX = dot(w, X);
    const spinY = dot(w, Y);
    const spinZ = dot(w, Z);

    const rateX = -spinZ;
    const rateZ = spinX;

    const gimbalAccel = T * v.com * Math.sin(0.212) / I;
    const finAccel = finAuthority / I;

    const angularBrake = Math.max(
      0.008, 0.53 * gimbalAccel + 0.65 * finAccel
    );

    const angularGain = 2.16;

    const desiredRate = Math.min(
      this.ship ? 1.05 : 0.68,
      stopSpeed(angle, angularBrake, angularGain)
    );

    const factor = desiredRate / Math.max(0.000001, angle);
    const rateGain = 7.05;

    let alphaX = rateGain * (errorX * factor - rateX);
    let alphaZ = rateGain * (errorZ * factor - rateZ);

    alphaX -= (Ir / I) * spinY * spinX;
    alphaZ -= (Ir / I) * spinY * spinZ;

    // Cancel measured engine imbalance and aerodynamic torque.
    const requiredX =
      I * alphaX - v.pressure_centre * Fx + momentX;

    const requiredZ =
      I * alphaZ - v.pressure_centre * Fz + momentZ;

    let gx = 0, gz = 0;

    if (T > 5000) {
      const scale = T * v.com;

      gx = -Math.asin(clamp(requiredX / scale, -0.55, 0.55));
      gz = -Math.asin(clamp(requiredZ / scale, -0.55, 0.55));

      const maxGimbal = Math.min(
        v.engine.gimbal,
        0.213 + 0.048 * smooth((angle - 0.12) / 0.3)
      );

      const limited = limit2(gx, gz, maxGimbal);

      gx = limited[0];
      gz = limited[1];
    }

    // Predict actuator slew; fins supply the moment that the
    // gimbal cannot supply during this integration interval.
    const gStep = limit2(
      gx - gy[0], gz - gy[1], v.engine.gimbal_rate * dt
    );

    const actualGX = gy[0] + gStep[0];
    const actualGZ = gy[1] + gStep[1];

    const residualX =
      requiredX + T * v.com * Math.sin(actualGX);

    const residualZ =
      requiredZ + T * v.com * Math.sin(actualGZ);

    let finX = 0, finZ = 0;

    if (finAuthority > 1) {
      finX = clamp(residualZ / finAuthority, -1, 1);
      finZ = clamp(-residualX / finAuthority, -1, 1);
    }

    const rollAuthority = 0.3 * finAuthority + 0.05 * T;

    const finY = rollAuthority > 1
      ? clamp(-4.3 * spinY * Ir / rollAuthority, -1, 1)
      : 0;

    return {
      engines,
      throttle,
      gimbal: [gx, gz],
      fins: [finX, finY, finZ]
    };
  }
}
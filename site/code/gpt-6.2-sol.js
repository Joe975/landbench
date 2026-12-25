const G = 9.81;
const UP = [0, 1, 0];

const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0]
];

function limit2(x, z, limit) {
  const r = Math.hypot(x, z);
  const k = r > limit ? limit / r : 1;
  return [k * x, k * z];
}

function hinge(x, width) {
  if (x <= 0) return [0, 0];
  if (x < width) return [x * x / (2 * width), x / width];
  return [x - width / 2, 1];
}

function segmentRange(x, z, tx, tz, cx, cz) {
  const dx = tx - x, dz = tz - z;
  const k = clamp(((cx - x) * dx + (cz - z) * dz) /
                  Math.max(0.001, dx * dx + dz * dz), 0, 1);
  return Math.hypot(x + k * dx - cx, z + k * dz - cz);
}

function stopSpeed(d, a, delay) {
  const b = a * delay;
  return Math.sqrt(b * b + 2 * a * Math.max(0, d)) - b;
}

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.ship = vehicle.stage === "ship";
    this.count = vehicle.engines.length;
    this.on = Array(this.count).fill(false);
    this.age = Array(this.count).fill(0);
    this.dead = Array(this.count).fill(false);
    this.prevFins = [0, 0, 0];
    this.noseRef = [0, 0];
    this.guideAccel = [0, 0];
    this.trim = [0, 0];
    this.verticalBias = 0;
    this.time = null;
    this.ignition = null;
    this.bankTime = -Infinity;
    this.gustUntil = -Infinity;
    this.floor = null;
    this.filteredForce = null;
    this.belly = null;
    this.wind = null;
    this.flip = false;
    this.upright = false;
    this.abort = false;
    this.entry = false;
    this.final = false;
    this.commit = false;
    this.primary = -1;
    this.detour = null;
    this.zone = null;
    this.shortField = false;
    this.parkSince = null;
    this.parkRelease = null;
    this.parkAlong = 10.5;
    this.tower = vehicle.solids.find(b => b.name === "the tower");
    const o = vehicle.open_side;
    const r = Math.hypot(o[0], o[2]) || 1;
    this.ox = o[0] / r;
    this.oz = o[2] / r;
  }

  safePoint(x, z) {
    return !this.v.keep_out.some(c =>
      Math.hypot(x - c.at[0], z - c.at[1]) < c.radius + 11) &&
      !this.v.solids.some(b =>
        Math.hypot(x - b.at[0], z - b.at[1]) < Math.hypot(...b.half) + 12);
  }

  landingPoint(x, z, vx, vz, shortField) {
    let best = null, cost = Infinity;
    const consider = (px, pz) => {
      if (!this.safePoint(px, pz)) return;
      const score = Math.hypot(px - x - 1.4 * vx, pz - z - 1.4 * vz);
      if (score < cost) {
        best = [px, pz];
        cost = score;
      }
    };
    if (shortField) {
      consider(x, z);
      for (const r of [10, 20, 35, 52, 73, 100, 133, 175, 220]) {
        for (let j = 0; j < 40; ++j) {
          const a = j * Math.PI / 20;
          consider(x + r * Math.cos(a), z + r * Math.sin(a));
        }
      }
    } else {
      for (const zone of this.v.zones) {
        for (const f of [0, 0.55, 0.86]) {
          for (let j = 0; j < (f ? 36 : 1); ++j) {
            const a = j * Math.PI / 18;
            consider(zone.at[0] + f * zone.radius * Math.cos(a),
                     zone.at[1] + f * zone.radius * Math.sin(a));
          }
        }
      }
    }
    return best || this.v.zones[0].at.slice();
  }

  profile(h, floor, highA) {
    const d = h - floor;
    const lowA = this.ship ? 1.65 : 2.05;
    const final = (this.abort ? 1.85 : 1.28) * clamp(1 - floor / 1.25, 0, 1);
    if (d < 0) {
      const w = final + 0.76 * d;
      return [Math.max(-5, w), w > -5 ? 0.76 : 0];
    }
    const [l, dl] = hinge(d - (this.abort ? 2.4 : 3.8) * final, 3.6);
    const [b, db] = hinge(d - (this.ship ? 22 : 14), this.ship ? 33 : 42);
    const w = Math.sqrt(final * final + 2 * lowA * l + 2 * (highA - lowA) * b);
    return [
      w,
      w > 0.001 ? (lowA * dl + (highA - lowA) * db) / w
                : (final === 0 ? Math.sqrt(lowA / 3.6) : 0)
    ];
  }

  engineOrder(ax, az, wx, wz, rho) {
    const live = i => !this.dead[i];
    if (this.ship) {
      if (this.primary < 0 || !live(this.primary)) {
        let best = Infinity;
        const v = this.v;
        const q = 0.5 * rho * (wx * wx + wz * wz);
        const k = 0.5 * rho * Math.hypot(wx, wz);
        const fX = k * v.drag[0] * (wx * ax[0] + wz * ax[2]);
        const fZ = k * v.drag[2] * (wx * az[0] + wz * az[2]);
        const residual = a => Math.sign(a) * Math.max(0, Math.abs(a) - 0.8 * q * v.fins);
        for (let i = 0; i < this.count; ++i) {
          if (!live(i)) continue;
          const [ex, ez] = v.engines[i];
          const score = Math.hypot(
            fX - residual(ex * v.dry * G - v.pressure_centre * fX) / v.com,
            fZ + residual(-ez * v.dry * G + v.pressure_centre * fZ) / v.com
          );
          if (score < best) { best = score; this.primary = i; }
        }
      }
      const order = [this.primary, 0, 1, 2];
      return order.filter((i, j) => i >= 0 && live(i) && order.indexOf(i) === j);
    }
    const pairs = [[3, 8], [4, 9], [5, 10], [6, 11], [7, 12]];
    const intact = pairs.filter(p => p.every(live));
    const order = [...(intact[0] || []), 0, 1, 2, ...intact.flat(), ...pairs.flat()];
    return order.filter((i, j) => live(i) && order.indexOf(i) === j);
  }

  step(s) {
    const v = this.v, e = v.engine, t = s.time;
    const dt = this.time === null ? v.step : clamp(t - this.time, 0.005, 0.06);
    this.time = t;
    const [x, y, z] = s.position;
    const [vx, vy, vz] = s.velocity;
    const ax = s.attitude.x, n = s.attitude.y, az = s.attitude.z;
    const spin = s.spin, air = s.airspeed;
    const body = a => [dot(a, ax), dot(a, n), dot(a, az)];
    const omega = body(spin);
    const nRate = cross(spin, n);
    const mass = 0.75 * (v.dry + s.fuel) + 0.25 * s.mass;
    const weight = mass * G, inertia = mass * v.gyration2;
    const hoverTime = s.fuel * e.exhaust / weight;
    const lean = Math.acos(clamp(n[1], -1, 1));
    const rawH = s.above_arms;
    const bottom = y - v.com * n[1];
    const pinL = v.pins - v.com;
    const pinX = x + pinL * n[0], pinZ = z + pinL * n[2];
    const pinVX = vx + pinL * nRate[0], pinVZ = vz + pinL * nRate[2];
    const speed = Math.hypot(vx, vz), pinSpeed = Math.hypot(pinVX, pinVZ);
    const levelRate = Math.hypot(...nRate);
    const rho = Math.min(1.225, 1.3 * Math.exp(-Math.max(0, y) / 7500));
    const airMag = Math.hypot(...air);
    const dragK = 0.5 * rho * airMag;
    const fin = Math.min(dragK * airMag, 60000) * v.fins;
    const drag = body(air).map((a, i) => -dragK * v.drag[i] * a);
    const dragWorld = ax.map((a, i) => a * drag[0] + n[i] * drag[1] + az[i] * drag[2]);
    const wx = vx - air[0], wz = vz - air[2];

    if (!this.belly) this.belly = n.slice();
    if (!this.abort && s.tower_go === false) {
      this.abort = true;
      this.commit = false;
      this.detour = null;
      this.zone = this.landingPoint(x, z, vx, vz, false);
      this.floor = null;
    }
    if (!this.wind) this.wind = [wx, wz];
    if (!this.abort && rawH < 8.5 &&
        Math.hypot(wx - this.wind[0], wz - this.wind[1]) > 5) {
      this.gustUntil = Math.max(this.gustUntil, t + 0.92);
    }
    const windAlpha = 1 - Math.exp(-dt / 1.4);
    this.wind[0] += windAlpha * (wx - this.wind[0]);
    this.wind[1] += windAlpha * (wz - this.wind[1]);

    let thrust = 0, mountX = 0, mountZ = 0, lostBurningEngine = false;
    for (let i = 0; i < this.count; ++i) {
      const ti = Math.max(0, s.engines[i].thrust || 0);
      this.age[i] = this.on[i] ? this.age[i] + dt : 0;
      if (!this.dead[i] && this.age[i] > e.start_delay + 0.38 && ti < 0.04 * e.thrust) {
        this.dead[i] = true;
        lostBurningEngine = true;
      }
      thrust += ti;
      mountX -= v.engines[i][1] * ti;
      mountZ += v.engines[i][0] * ti;
    }
    const extX = mountX + v.pressure_centre * drag[2];
    const extZ = mountZ - v.pressure_centre * drag[0];
    const gb = s.gimbal || [0, 0];
    const sgx = Math.sin(gb[0]), sgz = Math.sin(gb[1]);
    const cg = Math.cos(gb[0]) * Math.cos(gb[1]);

    const lever = v.gyration2 / v.com;
    const guideX = x + lever * n[0], guideZ = z + lever * n[2];
    const guideVX = vx + lever * nRate[0], guideVZ = vz + lever * nRate[2];
    const fgX = -(extZ + fin * this.prevFins[2]) / v.com;
    const fgZ =  (extX + fin * this.prevFins[0]) / v.com;
    const centripetal = cross(spin, nRate);
    const pointAccel = i => (thrust * cg * n[i] + dragWorld[i] +
                             fgX * ax[i] + fgZ * az[i]) / mass + lever * centripetal[i];
    const af = 1 - Math.exp(-dt / 0.22);
    this.guideAccel[0] += af * (clamp(pointAccel(0), -7, 7) - this.guideAccel[0]);
    this.guideAccel[1] += af * (clamp(pointAccel(2), -7, 7) - this.guideAccel[1]);

    const along = pinX * this.ox + pinZ * this.oz;
    const across = pinZ * this.ox - pinX * this.oz;
    const va = pinVX * this.ox + pinVZ * this.oz;
    const vc = pinVZ * this.ox - pinVX * this.oz;
    const centerAlong = x * this.ox + z * this.oz;
    const centerAcross = z * this.ox - x * this.oz;
    const alongV = vx * this.ox + vz * this.oz;
    const aim = 0.90;
    const catchRange = Math.hypot(along - aim, across);
    const h = this.abort ? bottom : rawH + pinL * (1 - n[1]);
    const baseY = y - h;
    const boosterCatch = !this.ship && !this.abort && !!this.tower;
    let parking = boosterCatch && this.parkRelease === null;
    let tx, tz, floorRequest;

    if (this.abort) {
      let range = Math.hypot(this.zone[0] - x, this.zone[1] - z);
      if (!this.shortField && bottom < 105 && vy > -14 && range > 45) {
        const toward = ((this.zone[0] - x) * vx + (this.zone[1] - z) * vz) / range;
        const travel = 2 * Math.sqrt(range / 3.25) - 0.24 * clamp(toward, -10, 18);
        if (hoverTime < travel + 0.8) {
          const short = this.landingPoint(x, z, vx, vz, true);
          const shortRange = Math.hypot(short[0] - x, short[1] - z);
          if (shortRange + 35 < range) {
            this.shortField = true;
            this.zone = short;
            this.detour = null;
            range = shortRange;
          }
        }
      }
      [tx, tz] = this.zone;
      floorRequest = Math.max(clamp((range - 8) * 0.16, 0, 27),
                              clamp((speed - 2.2) * 0.74, 0, 16));
      if (bottom < 8 && (range > 7 || speed > 2.4 || lean > 0.16)) {
        floorRequest = Math.max(2.4, floorRequest);
      }
    } else {
      if (centerAlong > 2.3 && (Math.abs(centerAcross) < 55 || centerAlong > 14)) {
        this.entry = true;
      }
      if (centerAlong > -0.8 && catchRange < 5 && speed < 3.5) this.entry = true;

      // The booster brakes above the roof first. Release the height floor
      // only after it has made a slow, upright arrival on the open side.
      if (parking) {
        const staged = this.ignition !== null && Math.abs(vy) < 12 &&
          centerAlong > 6.0 && centerAlong < 21 &&
          centerAlong + 1.8 * alongV > 5.3 && Math.abs(centerAcross) < 9.0 &&
          speed < 2.8 && Math.hypot(guideVX, guideVZ) < 3.1 &&
          lean < 0.135 && levelRate < 0.098;
        if (!staged) this.parkSince = null;
        else if (this.parkSince === null) this.parkSince = t;
        else if (t - this.parkSince >= 0.42) {
          this.parkRelease = t;
          this.parkAlong = clamp(centerAlong, 6.5, 14);
          this.entry = true;
          this.detour = null;
          parking = false;
        }
      }

      let destination = this.entry ? aim : 10;
      if (parking) destination = 10.5;
      else if (boosterCatch) {
        const u = clamp((t - this.parkRelease) / 4.9, 0, 1);
        destination = this.parkAlong + (aim - this.parkAlong) * u * u * (3 - 2 * u);
      }
      tx = destination * this.ox;
      tz = destination * this.oz;

      const predictedRange = Math.hypot(along - aim + 1.4 * va, across + 1.4 * vc);
      if (!parking && !this.final && this.entry && catchRange < 4.6 &&
          predictedRange < 4.4 && speed < 1.6 && levelRate < 0.11) this.final = true;
      if (this.final && !this.commit && (catchRange > 7 || speed > 3.1)) this.final = false;
      floorRequest = Math.max(
        clamp(0.30 * (Math.max(catchRange, 0.78 * predictedRange) - 4), 0, 30),
        clamp(0.78 * (speed - 2), 0, 17)
      );
      if (!this.final) floorRequest = Math.max(floorRequest, this.entry ? 4.8 : 10);
      if (parking) {
        floorRequest = Math.max(floorRequest, this.tower.top + v.com + v.hull + 14 - baseY);
      }

      const c = v.catch;
      const lowFuel = hoverTime < 6.5;
      const margin = lowFuel ? 0.91 : 0.75;
      const crossMargin = lowFuel ? 0.89 : 0.68;
      const ready = this.entry && !parking && !this.detour &&
        Math.abs(along) < margin * c.along &&
        Math.abs(across) < crossMargin * c.across &&
        Math.abs(along + 0.64 * va) < 0.91 * c.along &&
        Math.abs(across + 0.64 * vc) < 0.84 * c.across &&
        speed < (lowFuel ? 0.90 : 0.71) * c.drift &&
        pinSpeed < (lowFuel ? 0.95 : 0.84) * c.drift &&
        lean < (lowFuel ? 0.96 : 0.89) * c.lean && levelRate < 0.075;
      const gust = t < this.gustUntil && !lowFuel;
      if (ready && !gust && rawH < 0.80) this.commit = true;
      if (!this.commit && rawH < 9.0 && (!ready || gust)) {
        floorRequest = Math.max(floorRequest, gust ? 2.8 : 2.3);
      }
      if (this.commit) floorRequest = 0;
    }

    let avoidX = 0, avoidZ = 0;
    if (this.detour && Math.hypot(x - this.detour[0], z - this.detour[1]) < 4.8) {
      this.detour = null;
    }
    if (!this.commit) {
      for (const b of v.solids) {
        // On the planned booster overflight the roof floor is already
        // active. On the subsequent approach use a continuous speed limit.
        if (boosterCatch && b === this.tower &&
            (parking || centerAlong > -5.8)) continue;
        const [bx, bz] = b.at;
        const r = Math.hypot(...b.half) + v.hull + 5.4;
        const dx = x - bx, dz = z - bz;
        const range = Math.max(0.1, Math.hypot(dx, dz));
        const radial = (dx * vx + dz * vz) / range;
        const direct = segmentRange(x, z, tx, tz, bx, bz) < r;
        const moving = segmentRange(x, z, x + 1.8 * vx, z + 1.8 * vz, bx, bz) < r + 1;
        const clearY = b.top + v.com + v.hull + 9;
        if ((direct || moving) && y > clearY - 9) {
          floorRequest = Math.max(floorRequest, clearY - baseY);
        }
        if (bottom + Math.min(0, 1.7 * vy) > b.top + 9) continue;
        if (direct && !this.detour && y <= clearY - 9) {
          const a = Math.atan2(dz, dx);
          const side = Math.sin(Math.atan2(tz - bz, tx - bx) - a) >= 0 ? 1 : -1;
          const turn = a + side * (range < r ? 0.46 : 0.89);
          this.detour = [bx + (r + 7) * Math.cos(turn), bz + (r + 7) * Math.sin(turn)];
        }
        if (range < r + 19 && (moving || range < r + 3.5)) {
          const allowed = stopSpeed(range - r - 1.0, 1.25, 0.9);
          const a = clamp(1.08 * (-radial - allowed) + 0.52 * Math.max(0, r + 1 - range), 0, 5);
          avoidX += a * dx / range;
          avoidZ += a * dz / range;
        }
      }
    }
    if (this.detour && !this.commit) {
      [tx, tz] = this.detour;
      floorRequest = Math.max(floorRequest, 10);
    }

    const closingLane = boosterCatch && !parking;
    const floorRate = h < 10 ? 3.4 : closingLane ? 21 : 9;
    if (this.floor === null || this.ignition === null) this.floor = floorRequest;
    else this.floor += clamp(floorRequest - this.floor, -floorRate * dt, 34 * dt);

    const liveCount = this.dead.reduce((sum, dead) => sum + (dead ? 0 : 1), 0);
    const reserveCount = Math.max(1, Math.min(liveCount, this.count - 1));
    const highA = this.ship
      ? clamp(0.94 * reserveCount * e.thrust / mass - G + 1.8, 5.0, 17.4)
      : clamp(0.87 * reserveCount * e.thrust / mass - G, 25, 75);
    const down = Math.max(0, -vy);
    const coastA = clamp(G - (this.ship ? 0.70 : 1) * dragWorld[1] / mass, -24, 11);
    const atBrakeCurve = (delay, margin) => {
      const hp = h - Math.max(0, down * delay + 0.5 * coastA * delay * delay);
      return Math.max(0, down + coastA * delay) + margin >= this.profile(hp, this.floor, highA)[0];
    };
    if (this.ship && !this.flip && atBrakeCurve(5.15, 5.5)) this.flip = true;
    if (this.ignition === null &&
        atBrakeCurve(this.ship ? 0.93 + 1.66 * Math.min(lean, 1.68) : parking ? 1.04 : 0.93,
                     this.ship ? 4.5 : 2.8)) {
      this.ignition = t;
      this.bankTime = t + 0.95;
      this.flip = true;
    }
    const lit = this.ignition !== null;
    const since = lit ? t - this.ignition : 0;
    if (lean < 0.23) this.upright = true;

    const dirY = n[1] * cg + ax[1] * sgx + az[1] * sgz;
    const measuredAy = (thrust * dirY + dragWorld[1]) / mass - G;
    const lead = this.ship ? 0.31 : 0.29;
    const futureV = vy + lead * measuredAy;
    const futureH = h + lead * vy + 0.5 * lead * lead * measuredAy;
    let [wRef, slope] = this.profile(futureH, this.floor, closingLane ? 4.2 : highA);
    if (closingLane && wRef > 13.8) {
      wRef = 13.8;
      slope = 0;
    }
    const vErr = futureV + wRef;
    if (lit && Math.abs(vy) < 11 && lean < 0.33 && thrust > 0.35 * weight) {
      this.verticalBias = clamp(this.verticalBias - 0.23 * dt * vErr, -0.55, 0.55);
    } else {
      this.verticalBias *= Math.exp(-dt);
    }
    const accelY = clamp(-slope * futureV - (this.ship ? 1.19 : 1.24) * vErr +
                         this.verticalBias, -8.3, highA + (this.ship ? 13 : 25));
    const force = Math.max(0, mass * (G + accelY) - dragWorld[1]) /
                  clamp(0.45 * dirY + 0.55 * n[1], 0.43, 1);
    if (this.filteredForce === null || !lit) this.filteredForce = force;
    else this.filteredForce += (1 - Math.exp(-dt / 0.17)) * (force - this.filteredForce);

    let engines = Array(this.count).fill(false), throttle = e.min_throttle;
    if (lit && liveCount && s.fuel > 0) {
      const minimum = Math.min(liveCount, this.ship ? 1 : 2);
      let size = this.on.filter((on, i) => on && !this.dead[i]).length;
      if (since < 0.94 || (this.ship && lean > 0.66) || (parking && down > 95)) {
        size = liveCount;
      } else if (size < minimum) {
        size = minimum;
      } else if (t >= this.bankTime || lostBurningEngine) {
        const downSize = clamp(Math.ceil(this.filteredForce / (0.81 * e.thrust)), minimum, liveCount);
        const upSize = clamp(Math.ceil(force / (0.92 * e.thrust)), minimum, liveCount);
        if (force > 0.975 * size * e.thrust && upSize > size) {
          size = upSize;
          this.bankTime = t + 0.65;
        } else if (t >= this.bankTime && downSize < size && force < 0.92 * downSize * e.thrust) {
          size = downSize;
          this.bankTime = t + 0.33;
        }
      }
      if (size >= liveCount) engines = this.dead.map(d => !d);
      else {
        const order = this.engineOrder(ax, az, wx, wz, rho);
        for (let i = 0; i < size; ++i) engines[order[i]] = true;
      }
      const decay = Math.exp(-lead / e.spool);
      let response = 0;
      for (let i = 0; i < this.count; ++i) {
        if (!engines[i]) continue;
        const wait = Math.max(0, e.start_delay - this.age[i]);
        response += 1 - Math.exp(-Math.max(0, lead - wait) / e.spool);
      }
      const denom = e.thrust * Math.max(0.65 * size * (1 - decay), response);
      const targetForce = this.ship && lean > 0.66
        ? Math.max(force, 0.55 * size * e.thrust) : force;
      throttle = clamp((targetForce - decay * thrust) / Math.max(1, denom), e.min_throttle, 1);
      if (since < e.start_delay + 0.10) throttle = 1;
    }

    const spare = a => Math.sign(a) * Math.max(0, Math.abs(a) - 0.80 * fin);
    const trimX = -spare(extZ) / v.com, trimZ = spare(extX) / v.com;
    const trimFx = ax[0] * trimX + az[0] * trimZ;
    const trimFz = ax[2] * trimX + az[2] * trimZ;
    let ux = ax[0], uz = ax[2], ur = Math.hypot(ux, uz);
    if (ur < 0.25) { ux = az[2]; uz = -az[0]; ur = Math.hypot(ux, uz); }
    ux /= Math.max(0.001, ur);
    uz /= Math.max(0.001, ur);
    const steerThrust = clamp(0.69 * thrust + 0.31 * force, 0.83 * weight,
                              Math.max(weight, liveCount * e.thrust));
    const solveTilt = (accX, accZ, equilibrium) => {
      const speedFraction = equilibrium ? 0 : 0.40;
      const vxAir = -wx + speedFraction * vx, vzAir = -wz + speedFraction * vz;
      const ay = equilibrium ? clamp(air[1], -4, 4) : air[1];
      const k = 0.5 * rho * Math.hypot(vxAir, ay, vzAir);
      const thrustY = equilibrium ? weight : steerThrust;
      const fx = mass * accX - trimFx, fz = mass * accZ - trimFz;
      const solve = (bx, bz, d) =>
        (fx * bx + fz * bz + k * d * (vxAir * bx + vzAir * bz)) /
        Math.max(0.54 * thrustY, thrustY + k * ay * (d - v.drag[1]));
      const a = solve(ux, uz, v.drag[0]), b = solve(-uz, ux, v.drag[2]);
      return [ux * a - uz * b, uz * a + ux * b];
    };

    const steady = limit2(...solveTilt(0, 0, true), 0.16);
    const trimAlpha = 1 - Math.exp(-dt / 0.47);
    this.trim[0] += trimAlpha * (steady[0] - this.trim[0]);
    this.trim[1] += trimAlpha * (steady[1] - this.trim[1]);
    const terminal = !parking && !this.abort && this.entry && !this.detour
      ? clamp((20 - catchRange) / 15, 0, 1) * clamp((34 - rawH) / 19, 0, 1) : 0;
    const adjust = terminal * (pinL - lever);

    // Guide the point at which gimbal translation and gimbal-induced
    // angular acceleration cancel. Offset the target for pin trim.
    const preview = this.abort ? 0.38 : parking ? 0.71 : 0.53;
    const dx = tx - guideX - adjust * this.trim[0] - preview * guideVX;
    const dz = tz - guideZ - adjust * this.trim[1] - preview * guideVZ;
    const range = Math.hypot(dx, dz);
    const brake = this.abort ? 2.7 : parking ? 1.05 : this.ship ? 1.05 : 1.27;
    const vTarget = Math.min(
      this.abort ? 29 : parking ? 13 : closingLane ? 6 : this.ship ? 15 : 18,
      stopSpeed(range, brake, this.abort ? 0.44 : parking ? 0.87 : 0.68),
      (this.abort ? 0.47 : parking ? 0.36 : 0.41 - 0.10 * terminal) * range
    );
    let targetVX = vTarget * dx / Math.max(0.01, range);
    let targetVZ = vTarget * dz / Math.max(0.01, range);
    if (closingLane) {
      const allowed = stopSpeed(centerAlong + 6.8 + 0.6 * Math.min(0, alongV), 1.03, 1.15);
      const delta = Math.max(0, -allowed - targetVX * this.ox - targetVZ * this.oz);
      targetVX += delta * this.ox;
      targetVZ += delta * this.oz;
    }
    const gain = this.abort ? 0.95 : parking ? 0.93 : 1.03 - 0.10 * terminal;
    const latLimit = this.abort ? 5.5 : clamp(2.5 + 0.081 * steerThrust / mass, 3.1, 7);
    const [accX, accZ] = limit2(
      gain * (targetVX - guideVX - 0.30 * this.guideAccel[0]) + avoidX,
      gain * (targetVZ - guideVZ - 0.30 * this.guideAccel[1]) + avoidZ,
      latLimit
    );

    let nose = UP;
    if (this.ship && !this.flip) {
      nose = this.belly;
    } else if (lit && (!this.ship || this.upright)) {
      let [hx, hz] = solveTilt(accX, accZ, false);
      let tiltCap;
      if (this.abort) {
        tiltCap = 0.15 + 0.30 * clamp((bottom - 3) / 17, 0, 1);
      } else if (this.commit) {
        tiltCap = 0.062;
      } else {
        const close = this.final ? clamp((9 - rawH) / 8, 0, 1) : 0;
        const cruiseTilt = parking ? 0.238 : closingLane ? 0.205 : 0.294;
        tiltCap = cruiseTilt * (1 - close) + 0.108 * close;
      }
      if (closingLane && !this.commit && bottom < this.tower.top + 12) {
        const allowable = clamp((centerAlong + 10.7) / (v.length - v.com), 0.035, tiltCap);
        const delta = Math.max(0, -allowable - hx * this.ox - hz * this.oz);
        hx += delta * this.ox;
        hz += delta * this.oz;
      }
      const blend = clamp((since - e.start_delay) / 0.70, 0, 1);
      const goal = limit2(hx * blend, hz * blend, tiltCap);
      const step = limit2((goal[0] - this.noseRef[0]) / 0.19,
                          (goal[1] - this.noseRef[1]) / 0.19, this.ship ? 0.31 : 0.27);
      this.noseRef[0] += step[0] * dt;
      this.noseRef[1] += step[1] * dt;
      const [nx, nz] = limit2(this.noseRef[0], this.noseRef[1], tiltCap);
      nose = [nx, Math.sqrt(1 - nx * nx - nz * nz), nz];
    } else if (!this.ship && atBrakeCurve(1.65, 2)) {
      const k = 0.042 / Math.max(8, range);
      nose = [k * dx, Math.sqrt(1 - k * k * (dx * dx + dz * dz)), k * dz];
    }

    const actualAX = (extX - thrust * v.com * sgz + fin * this.prevFins[0]) / inertia;
    const actualAZ = (extZ + thrust * v.com * sgx + fin * this.prevFins[2]) / inertia;
    const turn = cross(n, nose);
    const sn = Math.hypot(...turn);
    const angle = Math.atan2(sn, clamp(dot(n, nose), -1, 1));
    const turnB = sn > 1e-6 ? body(turn) : [angle > 1 ? 1 : 0, 0, 0];
    const turnScale = sn > 1e-6 ? angle / sn : angle;
    const errX = turnB[0] * turnScale - 0.076 * omega[0];
    const errZ = turnB[2] * turnScale - 0.076 * omega[2];
    const err = Math.hypot(errX, errZ);
    const authority = clamp((fin + thrust * v.com * Math.sin(e.gimbal)) / inertia, 0.056, 1.55);
    const flipping = this.ship && this.flip && !this.upright;
    const turnRate = Math.min(flipping ? 0.96 : 0.61,
                              (flipping ? 1.78 : 1.26) * err,
                              0.83 * Math.sqrt(2 * authority * err));
    const kr = flipping ? 3.36 : 2.98;
    const needX = inertia * kr * (turnRate * errX / Math.max(1e-6, err) -
                                 omega[0] - 0.10 * actualAX) - extX;
    const needZ = inertia * kr * (turnRate * errZ / Math.max(1e-6, err) -
                                 omega[2] - 0.10 * actualAZ) - extZ;

    let gimbal = [0, 0];
    if (thrust > 10000 || engines.some(Boolean)) {
      const arm = v.com * Math.max(thrust, 0.23 * weight);
      const gx = Math.asin(clamp(spare(needZ) / arm, -0.6, 0.6));
      const gz = Math.asin(clamp(-spare(needX) / arm, -0.6, 0.6));
      gimbal = limit2(gx, gz, e.gimbal);
    }
    const gStep = limit2(gimbal[0] - gb[0], gimbal[1] - gb[1], e.gimbal_rate * dt);
    const gx = gb[0] + gStep[0], gz = gb[1] + gStep[1];
    const fins = [
      clamp((needX + thrust * v.com * Math.sin(gz)) / Math.max(1, fin), -1, 1),
      clamp(-2.4 * mass * v.roll_gyration2 * omega[1] /
            Math.max(1, 0.3 * fin + 0.05 * thrust), -1, 1),
      clamp((needZ - thrust * v.com * Math.sin(gx)) / Math.max(1, fin), -1, 1)
    ];
    this.prevFins = fins.slice();
    for (let i = 0; i < this.count; ++i) if (!engines[i] || !this.on[i]) this.age[i] = 0;
    this.on = engines.slice();
    return { engines, throttle, gimbal, fins };
  }
}
export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.isShip = vehicle.stage === 'ship';
    this.nEng = vehicle.engines.length;
    this.g = 9.81;

    const os = vehicle.open_side;
    const osL = Math.hypot(os[0], os[2]) || 1;
    this.openSide = [os[0] / osL, 0, os[2] / osL];
    this.acrossSide = [-this.openSide[2], 0, this.openSide[0]];
    this.pinOffset = vehicle.pins - vehicle.com;
    this.lEff = vehicle.gyration2 / vehicle.com;

    this.phase = 'COAST'; // 'COAST' | 'FLIP' | 'BURN'
    this.prevTime = null;
    this.burnTime = 0;
    this.lastShedTime = -10;
    this.bellySign = null;
    this.abortZone = null;

    this.dead = new Array(this.nEng).fill(false);
    this.cmdOnTimer = new Array(this.nEng).fill(0);
    this.cmdEngines = new Array(this.nEng).fill(false);
    this.lastCmd = {
      engines: new Array(this.nEng).fill(false),
      throttle: vehicle.engine.min_throttle,
      gimbal: [0, 0],
      fins: [0, 0, 0]
    };

    this.windFilt = [0, 0, 0];
    this.viY = 0;
    this.intEp = [0, 0];
  }

  step(sensors) {
    const v = this.v;
    const dt = (this.prevTime !== null && sensors.time > this.prevTime)
      ? Math.min(0.1, sensors.time - this.prevTime)
      : (v.step || 0.02);
    this.prevTime = sensors.time;

    const clamp = (x, lo, hi) => (x < lo ? lo : x > hi ? hi : x);
    const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const cross = (a, b) => [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
    const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
    const norm = (a) => Math.hypot(a[0], a[1], a[2]);
    const normalize = (a, fallback = [0, 1, 0]) => {
      const n = norm(a);
      return n > 1e-8 ? [a[0] / n, a[1] / n, a[2] / n] : fallback.slice();
    };
    const toBody = (w, att) => [dot(w, att.x), dot(w, att.y), dot(w, att.z)];
    const toSite = (b, att) => [
      b[0] * att.x[0] + b[1] * att.y[0] + b[2] * att.z[0],
      b[0] * att.x[1] + b[1] * att.y[1] + b[2] * att.z[1],
      b[0] * att.x[2] + b[1] * att.y[2] + b[2] * att.z[2]
    ];

    const pos = sensors.position;
    const vel = sensors.velocity;
    const att = sensors.attitude;
    const spin = sensors.spin;
    const omegaBody = toBody(spin, att);
    const mass = Math.max(v.dry * 0.8, sensors.mass || (v.dry + sensors.fuel));
    const Ixz = mass * v.gyration2;
    const Iy = mass * v.roll_gyration2;
    const T1 = v.engine.thrust;
    const minThr = v.engine.min_throttle;
    const aboveArms = sensors.above_arms;
    const h = pos[1];

    // Engine health & actual thrust / torque estimation
    let T_actual = 0;
    let tauOffX = 0;
    let tauOffZ = 0;
    for (let i = 0; i < this.nEng; i++) {
      if (this.cmdEngines[i]) {
        this.cmdOnTimer[i] += dt;
      } else {
        this.cmdOnTimer[i] = 0;
      }
      const thr = (sensors.engines[i] && Number.isFinite(sensors.engines[i].thrust))
        ? sensors.engines[i].thrust
        : 0;
      if (this.cmdOnTimer[i] > 0.72 && sensors.fuel > 50 && thr < 0.05 * T1) {
        this.dead[i] = true;
      }
      T_actual += thr;
      const [ex, ez] = v.engines[i];
      tauOffX += -ez * thr;
      tauOffZ += ex * thr;
    }

    // Aerodynamics & external wind estimate
    const rho = Math.min(1.225, 1.3 * Math.exp(-h / 7500));
    const vAirBody = toBody(sensors.airspeed, att);
    const vAirMag = norm(vAirBody);
    const q = 0.5 * rho * vAirMag * vAirMag;
    const FaeroBody = [
      -0.5 * rho * vAirMag * vAirBody[0] * v.drag[0],
      -0.5 * rho * vAirMag * vAirBody[1] * v.drag[1],
      -0.5 * rho * vAirMag * vAirBody[2] * v.drag[2]
    ];
    const FaeroSite = toSite(FaeroBody, att);
    const tauAeroBody = [
      v.pressure_centre * FaeroBody[2],
      0,
      -v.pressure_centre * FaeroBody[0]
    ];
    const windSite = sub(vel, sensors.airspeed);
    const wAlpha = dt / (0.6 + dt);
    this.windFilt[0] += wAlpha * (windSite[0] - this.windFilt[0]);
    this.windFilt[1] += wAlpha * (windSite[1] - this.windFilt[1]);
    this.windFilt[2] += wAlpha * (windSite[2] - this.windFilt[2]);

    // Steady-state gimbal trim for active offset torque
    let gxTrim = 0;
    let gzTrim = 0;
    if (T_actual > 1e4) {
      gxTrim = Math.asin(clamp(-tauOffZ / (T_actual * v.com), -0.95, 0.95));
      gzTrim = Math.asin(clamp(tauOffX / (T_actual * v.com), -0.95, 0.95));
      const gTrimNorm = Math.hypot(gxTrim, gzTrim);
      if (gTrimNorm > v.engine.gimbal) {
        gxTrim *= v.engine.gimbal / gTrimNorm;
        gzTrim *= v.engine.gimbal / gTrimNorm;
      }
    }

    // Phase management & Ignition trigger (needed before percussion-point selection)
    const abort = sensors.tower_go === false;
    const aDragY = FaeroSite[1] / mass;
    if (this.phase === 'COAST') {
      if (this.isShip) {
        if (this.bellySign === null) {
          this.bellySign = att.x[1] >= 0 ? 1 : -1;
        }
        if (att.y[1] > 0.75) {
          const aBrake = (0.78 * 2 * T1) / mass - this.g;
          const tDelay = v.engine.start_delay + v.engine.spool;
          const vAfter = vel[1] + (aDragY - this.g) * tDelay;
          const hAfter = aboveArms + vel[1] * tDelay + 0.5 * (aDragY - this.g) * tDelay * tDelay;
          const dStop = vAfter < 0 ? 50 + Math.max(0, vAfter * vAfter - 166) / (2 * Math.max(4, aBrake)) : 0;
          if (hAfter <= dStop + 20 || (abort && pos[1] < 320)) {
            this.phase = 'BURN';
            this.burnTime = 0;
          }
        } else {
          const tDelay = 1.95;
          const aBrake = (0.78 * 2 * T1) / mass - this.g;
          const vAfter = vel[1] + (aDragY - this.g) * tDelay;
          const hAfter = aboveArms + vel[1] * tDelay + 0.5 * (aDragY - this.g) * tDelay * tDelay;
          const dBrake = vAfter < 0 ? 50 + Math.max(0, vAfter * vAfter - 166) / (2 * Math.max(4, aBrake)) : 0;
          if (hAfter <= dBrake + 15 || (abort && pos[1] < 380)) {
            this.phase = 'FLIP';
            this.burnTime = 0;
          }
        }
      } else {
        const aBrake = (0.72 * 12 * T1) / mass + 0.35 * Math.max(0, aDragY) - this.g;
        const tDelay = v.engine.start_delay + v.engine.spool;
        const vAfter = vel[1] + (aDragY - this.g) * tDelay;
        const hAfter = aboveArms + vel[1] * tDelay + 0.5 * (aDragY - this.g) * tDelay * tDelay;
        const dStop = vAfter < 0 ? 140 + Math.max(0, vAfter * vAfter - 2776) / (2 * Math.max(10, aBrake)) : 0;
        if (hAfter <= dStop + 20 || (abort && pos[1] < 400)) {
          this.phase = 'BURN';
          this.burnTime = 0;
        }
      }
    } else if (this.phase === 'FLIP') {
      this.burnTime += dt;
      if (att.y[1] > 0.88) {
        this.phase = 'BURN';
        this.burnTime = 0;
      }
    } else {
      this.burnTime += dt;
    }

    // Center-of-percussion point eliminates tail-wags-dog RHP zero when upright in BURN
    const usePerc = (this.phase === 'BURN' && att.y[1] > 0.85);
    const effLever = usePerc ? this.lEff : 0;
    const ctrlPosHoriz = [
      pos[0] + effLever * att.y[0],
      pos[2] + effLever * att.y[2]
    ];
    const spinCrossY = cross(spin, att.y);
    const ctrlVelHoriz = [
      vel[0] + effLever * spinCrossY[0],
      vel[2] + effLever * spinCrossY[2]
    ];

    // Determine Abort vs Catch target
    let targetHoriz = [0, 0];
    let targetAlt = aboveArms;
    let isTouchdownGround = false;

    const alongPos = dot([pos[0], 0, pos[2]], this.openSide);
    const acrossPos = dot([pos[0], 0, pos[2]], this.acrossSide);

    if (!abort) {
      let aimAlong = 0;
      let aimAcross = 0;
      if (aboveArms > 25) {
        aimAlong = 10;
      } else if (aboveArms > 6) {
        aimAlong = 10 * ((aboveArms - 6) / 19);
      }

      if (aboveArms < 120 && alongPos < -2.0 && Math.abs(acrossPos) < 13) {
        aimAlong = Math.max(aimAlong, 6);
        if (alongPos < -6) {
          aimAcross = acrossPos >= 0 ? 14 : -14;
        }
      }

      const pinTargetX = aimAlong * this.openSide[0] + aimAcross * this.acrossSide[0];
      const pinTargetZ = aimAlong * this.openSide[2] + aimAcross * this.acrossSide[2];

      // Open-loop pin-to-ctrlPos offset from external wind & engine trim
      const wSpd = Math.hypot(this.windFilt[0], this.windFilt[2]);
      const wDrag = this.isShip ? v.drag[2] : v.drag[0];
      const fWindX = 0.5 * rho * wSpd * this.windFilt[0] * wDrag;
      const fWindZ = 0.5 * rho * wSpd * this.windFilt[2] * wDrag;
      const leanWindX = clamp(-fWindX / (mass * this.g), -0.055, 0.055);
      const leanWindZ = clamp(-fWindZ / (mass * this.g), -0.055, 0.055);
      const trimSite = T_actual > 1e4
        ? toSite([Math.sin(gxTrim), 0, Math.sin(gzTrim)], att)
        : [0, 0, 0];
      const ssLeanX = clamp(leanWindX - trimSite[0], -0.06, 0.06);
      const ssLeanZ = clamp(leanWindZ - trimSite[2], -0.06, 0.06);

      const offsetBlend = clamp((20 - aboveArms) / 12, 0, 1);
      const remArm = this.pinOffset - effLever;
      targetHoriz = [
        pinTargetX - offsetBlend * remArm * ssLeanX,
        pinTargetZ - offsetBlend * remArm * ssLeanZ
      ];
      targetAlt = aboveArms;
    } else {
      isTouchdownGround = true;
      const bottomH = pos[1] - v.com * Math.max(0, att.y[1]);

      if (!this.abortZone && v.zones && v.zones.length > 0) {
        let best = v.zones[0];
        let bestScore = Infinity;
        for (const z of v.zones) {
          const dx = z.at[0] - (pos[0] + vel[0] * 2.5);
          const dz = z.at[1] - (pos[2] + vel[2] * 2.5);
          const d = Math.hypot(dx, dz);
          if (d < bestScore) {
            bestScore = d;
            best = z;
          }
        }
        this.abortZone = best;
      }

      const zone = this.abortZone || { at: [190, 200], radius: 90 };
      let tx = zone.at[0];
      let tz = zone.at[1];
      const distToZone = Math.hypot(tx - pos[0], tz - pos[2]);

      const lowFuelCrit = sensors.fuel < (this.isShip ? 1600 : 3500);
      if (lowFuelCrit && distToZone > zone.radius - 15) {
        tx = pos[0];
        tz = pos[2];
        if (v.keep_out) {
          for (const ko of v.keep_out) {
            const dx = tx - ko.at[0];
            const dz = tz - ko.at[1];
            const d = Math.hypot(dx, dz);
            const safeR = ko.radius + v.hull + 8;
            if (d < safeR) {
              const ux = d > 1e-3 ? dx / d : 1;
              const uz = d > 1e-3 ? dz / d : 0;
              tx = ko.at[0] + ux * (safeR + 10);
              tz = ko.at[1] + uz * (safeR + 10);
            }
          }
        }
        targetHoriz = [tx, tz];
        targetAlt = Math.max(0, bottomH);
      } else {
        if (pos[1] - v.com < 155 && v.solids) {
          for (const s of v.solids) {
            if (pos[1] - v.com < s.top + 15) {
              const dx = pos[0] - s.at[0];
              const dz = pos[2] - s.at[1];
              const d = Math.hypot(dx, dz);
              const safeR = Math.hypot(s.half[0], s.half[1]) + v.hull + 12;
              if (d < safeR * 1.8) {
                const ux = d > 1e-3 ? dx / d : 0.7;
                const uz = d > 1e-3 ? dz / d : 0.7;
                tx = pos[0] + ux * 40;
                tz = pos[2] + uz * 40;
              }
            }
          }
        }
        targetHoriz = [tx, tz];
        targetAlt = distToZone > zone.radius * 0.55 ? 115 : Math.max(0, bottomH);
      }
    }

    // Desired vertical velocity & feedforward deceleration
    let vyDes = -1.1;
    let ayFF = 0;
    let kpVy = 2.0;
    const isAbortCruise = abort && this.abortZone &&
      Math.hypot(this.abortZone.at[0] - pos[0], this.abortZone.at[1] - pos[2]) > this.abortZone.radius * 0.55 &&
      !(sensors.fuel < (this.isShip ? 1600 : 3500));

    if (isAbortCruise) {
      const cruiseAlt = 115;
      vyDes = clamp((cruiseAlt - pos[1]) * 0.45, -6, 12);
      kpVy = 1.5;
    } else {
      const hRem = Math.max(0, targetAlt);
      let vTouch = isTouchdownGround ? 2.0 : 1.1;
      if (!isTouchdownGround && hRem < 2.5 && sensors.fuel > 1500) {
        const armsVal = Array.isArray(sensors.arms)
          ? Math.max(Math.abs(sensors.arms[0] || 0), Math.abs(sensors.arms[1] || 0))
          : Math.abs(sensors.arms || 0);
        if (armsVal > v.catch.arms * 0.85) {
          vTouch = 0.35;
        }
      }

      if (hRem <= 20) {
        const vMag = vTouch + 0.15 * hRem;
        vyDes = -vMag;
        ayFF = 0.15 * vMag;
      } else if (!this.isShip) {
        if (hRem <= 60) {
          vyDes = -Math.sqrt(16 + 2 * 4.5 * (hRem - 20));
          ayFF = 4.5;
        } else if (hRem <= 140) {
          vyDes = -Math.sqrt(376 + 2 * 15.0 * (hRem - 60));
          ayFF = 15.0;
        } else {
          vyDes = -Math.sqrt(2776 + 2 * 55.0 * (hRem - 140));
          ayFF = 55.0;
        }
      } else {
        if (hRem <= 50) {
          vyDes = -Math.sqrt(16 + 2 * 2.5 * (hRem - 20));
          ayFF = 2.5;
        } else {
          vyDes = -Math.sqrt(166 + 2 * 14.0 * (hRem - 50));
          ayFF = 14.0;
        }
      }

      const errH = Math.hypot(targetHoriz[0] - ctrlPosHoriz[0], targetHoriz[1] - ctrlPosHoriz[1]);
      if (!abort && hRem < 18 && hRem > 3 && errH > 6 && sensors.fuel > 3000) {
        vyDes = Math.max(vyDes, -Math.max(1.0, (hRem - 3) * 0.30));
        ayFF = Math.min(ayFF, 2.0);
      } else if (isTouchdownGround && hRem < 18 && errH > 12) {
        vyDes = Math.max(vyDes, -2.0);
      }
      if (hRem < 15) kpVy = 2.3;
    }

    if (this.phase === 'BURN' && this.burnTime > 1.0 && T_actual > 0.2 * T1) {
      const vyErr = clamp(vyDes - vel[1], -2.5, 2.5);
      const satHi = this.lastCmd.throttle > 0.97 && vyErr > 0;
      const satLo = this.lastCmd.throttle < minThr + 0.02 && vyErr < 0;
      if (!satHi && !satLo) {
        this.viY = clamp(this.viY + vyErr * dt, -3.0, 3.0);
      }
    }

    const ayCmd = ayFF + kpVy * (vyDes - vel[1]) + 0.9 * this.viY;
    const TyCmd = Math.max(0.05 * mass * this.g, mass * (ayCmd + this.g) - FaeroSite[1]);

    // Horizontal guidance on center-of-percussion
    const ep = [targetHoriz[0] - ctrlPosHoriz[0], targetHoriz[1] - ctrlPosHoriz[1]];
    const errDist = Math.hypot(ep[0], ep[1]);
    const kpPos = (!abort && aboveArms < 20 && this.isShip) ? 0.30 : 0.24;
    const kpVh = (!abort && aboveArms < 20 && this.isShip) ? 0.65 : 0.56;
    const maxVh = isAbortCruise
      ? 42
      : clamp(Math.min(0.25 * Math.max(aboveArms, 8), 1.5 + 0.35 * errDist), 2.0, 22.0);

    let vhDes = [kpPos * ep[0], kpPos * ep[1]];
    const vhDesMag = Math.hypot(vhDes[0], vhDes[1]);
    if (vhDesMag > maxVh) {
      vhDes = [vhDes[0] * (maxVh / vhDesMag), vhDes[1] * (maxVh / vhDesMag)];
    }

    if (!abort && aboveArms < 90 && alongPos < 0.0 && Math.abs(acrossPos) < 13) {
      const vAlongDes = vhDes[0] * this.openSide[0] + vhDes[1] * this.openSide[2];
      if (vAlongDes < 0) {
        vhDes[0] -= vAlongDes * this.openSide[0];
        vhDes[1] -= vAlongDes * this.openSide[2];
      }
    }

    if (this.phase === 'BURN' && !abort && aboveArms < 12 && errDist < 3) {
      this.intEp[0] = clamp(this.intEp[0] + ep[0] * dt, -2, 2);
      this.intEp[1] = clamp(this.intEp[1] + ep[1] * dt, -2, 2);
    }

    const ahCmd = [
      kpVh * (vhDes[0] - ctrlVelHoriz[0]) + 0.05 * this.intEp[0],
      kpVh * (vhDes[1] - ctrlVelHoriz[1]) + 0.05 * this.intEp[1]
    ];

    const FhCmd = [
      mass * ahCmd[0] - FaeroSite[0],
      mass * ahCmd[1] - FaeroSite[2]
    ];

    let maxTilt = 0.28;
    if (isAbortCruise) {
      maxTilt = 0.38;
    } else if (!abort) {
      if (aboveArms < 2.2) maxTilt = 0.14;
      else if (aboveArms < 15) maxTilt = 0.11;
      else if (aboveArms < 40) maxTilt = 0.16;
    } else {
      if (targetAlt < 4) maxTilt = 0.55 * v.set_down.lean;
      else maxTilt = 0.22;
    }

    const FhMag = Math.hypot(FhCmd[0], FhCmd[1]);
    const maxFh = TyCmd * Math.tan(maxTilt);
    const FhClamped = FhMag > maxFh && FhMag > 1e-3
      ? [FhCmd[0] * (maxFh / FhMag), FhCmd[1] * (maxFh / FhMag)]
      : FhCmd;

    const TvecCmd = [FhClamped[0], TyCmd, FhClamped[1]];
    const TdirCmd = normalize(TvecCmd, [0, 1, 0]);

    // Engine allocation & throttle
    let throttle = minThr;
    let nextEngines = new Array(this.nEng).fill(false);

    if (this.phase === 'COAST') {
      nextEngines.fill(false);
      throttle = minThr;
    } else if (this.phase === 'FLIP') {
      for (let i = 0; i < this.nEng; i++) {
        nextEngines[i] = !this.dead[i];
      }
      const nHealthy = nextEngines.filter(Boolean).length;
      const urgent = (vel[1] * vel[1]) / 24 > Math.max(20, aboveArms - 60);
      if (att.y[1] < 0.35 && !urgent) {
        throttle = minThr;
      } else {
        const Tdes = TyCmd / Math.max(0.40, att.y[1]);
        throttle = clamp(Tdes / Math.max(1, nHealthy * T1), minThr, 1.0);
      }
    } else {
      const hRem = Math.max(0, targetAlt);
      let minEngines = this.isShip ? 1 : 2;
      if (!isAbortCruise) {
        if (this.isShip) {
          if (hRem >= 55 || -vel[1] >= 18) minEngines = 2;
        } else {
          if (hRem >= 150 || -vel[1] >= 65) minEngines = 5;
          else if (hRem >= 75 || -vel[1] >= 24) minEngines = 3;
        }
      }

      let currentHealthyOn = 0;
      for (let i = 0; i < this.nEng; i++) {
        if (this.cmdEngines[i] && !this.dead[i]) currentHealthyOn++;
      }

      if (!this.isShip && this.burnTime < 0.80) {
        for (let i = 0; i < this.nEng; i++) nextEngines[i] = !this.dead[i];
      } else {
        const Tdes = TyCmd / Math.max(0.5, att.y[1]);
        let nWant = Math.max(minEngines, currentHealthyOn || minEngines);

        if (nWant > minEngines && (sensors.time - this.lastShedTime) > 0.35) {
          if (Tdes < nWant * 0.46 * T1 ||
             (!abort && hRem < 35 && -vel[1] < 16 && Tdes < minEngines * 0.85 * T1)) {
            nWant = Math.max(minEngines, Math.ceil(Tdes / (0.72 * T1)));
            if (!this.isShip && nWant > 3 && nWant % 2 === 0) nWant += 1;
            this.lastShedTime = sensors.time;
          }
        } else if (Tdes > nWant * 0.96 * T1 && (vel[1] < vyDes - 1.5 || isAbortCruise) &&
                   (sensors.time - this.lastShedTime) > 0.25) {
          nWant = Math.min(this.nEng, Math.ceil(Tdes / (0.78 * T1)));
          if (!this.isShip && nWant > 3 && nWant % 2 === 0) nWant += 1;
          this.lastShedTime = sensors.time;
        }

        nextEngines = this._selectEngines(nWant, FaeroSite, att);
      }

      const activeHealthy = nextEngines.filter((on, i) => on && !this.dead[i]).length;
      const Tdes = TyCmd / Math.max(0.5, att.y[1]);
      throttle = clamp(Tdes / Math.max(1, activeHealthy * T1), minThr, 1.0);
    }

    this.cmdEngines = nextEngines.slice();

    // Attitude error in body frame
    let rotErrBody = [0, 0, 0];

    if (this.phase === 'COAST' && this.isShip && Math.abs(att.x[1]) > 0.2) {
      const steerKp = 0.015;
      const steerKd = 0.04;
      const ux = clamp(steerKp * ep[0] - steerKd * ctrlVelHoriz[0], -0.28, 0.28);
      const uz = clamp(steerKp * ep[1] - steerKd * ctrlVelHoriz[1], -0.28, 0.28);
      const upTarget = normalize([ux, 1, uz], [0, 1, 0]);
      const dxTarget = scale(upTarget, this.bellySign);

      const hErrDist = Math.hypot(ep[0], ep[1]);
      let heading = hErrDist > 18
        ? normalize([ep[0], 0, ep[1]], this.openSide)
        : this.openSide.slice();
      const hd = dot(heading, dxTarget);
      heading = normalize(sub(heading, scale(dxTarget, hd)), [1, 0, 0]);

      const xCur = scale(att.x, this.bellySign);
      const cX = cross(xCur, upTarget);
      const sX = norm(cX);
      const dX = clamp(dot(xCur, upTarget), -1, 1);
      const angX = Math.atan2(sX, dX);
      let errSite = sX > 1e-6 ? scale(cX, angX / sX) : [0, 0, 0];

      const cY = cross(att.y, heading);
      const angY = Math.atan2(dot(cY, upTarget), clamp(dot(att.y, heading), -1, 1));
      errSite = add(errSite, scale(upTarget, angY));
      rotErrBody = toBody(errSite, att);
    } else if (this.phase === 'COAST') {
      const steerKp = 0.008;
      const steerKd = 0.025;
      const nx = clamp(-(steerKp * ep[0] - steerKd * ctrlVelHoriz[0]), -0.14, 0.14);
      const nz = clamp(-(steerKp * ep[1] - steerKd * ctrlVelHoriz[1]), -0.14, 0.14);
      const coastDir = normalize([nx, 1, nz], [0, 1, 0]);
      const c = cross(att.y, coastDir);
      const s = norm(c);
      const ang = Math.atan2(s, clamp(dot(att.y, coastDir), -1, 1));
      const errSite = s > 1e-6 ? scale(c, ang / s) : [0, 0, 0];
      rotErrBody = toBody(errSite, att);
    } else {
      let uAlignBody = [0, 1, 0];
      if (T_actual > 1e4 && this.phase === 'BURN') {
        uAlignBody = [
          Math.sin(gxTrim),
          Math.cos(gxTrim) * Math.cos(gzTrim),
          Math.sin(gzTrim)
        ];
      }

      let targetDir = TdirCmd;
      if (this.phase === 'BURN') {
        let maxBodyLean = 1.0;
        if (!abort && aboveArms < 2.2) {
          const tBlend = clamp((aboveArms - 0.8) / 1.4, 0, 1);
          maxBodyLean = (0.72 + 0.50 * tBlend) * v.catch.lean;
        } else if (isTouchdownGround && targetAlt < 3.0) {
          maxBodyLean = 0.55 * v.set_down.lean;
        }
        if (maxBodyLean < 0.5) {
          const trimSite = toSite([Math.sin(gxTrim), 0, Math.sin(gzTrim)], att);
          let bx = TdirCmd[0] - trimSite[0];
          let bz = TdirCmd[2] - trimSite[2];
          const bMag = Math.hypot(bx, bz);
          const maxHoriz = Math.sin(maxBodyLean);
          if (bMag > maxHoriz && bMag > 1e-6) {
            bx *= maxHoriz / bMag;
            bz *= maxHoriz / bMag;
          }
          targetDir = normalize([bx + trimSite[0], Math.cos(maxBodyLean), bz + trimSite[2]], [0, 1, 0]);
        }
      }

      const aSite = toSite(uAlignBody, att);
      const c = cross(aSite, targetDir);
      const s = norm(c);
      const d = clamp(dot(aSite, targetDir), -1, 1);
      const ang = Math.atan2(s, d);
      let errSite;
      if (s > 1e-6) {
        errSite = scale(c, ang / s);
      } else if (d < 0) {
        const perp = Math.abs(aSite[0]) < 0.9 ? cross(aSite, [1, 0, 0]) : cross(aSite, [0, 0, 1]);
        errSite = scale(normalize(perp), ang);
      } else {
        errSite = [0, 0, 0];
      }
      rotErrBody = toBody(errSite, att);

      if (this.isShip && this.phase === 'BURN' && !abort && aboveArms < 25) {
        const wHoriz = [windSite[0], 0, windSite[2]];
        const wSpeed = norm(wHoriz);
        if (wSpeed > 5) {
          const wDir = scale(wHoriz, 1 / wSpeed);
          const signZ = dot(att.z, wDir) >= 0 ? 1 : -1;
          const dz = scale(wDir, signZ);
          rotErrBody[1] = dot(cross(att.z, dz), att.y);
        }
      }
    }

    // Attitude bandwidth scaled to available angular acceleration
    const finCap = Math.min(q, 60000) * v.fins;
    const finCapY = 0.3 * finCap + 0.05 * T_actual;
    const gimbMaxTau = T_actual * Math.sin(v.engine.gimbal) * v.com;
    const alphaMaxXZ = Math.max(0.10, (gimbMaxTau + finCap) / Ixz);
    const aBrake = 0.42 * alphaMaxXZ;

    const wnAtt = clamp(3.8 * Math.sqrt(alphaMaxXZ), 1.50, 3.2);
    const zetaAtt = 0.85;
    const kOmg = 2 * zetaAtt * wnAtt;
    const kErr = wnAtt / (2 * zetaAtt);

    const alphaCmd = [0, 0, 0];
    for (const k of [0, 2]) {
      const err = rotErrBody[k];
      const rateLin = kErr * err;
      const rateSqrt = Math.sign(err) * Math.sqrt(2 * aBrake * Math.abs(err));
      const omegaDes = clamp(
        Math.abs(rateLin) < Math.abs(rateSqrt) ? rateLin : rateSqrt,
        -1.0,
        1.0
      );
      alphaCmd[k] = kOmg * (omegaDes - omegaBody[k]);
    }
    const omegaDesY = clamp(1.8 * rotErrBody[1], -0.7, 0.7);
    alphaCmd[1] = 4.0 * (omegaDesY - omegaBody[1]);

    const tauCtrl = [
      alphaCmd[0] * Ixz - tauAeroBody[0] - tauOffX,
      alphaCmd[1] * Iy,
      alphaCmd[2] * Ixz - tauAeroBody[2] - tauOffZ
    ];

    let gx = 0;
    let gz = 0;
    let tauGimbAppliedX = 0;
    let tauGimbAppliedZ = 0;

    if (T_actual > 1e4) {
      const sinGz = clamp(-tauCtrl[0] / (T_actual * v.com), -0.95, 0.95);
      const sinGx = clamp(tauCtrl[2] / (T_actual * v.com), -0.95, 0.95);
      gx = Math.asin(sinGx);
      gz = Math.asin(sinGz);
      const gNorm = Math.hypot(gx, gz);
      if (gNorm > v.engine.gimbal) {
        gx *= v.engine.gimbal / gNorm;
        gz *= v.engine.gimbal / gNorm;
      }
      const sGx = sensors.gimbal ? sensors.gimbal[0] : gx;
      const sGz = sensors.gimbal ? sensors.gimbal[1] : gz;
      tauGimbAppliedX = -T_actual * Math.sin(sGz) * v.com;
      tauGimbAppliedZ = T_actual * Math.sin(sGx) * v.com;
    }

    const fins = [0, 0, 0];
    if (finCap > 1) {
      fins[0] = clamp((tauCtrl[0] - tauGimbAppliedX) / finCap, -1, 1);
      fins[2] = clamp((tauCtrl[2] - tauGimbAppliedZ) / finCap, -1, 1);
    }
    if (finCapY > 1) {
      fins[1] = clamp(tauCtrl[1] / finCapY, -1, 1);
    }

    const cmd = {
      engines: nextEngines,
      throttle: Number.isFinite(throttle) ? clamp(throttle, minThr, 1.0) : minThr,
      gimbal: [
        Number.isFinite(gx) ? gx : 0,
        Number.isFinite(gz) ? gz : 0
      ],
      fins: [
        Number.isFinite(fins[0]) ? fins[0] : 0,
        Number.isFinite(fins[1]) ? fins[1] : 0,
        Number.isFinite(fins[2]) ? fins[2] : 0
      ]
    };

    this.lastCmd = cmd;
    return cmd;
  }

  _selectEngines(nWant, FaeroSite, att) {
    const out = new Array(this.nEng).fill(false);
    const healthy = [];
    for (let i = 0; i < this.nEng; i++) {
      if (!this.dead[i]) healthy.push(i);
    }
    if (healthy.length === 0) return out;
    const nTarget = Math.min(nWant, healthy.length);

    if (this.isShip) {
      if (nTarget === 1) {
        const cur = [];
        for (let i = 0; i < this.nEng; i++) {
          if (this.cmdEngines[i] && !this.dead[i]) cur.push(i);
        }
        if (cur.length === 1) {
          out[cur[0]] = true;
          return out;
        }
        let bestIdx = healthy[0];
        const fHoriz = Math.hypot(FaeroSite[0], FaeroSite[2]);
        if (fHoriz > 1e4) {
          let bestScore = -Infinity;
          for (const i of healthy) {
            const [ex, ez] = this.v.engines[i];
            const bx = -ex;
            const bz = -ez;
            const sx = bx * att.x[0] + bz * att.z[0];
            const sz = bx * att.x[2] + bz * att.z[2];
            const score = -(sx * FaeroSite[0] + sz * FaeroSite[2]);
            if (score > bestScore) {
              bestScore = score;
              bestIdx = i;
            }
          }
        }
        out[bestIdx] = true;
        return out;
      }
      for (let k = 0; k < nTarget; k++) out[healthy[k]] = true;
      return out;
    }

    const inner = [0, 1, 2].filter(i => !this.dead[i]);
    const pairs = [[3, 8], [4, 9], [5, 10], [6, 11], [7, 12]];
    const chosen = [];

    if (nTarget <= 2) {
      const curInner = inner.filter(i => this.cmdEngines[i]);
      const pool = curInner.length >= nTarget ? curInner : inner;
      for (let k = 0; k < Math.min(nTarget, pool.length); k++) {
        chosen.push(pool[k]);
      }
    } else {
      for (const i of inner) {
        if (chosen.length < nTarget) chosen.push(i);
      }
      const sortedPairs = pairs.slice().sort((a, b) => {
        const aOn = (this.cmdEngines[a[0]] && this.cmdEngines[a[1]]) ? 1 : 0;
        const bOn = (this.cmdEngines[b[0]] && this.cmdEngines[b[1]]) ? 1 : 0;
        return bOn - aOn;
      });
      for (const p of sortedPairs) {
        if (chosen.length + 2 <= nTarget && !this.dead[p[0]] && !this.dead[p[1]]) {
          chosen.push(p[0], p[1]);
        }
      }
    }

    while (chosen.length < nTarget) {
      let sumX = 0;
      let sumZ = 0;
      for (const idx of chosen) {
        sumX += this.v.engines[idx][0];
        sumZ += this.v.engines[idx][1];
      }
      let bestIdx = -1;
      let bestDist = Infinity;
      for (const i of healthy) {
        if (chosen.includes(i)) continue;
        const d = Math.hypot(sumX + this.v.engines[i][0], sumZ + this.v.engines[i][1]);
        const bonus = this.cmdEngines[i] ? -0.2 : 0;
        if (d + bonus < bestDist) {
          bestDist = d + bonus;
          bestIdx = i;
        }
      }
      if (bestIdx === -1) break;
      chosen.push(bestIdx);
    }

    for (const idx of chosen) out[idx] = true;
    return out;
  }
}
const G = 9.81;

const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
const norm2 = (x, z) => Math.sqrt(x*x + z*z);

function limit2(x, z, limit) {
  const n = norm2(x, z);
  if (n > limit && n > 0) {
    const k = limit/n;
    return [x*k, z*k];
  }
  return [x, z];
}

function smooth(x) {
  x = clamp(x, 0, 1);
  return x*x*(3-2*x);
}

function fromBody(a, x, y, z) {
  return [
    a.x[0]*x + a.y[0]*y + a.z[0]*z,
    a.x[1]*x + a.y[1]*y + a.z[1]*z,
    a.x[2]*x + a.y[2]*y + a.z[2]*z
  ];
}

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.boost = vehicle.stage === "booster";
    this.dt = vehicle.step || 0.02;
    this.N = vehicle.engines.length;
    this.full = vehicle.engine.thrust;

    this.d = vehicle.gyration2/vehicle.com;
    this.pin = vehicle.pins-vehicle.com;

    // catch_height is the altitude of the bottom of the upright
    // vehicle at interception, not the altitude of the pins.
    this.catchY = vehicle.catch_height+vehicle.com;

    this.want = new Array(this.N).fill(false);
    this.failed = new Array(this.N).fill(false);
    this.since = new Array(this.N).fill(-100);
    this.seen = new Array(this.N).fill(false);

    this.lit = false;
    this.lightTime = -100;
    this.lastChange = -100;
    this.overTime = 0;

    this.abort = false;
    this.released = false;
    this.zone = [0,0];
    this.abortEnd = 0;

    this.wind = null;
    this.lastTime = null;

    // Piecewise-linear braking acceleration versus distance
    // remaining. Integrating it gives a continuous speed profile.
    this.ramps = [
      [6,10,1.25],
      [24,52,3.25],
      this.boost ? [115,255,37.5] : [120,275,6.7]
    ];

    this.groundRamps = [
      [0,7,1.65],
      [22,48,2.85],
      this.boost ? [115,255,37.5] : [120,275,6.7]
    ];

    // Nominal time to interception, used by horizontal guidance.
    this.tableStep = 0.5;
    this.timeTable = [0];
    let old = this.profile(0).speed;

    for (let i = 1; i <= 9000; ++i) {
      const speed = this.profile(i*this.tableStep).speed;
      this.timeTable.push(
        this.timeTable[i-1] +
        0.5*this.tableStep*(1/old+1/speed)
      );
      old = speed;
    }
  }

  integrateProfile(h, ramps, finalSpeed) {
    h = Math.max(0,h);

    let energy = finalSpeed*finalSpeed;
    let accel = 0;

    for (let i = 0; i < ramps.length; ++i) {
      const r = ramps[i];
      const x = h-r[0];
      const width = r[1]-r[0];
      if (x <= 0) continue;

      if (x < width) {
        accel += r[2]*x/width;
        energy += r[2]*x*x/width;
      } else {
        accel += r[2];
        energy += 2*r[2]*(x-0.5*width);
      }
    }

    return {speed:Math.sqrt(energy),accel};
  }

  profile(h) {
    return this.integrateProfile(h,this.ramps,1.32);
  }

  timeLeft(h) {
    if (h <= 0) return 0;

    const x = h/this.tableStep;
    const i = Math.floor(x);
    const n = this.timeTable.length-1;

    if (i >= n) {
      return this.timeTable[n] +
        (h-n*this.tableStep)/this.profile(h).speed;
    }

    return this.timeTable[i] +
      (x-i)*(this.timeTable[i+1]-this.timeTable[i]);
  }

  verticalReference(h) {
    if (!this.abort) return this.profile(h);

    if (this.released) {
      return this.integrateProfile(h,this.groundRamps,2.05);
    }

    // During a diversion, descend toward a holding altitude
    // until there is sufficient time to finish the lateral transfer.
    const p = this.profile(h);
    const hold = clamp(0.27*h,-4,4);

    if (h < 13 && hold < p.speed) {
      return {
        speed:hold,
        accel:hold > -4 ? 0.27*hold : 0
      };
    }

    return p;
  }

  startAbort(s) {
    this.abort = true;

    const v = this.v;
    const p = s.position;
    const u = s.velocity;
    const open = v.open_side;

    let best = [140,150];
    let bestCost = Infinity;

    for (let i = 0; i < v.zones.length; ++i) {
      const zone = v.zones[i];
      const cx = zone.at[0];
      const cz = zone.at[1];
      const r = Math.max(1,norm2(cx,cz));
      const inset = Math.min(zone.radius*0.68,r*0.3);

      const x = cx*(1-inset/r);
      const z = cz*(1-inset/r);
      const dx = x-p[0];
      const dz = z-p[2];
      const distance = norm2(dx,dz);
      const length2 = Math.max(1,dx*dx+dz*dz);

      let cost = distance;
      if (x*open[0]+z*open[2] < 0) cost += 28;

      for (let j = 0; j < v.solids.length; ++j) {
        const b = v.solids[j];

        const t = clamp(
          ((b.at[0]-p[0])*dx+(b.at[1]-p[2])*dz)/length2,
          0,1
        );

        const ex = p[0]+t*dx-b.at[0];
        const ez = p[2]+t*dz-b.at[1];

        const c = Math.cos(b.yaw);
        const sn = Math.sin(b.yaw);
        const bx = Math.abs(c*ex+sn*ez)-b.half[0];
        const bz = Math.abs(-sn*ex+c*ez)-b.half[1];

        const clearance = norm2(Math.max(0,bx),Math.max(0,bz));

        if (clearance < 14) {
          cost += (14-clearance)*35;
        }
      }

      for (let j = 0; j < v.keep_out.length; ++j) {
        const k = v.keep_out[j];
        const clearance = norm2(x-k.at[0],z-k.at[1])-k.radius;
        if (clearance < 12) cost += (12-clearance)*100;
      }

      if (cost < bestCost) {
        bestCost = cost;
        best = [x,z];
      }
    }

    this.zone = best;

    const dx = best[0]-p[0];
    const dz = best[1]-p[2];
    const distance = Math.max(1,norm2(dx,dz));
    const away = -(dx*u[0]+dz*u[2])/distance;

    const transfer = Math.sqrt(6*distance/3.15) +
      clamp(away*0.45,-2,7) + (this.lit ? 0 : 2.5);

    const descent = this.timeLeft(p[1]-v.com-31);

    this.abortEnd = s.time+Math.max(5,transfer,descent-7);
  }

  selectEngine(i,on,time) {
    if (this.want[i] === on) return;

    this.want[i] = on;

    if (on) {
      this.since[i] = time;
      this.seen[i] = false;
    }
  }

  countWanted() {
    let n = 0;
    for (let i = 0; i < this.N; ++i) {
      if (this.want[i]) ++n;
    }
    return n;
  }

  ignite(time) {
    this.lit = true;
    this.lightTime = time;
    this.lastChange = time;

    // Opposing outer-ring pairs give the booster a balanced
    // landing configuration independent of its centre engines.
    const indices = this.boost ?
      [3,8,4,9,5,10,6,11] : [0,1,2];

    for (let i = 0; i < indices.length; ++i) {
      const j = indices[i];

      if (j < this.N && !this.failed[j]) {
        this.selectEngine(j,true,time);
      }
    }
  }

  checkEngines(s) {
    let lost = false;

    for (let i = 0; i < this.N; ++i) {
      if (!this.want[i]) continue;

      const t = s.engines[i].thrust;
      const age = s.time-this.since[i];

      if (age > this.v.engine.start_delay &&
          t > 0.18*this.full) {
        this.seen[i] = true;
      }

      const overdue = age > this.v.engine.start_delay+0.34;

      if ((overdue || this.seen[i]) && t < 0.035*this.full) {
        this.failed[i] = true;
        this.selectEngine(i,false,s.time);
        lost = true;
      }
    }

    if (lost) {
      this.lastChange = s.time;
      this.overTime = 0;
    }

    return lost;
  }

  reduceTo(count,s,windBody) {
    const active = [];

    for (let i = 0; i < this.N; ++i) {
      if (this.want[i] && !this.failed[i]) active.push(i);
    }

    if (count >= active.length || count < 1) return;

    let bestScore = Infinity;
    let bestMask = 0;

    const end = 1 << active.length;
    const windMag = norm2(windBody[0],windBody[1]);
    const wx = windBody[0]/Math.max(1,windMag);
    const wz = windBody[1]/Math.max(1,windMag);

    for (let mask = 1; mask < end; ++mask) {
      let n = 0;
      let x = 0;
      let z = 0;
      let quality = 0;

      for (let j = 0; j < active.length; ++j) {
        if (!(mask & (1 << j))) continue;

        ++n;
        const i = active[j];
        x += this.v.engines[i][0];
        z += this.v.engines[i][1];
        quality += s.engines[i].thrust/this.full;
      }

      if (n !== count) continue;

      x /= count;
      z /= count;

      let score = x*x+z*z-0.004*quality;

      if (!this.boost) {
        // Minimize the steady lean required to counter wind.
        score -= 0.95*clamp(windMag/8,0,1)*(x*wx+z*wz);
      }

      if (score < bestScore) {
        bestScore = score;
        bestMask = mask;
      }
    }

    for (let j = 0; j < active.length; ++j) {
      if (!(bestMask & (1 << j))) {
        this.selectEngine(active[j],false,s.time);
      }
    }

    this.lastChange = s.time;
  }

  addEngine(time) {
    let x = 0;
    let z = 0;

    for (let i = 0; i < this.N; ++i) {
      if (this.want[i]) {
        x += this.v.engines[i][0];
        z += this.v.engines[i][1];
      }
    }

    let best = -1;
    let cost = Infinity;

    for (let i = 0; i < this.N; ++i) {
      if (this.want[i] || this.failed[i]) continue;

      const e = this.v.engines[i];
      const c = (x+e[0])*(x+e[0])+(z+e[1])*(z+e[1]);

      if (c < cost) {
        cost = c;
        best = i;
      }
    }

    if (best < 0) return false;

    this.selectEngine(best,true,time);
    this.lastChange = time;

    return true;
  }

  engineControl(s,request,nominal,velocityError,windBody,dt) {
    const lost = this.checkEngines(s);

    let n = this.countWanted();
    const minCount = this.boost ? 2 : 1;

    while (n < minCount && this.addEngine(s.time)) ++n;

    if (n === 0) return 1;

    const age = s.time-this.lightTime;
    const stable = s.time-this.lastChange;

    if (request > n*this.full*1.035 &&
        (nominal > n*this.full*0.93 || velocityError > 1)) {
      this.overTime += dt;
    } else {
      this.overTime = Math.max(0,this.overTime-2*dt);
    }

    if (age > 0.85 &&
        (this.overTime > 0.16 ||
         (lost && request > n*this.full*0.97))) {
      if (this.addEngine(s.time)) ++n;
      this.overTime = 0;
    } else if (age > 0.95 && stable > 0.46) {
      let next = n;

      if (this.boost) {
        if (n > 6 && request < 1.22e6*n) {
          next = 6;
        } else if (n > 4 && request < 1.22e6*n) {
          next = 4;
        } else if (n > 2 && request < 4.45e6) {
          next = 2;
        }
      } else {
        if (n === 3 && request < 3.25e6) next = 2;
        if (n === 2 && request < 2.16e6) next = 1;
      }

      if (next < n &&
          nominal < next*this.full*0.975 &&
          request < next*this.full*0.975) {
        this.reduceTo(next,s,windBody);
        n = this.countWanted();
      }
    }

    let available = 0;

    for (let i = 0; i < this.N; ++i) {
      if (!this.want[i]) continue;

      if (s.time-this.since[i] >= this.v.engine.start_delay-0.015 ||
          s.engines[i].thrust > 0.08*this.full) {
        ++available;
      }
    }

    if (!available) available = n;

    return clamp(
      request/(this.full*Math.max(1,available)),
      this.v.engine.min_throttle,1
    );
  }

  aero(a,air,rho) {
    const drag = this.v.drag;
    const speed = Math.sqrt(dot(air,air));
    const k = -0.5*rho*speed;

    const x = k*dot(air,a.x)*drag[0];
    const y = k*dot(air,a.y)*drag[1];
    const z = k*dot(air,a.z)*drag[2];

    return {
      x,y,z,
      site:fromBody(a,x,y,z),
      speed
    };
  }

  attitudeControl(s,desired,force,tx,tz,aero,q,mass,dt) {
    const v = this.v;
    const a = s.attitude;
    const inertia = mass*v.gyration2;
    const finTorque = Math.min(q,60000)*v.fins;
    const engineTorque = force*v.com;
    const maxG = v.engine.gimbal;

    const wx = dot(s.spin,a.x);
    const wy = dot(s.spin,a.y);
    const wz = dot(s.spin,a.z);

    const rateX = -wz;
    const rateZ = wx;

    let ex = dot(desired,a.x);
    let ez = dot(desired,a.z);

    const cosine = clamp(dot(desired,a.y),-1,1);
    const sine = norm2(ex,ez);

    if (sine > 1e-8) {
      const scale = Math.atan2(sine,cosine)/sine;
      ex *= scale;
      ez *= scale;
    }

    const error = norm2(ex,ez);

    const biasX = tx-v.pressure_centre*aero.x;
    const biasZ = tz-v.pressure_centre*aero.z;
    const bias = norm2(biasX,biasZ);

    const maxTorque = finTorque+engineTorque*Math.sin(maxG);
    const authority = Math.max(
      0.012,(maxTorque-0.8*bias)/inertia
    );

    const finShare = finTorque/Math.max(1,maxTorque);
    const braking = Math.max(
      0.009,authority*(0.48+0.34*finShare)
    );

    const angleGain = 2.05+0.55*finShare;
    const rateGain = 5.65+2.4*finShare;

    // Angular stopping-distance envelope. It permits a rapid
    // belly-flop recovery without a large terminal overshoot.
    const corner = braking/(angleGain*angleGain);
    let desiredRate;

    if (error < corner) {
      desiredRate = angleGain*error;
    } else {
      desiredRate = Math.sqrt(
        Math.max(0,2*braking*(error-0.5*corner))
      );
    }

    desiredRate = Math.min(desiredRate,1.05);

    const scale = desiredRate/Math.max(1e-8,error);

    let ax = rateGain*(scale*ex-rateX);
    let az = rateGain*(scale*ez-rateZ);

    const maxAccel = Math.max(
      0.015,(maxTorque-0.35*bias)/inertia
    );

    [ax,az] = limit2(
      ax,az,maxAccel*(0.91+0.09*finShare)
    );

    const requiredX = inertia*ax+biasX;
    const requiredZ = inertia*az+biasZ;

    let gx = 0;
    let gz = 0;

    if (engineTorque > 1000) {
      const allocation = clamp(
        engineTorque*Math.sin(maxG)/Math.max(1,0.75*finTorque),
        0,1
      );

      let sx = -requiredX*allocation/engineTorque;
      let sz = -requiredZ*allocation/engineTorque;

      [sx,sz] = limit2(sx,sz,Math.sin(maxG));

      gx = Math.asin(clamp(sx,-1,1));
      gz = Math.asin(clamp(sz,-1,1));

      [gx,gz] = limit2(gx,gz,maxG);
    }

    // Allocate the torque the rate-limited gimbal cannot yet
    // generate to the aerodynamic controls.
    const actual = s.gimbal;
    const change = limit2(
      gx-actual[0],gz-actual[1],v.engine.gimbal_rate*dt
    );

    const predictedX = actual[0]+change[0];
    const predictedZ = actual[1]+change[1];

    let fx = 0;
    let fz = 0;

    if (finTorque > 1) {
      fx = clamp(
        (requiredZ+engineTorque*Math.sin(predictedZ))/finTorque,
        -1,1
      );

      fz = clamp(
        -(requiredX+engineTorque*Math.sin(predictedX))/finTorque,
        -1,1
      );
    }

    const rollTorque = 0.3*finTorque+0.05*force;

    const fy = rollTorque > 1 ?
      clamp(-4*wy*mass*v.roll_gyration2/rollTorque,-1,1) : 0;

    return {
      gimbal:[gx,gz],
      fins:[fx,fy,fz]
    };
  }

  step(s) {
    const v = this.v;

    const dt = this.lastTime === null ? this.dt :
      clamp(s.time-this.lastTime,0.005,0.06);

    this.lastTime = s.time;

    const a = s.attitude;
    const p = s.position;
    const vel = s.velocity;
    const n = a.y;

    const mass = v.dry+Math.max(0,s.fuel);
    const sink = -vel[1];

    if (!s.tower_go && !this.abort) this.startAbort(s);

    const groundHeight = p[1]-v.com;
    const catchHeight = p[1]-this.catchY;
    const transferLeft = this.abortEnd-s.time;

    if (this.abort && !this.released) {
      const dv = v.engine.exhaust*Math.log(mass/v.dry);

      if (transferLeft < 5.8 ||
          (dv < 105 && groundHeight < 80)) {
        this.released = true;
      }
    }

    // Use a smooth centre-of-mass reference during the flip,
    // then the actual measured distance to the arms on approach.
    let h;

    if (this.abort) {
      h = groundHeight-(this.released ? 0 : 31);
    } else {
      h = catchHeight;

      if (Number.isFinite(s.above_arms) &&
          Math.abs(s.above_arms-catchHeight) < 3) {
        const weight = 1-smooth((catchHeight-12)/50);
        h += weight*(s.above_arms-catchHeight);
      }
    }

    const rho = Math.min(
      1.225,1.3*Math.exp(-Math.max(0,p[1])/7500)
    );

    const aero = this.aero(a,s.airspeed,rho);
    const q = 0.5*rho*aero.speed*aero.speed;

    const wind = [
      vel[0]-s.airspeed[0],
      vel[1]-s.airspeed[1],
      vel[2]-s.airspeed[2]
    ];

    if (!this.wind) this.wind = wind.slice();

    const windLag = 1-Math.exp(-dt/0.18);

    for (let i = 0; i < 3; ++i) {
      this.wind[i] += windLag*(wind[i]-this.wind[i]);
    }

    const windBody = [dot(wind,a.x),dot(wind,a.z)];

    let force = 0;
    let tx = 0;
    let tz = 0;

    for (let i = 0; i < this.N; ++i) {
      const f = Math.max(0,s.engines[i].thrust);
      const e = v.engines[i];

      force += f;
      tx += e[0]*f;
      tz += e[1]*f;
    }

    const gx = s.gimbal[0];
    const gz = s.gimbal[1];

    const thrustDirection = fromBody(
      a,Math.sin(gx),Math.cos(gx)*Math.cos(gz),Math.sin(gz)
    );

    const verticalThrust = force*thrustDirection[1];
    const dragUp = aero.site[1]/mass;
    const freeDown = G-dragUp;
    const tau = v.engine.spool;

    // Predict free fall through the ignition delay and equivalent
    // engine spool-up delay before committing to the landing burn.
    if (!this.lit) {
      const lead = v.engine.start_delay+tau;
      const futureH = h-sink*lead-0.5*freeDown*lead*lead;
      const futureSink = sink+freeDown*lead;

      const ignitionProfile = this.verticalReference(futureH);
      const margin = this.boost ? 2.3 : 1.7;

      if (futureSink >= ignitionProfile.speed-margin ||
          futureH < 20) {
        this.ignite(s.time);
      }
    }

    // Vertical guidance in a lag-compensated velocity coordinate.
    const measuredDown = freeDown-verticalThrust/mass;
    const predictedH = h-tau*sink;
    const predictedSink = sink+tau*measuredDown;

    const ref = this.verticalReference(predictedH);
    const velocityError = predictedSink-ref.speed;

    const kv = 1.42+0.58*(1-smooth((h-15)/120));
    const accelRequest = ref.accel+kv*velocityError;
    const projection = Math.max(0.64,thrustDirection[1]);

    let request = mass*(G+accelRequest-dragUp)/projection;
    const nominal = Math.max(
      0,mass*(G+ref.accel-dragUp)/projection
    );

    if (this.abort && !this.released && h < 4) {
      request = Math.min(request,mass*16.2/projection);
    }

    let throttle = 1;

    if (this.lit) {
      throttle = this.engineControl(
        s,Math.max(0,request),nominal,velocityError,windBody,dt
      );
    }

    // Guide the point I/(m*com) above the centre of mass.
    // Gimbal force and angular acceleration cancel to first order
    // at this point, avoiding wrong-way lateral feedback.
    const wx = dot(s.spin,a.x);
    const wz = dot(s.spin,a.z);

    const ndx = -wz*a.x[0]+wx*a.z[0];
    const ndz = -wz*a.x[2]+wx*a.z[2];

    const px = p[0]+this.d*n[0];
    const pz = p[2]+this.d*n[2];

    const vx = vel[0]+this.d*ndx;
    const vz = vel[2]+this.d*ndz;

    const tgo = this.timeLeft(Math.max(0,h));

    const time = this.abort ?
      Math.max(4.2,transferLeft) :
      Math.max(4.35,tgo-8.8);

    // Short wind extrapolation anticipates the torque and lateral
    // acceleration from a gust that is still building.
    let futureAero = aero;
    const predictedWind = wind.slice();

    if (h < 75 || (this.abort && groundHeight < 90)) {
      const leadWeight = this.abort ?
        0.7 : 1-smooth((h-14)/50);

      let dwx = 2*(wind[0]-this.wind[0])*leadWeight;
      let dwz = 2*(wind[2]-this.wind[2])*leadWeight;

      [dwx,dwz] = limit2(dwx,dwz,8.5);

      predictedWind[0] += dwx;
      predictedWind[2] += dwz;

      futureAero = this.aero(a,[
        s.airspeed[0]-dwx,
        s.airspeed[1],
        s.airspeed[2]-dwz
      ],rho);
    }

    const cpRatio = v.pressure_centre/v.com;

    const airX = (
      futureAero.site[0]+
      cpRatio*(futureAero.site[0]-futureAero.y*n[0])
    )/mass;

    const airZ = (
      futureAero.site[2]+
      cpRatio*(futureAero.site[2]-futureAero.y*n[2])
    )/mass;

    let offsetX = 0;
    let offsetZ = 0;

    if (force > 50000) {
      const off = fromBody(a,tx/force,0,tz/force);
      offsetX = off[0]/v.com;
      offsetZ = off[2]/v.com;
    }

    const windForce = this.aero(
      a,[-predictedWind[0],0,-predictedWind[2]],rho
    );

    const windX = (
      windForce.site[0]+
      cpRatio*(windForce.site[0]-windForce.y*n[0])
    )/mass;

    const windZ = (
      windForce.site[2]+
      cpRatio*(windForce.site[2]-windForce.y*n[2])
    )/mass;

    const equilibriumX = offsetX-windX/G;
    const equilibriumZ = offsetZ-windZ/G;
    const equilibriumMagnitude = norm2(equilibriumX,equilibriumZ);

    const landingTrim = limit2(
      equilibriumX,equilibriumZ,0.051
    );

    let goalX = 0;
    let goalZ = 0;

    if (this.abort) {
      goalX = this.zone[0];
      goalZ = this.zone[1];
    } else {
      // Account for the difference between the guided point and
      // the actual capture pins at the predicted landing attitude.
      const pinCorrection = this.pin-this.d;
      const blend = 1-smooth((h-12)/55);

      goalX = -pinCorrection*landingTrim[0]*blend;
      goalZ = -pinCorrection*landingTrim[1]*blend;

      if (equilibriumMagnitude > 0.055 && h < 18) {
        const excess = Math.min(
          0.75,(equilibriumMagnitude-0.055)*G*0.90
        );

        const weight = 1-smooth((h-8)/10);

        goalX += weight*excess*equilibriumX/equilibriumMagnitude;
        goalZ += weight*excess*equilibriumZ/equilibriumMagnitude;
      }
    }

    // Cubic rendezvous guidance, transitioning to an ordinary
    // damped position controller during the final approach.
    let ux = 6*(goalX-px)/(time*time)-4*vx/time;
    let uz = 6*(goalZ-pz)/(time*time)-4*vz/time;

    const open = v.open_side;

    if (!this.abort && tgo > 11.7) {
      const along = px*open[0]+pz*open[2];
      const alongSpeed = vx*open[0]+vz*open[2];

      const standoff = 10*smooth((tgo-13)/3.5);

      // Reach the open side while still safely above the tower.
      // A shallower position gain begins braking earlier on a
      // fast approach from behind the tower.
      const positionGain = this.boost ? 0.265 : 0.212;
      const speedGain = this.boost ? 1.08 : 1.04;

      const safe = -speedGain*alongSpeed -
        positionGain*(along-standoff);

      const current = ux*open[0]+uz*open[2];

      const correction = Math.max(0,safe-current)*
        smooth((tgo-11.7)/2.7);

      ux += correction*open[0];
      uz += correction*open[2];
    }

    if (this.abort && groundHeight < 170) {
      for (let i = 0; i < v.solids.length; ++i) {
        const b = v.solids[i];
        if (groundHeight > b.top+15) continue;

        const dx = px-b.at[0];
        const dz = pz-b.at[1];
        const r = Math.max(0.1,norm2(dx,dz));

        const clearance = r-Math.max(b.half[0],b.half[1])-v.hull;

        if (clearance > 23) continue;

        const radial = (vx*dx+vz*dz)/r;

        const repel = clamp(
          0.22*(15-clearance)-0.82*radial,0,4.2
        )*smooth((23-clearance)/9);

        ux += repel*dx/r;
        uz += repel*dz/r;
      }
    }

    const accLimit = this.abort ?
      4.1 : 3.45+2.25*smooth((h-110)/300);

    [ux,uz] = limit2(ux,uz,accLimit);

    const nominalPower = Math.max(6.7,G+ref.accel-dragUp);
    const actualPower = force/mass*Math.cos(gx)*Math.cos(gz);

    const power = Math.max(
      6.5,
      0.72*nominalPower+
      0.28*clamp(actualPower,0.65*nominalPower,1.35*nominalPower)
    );

    let noseX = offsetX+(ux-airX)/power;
    let noseZ = offsetZ+(uz-airZ)/power;

    let leanLimit;

    if (this.abort) {
      leanLimit = 0.345;

      if (this.released) {
        leanLimit = 0.12+0.225*smooth(groundHeight/17);
      }
    } else {
      // Reserve sufficient angular stopping distance to arrive
      // inside the capture lean constraint, even during a gust.
      leanLimit = clamp(
        0.0495+0.037*Math.pow(Math.max(0,tgo-0.70),2),
        0.0495,0.305
      );
    }

    [noseX,noseZ] = limit2(noseX,noseZ,leanLimit);

    // Aerodynamic steering on the booster; immediate upright
    // recovery on the ship before blending in powered guidance.
    let coastX = 0;
    let coastZ = 0;

    if (this.boost) {
      const remaining = Math.max(10,tgo-8.5);

      const targetX = this.abort ? this.zone[0] : 0;
      const targetZ = this.abort ? this.zone[1] : 0;

      let cruiseX = (targetX-p[0])/remaining;
      let cruiseZ = (targetZ-p[2])/remaining;

      [cruiseX,cruiseZ] = limit2(cruiseX,cruiseZ,15);

      const axialSpeed = Math.max(80,-s.airspeed[1]);
      const ratio = v.drag[0]/Math.max(20,v.drag[0]-v.drag[1]);

      coastX = -ratio*(cruiseX-wind[0])/axialSpeed+
        0.012*(vel[0]-cruiseX);

      coastZ = -ratio*(cruiseZ-wind[2])/axialSpeed+
        0.012*(vel[2]-cruiseZ);

      [coastX,coastZ] = limit2(coastX,coastZ,0.19);
    }

    const burnAge = this.lit ? s.time-this.lightTime : -1;

    const blend = this.lit ?
      smooth((burnAge-(this.boost ? 0.24 : 0.17))/0.65) : 0;

    noseX = coastX+(noseX-coastX)*blend;
    noseZ = coastZ+(noseZ-coastZ)*blend;

    [noseX,noseZ] = limit2(noseX,noseZ,0.38);

    const desired = [
      noseX,
      Math.sqrt(Math.max(0.01,1-noseX*noseX-noseZ*noseZ)),
      noseZ
    ];

    const angular = this.attitudeControl(
      s,desired,force,tx,tz,aero,q,mass,dt
    );

    return {
      engines:this.want.slice(),
      throttle:clamp(throttle,v.engine.min_throttle,1),
      gimbal:angular.gimbal,
      fins:angular.fins
    };
  }
}
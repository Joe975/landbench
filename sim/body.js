// One stage as a rigid body: engines that take time to start, throttle, gimbal and fail; fins or flaps; air; fuel; the arms;
// and how it ends. It knows nothing about who is flying. Everything it is told comes in as commands or faults.
import {
  STEP, G, ENGINE, CRAFT, OPEN_SIDE, ACROSS, HULL, CATCH, SET_DOWN, SOLIDS, ZONES, KEEP_OUT,
} from "./craft.js";
import { add, sub, scale, dot, cross, len, clamp, lerp, smoothstep, toSite, toBody, turned, angle } from "./vec.js";

const UP = [0, 1, 0];
const DEG = Math.PI / 180;
/** How far each arm stands open for a stage this high above the rails. */
const ARMS = [[4, 0], [20, 5 * DEG], [45, 14 * DEG], [75, 24 * DEG]];
const ARMS_READY = 24 * DEG, ARMS_WIDE = 47 * DEG, ARMS_RATE = 9 * DEG;

export const REST = { engines: [], throttle: 0, gimbal: [0, 0], fins: [0, 0, 0] };

function armsFor(above) {
  if (above <= ARMS[0][0]) return 0;
  for (let i = 1; i < ARMS.length; i++) {
    if (above < ARMS[i][0]) return lerp(ARMS[i - 1][1], ARMS[i][1], smoothstep(ARMS[i - 1][0], ARMS[i][0], above));
  }
  return ARMS_READY;
}

/** The box a hull runs into with its middle line at this point, if any. */
function hits(at) {
  return SOLIDS.find(({ at: [x, z], half, yaw, top }) => {
    if (at[1] <= 0 || at[1] > top) return false;
    const c = Math.cos(yaw), s = Math.sin(yaw), dx = at[0] - x, dz = at[2] - z;
    return Math.abs(dx * c - dz * s) < half[0] + HULL && Math.abs(dx * s + dz * c) < half[1] + HULL;
  });
}

export class Body {
  constructor(stage, { position, velocity, attitude, spin = [0, 0, 0], fuel, strength }) {
    this.stage = stage;
    this.craft = CRAFT[stage];
    this.t = 0;
    this.position = [...position];                    // the centre of mass
    this.velocity = [...velocity];
    this.attitude = attitude;
    this.spin = [...spin];                            // rad/s, site axes
    this.fuel = fuel;
    this.wind = [0, 0, 0];
    this.gimbal = [0, 0];
    this.throttle = 0;
    this.arms = ARMS_READY;
    this.tower_go = true;
    this.ignited = Infinity;
    this.engines = this.craft.engines.map((at, i) => ({
      at, on: false, since: 0, level: 0, thrust: 0, strength: strength?.[i] ?? 1, dead: false, no_light: false,
    }));
    this.push = 1;                                    // a fault can weaken every engine at once
    this.stuck_until = -Infinity;
    this.outcome = "";
    this.touch = null;
    this.was_above = this.above;
  }

  get mass() { return this.craft.dry + this.fuel; }
  get thrust() { return this.engines.reduce((sum, e) => sum + e.thrust, 0); }
  /** The bottom of the hull. */
  get foot() { return sub(this.position, scale(this.attitude.y, this.craft.com)); }
  /** Where the catch pins are. */
  get pins() { return add(this.position, scale(this.attitude.y, this.craft.pins - this.craft.com)); }
  /** How far it has to come down until the pins rest on the rails. */
  get above() { return this.foot[1] - this.craft.catch_height; }
  get air() { return sub(this.velocity, this.wind); }

  step(command) {
    this.t += STEP;
    const { craft } = this, mass = this.mass, air = this.air, speed = len(air);
    const rho = Math.min(1.225, 1.3 * Math.exp(-this.position[1] / 7500));
    const q = 0.5 * rho * speed * speed;
    const push = this.#burn(command);
    let torque = this.#steer(command, q, push);
    // Air: each side of the body has its own drag area. Broadside, it pushes a little off the middle.
    const local = toBody(this.attitude, air);
    const area = [...craft.drag];
    if (this.stage === "booster") area[1] *= lerp(0.72, 1.07, smoothstep(230, 400, speed));
    const drag = local.map((v, i) => -0.5 * rho * speed * v * area[i]);
    torque = add(torque, cross([0, craft.pressure_centre, 0], [drag[0], 0, drag[2]]));
    const force = toSite(this.attitude, add(push, drag));
    this.velocity = add(this.velocity, scale(add(scale(force, 1 / mass), [0, -G, 0]), STEP));
    this.position = add(this.position, scale(this.velocity, STEP));
    const inertia = mass * craft.gyration2;
    const twist = [torque[0] / inertia, torque[1] / (mass * craft.roll_gyration2), torque[2] / inertia];
    this.spin = scale(add(this.spin, scale(toSite(this.attitude, twist), STEP)), 1 - 0.02 * STEP);
    const rate = len(this.spin);
    if (rate > 1e-9) this.attitude = turned(this.attitude, scale(this.spin, 1 / rate), rate * STEP);
    this.#moveArms();
    this.#touching();
  }

  /** The most the fins or flaps can twist it about each body axis (N m) at this air pressure. */
  finLimit(q) {
    const most = clamp(q, 0, 60000) * this.craft.fins;
    return [most, most * 0.3 + this.thrust * 0.05, most];
  }

  #burn(command) {
    this.throttle = clamp(command.throttle, ENGINE.min_throttle, 1);
    let total = 0;
    this.engines.forEach((e, i) => {
      const wanted = Boolean(command.engines[i]) && !e.dead && this.fuel > 0;
      if (wanted && !e.on) {
        e.on = true;
        e.since = this.t;
        this.ignited = Math.min(this.ignited, this.t);
      } else if (!wanted) e.on = false;
      const ready = e.on && this.t - e.since >= ENGINE.start_delay;
      if (ready && e.no_light) { e.dead = true; e.on = false; }
      const goal = ready && !e.dead ? this.throttle : 0;
      e.level += (goal - e.level) * Math.min(STEP / ENGINE.spool, 1);
      if (e.level < 0.002) e.level = 0;
      e.thrust = e.level * e.strength * this.push * ENGINE.thrust;
      total += e.thrust;
    });
    this.fuel = Math.max(this.fuel - (total / ENGINE.exhaust) * STEP, 0);
    const [gx, gz] = this.gimbal;
    return [Math.sin(gx) * total, Math.cos(gx) * Math.cos(gz) * total, Math.sin(gz) * total];
  }

  #steer(command, q, push) {
    const most = this.finLimit(q);
    const out = command.fins.map((f, i) => clamp(f, -1, 1) * most[i]);
    // Engines that are not in the middle twist it.
    for (const e of this.engines) { out[0] -= e.at[1] * e.thrust; out[2] += e.at[0] * e.thrust; }
    out[0] -= push[2] * this.craft.com;
    out[2] += push[0] * this.craft.com;
    if (this.t >= this.stuck_until) {
      let [x, z] = command.gimbal;
      const far = Math.hypot(x, z);
      if (far > ENGINE.gimbal) { x *= ENGINE.gimbal / far; z *= ENGINE.gimbal / far; }
      let dx = x - this.gimbal[0], dz = z - this.gimbal[1];
      const step = Math.hypot(dx, dz), most_ = ENGINE.gimbal_rate * STEP;
      if (step > most_) { dx *= most_ / step; dz *= most_ / step; }
      this.gimbal = [this.gimbal[0] + dx, this.gimbal[1] + dz];
    }
    return out;
  }

  /** The tower closes its arms by itself round a stage that comes down between them, and opens them wide on an abort. */
  #moveArms() {
    const near = Math.hypot(this.pins[0], this.pins[2]) < 60;
    const goal = !this.tower_go ? ARMS_WIDE : near ? armsFor(this.above) : ARMS_READY;
    const step = clamp(goal - this.arms, -ARMS_RATE * STEP, ARMS_RATE * STEP);
    this.arms += step;
  }

  #touching() {
    const above = this.above, pins = this.pins, foot = this.foot;
    const lean = angle(this.attitude.y, UP), drift = Math.hypot(this.velocity[0], this.velocity[2]);
    const now = {
      off: Math.hypot(pins[0], pins[2]), along: dot(pins, OPEN_SIDE), across: dot(pins, ACROSS), sink: -this.velocity[1], drift, lean,
      arms: this.arms, fuel: this.fuel,
    };
    // Coming down through the rails.
    if (this.was_above > 0 && above <= 0 && now.off < 12) {
      const wrong = [];
      if (!this.tower_go) wrong.push("the arms were open after an abort");
      else if (this.arms >= CATCH.arms) wrong.push("the arms had not closed");
      if (Math.abs(now.along) >= CATCH.along || Math.abs(now.across) >= CATCH.across) wrong.push(`${now.off.toFixed(1)} m off centre`);
      if (now.sink >= CATCH.sink) wrong.push(`coming down at ${now.sink.toFixed(1)} m/s`);
      if (drift >= CATCH.drift) wrong.push(`drifting at ${drift.toFixed(1)} m/s`);
      if (lean >= CATCH.lean) wrong.push(`leaning ${(lean / DEG).toFixed(1)} degrees`);
      return wrong.length ? this.#finish("struck", `Missed the catch: ${wrong.join(", ")}`, now) : this.#finish("caught", "Caught", now);
    }
    this.was_above = above;
    for (const f of [0, 0.5, 1]) {
      const box = hits(add(foot, scale(this.attitude.y, this.craft.length * f)));
      if (box) return this.#finish("struck", `Hit ${box.name} at ${len(this.velocity).toFixed(0)} m/s`, now);
    }
    // The mount stands under the arms.
    const ground = Math.hypot(foot[0], foot[2]) < 9 ? 18 : 0;
    const lowest = Math.min(foot[1], foot[1] + this.attitude.y[1] * this.craft.length);
    if (foot[1] > ground && lowest > 0) return undefined;
    const within = ({ at: [x, z], radius }) => Math.hypot(foot[0] - x, foot[2] - z) < radius;
    const danger = KEEP_OUT.find(within), zone = ZONES.find(within);
    now.zone = zone?.name ?? "";
    const gentle = now.sink < SET_DOWN.sink && lean < SET_DOWN.lean && drift < SET_DOWN.drift;
    const where = danger ? ` at ${danger.name}` : zone ? ` in zone ${zone.name}` : " on open ground";
    const how = gentle ? "Set down" : `Hit the ground at ${len(this.velocity).toFixed(0)} m/s`;
    return this.#finish(danger ? "struck" : gentle ? "down" : "lost", how + where, now);
  }

  #finish(outcome, reason, touch) {
    this.outcome = outcome;
    this.reason = reason;
    this.touch = touch;
  }
}

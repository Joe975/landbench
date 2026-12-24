// The reference controller: the autopilot from the game LandBench grew out of, rewritten to see only what every controller
// sees. It works out the wind from its airspeed, and which engines have died from the thrust they give.
import { add, sub, scale, dot, cross, len, unit, clamp, limit, angle, toSite, toBody } from "../sim/vec.js";

const G = 9.81;
const FLAT = (v) => [v[0], 0, v[2]];
/** Which engines burn first when only some are wanted: the centre three, then the middle ring in opposite pairs. */
const ORDER = [0, 1, 2, 3, 8, 5, 10, 7, 12, 4, 9, 6, 11];
const PLAN = {
  booster: { steps: [13, 5, 3, 2], ignite: 0.6, stand_off: 22, above: 52, arrive: 13, tilt: 0.21, need: 8, aim: 10, ease: [0.2, 0.55], swing: 0.1, turn: 0.35, stop: 38 },
  ship: { steps: [3, 2, 1], ignite: 0, stand_off: 20, above: 48, arrive: 12, tilt: 0.3, need: 1, aim: -40, ease: [0.22, 0.55], swing: 0.16, turn: 0.75, stop: 9 },
};

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.plan = PLAN[vehicle.stage];
    this.dt = vehicle.step;
    this.phase = vehicle.stage === "ship" ? "belly" : "fall";
    this.engines = vehicle.engines.map((at) => ({ at, on: false, since: 0, level: 0, dead: false }));
    this.wanted = 0;
    this.thrust = 0;                                  // what it asks for, N
    this.nose = [0, 1, 0];
    this.point = [0, 1, 0];
    this.throttle = 0;
    this.ignited = Infinity;
    this.wind = null;                                 // its idea of the wind at the ground
    this.look_again = 0;
    this.drift = [0, 0, 0];
    this.left = 30;
    this.hover = 0;
    this.trim = [0, 0, 0];
    this.miss = 0;
    this.zone = null;                                 // where it goes when it cannot be caught
  }

  step(s) {
    const { dt } = this;
    this.s = s;
    this.pushing = s.engines.reduce((sum, e) => sum + e.thrust, 0);
    const wind = scale(sub(s.velocity, s.airspeed), 1 / (1 + s.position[1] / this.v.wind_scale));
    this.wind = this.wind ? add(this.wind, scale(sub(wind, this.wind), dt / 0.5)) : wind;
    const speed = len(s.airspeed), rho = Math.min(1.225, 1.3 * Math.exp(-s.position[1] / 7500));
    this.q = 0.5 * rho * speed * speed;
    this.#watchEngines();
    this.#think();
    const engines = this.#light();
    return { engines, throttle: this.throttle, ...this.#steer() };
  }

  // --- engines ---------------------------------------------------------------------------------------------------------

  /** An engine that should be pushing by now and is not has died. */
  #watchEngines() {
    const { start_delay, spool, thrust } = this.v.engine;
    this.engines.forEach((e, i) => {
      const goal = e.on && this.s.time - e.since >= start_delay + this.dt ? this.throttle : 0;
      e.level += (goal - e.level) * Math.min(this.dt / spool, 1);
      if (e.on && e.level > 0.25 && this.s.engines[i].thrust < 0.25 * e.level * thrust) { e.dead = true; e.on = false; }
    });
  }

  #light() {
    let on = 0;
    for (const i of ORDER) {
      const e = this.engines[i];
      if (!e) continue;
      const use = on < this.wanted && !e.dead;
      if (use && !e.on) e.since = this.s.time;
      e.on = use;
      if (use) on += 1;
    }
    const ready = this.engines.filter((e) => e.on && this.s.time - e.since >= this.v.engine.start_delay).length;
    this.throttle = on ? clamp(this.thrust / Math.max(ready * this.v.engine.thrust, 1), this.v.engine.min_throttle, 1) : this.v.engine.min_throttle;
    if (this.phase === "flip") this.throttle = Math.min(this.throttle, 0.6);
    return this.engines.map((e) => e.on);
  }

  /** Fewer engines as less push is needed: each runs best well above its lowest throttle. */
  #chooseEngines() {
    const { steps } = this.plan, { thrust, min_throttle } = this.v.engine;
    const at = Math.max(steps.indexOf(this.wanted), 0);
    if (at < steps.length - 1 && this.thrust < this.wanted * thrust * min_throttle * 1.04 && this.s.time - this.ignited > 1.5) this.wanted = steps[at + 1];
    else if (at > 0 && this.thrust > this.wanted * thrust * 1.02 && this.thrust > steps[at - 1] * thrust * min_throttle * 1.1) this.wanted = steps[at - 1];
  }

  // --- guidance --------------------------------------------------------------------------------------------------------

  #think() {
    const { s, plan, q } = this, m = s.mass, air = s.airspeed;
    if (!s.tower_go && ["burn", "final"].includes(this.phase)) this.phase = "divert";
    const away = !s.tower_go || this.phase === "divert";
    // The gate in front of the tower, a little out and above, where the landing burn ends.
    const gate = away ? this.#zone() : scale(this.v.open_side, plan.stand_off);
    const gate_y = away ? 14 : this.v.catch_height + plan.above, arrive = away ? 7 : plan.arrive;
    const low = s.above_arms + this.v.catch_height, height = low - gate_y, down = -s.velocity[1];
    const flat = FLAT(s.velocity), to_gate = FLAT(sub(gate, s.position));

    if (this.phase === "fall" || this.phase === "belly") {
      if (s.time >= this.look_again) this.#lookAhead(away ? gate : add(gate, scale(this.v.open_side, plan.aim)), gate_y, m);
      this.miss = len(this.drift);
      const pull = scale(this.drift, 3 / (this.left * this.left));
      if (this.phase === "fall") {
        // On top of what the drag of falling along its own length does anyway.
        const natural = scale(unit(air), (-q * this.v.drag[1]) / m);
        this.nose = this.#lean(add(FLAT(natural), limit(pull, 16)), 0, 0.17);
      } else this.nose = unit(add([0, 1, 0], scale(limit(pull, 2.6), 1 / G)));
      this.thrust = 0;
      if (this.#timeToLight(height, down, arrive, m)) {
        this.ignited = s.time;
        this.wanted = plan.steps[0];
        this.phase = this.v.stage === "booster" ? "burn" : "flip";
      }
      return;
    }
    if (this.phase === "final") {
      this.#slideIn(m, down, flat);
      // Blown right away from the tower: go and land somewhere open instead.
      if (this.miss > 140) this.phase = "divert";
      return;
    }
    let slow = Math.max(down * down - arrive * arrive, 0) / (2 * Math.max(height, 1));
    const left = Math.max((2 * Math.max(height, 1)) / Math.max(down + arrive, 5), 2);
    const pull = scale(sub(scale(to_gate, 6), scale(flat, 4 * left)), 1 / (left * left));
    this.miss = len(sub(to_gate, scale(flat, left)));
    if (height < 0 || down < arrive * 0.6) slow = down - arrive;
    this.thrust = Math.max(m * (slow + G) + ((s.velocity[1] * q) / Math.max(len(air), 1)) * this.v.drag[1] * 0.8, 0);
    this.nose = this.#lean(limit(pull, 9), this.thrust, plan.tilt);
    this.#chooseEngines();
    const lit = s.engines.filter((e) => e.thrust > 0.15 * this.v.engine.thrust).length;
    if (this.phase === "flip" && s.attitude.y[1] > 0.93) this.phase = "burn";
    if (s.time - this.ignited > 1.6 && this.phase !== "divert" && (lit < plan.need || (left > 5 && len(pull) > 13))) this.phase = "divert";
    else if (this.phase === "burn" && (left < 2.1 || height < 4 || down < arrive + 0.5)) this.phase = !away && len(to_gate) < 110 ? "final" : "divert";
    if (this.phase === "divert") this.#setDown(low, height, down, flat, to_gate, m);
  }

  /** The empty ground that is easier to reach from here. Chosen once. */
  #zone() {
    if (this.zone) return this.zone;
    const from = add(this.s.position, scale(this.s.velocity, 3)), far = (place) => len(FLAT(sub(place, from)));
    [this.zone] = this.v.zones.map(({ at }) => [at[0], 0, at[1]]).sort((a, b) => far(a) - far(b));
    return this.zone;
  }

  /** Fall on from here without steering, as far as the end of the burn: how far off that ends, and how long it takes. */
  #lookAhead(aim, gate_y, m) {
    this.look_again = this.s.time + 0.2;
    let p = this.s.position, v = this.s.velocity, left = 0;
    const h = 0.25, along = this.v.drag[1], areas = this.v.stage === "booster" ? [along, along, along] : [70, this.v.drag[0], 70];
    for (let i = 0; i < 800; i++) {
      const high = p[1] - this.v.com - gate_y;
      if (high < (v[1] * v[1]) / (2 * this.plan.stop) || high < 50) break;
      const a = sub(v, scale(this.wind, 1 + p[1] / this.v.wind_scale));
      const k = (0.5 * Math.min(1.225, 1.3 * Math.exp(-p[1] / 7500)) * len(a)) / m;
      v = add(v, scale([-a[0] * areas[0] * k, -a[1] * areas[1] * k - G, -a[2] * areas[2] * k], h));
      p = add(p, scale(v, h));
      left += h;
    }
    // The burn takes the sideways speed out as it stops the fall.
    const burn = (-2 * Math.max(p[1] - this.v.com - gate_y, 0)) / Math.min(v[1], -10);
    p = add(p, scale(v, burn * 0.4));
    this.left = Math.max(left + burn * 0.5, 2);
    this.drift = FLAT(sub(aim, p));
  }

  /** Light up when stopping in the height that is left takes the share of full thrust the burn was planned for. */
  #timeToLight(height, down, arrive, m) {
    // The ship: four seconds of turning over, then a gentle stop.
    if (this.v.stage === "ship") return height < down * 3.6 + (down * down) / 22;
    const { start_delay, spool, thrust } = this.v.engine;
    const room = Math.max(height - down * (start_delay + spool), 1);
    const need = (down * down - arrive * arrive) / (2 * room) + G - (0.33 * this.q * this.v.drag[1]) / m;
    return need > (this.plan.ignite * this.plan.steps[0] * thrust) / m;
  }

  /**
   * The nose for a sideways pull (m/s^2). Leaning pushes two ways at once: the engines push toward the lean, the air on the
   * hull pushes against it. Falling fast the air wins, so the same pull needs the opposite lean.
   */
  #lean(pull, thrust, most) {
    const air = this.s.airspeed, flow = len(air) > 1 ? scale(unit(air), -1) : [0, 1, 0], f = FLAT(flow);
    const side = this.q * this.v.drag[0], hold = thrust + this.q * this.v.drag[1] - side;
    let lean = f;
    if (Math.abs(hold) > 0.25 * Math.max(thrust, side)) lean = scale(sub(scale(pull, this.s.mass), scale(f, side)), 1 / hold);
    lean = thrust <= 0 ? add(f, limit(sub(lean, f), most)) : limit(lean, most);
    return unit(add([0, 1, 0], lean));
  }

  #slideIn(m, down, flat_) {
    const { s, plan, dt } = this, above = s.above_arms, nose = s.attitude.y;
    // Swinging the engines shoves the middle of the hull the wrong way first. One point further up feels only the lean, so
    // that is the point it steers: gyration^2 / arm above the centre of mass.
    const up = scale(nose, this.v.gyration2 / this.v.com);
    const flat = FLAT(add(s.velocity, cross(s.spin, up)));
    const off = FLAT(scale(add(s.position, up), -1)), out = len(off);
    this.miss = out;
    let sink = clamp(0.8 + 0.24 * Math.max(above, 0), 0.8, plan.arrive);
    // It would like to be dead centre, but it cannot hover for ever.
    if (above < 16) this.hover += dt;
    const patience = 1 + clamp((this.hover - 9) / 12, 0, 0.6);
    // Holding off-centre engines straight takes a steady sideways push: allow for it. What is still left over near the
    // middle is learnt slowly, at the pins.
    const twist = scale(this.#lever(), 1 / (this.v.com * m)), held = FLAT(toSite(s.attitude, [twist[2], 0, -twist[0]]));
    const pins = FLAT(scale(add(s.position, scale(nose, this.v.pins - this.v.com)), -1));
    this.trim = out < 5 ? limit(add(this.trim, scale(pins, 0.03 * dt)), 0.35) : scale(this.trim, 1 - 0.2 * dt);
    // Do not come down past the rails until it is over them.
    const dry = s.fuel < (this.pushing / this.v.engine.exhaust) * 9;     // nine seconds left: now or never
    const settled = len(pins) <= 1.3 * patience && len(flat) <= 0.9 * patience && nose[1] >= 1 - Math.min(0.0014 * patience, 0.0021);
    if (above < 16 && above > 0.5 && !dry && !settled) sink = clamp((above - 5) * 0.4, -0.6, 2);
    // Slowly enough for the hull to follow: ask for a speed, then lean to get it.
    const speed = len(flat), want = scale(sub(limit(scale(off, plan.ease[0]), 3), flat), plan.ease[1]);
    const pull = add(add(limit(want, clamp(1.4 + 0.2 * (speed - 3), 1.4, 2.6)), this.trim), held);
    this.thrust = Math.max(m * (G + 1.3 * (down - sink)), 0);
    this.nose = this.#lean(pull, this.thrust, 0.16 + 0.012 * clamp(speed - 3, 0, 8));
    this.#chooseEngines();
  }

  /** Touch down on open ground when the tower is out of reach. */
  #setDown(low, height, down, flat, to_gate, m) {
    if (height > 60 && down > 12) return;
    let sink = clamp(1 + 0.2 * Math.max(low - len(flat) * 1.5, 0), 1, 8);
    // Still beside the tower: get clear before coming down past the arms.
    const safe = this.v.catch_height + 12;
    if (Math.hypot(this.s.position[0], this.s.position[2]) < 45 && low > this.v.catch_height) sink = clamp((low - safe) * 0.4, -3, 8);
    this.thrust = Math.max(m * (G + 1.2 * (down - sink)), 0);
    const way = low > 60 ? scale(to_gate, 0.1) : [0, 0, 0];
    this.nose = this.#lean(limit(sub(way, scale(flat, 0.6)), 3), this.thrust, 0.2);
    this.#chooseEngines();
  }

  // --- attitude --------------------------------------------------------------------------------------------------------

  #wantedAttitude() {
    const open = this.v.open_side;
    if (this.phase === "belly") {
      const nose = unit(sub(open, scale(this.nose, dot(open, this.nose))));
      return { x: this.nose, y: nose, z: cross(this.nose, nose) };
    }
    // Under power the wanted lean moves no faster than the gimbal can swing the hull.
    const apart = angle(this.point, this.nose);
    if (this.phase === "fall" || this.phase === "flip" || apart < 1e-5) this.point = this.nose;
    else {
      const f = Math.min((this.plan.swing * this.dt) / apart, 1);
      this.point = unit(add(scale(this.point, Math.sin((1 - f) * apart)), scale(this.nose, Math.sin(f * apart))));
    }
    const side = this.v.stage === "ship" ? scale(open, -1) : open;          // the ship lands with its tiles facing out
    const z = unit(cross(side, this.point));
    return { x: cross(this.point, z), y: this.point, z };
  }

  /** The twist from engines that are not in the middle (N m, body axes). */
  #lever() {
    return this.s.engines.reduce((sum, e, i) => add(sum, [-this.v.engines[i][1] * e.thrust, 0, this.v.engines[i][0] * e.thrust]), [0, 0, 0]);
  }

  /** Turn toward the wanted attitude: fins or flaps do what the air allows, the gimbal does the rest. */
  #steer() {
    const { s, v } = this, to = this.#wantedAttitude(), from = s.attitude;
    const error = turnBetween(from, to), far = len(error), m = s.mass, inertia = m * v.gyration2;
    const fins = clamp(this.q, 0, 60000) * v.fins, roll = fins * 0.3 + this.pushing * 0.05;
    // Turn no faster than what steers it can stop again in the angle that is left.
    const grip = (fins + this.pushing * Math.sin(v.engine.gimbal) * v.com) / inertia;
    const rate = limit(scale(error, 1.3), Math.min(Math.sqrt(0.9 * grip * far), this.plan.turn));
    const want = toBody(from, scale(sub(rate, s.spin), 2.8));
    const goal = [want[0] * inertia, want[1] * m * v.roll_gyration2, want[2] * inertia];
    const by_air = [clamp(goal[0], -fins, fins), clamp(goal[1], -roll, roll), clamp(goal[2], -fins, fins)];
    let gimbal = [0, 0];
    if (this.pushing > 1e5) {
      const rest = sub(sub(goal, by_air), this.#lever()), most = Math.sin(v.engine.gimbal);
      gimbal = limit([rest[2] / (v.com * this.pushing), -rest[0] / (v.com * this.pushing), 0], most).slice(0, 2);
    }
    return { gimbal, fins: [fins ? by_air[0] / fins : 0, roll ? by_air[1] / roll : 0, fins ? by_air[2] / fins : 0] };
  }
}

/** The turn that takes one attitude to another, as an axis times an angle, site axes. */
function turnBetween(from, to) {
  const twice = add(add(cross(from.x, to.x), cross(from.y, to.y)), cross(from.z, to.z));     // 2 sin(angle) x axis
  const cos = (dot(from.x, to.x) + dot(from.y, to.y) + dot(from.z, to.z) - 1) / 2, sin = len(twice) / 2;
  if (sin < 1e-9) return [0, 0, 0];
  return scale(twice, Math.atan2(sin, cos) / (2 * sin));
}

// A plain controller to start from: fall, light up when it must, brake to a gentle sink, lean toward the arms, wait above them
// until it is lined up. It takes no notice of the push of the air on a leaning hull, dead engines, gusts or aborts. It is here to
// show the interface, and to check that the bench asks for more than this.
import { add, sub, scale, cross, unit, limit, clamp, toBody } from "../sim/vec.js";

export class Controller {
  constructor(vehicle) {
    this.v = vehicle;
    this.lit = false;
    this.learnt = [0, 0, 0];                          // the steady sideways push it turns out to need
  }

  step(s) {
    const { v } = this, { engine } = v, down = -s.velocity[1], above = s.above_arms;
    const g = 9.81, all = v.engines.length, most = all * engine.thrust;

    // Vertical: light up when half of full thrust would just stop it 20 m above the arms.
    const room = Math.max(above - 20, 1), needed = (down * down) / (2 * room) + g;
    const turning = v.stage === "ship" ? down * 3 : 0;
    if (!this.lit && ((down * down) / (2 * Math.max(room - turning - down * 0.8, 1)) + g) * s.mass > 0.5 * most) this.lit = true;
    const missing = Math.hypot(s.position[0], s.position[2]), moving = Math.hypot(s.velocity[0], s.velocity[2]);
    const wait = above < 25 && above > 0.5 && (missing > 1.2 || moving > 0.8);
    const sink = wait ? clamp((above - 8) * 0.3, -1, 3) : clamp(above * 0.2, 1, 12);
    const thrust = !this.lit ? 0 : s.mass * (above > 60 && down > 14 ? needed : g + 1.2 * (down - sink));

    // Sideways: ask for a speed toward the arms, coming in from the open side, then lean to get it.
    const aim = scale(v.open_side, above > 40 ? 15 : 0);
    const off = [aim[0] - s.position[0], 0, aim[2] - s.position[2]], flat = [s.velocity[0], 0, s.velocity[2]];
    if (above < 40) this.learnt = limit(add(this.learnt, scale(off, 0.005 * v.step)), 1);
    const pull = add(limit(scale(sub(limit(scale(off, 0.15), 4), flat), 0.4), 1.5), this.learnt);
    const nose = !this.lit && v.stage === "ship" ? unit(v.open_side) : unit(add([0, 1, 0], this.lit ? scale(pull, 1 / g) : [0, 0, 0]));

    // Attitude: turn the nose toward where it should point, with the fins and the engines together.
    const turn = add(scale(cross(s.attitude.y, nose), 3), scale(s.spin, -3.2));
    const torque = scale(toBody(s.attitude, turn), s.mass * v.gyration2);
    // Engines that are not in the middle twist it: push back.
    s.engines.forEach((e, i) => { torque[0] += v.engines[i][1] * e.thrust; torque[2] -= v.engines[i][0] * e.thrust; });
    const pushing = s.engines.reduce((sum, e) => sum + e.thrust, 0), arm = Math.max(pushing, 1e5) * v.com;
    const gimbal = pushing > 1e5 ? limit([torque[2] / arm, -torque[0] / arm, 0], engine.gimbal).slice(0, 2) : [0, 0];
    const fins = pushing > 1e5 ? [0, 0, 0] : [clamp(torque[0] / 1e7, -1, 1), clamp(-s.spin[1] * 5, -1, 1), clamp(torque[2] / 1e7, -1, 1)];

    // Engines: as few as can do it, the centre three first.
    const count = this.lit ? clamp(Math.ceil(thrust / (0.8 * engine.thrust)), 1, all) : 0;
    return { engines: v.engines.map((_, i) => i < count), throttle: clamp(thrust / Math.max(count * engine.thrust, 1), engine.min_throttle, 1), gimbal, fins };
  }
}

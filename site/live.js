// Fly a landing in the page with the bench's own sim. Only the two house controllers: code a model wrote stays in its sandbox.
import { fly } from "./sim/fly.js";
import { CRAFT, OPEN_SIDE, ACROSS } from "./sim/craft.js";
import { Controller as autopilot } from "./controllers/autopilot.js";
import { Controller as simple } from "./controllers/simple.js";
export { CRAFT };
export const HOUSE = { autopilot, simple };
const flat = (v, w) => v[0] * w[0] + v[2] * w[2];
/** The same rows the data file holds: along, across, height, where the nose points, engines lit, meganewtons, tonnes of fuel. */
export function flown(id, trial) {
  const { outcome, points, reason, log, tape } = fly(trial, HOUSE[id], { tape: true }), last = tape.rows.length - 1;
  return { outcome, points, reason, log, rows: tape.rows.filter((_, i) => i % 5 === 0 || i === last).map((r) => {
    const at = [r[1], r[2], r[3]], [x, y, z, w] = r.slice(4, 8), nose = [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)];
    return [flat(at, OPEN_SIDE), flat(at, ACROSS), at[1], flat(nose, OPEN_SIDE), nose[1], flat(nose, ACROSS), r[8], r[9] / 1e6, r[15] / 1000];
  }) };
}

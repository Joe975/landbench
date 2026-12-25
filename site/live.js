// Fly a landing in the page: the bench's own sim, and the code a model was scored on.
import { Flight } from "./sim/fly.js";
import { CRAFT, OPEN_SIDE, ACROSS, brief } from "./sim/craft.js";
import { cage, parts, pilot } from "./cage.js";
export { CRAFT };
const flat = (v, w) => v[0] * w[0] + v[2] * w[2], kept = {};
const load = (file) => (kept[file] ??= fetch(file).then((r) => { if (!r.ok) throw new Error("the code did not load"); return r.text(); }).catch((error) => { delete kept[file]; throw error; }));

/** The same rows the data file holds: along, across, height, where the nose points, engines lit, meganewtons, tonnes of fuel. */
export async function flown(id, trial, signal) {
  const box = await cage(await load(`code/${id}.js`), await parts((name) => load(`sim/${name}.js`)), trial, { signal });
  try {
    const { outcome, points, reason, log, tape } = await pilot(new Flight(trial, { tape: true }), brief(trial.stage), box, signal), last = tape.rows.length - 1;
    return { outcome, points, reason, log, rows: tape.rows.filter((_, i) => i % 5 === 0 || i === last).map((r) => {
      const at = [r[1], r[2], r[3]], [x, y, z, w] = r.slice(4, 8), nose = [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)];
      return [flat(at, OPEN_SIDE), flat(at, ACROSS), at[1], flat(nose, OPEN_SIDE), nose[1], flat(nose, ACROSS), r[8], r[9] / 1e6, r[15] / 1000];
    }) };
  } finally { box.close(); }
}

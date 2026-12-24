// A trial: which stage, which day, and what goes wrong when. Plain JSON, so it can be copied, linked and submitted.
//
//   { "landbench": 1, "name": "Late crosswind", "stage": "booster", "seed": 42, "fuel": 0.7,
//     "wind": { "speed": 7, "from": 120 },
//     "events": [{ "when": { "above_arms": 60 }, "do": "wind", "speed": 25, "from": 210, "over": 1.5 }] }
import { CRAFT } from "./craft.js";

export const VERSION = 1;
const number = (lo, hi) => ({ lo, hi });

/** Moments an event can wait for: seconds from the start, seconds after the first engine is lit, metres left to the rails. */
export const WHEN = { time: number(0, 150), burn: number(0, 150), above_arms: number(0, 3000) };
/** Everything that can happen, and what it needs. A field listed under `may` can be left out. */
export const EVENTS = {
  engine_out: { says: "An engine dies", needs: { engine: "engine" } },
  no_light: { says: "An engine will not light", needs: { engine: "engine" } },
  weak_engines: { says: "Every engine gives this share of its thrust", needs: { share: number(0.3, 1) } },
  gimbal_stick: { says: "The engines stop swinging for this many seconds", needs: { seconds: number(0.1, 150) } },
  fuel_loss: { says: "This share of the fuel left is lost", needs: { share: number(0, 1) } },
  wind: {
    says: "The wind near the ground changes, and changes back if `seconds` is given",
    needs: { speed: number(0, 60), from: number(0, 360) }, may: { over: number(0, 60), seconds: number(0, 150) },
  },
  tower_abort: { says: "The tower calls off the catch and opens its arms", needs: {} },
};

const FIELDS = ["landbench", "name", "stage", "seed", "fuel", "wind", "events"];
const isObject = (v) => v !== null && typeof v === "object" && !Array.isArray(v);

/** What is wrong with a trial, in words. Empty when it can be flown. */
export function problems(trial) {
  if (!isObject(trial)) return ["A trial is a JSON object"];
  const out = [];
  const check = (value, { lo, hi }, what) => {
    if (typeof value !== "number" || !(value >= lo && value <= hi)) out.push(`${what} must be a number from ${lo} to ${hi}`);
  };
  const extra = (given, known, what) => {
    for (const key of Object.keys(given)) if (!known.includes(key)) out.push(`${what} has an unknown field: ${key.slice(0, 40)}`);
  };
  extra(trial, FIELDS, "The trial");
  if (trial.landbench !== VERSION) out.push(`landbench must be ${VERSION}`);
  if (trial.name !== undefined && (typeof trial.name !== "string" || trial.name.length > 80)) out.push("name must be text of up to 80 characters");
  if (!Object.hasOwn(CRAFT, String(trial.stage))) return [...out, `stage must be one of: ${Object.keys(CRAFT).join(", ")}`];
  if (!Number.isInteger(trial.seed) || trial.seed < 0 || trial.seed > 0xffffffff) out.push("seed must be a whole number from 0 to 4294967295");
  if (trial.fuel !== undefined) check(trial.fuel, number(0, 1.5), "fuel");
  if (trial.wind !== undefined) {
    if (!isObject(trial.wind)) out.push("wind must have speed and from");
    else {
      extra(trial.wind, ["speed", "from"], "wind");
      check(trial.wind.speed, number(0, 60), "wind speed");
      check(trial.wind.from, number(0, 360), "wind from");
    }
  }
  const events = trial.events ?? [];
  if (!Array.isArray(events) || events.length > 20) return [...out, "events must be a list of up to 20"];
  events.forEach((event, i) => {
    const what = `Event ${i + 1}`;
    if (!isObject(event) || !Object.hasOwn(EVENTS, String(event.do))) {
      out.push(`${what}: do must be one of: ${Object.keys(EVENTS).join(", ")}`);
      return;
    }
    const { needs, may = {} } = EVENTS[event.do];
    extra(event, ["when", "do", ...Object.keys(needs), ...Object.keys(may)], what);
    if (event.when !== undefined) {
      const keys = isObject(event.when) ? Object.keys(event.when) : [];
      if (keys.length !== 1 || !Object.hasOwn(WHEN, keys[0])) out.push(`${what}: when must be one of: ${Object.keys(WHEN).join(", ")}`);
      else check(event.when[keys[0]], WHEN[keys[0]], `${what}: ${keys[0]}`);
    }
    for (const [key, kind] of Object.entries({ ...needs, ...may })) {
      if (event[key] === undefined && key in may) continue;
      if (kind !== "engine") check(event[key], kind, `${what}: ${key}`);
      else {
        const last = CRAFT[trial.stage].engines.length - 1;
        if (!Number.isInteger(event[key]) || event[key] < 0 || event[key] > last) out.push(`${what}: engine must be a whole number from 0 to ${last}`);
      }
    }
  });
  return out;
}

/** Wind at the ground as a vector, from a speed and the compass bearing it blows from (0 north, 90 east). */
export function windVector({ speed, from }) {
  const a = (from * Math.PI) / 180;
  return [-Math.sin(a) * speed, 0, Math.cos(a) * speed];
}

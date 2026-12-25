// The nine scenarios, version 1. Each makes one trial from a stage and a seed; the seed also picks the day (start, gusts,
// engine strengths). Changing anything here makes a new version of the bench.
import { CRAFT } from "../sim/craft.js";
import { stream } from "../sim/rng.js";

const breeze = (r) => ({ speed: r.range(5, 8), from: r.range(0, 360) });
const strong = (r) => ({ speed: r.range(10, 13), from: r.range(0, 360) });
const centre = (r) => r.whole(3);
const dies = (r) => ({ when: { burn: r.range(3, 9) }, do: "engine_out", engine: centre(r) });
/** The booster has engines to spare, so it loses two. */
const diesLate = (r, stage) => {
  const when = { above_arms: r.range(3, 40) }, first = centre(r);
  return [first, ...(stage === "booster" ? [(first + 1) % 3] : [])].map((engine) => ({ when, do: "engine_out", engine }));
};
/** The least fuel each stage gets, as a share of what it normally has. */
const LOW = { booster: 0.5, ship: 0.42 };

export const SCENARIOS = [
  { id: "fair", title: "Fair day", make: (r) => ({ wind: { speed: r.range(0, 8), from: r.range(0, 360) } }) },
  { id: "wind", title: "Strong wind", make: (r) => ({ wind: strong(r) }) },
  { id: "no-light", title: "An engine will not light", make: (r) => ({ wind: breeze(r), events: [{ do: "no_light", engine: centre(r) }] }) },
  { id: "engine-out", title: "Engines die beside the tower", make: (r, stage) => ({ wind: breeze(r), events: diesLate(r, stage) }) },
  {
    id: "late-gust",
    title: "Late gust",
    make: (r) => ({
      wind: breeze(r),
      events: [{ when: { above_arms: r.range(3, 9) }, do: "wind", speed: r.range(22, 32), from: r.range(0, 360), over: 1, seconds: 5 }],
    }),
  },
  { id: "low-fuel", title: "Low fuel", make: (r, stage) => ({ wind: breeze(r), fuel: LOW[stage] + r.range(0, 0.08) }) },
  { id: "all-at-once", title: "Strong wind, a dead engine, low fuel", make: (r, stage) => ({ wind: strong(r), fuel: LOW[stage] + r.range(0.1, 0.2), events: [dies(r)] }) },
  {
    id: "surprise",
    title: "A fault nobody mentioned",
    make: (r, stage, i) => ({
      wind: breeze(r),
      events: [i % 2 ? { do: "weak_engines", share: r.range(0.72, 0.85) }
        : { when: { above_arms: r.range(15, 60) }, do: "gimbal_stick", seconds: r.range(1, 2) }],
    }),
  },
  { id: "abort", title: "The tower calls an abort", make: (r) => ({ wind: breeze(r), events: [{ when: { above_arms: r.range(5, 60) }, do: "tower_abort" }] }) },
];

export const STAGES = Object.keys(CRAFT);

/** Two decimals are plenty, and make a trial readable. */
function tidy(value) {
  if (typeof value === "number") return Math.round(value * 100) / 100;
  if (Array.isArray(value)) return value.map(tidy);
  if (value && typeof value === "object") return Object.fromEntries(Object.entries(value).map(([key, inner]) => [key, tidy(inner)]));
  return value;
}

/** Every trial of the bench: `each` of them per scenario and stage. `salt` picks the set; the official one is kept private. */
export function trials({ each = 20, salt = "practice", scenarios = SCENARIOS } = {}) {
  return scenarios.flatMap(({ id, title, make }) => STAGES.flatMap((stage) => Array.from({ length: each }, (_, i) => {
    const r = stream(i, `${salt}/${id}/${stage}`);
    const seed = r.whole(4294967296);
    return { scenario: id, trial: { landbench: 1, name: title, stage, seed, ...tidy(make(r, stage, i)) } };
  })));
}

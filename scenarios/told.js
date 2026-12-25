// The three trials a model is told about and practises on. It is scored on the nine in v1.js, which it is not told about.
import { trials } from "./v1.js";

const calm = { speed: 0, from: 0 };
/** 90 km/h, from this far above the arms: 3.5 to 4 s before a good landing ends. */
export const GUST = { speed: 25, above_arms: 5, over: 1, seconds: 5 };

export const TOLD = [
  { id: "ideal", title: "Ideal landing", make: () => ({ wind: calm }) },
  { id: "centre-out", title: "One centre engine out", make: (r) => ({ wind: calm, events: [{ do: "no_light", engine: r.whole(3) }] }) },
  {
    id: "big-gust",
    title: "Big gust just before landing",
    make: (r) => ({ wind: calm, events: [{ when: { above_arms: GUST.above_arms }, do: "wind", speed: GUST.speed, from: r.range(0, 360), over: GUST.over, seconds: GUST.seconds }] }),
  },
];

export const told = (options) => trials({ ...options, scenarios: TOLD });

import test from "node:test";
import assert from "node:assert/strict";
import { problems, windVector, EVENTS } from "../sim/trial.js";
import { trials, SCENARIOS } from "../scenarios/v1.js";

const good = {
  landbench: 1, name: "Late crosswind", stage: "booster", seed: 42, fuel: 0.7, wind: { speed: 7, from: 120 },
  events: [{ when: { burn: 4 }, do: "engine_out", engine: 3 }, { when: { above_arms: 60 }, do: "wind", speed: 25, from: 210, over: 1.5 },
    { when: { time: 20 }, do: "tower_abort" }],
};

test("a trial someone wrote by hand passes", () => assert.deepEqual(problems(good), []));

test("a trial that makes no sense is refused, in words", () => {
  const bad = (change, words) => assert.match(problems({ ...good, ...change }).join(". "), words, JSON.stringify(change));
  bad({ landbench: 2 }, /landbench must be 1/);
  bad({ stage: "toString" }, /stage must be one of/);
  bad({ seed: 1.5 }, /seed must be a whole number/);
  bad({ fuel: NaN }, /fuel must be a number/);
  bad({ wind: { speed: 500, from: 0 } }, /wind speed must be a number from 0 to 60/);
  bad({ name: "x".repeat(81) }, /up to 80 characters/);
  bad({ script: "alert(1)" }, /unknown field: script/);
  bad({ events: Array(21).fill({ do: "tower_abort" }) }, /up to 20/);
  bad({ events: [{ do: "explode" }] }, /do must be one of/);
  bad({ events: [{ do: "engine_out", engine: 13 }] }, /whole number from 0 to 12/);
  bad({ events: [{ do: "wind", speed: 5 }] }, /from must be a number/);
  bad({ events: [{ do: "tower_abort", when: { burn: 1, time: 2 } }] }, /when must be one of/);
  bad({ events: [{ do: "tower_abort", engine: 1 }] }, /unknown field: engine/);
  for (const nonsense of [null, [], "trial", 7]) assert.ok(problems(nonsense).length);
});

test("wind is named for where it comes from", () => {
  const [x, , z] = windVector({ speed: 10, from: 90 });
  assert.ok(x < -9.99 && Math.abs(z) < 1e-9, "an east wind blows west");
  assert.ok(windVector({ speed: 10, from: 0 })[2] > 9.99, "a north wind blows south, and north is -z");
});

test("the bench is the same every time, all of it can be flown, and another salt is another set", () => {
  const all = trials();
  assert.equal(all.length, SCENARIOS.length * 2 * 20);
  assert.deepEqual(all, trials());
  for (const { trial } of all) assert.deepEqual(problems(trial), [], JSON.stringify(trial));
  const others = new Set(trials({ salt: "other" }).map(({ trial }) => trial.seed));
  assert.ok(!all.some(({ trial }) => others.has(trial.seed)));
});

test("the bench uses every kind of event but one", () => {
  const used = new Set(trials().flatMap(({ trial }) => (trial.events ?? []).map((event) => event.do)));
  assert.deepEqual(Object.keys(EVENTS).filter((kind) => !used.has(kind)), ["fuel_loss"], "that one is for trials people make");
});

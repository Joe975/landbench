// What the two controllers here score, and that a landing comes out the same on every machine. After a change to the physics,
// the scenarios or the autopilot that is meant to change results: UPDATE=1 node --test test/bench.test.js
import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync, writeFileSync } from "node:fs";
import { fly } from "../sim/fly.js";
import { trials } from "../scenarios/v1.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";
import { Controller as Simple } from "../controllers/simple.js";

const few = trials({ each: 4 });
const score = (results) => results.reduce((sum, r) => sum + r.points, 0) / results.length;
const flown = few.map(({ trial }) => fly(trial, Autopilot));

test("the bench asks for more than a simple controller, and less than the impossible", () => {
  const reference = score(flown), simple = score(few.map(({ trial }) => fly(trial, Simple)));
  assert.ok(reference > 65 && reference < 95, `the autopilot scored ${reference}`);
  assert.ok(simple > 5 && simple < 35, `the simple controller scored ${simple}`);
});

test("every landing ends as it did when it was recorded, to the last digit", () => {
  const file = new URL("./fixtures/landings.json", import.meta.url);
  const now = flown.map(({ outcome, seconds, fuel_left, touch }, i) => ({ scenario: few[i].scenario, stage: few[i].trial.stage, outcome, seconds, fuel_left, touch }));
  if (process.env.UPDATE) writeFileSync(file, `[\n${now.map((row) => JSON.stringify(row)).join(",\n")}\n]\n`);
  assert.deepEqual(now, JSON.parse(readFileSync(file, "utf8")));
});

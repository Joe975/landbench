import test from "node:test";
import assert from "node:assert/strict";
import { fly } from "../sim/fly.js";
import { ENGINE } from "../sim/craft.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";

const trial = (more = {}) => ({ landbench: 1, stage: "booster", seed: 5, wind: { speed: 5, from: 30 }, ...more });

/** The autopilot, with someone watching what it sees and changing what it says. */
const watched = (watch, change = (command) => command) => class extends Autopilot {
  step(sensors) {
    watch(sensors);
    return change(super.step(sensors), sensors);
  }
};

test("the same trial and code give the same flight, watched or not", () => {
  const { tape, ...one } = fly(trial(), Autopilot, { tape: true });
  assert.deepEqual(one, fly(trial(), Autopilot));
  assert.ok(tape.rows.length > 400 && tape.rows.every((row) => row.length === tape.columns.length && row.every(Number.isFinite)));
  assert.notEqual(one.seconds, fly(trial({ seed: 6 }), Autopilot).seconds);
});

test("a controller sees its instruments and nothing about the trial", () => {
  let seen;
  fly(trial({ events: [{ do: "no_light", engine: 1 }] }), watched((s) => { seen = s; }));
  assert.deepEqual(Object.keys(seen).sort(), ["above_arms", "airspeed", "arms", "attitude", "engines", "fuel", "gimbal", "mass", "position",
    "spin", "time", "tower_go", "velocity"]);
  assert.deepEqual(Object.keys(seen.engines[0]).sort(), ["on", "thrust"]);
});

test("an engine that dies stops pushing, at the moment asked for", () => {
  let lit = Infinity, stopped = Infinity;
  const result = fly(trial({ events: [{ when: { burn: 4 }, do: "engine_out", engine: 0 }] }), watched((s) => {
    if (s.engines[0].on) lit = Math.min(lit, s.time);
    if (lit < Infinity && !s.engines[0].on) stopped = Math.min(stopped, s.time);
  }));
  assert.ok(Math.abs(stopped - lit - 4) < 0.05, `${stopped - lit}`);
  assert.equal(result.outcome, "caught", result.reason);
});

test("an engine that will not light never pushes", () => {
  let most = 0;
  fly(trial({ events: [{ do: "no_light", engine: 2 }] }), watched((s) => { most = Math.max(most, s.engines[2].thrust); }));
  assert.equal(most, 0);
});

test("weak engines, a stuck gimbal, lost fuel and a change of wind do what they say", () => {
  let most = 0;
  fly(trial({ events: [{ do: "weak_engines", share: 0.5 }] }), watched((s) => { most = Math.max(most, s.engines[0].thrust); }));
  assert.ok(most > 0.4 * ENGINE.thrust && most < 0.52 * ENGINE.thrust);

  const swings = new Set();
  const stick = { when: { time: 9 }, do: "gimbal_stick", seconds: 1 };
  fly(trial({ events: [stick] }), watched((s) => { if (s.time > 9.05 && s.time < 9.95) swings.add(String(s.gimbal)); }));
  assert.equal(swings.size, 1);

  const fuel = [];
  fly(trial({ events: [{ when: { time: 1 }, do: "fuel_loss", share: 0.5 }] }), watched((s) => fuel.push(s.fuel)));
  assert.ok(Math.abs(fuel[60] / fuel[40] - 0.5) < 1e-9);

  const wind = [];
  const change = { when: { time: 1 }, do: "wind", speed: 40, from: 90, over: 1, seconds: 1 };
  fly(trial({ events: [change] }), watched((s) => wind.push((s.velocity[0] - s.airspeed[0]) / (1 + s.position[1] / 3500))));
  assert.ok(Math.abs(wind[40]) < 5 && wind[110] < -30 && Math.abs(wind[220]) < 8, `${wind[40]} ${wind[110]} ${wind[220]}`);
});

test("after an abort the arms open, nothing is caught, and a zone is worth full points", () => {
  const abort = [{ when: { above_arms: 30 }, do: "tower_abort" }];
  for (const stage of ["booster", "ship"]) {
    let arms = 0;
    const result = fly(trial({ stage, events: abort }), watched((s) => { if (!s.tower_go) arms = s.arms; }));
    assert.ok(arms > 0.6, "wide open");
    assert.equal(result.outcome, "down", result.reason);
    assert.equal(result.points, result.touch.zone ? 100 : 40);
  }
  const Deaf = class extends Autopilot {
    step(sensors) { return super.step({ ...sensors, tower_go: true }); }
  };
  const result = fly(trial({ events: abort }), Deaf);
  assert.deepEqual([result.outcome, result.points], ["struck", 0]);
  assert.match(result.reason, /arms were open/);
});

test("code that breaks keeps its last command, and is reported", () => {
  let calls = 0;
  const once = fly(trial(), watched(() => { calls += 1; if (calls === 50) throw new Error("oh no"); }));
  assert.equal(once.faults.count, 1);
  assert.match(once.faults.first, /oh no/);
  assert.equal(once.outcome, "caught");
  const mad = fly(trial(), watched(() => {}, (command) => ({ ...command, throttle: NaN })));
  assert.ok(mad.faults.count > 100 && mad.outcome !== "caught");
  const unbuilt = fly(trial(), class { constructor() { throw new Error("never built"); } });
  assert.ok(unbuilt.points < 40 && /never built/.test(unbuilt.faults.first));
});

test("a controller cannot reach the sim through what it is given", () => {
  const vandal = watched(() => {}, (command, s) => {
    s.position[1] = 0;
    s.engines[0].thrust = 1e9;
    s.attitude.y[0] = 9;
    return command;
  });
  assert.deepEqual(fly(trial(), vandal), fly(trial(), Autopilot));
});

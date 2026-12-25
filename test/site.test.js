import test from "node:test";
import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { show, hover, spare } from "../bin/results.js";
import { fly, Flight } from "../sim/fly.js";
import { brief } from "../sim/craft.js";
import { parts, pilot, SANDBOX, POLICY } from "../site/cage.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";

const data = JSON.parse(readFileSync(new URL("../site/data.json", import.meta.url), "utf8"));

test("every score on the site is the mean of three runs of 360 landings, and the middle run is the one shown", () => {
  for (const e of data.entries) {
    assert.equal(e.paths.length, 360, e.name);
    assert.equal(e.runs.length, 3, e.name);
    assert.ok(Math.abs(e.runs.reduce((sum, r) => sum + r.score, 0) / 3 - e.score) < 0.11, e.name);
    const shown = e.runs[e.middle];
    assert.ok(Math.abs(e.paths.reduce((sum, p) => sum + p.z, 0) / 360 - shown.score) < 0.051, e.name);
    assert.equal(e.paths.filter((p) => p.o === "caught").length, shown.caught, e.name);
    assert.ok(e.runs.filter((r) => r.score >= shown.score).length >= 2 && e.runs.filter((r) => r.score <= shown.score).length >= 2, `${e.name}: not the middle run`);
    const ends = Object.values(e.ends).flat();
    assert.ok(ends.every((l) => l.reduce((a, b) => a + b) === 60), e.name);
    assert.equal(ends.reduce((sum, l) => sum + l[0], 0), e.runs.reduce((sum, r) => sum + r.caught, 0), e.name);
  }
});

test("fuel left and hover time come from catches that began with normal fuel", () => {
  // Down at 20 m/s for two seconds, then still for three. Fuel falls from 30 t to `left`.
  const tape = (left) => ({ columns: ["t", "x", "y", "z", "fuel"], rows: Array.from({ length: 101 }, (_, i) => [i * 0.05, 0, Math.max(40 - i, 0), 0, 30000 + ((left - 30) * 1000 * i) / 100]) });
  const flight = (left, scenario = "fair", outcome = "caught") => ({ scenario, result: { outcome, tape: tape(left) } });
  assert.ok(Math.abs(hover(tape(10)) - 3) < 0.21);
  const s = spare([flight(10), flight(12), flight(14), flight(1, "low-fuel"), flight(1, "all-at-once"), flight(2, "fair", "lost")]);
  assert.deepEqual([s.catches, s.start, s.left], [3, 30, 12]);
  assert.equal(spare([flight(5, "fair", "down")]), null);
  for (const e of data.entries) for (const v of [e.spare.booster, e.spare.ship]) assert.ok(!v || (v.left >= 0 && v.left < v.start && v.hover >= 0), e.name);
});

test("the landings you can watch are public ones, and the sim still flies them the same way", () => {
  const open = show();
  for (const r of data.replays) {
    const found = open.find((f) => f.trial.seed === r.seed && f.scenario === r.scenario);
    assert.ok(found, `${r.scenario}, ${r.stage}: not from the public set`);
    assert.equal(fly(found.trial, Autopilot).reason, r.check, "the sim has changed: run bin/results.js again");
    for (const e of data.entries) assert.ok(r.flights[e.id], e.name);
  }
  assert.ok(data.entries.every((e) => e.paths.every((p) => Object.keys(p).join() === "s,b,o,z,p")), "nothing else about a hidden landing");
});

test("the site is about models: our own controllers are not on it", () => {
  const files = ["index.html", "page.js", "desk.js", "live.js", "cage.js", "look.css", "scene.js", "data.json"].map((f) => readFileSync(new URL(`../site/${f}`, import.meta.url), "utf8")).join("\n");
  assert.doesNotMatch(files, /autopilot|simple controller|reference/i);
});

test("flown through questions and answers, a landing ends as it does on the bench", async () => {
  const { trial } = show().find((f) => f.scenario === "engine-out" && f.trial.stage === "ship"), wire = (v) => JSON.parse(JSON.stringify(v));
  let controller, asked = 0;
  const start = async (about) => { controller = new Autopilot(wire(about)); return { command: null }; };
  const ask = async (sensors) => { asked += 1; return { command: wire(controller.step(wire(sensors))) }; };
  assert.deepEqual(await pilot(new Flight(trial), brief(trial.stage), { start, ask }), fly(trial, Autopilot));
  // Code that goes quiet is asked once more and no further, and the landing still ends.
  const before = asked, hung = await pilot(new Flight(trial), brief(trial.stage), { start, ask: async (s) => (asked - before < 100 ? ask(s) : (asked += 1, null)) });
  assert.equal(asked - before, 101); assert.match(hung.faults.first, /stopped answering/);
});

test("the copy of the sim that goes in with the code is whole", async () => {
  const files = await parts(async (name) => readFileSync(new URL(`../sim/${name}.js`, import.meta.url), "utf8"));
  for (const [name, text] of Object.entries(files)) for (const [, from] of text.matchAll(/^(?:import|export) [^;]*? from (".*?");/gm)) assert.ok(from.slice(3, -4) in files, `${name} needs ${from}`);
  assert.ok(files.fly && files.body && files.craft);
});

test("a visitor's browser keeps a model's code locked in, and has the code of every model", () => {
  assert.equal(SANDBOX, "allow-scripts", "anything more lets the code reach the page");
  assert.equal(POLICY, "default-src 'none'; script-src 'unsafe-inline' blob:; worker-src blob:", "anything more lets the code reach the network");
  for (const { id } of data.entries) assert.ok(existsSync(new URL(`../site/code/${id}.js`, import.meta.url)), id);
});

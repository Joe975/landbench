import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { show } from "../bin/results.js";
import { fly } from "../sim/fly.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";

const data = JSON.parse(readFileSync(new URL("../site/data.json", import.meta.url), "utf8"));

test("every score on the site is the mean of its 360 landings", () => {
  for (const e of data.entries) {
    assert.equal(e.paths.length, 360, e.name);
    assert.ok(Math.abs(e.paths.reduce((sum, p) => sum + p.z, 0) / 360 - e.score) < 0.051, e.name);
  }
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
  const files = ["index.html", "page.js", "desk.js", "look.css", "scene.js", "data.json"].map((f) => readFileSync(new URL(`../site/${f}`, import.meta.url), "utf8")).join("\n");
  assert.doesNotMatch(files, /autopilot|simple controller|reference/i);
});

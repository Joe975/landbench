// Code nobody has read: the same landings as code that is trusted, no way out, and no way to hang the bench. The tests that need
// Docker are skipped where it is not running.
import test from "node:test";
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { readFileSync } from "node:fs";
import { fly } from "../sim/fly.js";
import { trials } from "../scenarios/v1.js";
import { flyContained, SILENT } from "../bin/contain.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";

const few = trials({ each: 1 }).map(({ trial }) => trial), code = readFileSync(new URL("../controllers/autopilot.js", import.meta.url), "utf8");
const skip = spawnSync("docker", ["info"], { stdio: "ignore", timeout: 20000 }).status !== 0 && "Docker is not running";
/** A controller that does something first, then holds still. */
const does = (first, step = "") => `export class Controller { constructor(v) { this.n = v.engines.length; ${first} }
  step(s) { ${step}; return { engines: Array(this.n).fill(false), throttle: 1, gimbal: [0, 0], fins: [0, 0, 0] }; } }`;
const one = async (text, options) => (await flyContained(few.slice(0, 1), text, options))[0];

test("held at arm's length, a controller flies the same landings to the last digit", async () => {
  assert.deepEqual(await flyContained(few, code, { bare: true, groups: 4 }), few.map((trial) => fly(trial, Autopilot)));
});

test("in the container too", { skip }, async () => {
  assert.deepEqual(await flyContained(few, code, { groups: 4 }), few.map((trial) => fly(trial, Autopilot)));
});

test("a controller has no files, network or clock, its chance is the same every time, and it cannot import", async () => {
  const found = await one(does("throw new Error([typeof process, typeof require, typeof fetch, typeof Date, typeof setTimeout].join())"), { bare: true });
  assert.match(found.faults.first, /undefined,undefined,undefined,undefined,undefined/);
  const roll = does("throw new Error(String(Math.random()))");
  assert.equal((await one(roll, { bare: true })).faults.first, (await one(roll, { bare: true })).faults.first);
  assert.match((await one(`import fs from "node:fs"; ${does("")}`, { bare: true })).faults.first, /cannot import/);
  assert.match((await one("const a = ;", { bare: true })).faults.first, /Unexpected token/);
  assert.match((await one("export const a = 1;", { bare: true })).faults.first, /does not export a class|does not provide/);
});

test("nothing learnt in one landing reaches the next", async () => {
  const learns = `let seen = 0; ${does("seen += 1; if (seen > 1) throw new Error('again')")}`;
  const results = await flyContained(few.slice(0, 3), learns, { bare: true, groups: 1 });
  assert.deepEqual(results.map((r) => r.faults.count), [0, 0, 0]);
});

test("code that hangs loses its controller, and only in the landing where it hung", async () => {
  const hangs = does("this.ship = v.stage === 'ship'", "if (this.ship && s.time > 1) for (;;);");
  const [booster, ship] = await flyContained([few[0], few[1]], hangs, { bare: true, groups: 1 });
  assert.equal(few[1].stage, "ship");
  assert.equal(booster.faults.count, 0);
  assert.ok(/^1[.]0. s: /.test(ship.faults.first) && ship.faults.first.endsWith(SILENT), ship.faults.first);
});

test("even code that gets out of its own world finds no network, no keys and nowhere to write", { skip }, async () => {
  // Stands in for an escape: the container's own Node, run with the same limits, is what has to hold.
  const { container } = await import("../bin/contain.js");
  const probe = `const fs = require("fs"), os = require("os"); let wrote = "wrote"; try { fs.writeFileSync("/tmp/x", "x"); } catch (e) { wrote = e.code; }
    console.log(JSON.stringify([wrote, Object.keys(os.networkInterfaces()).filter((n) => n !== "lo"), process.getuid(), Object.keys(process.env).filter((k) => /KEY|TOKEN/.test(k))]))`;
  const { stdout } = spawnSync("docker", container("landbench-probe", ["-e", probe]), { encoding: "utf8", timeout: 60000 });
  assert.deepEqual(JSON.parse(stdout), ["EROFS", [], 65534, []]);
});

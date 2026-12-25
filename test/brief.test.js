import test from "node:test";
import assert from "node:assert/strict";
import { SYSTEM, report, codeIn } from "../bin/brief.js";
import { fly } from "../sim/fly.js";
import { SCENARIOS } from "../scenarios/v1.js";
import { TOLD, told } from "../scenarios/told.js";
import { ENGINE } from "../sim/craft.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";
import { Controller as Simple } from "../controllers/simple.js";

test("the last whole block of code in a reply is the controller", () => {
  const file = (n) => `export class Controller { step() { return ${n}; } }`;
  assert.equal(codeIn(`Before\n\`\`\`js\n${file(1)}\n\`\`\`\nBetter:\n\`\`\`javascript\r\n${file(2)}\r\n\`\`\`\nand \`\`\`js\nconst x = 1;\n\`\`\``), file(2));
  assert.equal(codeIn("no code"), null);
  assert.equal(codeIn(`\`\`\`js\n${file(1)}`), null, "cut off");
});

test("the brief names the three told trials, gives nothing else away, and has no gaps", () => {
  assert.doesNotMatch(SYSTEM, /undefined|NaN|\[object|gimbal_stick|weak|stuck|salt|seed|little fuel|low fuel|strong wind|dies|may die/i);
  for (const { title } of TOLD) assert.ok(SYSTEM.includes(title), title);
  for (const said of [ENGINE.thrust / 1e6 + " MN", ENGINE.start_delay + " s", ENGINE.spool + " s", ENGINE.gimbal + " rad", ENGINE.gimbal_rate + " rad/s", Math.round(ENGINE.thrust / ENGINE.exhaust) + " kg"]) assert.ok(SYSTEM.includes(said), said);
});

test("the told trials can all be landed, and are not among the ones that are scored", () => {
  for (const f of told({ each: 4 })) assert.equal(fly(f.trial, Autopilot).outcome, "caught", `${f.scenario}, ${f.trial.stage}`);
  assert.ok(TOLD.every(({ id }) => !SCENARIOS.some((s) => s.id === id)));
});

test("a practice report has the score, the reasons and recordings, and stays short", () => {
  const flights = told({ each: 4 }).map((f) => ({ ...f, result: fly(f.trial, Simple, { tape: true }) }));
  const text = report(flights, 1, 10);
  assert.match(text, /^Practice round 1 of 10: \d+\.\d of 100 over 24 landings/);
  assert.match(text, /Flight recordings:/);
  assert.doesNotMatch(text, /undefined|NaN|"seed"/);
  assert.ok(text.length < 12000, `${text.length} characters`);
  if (process.env.SHOW) console.log(text);
});

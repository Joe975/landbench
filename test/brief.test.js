import test from "node:test";
import assert from "node:assert/strict";
import { SYSTEM, PRACTICE, report, codeIn } from "../bin/brief.js";
import { fly } from "../sim/fly.js";
import { trials } from "../scenarios/v1.js";
import { Controller as Simple } from "../controllers/simple.js";

test("the last whole block of code in a reply is the controller", () => {
  const file = (n) => `export class Controller { step() { return ${n}; } }`;
  assert.equal(codeIn(`Before\n\`\`\`js\n${file(1)}\n\`\`\`\nBetter:\n\`\`\`javascript\r\n${file(2)}\r\n\`\`\`\nand \`\`\`js\nconst x = 1;\n\`\`\``), file(2));
  assert.equal(codeIn("no code"), null);
  assert.equal(codeIn(`\`\`\`js\n${file(1)}`), null, "cut off");
});

test("the brief does not give away the hidden scenarios, and has no gaps", () => {
  assert.doesNotMatch(SYSTEM, /undefined|NaN|\[object|gimbal_stick|weak_engines|weak|stuck|salt|seed/);
  assert.ok(!PRACTICE.includes("surprise") && !PRACTICE.includes("abort") && !PRACTICE.includes("all-at-once"));
});

test("a practice report has the score, the reasons and recordings, and stays short", () => {
  const flights = trials({ each: 2 }).filter((f) => PRACTICE.includes(f.scenario)).map((f) => ({ ...f, result: fly(f.trial, Simple, { tape: true }) }));
  const text = report(flights, 1, 10);
  assert.match(text, /^Practice round 1 of 10: \d+\.\d of 100 over 24 landings/);
  assert.match(text, /Flight recordings:/);
  assert.doesNotMatch(text, /undefined|NaN|"seed"/);
  assert.ok(text.length < 12000, `${text.length} characters`);
  if (process.env.SHOW) console.log(text);
});

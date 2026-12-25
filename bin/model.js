#!/usr/bin/env node
// Let one model write a controller: a first try, then practice rounds, then the score on landings it has not seen.
//   node bin/model.js --model=claude-haiku-5-5 --out=folder [--effort=high] [--rounds=10] [--cap=1] [--each=10] [--salt-file=official.txt]
//   node bin/model.js --finish --out=folder [--salt-file=official.txt]      score a run that was cut short. Calls no model
//   node bin/model.js --resume --model=... --out=folder [the same options]   carry on a local model's run that was stopped
// Costs money. --cap stops it before the next reply once that many dollars are spent. Everything is saved in the folder as it goes.
import { mkdirSync, readFileSync, writeFileSync, existsSync } from "node:fs";
import { createServer } from "node:net";
import { join } from "node:path";
import { setTimeout as delay } from "node:timers/promises";
import { flyContained } from "./contain.js";
import { SYSTEM, FIRST, NO_CODE, report, codeIn } from "./brief.js";
import { talk } from "./providers.js";
import { versions, settled, sofar } from "./rounds.js";
import { trials } from "../scenarios/v1.js";
import { told } from "../scenarios/told.js";

const options = Object.fromEntries(process.argv.slice(2).map((arg) => arg.match(/^--([a-z-]+)(?:=(.*))?$/).slice(1)));
const { model, out, effort = "high" } = options, rounds = Number(options.rounds ?? 10), cap = Number(options.cap ?? 1), each = Number(options.each ?? 10);
const finish = "finish" in options, resume = "resume" in options, saved = finish || resume, file = out && join(out, "run.json");
if (!out || (!model && !finish)) throw new Error("Give --model and --out");
if (existsSync(file) !== saved) throw new Error(saved ? `${out} holds no run` : `${out} already holds a run`);
mkdirSync(out, { recursive: true });
const salt = options["salt-file"] ? readFileSync(options["salt-file"], "utf8").trim() : "trial-run";

const mean = (list) => list.reduce((sum, f) => sum + f.result.points, 0) / list.length;
const practice = told({ each }), hidden = trials({ salt });
/** Runs side by side fly in turn: the code has a time limit, and a busy computer would eat into it. Holding a port is letting go of it on any exit. */
const myTurn = async () => {
  for (;;) {
    const server = createServer(), held = await new Promise((ok) => server.once("error", () => ok(false)).listen(47361, "127.0.0.1", () => ok(true)));
    if (held) return () => new Promise((ok) => server.close(ok));
    await delay(500);
  }
};
const flown = async (set, code, tape) => {
  const done = await myTurn(), results = await flyContained(set.map((f) => f.trial), code, { groups: 8, tape }).finally(done);
  return set.map((f, i) => ({ ...f, result: results[i] }));
};
/** The best a controller did on the hidden set, in the table's terms. */
const scored = async (name, code) => {
  const flights = await flown(hidden, code, true);
  writeFileSync(join(out, `${name}-flights.json`), JSON.stringify(flights));
  const by = {};
  for (const f of flights) (by[f.scenario] ??= { booster: [], ship: [] })[f.trial.stage].push(f);
  return {
    score: mean(flights), caught: flights.filter((f) => f.result.outcome === "caught").length, struck: flights.filter((f) => f.result.outcome === "struck").length,
    landings: flights.length, scenarios: Object.fromEntries(Object.entries(by).map(([id, s]) => [id, { booster: mean(s.booster), ship: mean(s.ship) }])),
  };
};

const run = saved ? JSON.parse(readFileSync(file, "utf8")) : { model, effort, started: new Date().toISOString(), dollars: 0, turns: [] };
const save = () => writeFileSync(join(out, "run.json"), JSON.stringify(run, null, 1));
const before = resume ? sofar(run.turns, (name) => readFileSync(join(out, name), "utf8")) : { history: [], message: FIRST };
if (resume && (run.final || run.model !== model || run.effort !== effort || readFileSync(join(out, "system.md"), "utf8") !== SYSTEM)) throw new Error("That run is finished, or was asked something else");
const send = finish ? null : await talk(model, SYSTEM, effort, before.history);
if (!saved) writeFileSync(join(out, "system.md"), SYSTEM);
if (resume) (run.resumed ??= []).push({ turn: run.turns.length, at: new Date().toISOString() });

let { message } = before;
for (let turn = run.turns.length; turn <= rounds && !finish; turn++) {
  if (settled(run.turns)) { run.stopped = "Every practice landing earned full points"; break; }
  if (run.dollars >= cap) { run.stopped = `Spent ${run.dollars.toFixed(2)} of ${cap} dollars`; break; }
  const began = performance.now();
  writeFileSync(join(out, `${turn}-asked.md`), message);
  const reply = await send(message);
  if (reply.stop === "context_full") { run.stopped = "The conversation no longer fits in the model's context"; break; }
  run.dollars += reply.dollars;
  const code = codeIn(reply.text), entry = { turn, seconds: Math.round((performance.now() - began) / 1000), stop: reply.stop, served_by: reply.model, usage: reply.usage, dollars: reply.dollars };
  writeFileSync(join(out, `${turn}-reply.md`), reply.text);
  run.turns.push(entry);
  if (reply.stop === "refusal") { run.stopped = "The model declined"; save(); break; }
  if (code) {
    writeFileSync(join(out, `${turn}.js`), code);
    const flights = await flown(practice, code, true);
    entry.practice = mean(flights);
    entry.failed = flights.filter((f) => f.result.faults.count).length;
    message = report(flights, turn + 1, rounds);
  } else message = NO_CODE;
  save();
  console.log(`${turn}: ${code ? `${entry.practice.toFixed(1)} in practice, failed in ${entry.failed}` : `no code (${reply.stop})`}, ${entry.seconds} s, ${reply.usage.output_tokens} tokens out, $${run.dollars.toFixed(4)} so far`);
}
const { first, best } = versions(run.turns), written = ({ turn }) => readFileSync(join(out, `${turn}.js`), "utf8");
if (best) {
  run.first = { turn: first.turn, ...(await scored("first", written(first))) };
  run.final = best.turn === first.turn ? run.first : { turn: best.turn, ...(await scored("final", written(best))) };
  console.log(`First try ${run.first.score.toFixed(1)}. Final, from turn ${best.turn}: ${run.final.score.toFixed(1)}. $${run.dollars.toFixed(4)}`);
}
save();

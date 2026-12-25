#!/usr/bin/env node
// Everything the site shows, from the saved runs: node bin/results.js --salt-file=official.txt run-folder...
// Scores and paths come from the hidden landings, without their seeds, wind or events. The landings you can watch are another, public, set.
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { basename, join } from "node:path";
import { fileURLToPath } from "node:url";
import { fly } from "../sim/fly.js";
import { OPEN_SIDE, ACROSS } from "../sim/craft.js";
import { SCENARIOS, trials } from "../scenarios/v1.js";
import { flyContained } from "./contain.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";

const NAMES = { "claude-haiku-5-5": "Claude Haiku 5.5", "claude-sonnet-5-6": "Claude Sonnet 5.6", "claude-opus-5-6": "Claude Opus 5.6",
  "gpt-6-luna": "GPT-6 Luna", "gpt-6.2-sol": "GPT-6.2 Sol", "gpt-6.3-astra": "GPT-6.3 Astra", "gemini-4-hydrogen": "Gemini 4 Hydrogen", "gemini-4-neon": "Gemini 4 Neon" };
const SHOWN = ["fair", "wind", "engine-out", "late-gust", "low-fuel", "abort"];

const CODE = fileURLToPath(new URL("../site/code/", import.meta.url));

/** The public landings that can be watched are picked from these. */
export const show = () => trials({ each: 8, salt: "show" }).filter((f) => SHOWN.includes(f.scenario));

const mean = (list) => list.reduce((sum, f) => sum + f.result.points, 0) / list.length, r1 = (v) => Math.round(v * 10) / 10;
/** Along the way the tower opens, across it, and height. */
const flat = (row, way) => row[1] * way[0] + row[3] * way[2], spot = (row) => [flat(row, OPEN_SIDE), flat(row, ACROSS), row[2]];
const lean = (row) => {
  const [x, y, z, w] = row.slice(4, 8), nose = [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)];
  return [nose[0] * OPEN_SIDE[0] + nose[2] * OPEN_SIDE[2], nose[1], nose[0] * ACROSS[0] + nose[2] * ACROSS[2]];
};
/** The end of a path, from 420 m up. */
function path(rows) {
  const end = rows.slice(Math.max(rows.findIndex((row) => row[2] < 420), 0)), step = Math.max(Math.floor(end.length / 26), 1);
  return end.filter((_, i) => i % step === 0 || i === end.length - 1).map((row) => { const [a, , h] = spot(row); return [Math.round(a), Math.round(h)]; });
}
const film = ({ outcome, points, reason, log, tape: { rows } }) => ({
  outcome, points, reason, log,
  rows: rows.filter((_, n) => n % 5 === 0 || n === rows.length - 1).map((row) => [...spot(row).map(r1), ...lean(row).map((v) => Math.round(v * 1000) / 1000), row[8], r1(row[9] / 1e6), r1(row[15] / 1000)]),
});

async function main(args) {
  const salt = readFileSync(args.find((a) => a.startsWith("--salt-file=")).slice(12), "utf8").trim(), runs = args.filter((a) => !a.startsWith("--"));
  const open = show(), read = (file) => JSON.parse(readFileSync(file, "utf8"));
  const entries = [];
  const pending = [];
  mkdirSync(CODE, { recursive: true });
  for (const run of runs) {
    const file = join(run, "run.json"), id = basename(run).replace(/-[a-z]$/, ""), info = existsSync(file) ? read(file) : { model: NAMES[id] ? id : `claude-${id}` }, name = NAMES[info.model] ?? info.model;
    if (!info.final) { pending.push(name); continue; }
    const { first, final, turns } = info, code = readFileSync(join(run, `${final.turn}.js`), "utf8"), results = await flyContained(open.map((f) => f.trial), code, { groups: 6, tape: true });
    // Published as it was scored: the page flies it on landings a visitor sets up.
    if (code.includes(salt)) throw new Error("The salt is in the code");
    writeFileSync(join(CODE, `${info.model}.js`), code);
    entries.push({
      id: info.model, name, flights: read(join(run, `${final.turn === first.turn ? "first" : "final"}-flights.json`)), shown: open.map((f, i) => ({ ...f, result: results[i] })),
      run: { effort: info.effort, dollars: info.dollars, first: first.score, scored_turn: final.turn, turns: turns.map((t) => ({ turn: t.turn, practice: t.practice ?? null })) },
    });
  }
  // The landing of each kind that tells the models apart best, out of those the autopilot shows can be done.
  const guide = open.map((f) => fly(f.trial, Autopilot));
  const picked = SHOWN.flatMap((id) => ["booster", "ship"].map((stage) => {
    const spread = (i) => { const p = entries.map((e) => e.shown[i].result.points); return Math.max(...p) - Math.min(...p) + guide[i].points; };
    return open.map((_, i) => i).filter((i) => open[i].scenario === id && open[i].trial.stage === stage).sort((a, b) => spread(b) - spread(a))[0];
  }));
  const data = {
    pending, scenarios: SCENARIOS.map(({ id, title }) => ({ id, title })),
    entries: entries.map(({ id, name, flights, run }) => {
      const of = (stage) => flights.filter((f) => f.trial.stage === stage);
      return {
        id, name, run, score: r1(mean(flights)), booster: r1(mean(of("booster"))), ship: r1(mean(of("ship"))),
        ends: Object.fromEntries(["caught", "down", "lost", "struck"].map((o) => [o, flights.filter((f) => f.result.outcome === o).length])),
        cells: Object.fromEntries(SCENARIOS.map((s) => [s.id, ["booster", "ship"].map((stage) => r1(mean(of(stage).filter((f) => f.scenario === s.id))))])),
        paths: flights.map((f) => ({ s: f.scenario, b: f.trial.stage === "booster" ? 1 : 0, o: f.result.outcome, z: f.result.points, p: path(f.result.tape.rows) })),
      };
    }),
    replays: picked.map((i) => {
      const { scenario, trial: { stage, seed, wind, fuel = 1, events = [] } } = open[i];
      return { scenario, stage, seed, wind, fuel, events, check: guide[i].reason, flights: Object.fromEntries(entries.map((e) => [e.id, film(e.shown[i].result)])) };
    }),
  };
  const out = fileURLToPath(new URL("../site/data.json", import.meta.url)), text = JSON.stringify(data);
  if (text.includes(salt)) throw new Error("The salt is in the data");
  writeFileSync(out, text);
  console.log(`${Math.round(text.length / 1024)} KB. ${data.entries.map((e) => `${e.name} ${e.score}`).join(", ")}${pending.length ? `. Waiting for ${pending.join(", ")}` : ""}`);
  for (const r of data.replays) console.log(`${r.scenario}, ${r.stage}: ${Object.entries(r.flights).map(([id, f]) => `${id} ${f.points}`).join(", ")}`);
}
if (process.argv[1] === fileURLToPath(import.meta.url)) await main(process.argv.slice(2));

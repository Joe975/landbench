#!/usr/bin/env node
// Everything the site shows, from the saved runs: node bin/results.js --salt-file=official.txt run-folder...
// Runs of one model are put together: its scores are the averages.
// Scores and paths come from the hidden landings, without their seeds, wind or events. The landings you can watch are another, public, set.
import { mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { basename, join } from "node:path";
import { fileURLToPath } from "node:url";
import { fly } from "../sim/fly.js";
import { OPEN_SIDE, ACROSS } from "../sim/craft.js";
import { SCENARIOS, trials } from "../scenarios/v1.js";
import { flyContained } from "./contain.js";
import { Controller as Autopilot } from "../controllers/autopilot.js";

const NAMES = { "claude-haiku-5-5": "Claude Haiku 5.5", "claude-sonnet-5-6": "Claude Sonnet 5.6", "claude-opus-5-6": "Claude Opus 5.6",
  "gpt-6-luna": "GPT-6 Luna", "gpt-6.2-sol": "GPT-6.2 Sol", "gpt-6.3-astra": "GPT-6.3 Astra", "gemini-4-hydrogen": "Gemini 4 Hydrogen", "gemini-4-neon": "Gemini 4 Neon",
  "qwen4-35b-a3b": "Qwen4 35B", "qwen3.8-flash-next": "Qwen3.8 Flash Next", "muse-glimmer-1.5-30b": "Muse Glimmer 1.5" };
const SHOWN = ["fair", "wind", "engine-out", "late-gust", "low-fuel", "abort"];

const CODE = fileURLToPath(new URL("../site/code/", import.meta.url));

/** The public landings that can be watched are picked from these. */
export const show = () => trials({ each: 8, salt: "show" }).filter((f) => SHOWN.includes(f.scenario));

const mean = (list) => list.reduce((sum, f) => sum + f.result.points, 0) / list.length, r1 = (v) => Math.round(v * 10) / 10;
const middle = (list) => { const s = list.slice().sort((a, b) => a - b), n = s.length; return n ? (s[(n - 1) >> 1] + s[n >> 1]) / 2 : null; };
/** Seconds spent slower than 5 m/s: hovering, and the last moments before the catch. */
export function hover({ columns, rows }) {
  const [t, ...at] = ["t", "x", "y", "z"].map((c) => columns.indexOf(c));
  let slow = 0;
  for (let i = 5; i < rows.length; i++) {
    const now = rows[i], then = rows[i - 5], speed = Math.hypot(...at.map((k) => now[k] - then[k])) / (now[t] - then[t]);
    if (speed < 5) slow += now[t] - rows[i - 1][t];
  }
  return slow;
}
/** What a usual catch has to spare: tonnes of fuel left and seconds of hovering, over the catches that began with normal fuel. */
export function spare(flights) {
  const list = flights.filter((f) => f.result.outcome === "caught" && !["low-fuel", "all-at-once"].includes(f.scenario)), fuel = (f, row) => row[f.result.tape.columns.indexOf("fuel")] / 1000;
  if (!list.length) return null;
  return { catches: list.length, start: r1(middle(list.map((f) => fuel(f, f.result.tape.rows[0])))), left: r1(middle(list.map((f) => fuel(f, f.result.tape.rows.at(-1))))), hover: r1(middle(list.map((f) => hover(f.result.tape)))) };
}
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
  const models = new Map();
  for (const run of runs) {
    const info = read(join(run, "run.json"));
    if (!info.final) throw new Error(`${basename(run)} has no scored version`);
    const { first, final, turns } = info, flights = read(join(run, `${final.turn === first.turn ? "first" : "final"}-flights.json`));
    if (!models.has(info.model)) models.set(info.model, []);
    models.get(info.model).push({
      flights, score: mean(flights), code: readFileSync(join(run, `${final.turn}.js`), "utf8"),
      about: { score: r1(mean(flights)), caught: flights.filter((f) => f.result.outcome === "caught").length, effort: info.effort, dollars: info.dollars, first: first.score, scored_turn: final.turn, turns: turns.map((t) => ({ turn: t.turn, practice: t.practice ?? null })) },
    });
  }
  mkdirSync(CODE, { recursive: true });
  const entries = [];
  for (const [id, list] of models) {
    // What can be watched is the run in the middle, neither the model's best nor its worst.
    list.sort((a, b) => b.score - a.score);
    const middle = Math.floor(list.length / 2), { code, flights } = list[middle];
    if (code.includes(salt)) throw new Error("The salt is in the code");
    const results = await flyContained(open.map((f) => f.trial), code, { groups: 6, tape: true });
    // Published as it was scored: the page flies it on landings a visitor sets up.
    writeFileSync(join(CODE, `${id}.js`), code);
    entries.push({ id, name: NAMES[id] ?? id, middle, flights, all: list.flatMap((r) => r.flights), runs: list.map((r) => r.about), shown: open.map((f, i) => ({ ...f, result: results[i] })) });
  }
  // The landing of each kind that tells the models apart best, out of those the autopilot shows can be done.
  const guide = open.map((f) => fly(f.trial, Autopilot));
  const picked = SHOWN.flatMap((id) => ["booster", "ship"].map((stage) => {
    const spread = (i) => { const p = entries.map((e) => e.shown[i].result.points); return Math.max(...p) - Math.min(...p) + guide[i].points; };
    return open.map((_, i) => i).filter((i) => open[i].scenario === id && open[i].trial.stage === stage).sort((a, b) => spread(b) - spread(a))[0];
  }));
  const data = {
    scenarios: SCENARIOS.map(({ id, title }) => ({ id, title })),
    entries: entries.map(({ id, name, middle, flights, all, runs }) => {
      const of = (stage) => all.filter((f) => f.trial.stage === stage), by = (use) => Object.fromEntries(SCENARIOS.map((s) => [s.id, ["booster", "ship"].map((stage) => use(of(stage).filter((f) => f.scenario === s.id)))]));
      return {
        id, name, middle, runs, score: r1(mean(all)), booster: r1(mean(of("booster"))), ship: r1(mean(of("ship"))),
        cells: by((list) => r1(mean(list))), spare: { booster: spare(of("booster")), ship: spare(of("ship")) },
        ends: by((list) => ["caught", "down", "lost", "struck"].map((o) => list.filter((f) => f.result.outcome === o).length)),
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
  console.log(`${Math.round(text.length / 1024)} KB. ${data.entries.map((e) => `${e.name} ${e.score} (${e.runs.map((r) => r.score).join(", ")})`).join("; ")}`);
  for (const r of data.replays) console.log(`${r.scenario}, ${r.stage}: ${Object.entries(r.flights).map(([id, f]) => `${id} ${f.points}`).join(", ")}`);
}
if (process.argv[1] === fileURLToPath(import.meta.url)) await main(process.argv.slice(2));

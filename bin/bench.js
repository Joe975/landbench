#!/usr/bin/env node
// Fly a controller through the bench and print the table.
//   node bin/bench.js [controller.js] [--each=20] [--salt=practice] [--only=wind,abort] [--stage=ship] [--threads=8]
//                     [--out=results.json] [--why] [--trust]
// A controller you name runs in a container (Docker). --trust runs it as ordinary code instead, which is faster: read it first.
import { Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { availableParallelism } from "node:os";
import { readFileSync, writeFileSync } from "node:fs";
import { pathToFileURL } from "node:url";
import { resolve } from "node:path";
import { fly } from "../sim/fly.js";
import { flyContained } from "./contain.js";
import { SCENARIOS, STAGES, trials } from "../scenarios/v1.js";

const ENDINGS = ["caught", "down", "lost", "struck"];

if (isMainThread) await main();
else {
  const { Controller } = await import(workerData.controller);
  parentPort.on("message", ({ index, trial }) => parentPort.postMessage({ index, result: fly(trial, Controller) }));
}

async function main() {
  const options = { each: "20", salt: "practice", threads: String(Math.min(8, availableParallelism())) }, files = [];
  for (const arg of process.argv.slice(2)) {
    const [, key, value] = arg.match(/^--([a-z]+)(?:=(.*))?$/) ?? [];
    if (key) options[key] = value ?? true;
    else files.push(arg);
  }
  const controller = files[0] ? pathToFileURL(resolve(files[0])).href : new URL("../controllers/autopilot.js", import.meta.url).href;
  const only = options.only?.split(",");
  const flights = trials({ each: Number(options.each), salt: options.salt })
    .filter(({ scenario, trial }) => (!only || only.includes(scenario)) && (!options.stage || options.stage === trial.stage));
  if (!flights.length) throw new Error("Nothing to fly: check --only and --stage");
  const began = performance.now();
  if (files[0] && !options.trust) {
    const results = await flyContained(flights.map((f) => f.trial), readFileSync(resolve(files[0]), "utf8"), { groups: Number(options.threads) });
    flights.forEach((flight, i) => { flight.result = results[i]; });
  } else await flyAll(flights, controller, Number(options.threads));
  report(flights, options);
  console.log(`${flights.length} landings in ${((performance.now() - began) / 1000).toFixed(1)} s`);
  if (options.out) writeFileSync(options.out, JSON.stringify(flights, null, 1));
}

function flyAll(flights, controller, threads) {
  let next = 0, done = 0;
  return new Promise((ok, fail) => {
    const workers = Array.from({ length: Math.min(threads, flights.length) }, () => {
      const worker = new Worker(new URL(import.meta.url), { workerData: { controller } });
      const more = () => { if (next < flights.length) worker.postMessage({ index: next, trial: flights[next++].trial }); };
      worker.on("message", ({ index, result }) => {
        flights[index].result = result;
        done += 1;
        if (done < flights.length) return more();
        for (const each of workers) each.terminate();
        return ok();
      });
      worker.on("error", fail);
      more();
      return worker;
    });
  });
}

function report(flights, { why }) {
  const mean = (list) => (list.reduce((sum, f) => sum + f.result.points, 0) / list.length);
  const share = (list, ending) => `${Math.round((100 * list.filter((f) => f.result.outcome === ending).length) / list.length)}%`;
  const line = (first, cells) => console.log(first.padEnd(40) + cells.map((c) => String(c).padStart(9)).join(""));
  line("", ["stage", "points", ...ENDINGS]);
  for (const { id, title } of SCENARIOS) {
    for (const stage of STAGES) {
      const list = flights.filter((f) => f.scenario === id && f.trial.stage === stage);
      if (!list.length) continue;
      line(title, [stage, mean(list).toFixed(0), ...ENDINGS.map((e) => share(list, e))]);
      if (!why) continue;
      for (const { trial, result } of list.filter((f) => f.result.points < 100).slice(0, 6)) {
        console.log(`    seed ${trial.seed}: ${result.reason}, ${result.fuel_left} kg left. ${JSON.stringify(trial.events ?? "")}`);
      }
    }
  }
  for (const stage of STAGES) {
    const list = flights.filter((f) => f.trial.stage === stage);
    if (list.length) line(`All, ${stage}`, [stage, mean(list).toFixed(1)]);
  }
  line("LandBench", ["both", mean(flights).toFixed(1)]);
  const broken = flights.filter((f) => f.result.faults.count);
  if (broken.length) console.log(`The code failed in ${broken.length} landings. The first: ${broken[0].result.faults.first}`);
}

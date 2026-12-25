// Fly trials with code nobody has read. The code runs in a container with no network, no files and little memory; the sim runs
// out here and only passes sensors in and commands out, so the code cannot touch its own score.
import { spawn } from "node:child_process";
import { readFileSync } from "node:fs";
import { Flight } from "../sim/fly.js";
import { brief } from "../sim/craft.js";

/** Pinned: another version of Node could round a sine differently. */
export const IMAGE = "node:22.15.0-slim";
const GUEST = readFileSync(new URL("./guest.js", import.meta.url), "utf8");
const VEC = readFileSync(new URL("../sim/vec.js", import.meta.url), "utf8");
const NODE = ["--experimental-vm-modules", "--no-warnings", "--input-type=module", "-e", GUEST];
const DOCKER = ["run", "--rm", "-i", "--network=none", "--read-only", "--cap-drop=ALL", "--security-opt=no-new-privileges", "--user=65534:65534",
  "--memory=768m", "--memory-swap=768m", "--cpus=1", "--pids-limit=64", "--log-driver=none"];
/** What to pass to docker to run Node inside. */
export const container = (name, args) => [...DOCKER, `--name=${name}`, IMAGE, "node", ...args];
const ANSWER = 5000, START = 60000;                   // ms to wait for one answer, and for the first
const LONGEST_LINE = 20000;                           // characters in one answer
const STRIKES = 5;                                    // hangs before the rest of the group is given up on
export const SILENT = "The code stopped answering";

let count = 0;

/** A guest to talk to. `ask` sends a message and hands over one answer for each flight, in order. */
class Guest {
  constructor(bare) {
    this.name = `landbench-${process.pid}-${count++}`;
    this.bare = bare;
    this.child = bare ? spawn(process.execPath, NODE, { stdio: ["pipe", "pipe", "ignore"], env: {} })
      : spawn("docker", container(this.name, NODE), { stdio: ["pipe", "pipe", "pipe"] });
    this.text = "";
    this.trouble = "";
    this.lines = [];
    this.closed = false;
    this.wake = () => {};
    this.child.stdout.setEncoding("utf8").on("data", (data) => {
      const parts = (this.text + data).split("\n");
      this.text = parts.pop();
      this.lines.push(...parts);
      if (this.text.length > LONGEST_LINE) this.stop();
      this.wake();
    });
    this.child.stderr?.setEncoding("utf8").on("data", (data) => { this.trouble = (this.trouble + data).slice(-500); });
    this.child.stdin.on("error", () => {});
    this.child.on("error", (error) => { this.trouble = error.message; this.closed = true; this.wake(); });
    this.child.on("close", () => { this.closed = true; this.wake(); });
  }

  send(message) { this.child.stdin.write(`${JSON.stringify(message)}\n`); }

  /** The next answer, or null when it takes too long, dies or talks nonsense. */
  async answer(id, wait) {
    const until = Date.now() + wait;
    while (!this.lines.length) {
      if (this.closed || Date.now() >= until) return null;
      await new Promise((ok) => {
        const timer = setTimeout(ok, Math.max(until - Date.now(), 1));
        this.wake = () => { clearTimeout(timer); ok(); };
      });
    }
    const line = this.lines.shift();
    if (line.length > LONGEST_LINE) return null;
    try {
      const [who, command, error] = JSON.parse(line);
      return who === id ? { command, error: typeof error === "string" ? error : undefined } : null;
    } catch { return null; }
  }

  stop() {
    this.closed = true;
    this.child.kill();
    if (!this.bare) spawn("docker", ["kill", this.name], { stdio: "ignore" }).on("error", () => {});
  }
}

/** Fly one group in one guest. Code that hangs costs that flight its controller, and the group is flown again without it. */
async function flyGroup(trials, code, { bare, tape }) {
  const silent = new Map();                           // which flight stopped answering, and after how many answers
  for (;;) {
    const flights = trials.map((trial) => new Flight(trial, { tape }));
    const guest = new Guest(bare);
    const given = flights.map(() => 0);
    let hung = -1;
    const over = (i) => silent.size >= STRIKES || (silent.has(i) && given[i] >= silent.get(i));
    const ask = async (ids, message, take, wait) => {
      if (ids.length) guest.send(message);
      for (const [n, i] of ids.entries()) {
        const answer = await guest.answer(i, n ? ANSWER : wait);
        if (!answer) { hung = i; return; }
        given[i] += 1;
        take(i, answer);
      }
    };
    const all = flights.map((_, i) => i).filter((i) => { const quiet = over(i); if (quiet) flights[i].blame(SILENT); return !quiet; });
    await ask(all, { files: { main: code, vec: VEC }, start: all.map((i) => [i, brief(trials[i].stage)]) }, (i, { error }) => { if (error) flights[i].blame(error); }, START);
    if (hung === all[0] && !given[hung] && guest.trouble && !bare) { guest.stop(); throw new Error(`The container did not start: ${guest.trouble.trim()}`); }
    while (hung < 0) {
      const sensors = new Map();
      flights.forEach((flight, i) => {
        while (!flight.over && over(i)) { flight.sense(); flight.command(null, SILENT); }
        if (!flight.over) sensors.set(i, flight.sense());
      });
      if (!sensors.size) break;
      const ids = [...sensors.keys()];
      await ask(ids, { step: [...sensors] }, (i, { command, error }) => flights[i].command(command, error), ANSWER);
    }
    guest.stop();
    if (hung < 0) return flights.map((flight) => flight.result());
    silent.set(hung, given[hung]);
  }
}

/**
 * Results in the order of the trials.
 * @param {{groups?: number, bare?: boolean, tape?: boolean}} options bare: a plain process and no container, for tests of trusted code
 */
export async function flyContained(trials, code, { groups = 6, bare = false, tape = false } = {}) {
  const results = [], size = Math.min(groups, trials.length);
  await Promise.all(Array.from({ length: size }, async (_, g) => {
    const mine = trials.map((_, i) => i).filter((i) => i % size === g);
    const flown = await flyGroup(mine.map((i) => trials[i]), code, { bare, tape });
    mine.forEach((i, n) => { results[i] = flown[n]; });
  }));
  return results;
}

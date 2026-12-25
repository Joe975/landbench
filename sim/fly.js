// Fly one trial with one controller. The same trial and code always give the same flight.
import { STEP, CONTROL_EVERY, CRAFT, OPEN_SIDE, WIND_SCALE, LONGEST, brief } from "./craft.js";
import { add, scale, cross, unit, lerp, clamp, squared, quaternion } from "./vec.js";
import { stream } from "./rng.js";
import { Body, REST } from "./body.js";
import { problems, windVector } from "./trial.js";

const RAD = Math.PI / 180;
/** Points for each ending. After an abort, setting down inside a zone is the right answer. */
export const POINTS = { caught: 100, down: 40, lost: 10, struck: 0 };

/** Wind: a steady part that events can change, stronger with height, with gusts that wander. */
class Wind {
  constructor(trial, seed) {
    const day = stream(seed, "wind");
    const breeze = { speed: 7 * day.range(0.8, 1.15), from: day.range(0, 360) };
    this.random = stream(seed, "gusts");
    this.ground = windVector(trial.wind ?? breeze);
    this.gust = [0, 0];
    this.changes = [];
  }

  change(t, { speed, from, over = 1.5, seconds }) {
    const before = this.changes.at(-1)?.to ?? this.ground;
    this.changes = [{ at: t, over, start: this.ground, to: windVector({ speed, from }) }];
    if (seconds !== undefined) this.changes.push({ at: t + over + seconds, over, to: before });
  }

  step(t, height) {
    while (this.changes.length > 1 && t >= this.changes[1].at) {
      this.changes.shift();
      this.changes[0].start = this.ground;
    }
    const now = this.changes[0];
    if (now && t >= now.at) {
      const f = now.over > 0 ? clamp((t - now.at) / now.over, 0, 1) : 1;
      this.ground = now.start.map((v, i) => lerp(v, now.to[i], f));
    }
    this.gust = this.gust.map((g) => g + (-g * 0.45 + this.random.normal() * 4.2) * STEP);
    const high = 1 + Math.min(Math.max(height, 0), 9000) / WIND_SCALE, [x, , z] = this.ground;
    const along = high + 0.1 * this.gust[0], across = 0.1 * this.gust[1];
    return [x * along - z * across, 0, z * along + x * across];
  }
}

/** The start: five seconds before the reference autopilot would light its engines, never quite on the line. */
function atStart(trial) {
  const craft = CRAFT[trial.stage], { start } = craft, day = stream(trial.seed, "start");
  const way = day.range(0, 2 * Math.PI), far = start.spread * Math.sqrt(day.next());
  const off = [Math.cos(way) * far, 0, Math.sin(way) * far];
  const nose = unit(start.nose);
  // The booster faces the way the tower opens; the ship falls on its belly with its back to the sky.
  const side = start.belly ? [0, 1, 0] : cross(nose, cross(OPEN_SIDE, nose));
  return {
    position: add(start.position, off),
    velocity: add(add(start.velocity, scale(off, start.follow)), [day.range(-1.5, 1.5), day.range(-2, 2), day.range(-1.5, 1.5)]),
    attitude: squared({ x: side, y: nose }),
    fuel: craft.fuel * (trial.fuel ?? 1) * day.range(0.97, 1.03),
    strength: craft.engines.map(() => day.range(0.98, 1.02)),
    guess: day.range(0.985, 1.015),
  };
}

function happen(event, body, wind) {
  const engine = body.engines[event.engine];
  switch (event.do) {
    case "engine_out": engine.dead = true; break;
    case "no_light": engine.no_light = true; break;
    case "weak_engines": body.push = event.share; break;
    case "gimbal_stick": body.stuck_until = body.t + event.seconds; break;
    case "fuel_loss": body.fuel *= 1 - event.share; break;
    case "wind": wind.change(body.t, event); break;
    case "tower_abort": body.tower_go = false; break;
  }
}

const isDue = ({ when = { time: 0 } }, body) => ("time" in when ? body.t >= when.time - 1e-9
  : "burn" in when ? body.t - body.ignited >= when.burn - 1e-9 : body.above <= when.above_arms);

/** What the controller sees. Copies, so nothing it does to them reaches the sim. */
function sense(body, guess) {
  const { x, y, z } = body.attitude;
  return {
    time: body.t, position: [...body.position], velocity: [...body.velocity], attitude: { x: [...x], y: [...y], z: [...z] },
    spin: [...body.spin], above_arms: body.above, airspeed: body.air, fuel: body.fuel, mass: body.mass * guess,
    engines: body.engines.map((e) => ({ on: e.on, thrust: e.thrust })), gimbal: [...body.gimbal], arms: body.arms, tower_go: body.tower_go,
  };
}

/** Its commands, checked. Null when they make no sense. */
function understood(given, count) {
  const list = (v, n) => (Array.isArray(v) && v.length === n && v.every(Number.isFinite) ? [...v] : null);
  const gimbal = list(given?.gimbal, 2), fins = list(given?.fins, 3), throttle = given?.throttle;
  if (!gimbal || !fins || !Number.isFinite(throttle) || !Array.isArray(given.engines) || given.engines.length !== count) return null;
  return { engines: given.engines.map(Boolean), throttle, gimbal, fins };
}

/** One landing, moved on by whoever flies it: sense(), then command(), until it is over. */
export class Flight {
  /**
   * @param {object} trial see trial.js
   * @param {{tape?: boolean}} options tape: keep the flight so it can be watched
   */
  constructor(trial, { tape = false } = {}) {
    const wrong = problems(trial);
    if (wrong.length) throw new Error(`This trial cannot be flown. ${wrong.join(". ")}`);
    const { guess, ...start } = atStart(trial);
    this.body = new Body(trial.stage, start);
    this.wind = new Wind(trial, trial.seed);
    this.guess = guess;
    this.waiting = [...(trial.events ?? [])];
    this.log = [];
    this.rows = tape ? [] : null;
    this.steps = 0;
    this.faults = { count: 0, first: "" };
    this.now = { ...REST, engines: this.body.engines.map(() => false) };
    this.body.wind = this.wind.step(0, this.body.position[1]);
  }

  get over() { return Boolean(this.body.outcome) || this.body.t >= LONGEST; }

  blame(message) {
    this.faults.count += 1;
    this.faults.first ||= `${this.body.t.toFixed(2)} s: ${String(message).slice(0, 200)}`;
  }

  /** What the controller sees now. */
  sense() {
    this.#events();
    return sense(this.body, this.guess);
  }

  /** What it answers, or why it has no answer. Flies on to the next time it is asked. */
  command(given, error) {
    const next = error === undefined ? understood(given, this.body.engines.length) : null;
    if (next) this.now = next; else this.blame(error ?? "The commands were not complete numbers");
    this.#move();
    for (let i = 1; i < CONTROL_EVERY && !this.over; i++) {
      this.#events();
      this.#move();
    }
  }

  #events() {
    const { body } = this, due = this.waiting.filter((event) => isDue(event, body));
    if (!due.length) return;
    this.waiting = this.waiting.filter((event) => !due.includes(event));
    for (const event of due) {
      happen(event, body, this.wind);
      this.log.push([round(body.t, 2), event.do, event.engine ?? event.speed ?? event.share ?? null]);
    }
  }

  #move() {
    const { body } = this, unlit = body.ignited === Infinity;
    if (this.rows && this.steps % 5 === 0) this.rows.push(row(body));
    this.steps += 1;
    body.wind = this.wind.step(body.t, body.position[1]);
    body.step(this.now);
    if (unlit && body.ignited < Infinity) this.log.push([round(body.t, 2), "ignition", round(body.above, 0)]);
  }

  result() {
    const { body, rows, faults, log } = this, aborted = !body.tower_go, outcome = body.outcome || "lost";
    if (rows) rows.push(row(body));
    return {
      outcome, reason: body.reason ?? "Still in the air when time ran out", points: aborted && outcome === "down" && body.touch.zone ? 100 : POINTS[outcome],
      aborted, seconds: round(body.t, 2), fuel_left: round(body.fuel, 0),
      touch: body.touch && Object.fromEntries(Object.entries(body.touch).map(([k, v]) => [k, typeof v === "string" ? v : round(["lean", "arms"].includes(k) ? v / RAD : v, 2)])),
      faults, log, ...(rows && { tape: { every: STEP * 5, columns: COLUMNS, rows } }),
    };
  }
}

/**
 * Fly a trial with a controller that is trusted: it runs right here. For code nobody has read, see bin/contain.js.
 * @param {Function} Controller a class: new Controller(brief), then step(sensors) returns commands
 */
export function fly(trial, Controller, options) {
  const flight = new Flight(trial, options);
  let controller = null;
  try { controller = new Controller(brief(trial.stage)); } catch (error) { flight.blame(error?.message ?? error); }
  while (!flight.over) {
    const sensors = flight.sense();
    let command, wrong;
    try { command = controller?.step(sensors); } catch (error) { wrong = String(error?.message ?? error); }
    flight.command(command, wrong);
  }
  return flight.result();
}

const round = (v, places) => { const k = 10 ** places; return Math.round(v * k) / k; };

/** One line of the tape: where the bottom of the hull is, how it points, which engines burn, and the rest. */
const COLUMNS = ["t", "x", "y", "z", "qx", "qy", "qz", "qw", "lit", "thrust", "gimbal_x", "gimbal_z", "arms", "wind_x", "wind_z", "fuel"];
function row(body) {
  const lit = body.engines.reduce((bits, e, i) => bits | (e.level > 0.15 ? 1 << i : 0), 0);
  return [round(body.t, 2), ...body.foot.map((v) => round(v, 3)), ...quaternion(body.attitude).map((v) => round(v, 5)), lit, round(body.thrust, 0),
    ...body.gimbal.map((v) => round(v, 4)), round(body.arms, 4), round(body.wind[0], 2), round(body.wind[2], 2), round(body.fuel, 0)];
}

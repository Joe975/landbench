// What a model is told. It never sees the sim, the scenarios or the seeds.
import { brief } from "../sim/craft.js";
import { TOLD, GUST } from "../scenarios/told.js";

const vehicle = (stage) => JSON.stringify(brief(stage), (_, v) => (typeof v === "number" ? Math.round(v * 10000) / 10000 : v));

export const SYSTEM = `You write flight software. A simulator flies it, and nobody steers. Your code brings two stages of a rocket back to the launch tower, which
catches them between its arms: the booster (13 engines, falling tail first) and the ship (3 engines, falling belly first, so it must
turn upright under power). One file flies both.

Reply with the whole file in one \`\`\`js block. It is plain JavaScript with no imports, and exports one class:

export class Controller {
  constructor(vehicle) {}   // what is known about the stage, the tower and the ground: see below
  step(sensors) {           // called 50 times a second; returns the commands
    return { engines: [true, false, ...], throttle: 0.7, gimbal: [0, 0], fins: [0, 0, 0] };
  }
}

There is no clock, network or file access. If the code throws or returns something incomplete, its last commands stand.

# Units and axes
Metres, kilograms, newtons, seconds, radians. Site axes: x east, y up, z south. The origin is on the ground under the catch point. Body
axes: y points to the nose, x and z across. Vectors are [x, y, z].

# Sensors
- time; position and velocity of the centre of mass, site axes
- attitude: { x, y, z }, the body's three axes in site axes. attitude.y is where the nose points
- spin: turn rate, site axes, rad/s
- above_arms: how far it has to come down until the catch pins rest on the arms
- airspeed: velocity through the air, site axes. velocity minus airspeed is the wind
- fuel; mass (total, up to 1.5% wrong)
- engines: [{ on, thrust }]. A dead engine gives no thrust
- gimbal; arms (how far each arm is open); tower_go: false once the tower has called an abort

# Commands
- engines: true or false for each. The first thrust comes 0.55 s after an engine is turned on. Engines can be lit again
- throttle: 0.4 to 1, the same for every burning engine
- gimbal: [gx, gz], which way the engines push the tail, along body x and z, up to 0.2618 in all. It moves at 0.9 rad/s
- fins: [x, y, z], twist about each body axis, from -1 to 1 of what the air allows

# Engines
- Booster: 13. Engines 0, 1 and 2 are the centre ring, 1.05 m from the middle. Engines 3 to 12 are the outer ring, 2.55 m out
- Ship: 3, engines 0, 1 and 2, in one ring 1 m from the middle
- Full thrust is 2.45 MN each, give or take 2%. The lowest throttle is 40%, 0.98 MN, so few engines means a gentle landing. For
  comparison, the empty booster weighs 2.40 MN and the empty ship 1.47 MN
- An engine takes 0.55 s from being turned on to its first thrust. Thrust then follows the throttle with a time constant of 0.22 s,
  going up, down and off
- Any engine can be turned off and lit again, as often as you like. Each start takes the 0.55 s again
- All engines swing together: 15 degrees (0.2618 rad) from straight in any direction, at up to 0.9 rad/s (52 degrees a second)
- Fuel burnt is 756 kg a second for each engine at full throttle. The booster starts with about 74,400 kg and the ship with 31,800 kg,
  give or take 3%. With no fuel there is no thrust

# How it flies
Six degrees of freedom. With T the total thrust, v the airspeed in body axes, h the height:
- Air density rho = min(1.225, 1.3 exp(-h / 7500)), and q = 0.5 rho |v|^2
- Air force along each body axis i: -0.5 rho |v| v[i] vehicle.drag[i]. It acts vehicle.pressure_centre metres up the body from the centre of
  mass. A leaning hull is pushed sideways hard
- Engine force, body axes: T [sin gx, cos gx cos gz, sin gz]. It acts at the tail, vehicle.com metres below the centre of mass, so its
  twist is about body x: -T sin(gz) com, and about body z: +T sin(gx) com
- An engine at vehicle.engines[i] = [ex, ez] also twists by [-ez, 0, ex] times its own thrust
- Fins twist about body x and z by fins[i] min(q, 60000) vehicle.fins. About y: fins[1] (0.3 of that + 0.05 T)
- Moment of inertia: mass vehicle.gyration2 about x and z, mass vehicle.roll_gyration2 about y
- Fuel burnt per second: thrust / vehicle.engine.exhaust. Each engine gives vehicle.engine.thrust at full throttle, give or take 2%
- The wind grows with height: the wind at the ground times (1 + h / vehicle.wind_scale), with gusts
- Gravity is 9.81

# The start
About five seconds before a good autopilot would light the engines. The booster is about 2540 m up, falling at 325 m/s, tail first, some
130 m to the side. The ship is about 1470 m up in a
belly flop: lying flat, nose level, falling at 104 m/s, some 75 m to the side. It has to light its engines, flip upright, and brake to the
catch. Both starts vary.

# The catch
The tower stands behind the catch point and opens toward vehicle.open_side. It closes its arms by itself. A stage is caught when
above_arms reaches 0 with its pins (vehicle.pins metres up from its bottom) inside every limit in vehicle.catch: along and across the
arms (metres from the middle), sink and drift (m/s), lean (radians). Come in from the open side: the tower is 146 m tall and solid. The
bottom of the stage is vehicle.com metres below the centre of mass. The hull is ${brief("ship").hull} m in radius.

# The three trials
You are told about three. Each is flown by both stages, from a start that varies, on a calm day:
1. Ideal landing. Nothing goes wrong.
2. One centre engine out. Engine 0, 1 or 2 never lights: it is turned on and gives no thrust. The other engines are fine.
3. Big gust just before landing. ${GUST.above_arms} m above the arms, about four seconds before the catch, the wind goes from nothing to ${GUST.speed} m/s (${Math.round(GUST.speed * 3.6)} km/h) within
   ${GUST.over} s, from any direction, and blows for ${GUST.seconds} s.
Nothing tells the code which trial it is flying: it has to see it in the sensors. You practise on these three. The score comes from other
landings, and you are not told what happens in them, so write code that copes with more than this.

# If the tower calls an abort
tower_go turns false, the arms open, and nothing can be caught. Set the stage down gently inside one of vehicle.zones instead, away from
vehicle.solids and vehicle.keep_out.

# Points for each landing
Caught: 100. Set down upright on open ground (limits in vehicle.set_down): 40, or 100 inside a zone after an abort. Lost on open ground: 10.
Hitting the tower, missing the catch at the arms, or coming down in a keep_out circle: 0. The score is the mean over all landings, half of them booster and half ship.

# vehicle, for the booster
${vehicle("booster")}

# vehicle, for the ship
${vehicle("ship")}`;

export const FIRST = "Write the controller. This first version is scored as it is, before you have seen it fly.";

const title = Object.fromEntries(TOLD.map((s) => [s.id, s.title]));

const mean = (list) => list.reduce((sum, f) => sum + f.result.points, 0) / list.length;

/** A flight recording, about twenty lines: closer together near the end. */
function recording({ trial, scenario, result }) {
  const { columns, rows } = result.tape, at = (row, name) => row[columns.indexOf(name)];
  const last = at(rows.at(-1), "t");
  const wanted = [...Array.from({ length: 10 }, (_, i) => (i * Math.max(last - 10, 1)) / 10), 10, 8, 6, 5, 4, 3, 2, 1.5, 1, 0.5, 0].map((v, i) => (i < 10 ? v : last - v));
  const lines = [...new Set(wanted.filter((t) => t >= 0).map((t) => Math.min(Math.round(t / 0.05), rows.length - 1)))].sort((a, b) => a - b).map((i) => {
    const row = rows[i], before = rows[Math.max(i - 2, 0)], after = rows[Math.max(i, 2)], dt = at(after, "t") - at(before, "t");
    const v = ["x", "y", "z"].map((k) => (at(after, k) - at(before, k)) / dt);
    const [qx, , qz] = ["qx", "qy", "qz"].map((k) => at(row, k)), lean = Math.acos(Math.max(-1, Math.min(1, 1 - 2 * (qx * qx + qz * qz)))) * 57.2958;
    return [at(row, "t").toFixed(1), ...["x", "y", "z"].map((k) => at(row, k).toFixed(1)), ...v.map((n) => n.toFixed(1)), lean.toFixed(1),
      at(row, "lit").toString(2).replaceAll("0", "").length, (at(row, "thrust") / 1e6).toFixed(1), at(row, "fuel")].join(", ");
  });
  return `${trial.stage}, ${title[scenario]}: ${result.reason}\nEvents: ${JSON.stringify(result.log)}\nt, x, y, z of the bottom of the hull, vx, vy, vz of it, lean in degrees, engines burning, thrust in MN, fuel\n${lines.join("\n")}`;
}

/** The report after a practice round. */
export function report(flights, round, rounds) {
  const lines = TOLD.flatMap(({ id }) => ["booster", "ship"].map((stage) => {
    const list = flights.filter((f) => f.scenario === id && f.trial.stage === stage), missed = list.filter((f) => f.result.points < 100);
    const why = missed.slice(0, 2).map((f) => f.result.reason).join("; ");
    return `- ${title[id]}, ${stage}: ${mean(list).toFixed(0)}${why ? `. ${why}` : ""}`;
  }));
  const broken = flights.filter((f) => f.result.faults.count), worst = [];
  for (const stage of ["booster", "ship"]) {
    const list = flights.filter((f) => f.trial.stage === stage && f.result.points < 100);
    if (list.length) worst.push(recording(list[0]));
    if (list.length > 6) worst.push(recording(list[Math.floor(list.length / 2)]));
  }
  return `Practice round ${round} of ${rounds}: ${mean(flights).toFixed(1)} of 100 over ${flights.length} landings.
${lines.join("\n")}
${broken.length ? `\nThe code failed in ${broken.length} landings. The first: ${broken[0].result.faults.first}\n` : ""}
${worst.length ? `Flight recordings:\n\n${worst.join("\n\n")}\n` : ""}
Improve the controller and reply with the whole file again. The version that does best in practice is the one that is scored, on landings and faults you have not seen.`;
}

export const NO_CODE = "There was no complete ```js block in that reply, so nothing was flown. Reply with the whole file in one ```js block.";

/** The file in a reply: the last whole block of code. */
export function codeIn(text) {
  const blocks = [...text.matchAll(/```(?:js|javascript|mjs)?[ \t]*\r?\n([\s\S]*?)\r?\n```/g)].map((m) => m[1]);
  return blocks.filter((code) => /class\s+Controller/.test(code)).at(-1) ?? null;
}

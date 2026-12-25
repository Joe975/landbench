# LandBench

A benchmark of flight software written by language models. The model writes one JavaScript file. The sim flies it, from five
seconds before the landing burn until a Super Heavy booster or a Starship is caught by the tower, or is not. Engines fail, the wind
changes, fuel runs short, and the code is not told.

**See the scores and watch the landings: https://joe975.github.io/landbench/**

**Status:** early results, one run for each model. How exact a catch has to be is still an estimate, so scores may change.

Not connected with SpaceX. Many of the vehicle's numbers are estimates.

## Run it

Needs Node 22 or later. To fly a controller of your own it also needs Docker.

```
node bin/bench.js                              the reference autopilot, 360 landings
node bin/bench.js my-controller.js --why       yours, and how each failure ended
node bin/bench.js my-controller.js --only=late-gust,abort --stage=ship
node --test
```

A controller you name runs in a container with no network, files or keys, and sees only its sensors. `--trust` skips the container and
is about eight times faster, but gives the code full access to your computer: read it first.

## Let a model write one

```
pnpm install
node bin/model.js --model=claude-haiku-5-5 --out=runs/haiku --cap=1
```

The model gets the brief in `bin/brief.js` and writes a first version. The brief covers the vehicle, its engines
and the physics, and names three trials: an ideal landing, one centre engine out, and a big gust just before landing. The model has ten
practice rounds on those, each with scores and flight recordings. The version that does best in practice is scored on the nine scenarios,
which it is not told about. This spends money on your
`ANTHROPIC_API_KEY` (from the environment or `~/.config/llm.env`); `--cap` stops it, in dollars, before the next reply.

## Write a controller

```js
export class Controller {
  constructor(vehicle) {}       // masses, engines, limits, the tower, the ground: see brief() in sim/craft.js
  step(sensors) {               // 50 times a second
    return { engines: [true, true, true], throttle: 0.7, gimbal: [0, 0], fins: [0, 0, 0] };
  }
}
```

`controllers/simple.js` is a short one to start from. `controllers/autopilot.js` is the reference.

Metres, kilograms, newtons, seconds, radians. Site axes: x east, y up, z south, from the ground under the catch point. Body axes: y is
the nose.

| Sensors | |
|---|---|
| `time`, `position`, `velocity` | Position is the centre of mass |
| `attitude` | The body's `x`, `y` and `z` axes, in site axes |
| `spin` | Turn rate, site axes |
| `above_arms` | How far it has to come down until the catch pins rest on the arms |
| `airspeed` | Velocity through the air. The difference from `velocity` is the wind |
| `fuel`, `mass` | Mass is up to 1.5% wrong |
| `engines` | For each: `on`, and the `thrust` it gives. A dead engine gives none |
| `gimbal`, `arms`, `tower_go` | `tower_go` turns false when the tower calls an abort |

| Commands | |
|---|---|
| `engines` | On or off for each. Thrust starts 0.55 s after an engine is turned on |
| `throttle` | 0.4 to 1, for all of them |
| `gimbal` | Which way the engines push the tail, along body x and z. Up to 0.2618 (15 degrees) |
| `fins` | Twist about body x, y and z, from -1 to 1 of what the air allows |

The tower closes its arms by itself.

## Scoring

| Ending | Points |
|---|---|
| Caught: on the rails, slow, upright and centred | 100 |
| Set down upright on open ground | 40 |
| Lost on open ground | 10 |
| Hit the tower, the pad, the tanks or the people watching | 0 |

After an abort, setting down inside one of the two marked zones scores 100. The score is the mean over nine scenarios, both stages
and 20 seeds of each. If the code throws an error or returns nonsense, its last command stands, and the report says so.

| Reference, 100 seeds of each | Booster | Ship |
|---|---|---|
| Fair day | 100 | 100 |
| Strong wind | 97 | 100 |
| An engine will not light | 100 | 100 |
| Engines die beside the tower | 79 | 87 |
| Late gust | 97 | 87 |
| Low fuel | 66 | 47 |
| Strong wind, a dead engine, low fuel | 29 | 68 |
| A fault nobody mentioned | 56 | 71 |
| The tower calls an abort | 98 | 100 |
| **All** | **80** | **85** |

Both stages together: 82 for the reference, 14 for `simple.js`. Nobody knows yet whether 100 is possible.

## Trials

A trial is a piece of JSON:

```json
{ "landbench": 1, "name": "Late crosswind, one engine down", "stage": "booster", "seed": 42, "fuel": 0.7,
  "wind": { "speed": 7, "from": 120 },
  "events": [
    { "when": { "burn": 4 }, "do": "engine_out", "engine": 3 },
    { "when": { "above_arms": 60 }, "do": "wind", "speed": 25, "from": 210, "over": 1.5 },
    { "when": { "above_arms": 30 }, "do": "tower_abort" }] }
```

- **When:** `time` from the start, `burn` (seconds since the first engine was lit) or `above_arms` (metres). Left out, it is so from
  the start.
- **Do:** `engine_out`, `no_light`, `weak_engines`, `gimbal_stick`, `fuel_loss`, `wind`, `tower_abort`. `sim/trial.js` lists what each needs.
- The booster's engines are 0 to 12, the centre three first. The ship's are 0 to 2.

```js
import { fly } from "./sim/fly.js";
import { Controller } from "./controllers/autopilot.js";
console.log(fly(trial, Controller));
```

## The site

`site/` is the page. `node bin/results.js --salt-file=official.txt run-folder...` writes its data from saved runs. Every push to `main` puts
it live. To see it here: `mkdir -p out && cp -r site sim controllers out/ && mv out/sim out/controllers out/site/`, then serve `out/site`.

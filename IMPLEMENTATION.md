# LandBench: how it works

- `sim/craft.js`: the vehicles, the tower, the ground, and what a controller is told (`brief`).
- `sim/body.js`: one stage as a rigid body in 0.01 s steps, and how a landing ends. It knows nothing about who is flying.
- `sim/trial.js`: what a trial may contain, and what is wrong with one. `sim/fly.js`: flies one, 50 commands a second, and can keep a tape.
- `scenarios/v1.js`: the nine scenarios. `bin/bench.js`: flies them on several threads and prints the table.
- No dependencies, and nothing in `sim/` or `controllers/` needs Node, so the same files can run in a web page.

## The physics has a twin

The body is a copy of the one in a Godot game that shows the same landings. `tools/record_from_game.gd` records what the game's
autopilot commanded and where that took the stage; `test/physics.test.js` gives this body the same commands. After a second of flight
they are within 2 mm. The test puts it back on the game's path every second, because a stage falling tail first with nobody steering
is unstable, and rounding alone grows to metres within half a minute.

If the body in the game changes, record again and bring the change here, or the replays will not match.

## The same score everywhere

- Random numbers come from the trial's seed, with a separate stream for each use, so adding an event does not change the gusts.
- `test/fixtures/landings.json` holds the results of 72 landings recorded on Windows. GitHub flies them again on Linux.
- `Math.sin` and `Math.exp` can differ in the last digit between JavaScript engines. Node and Chrome share one. Firefox and Safari are
  not checked, so official results should be shown from saved tapes.

## Not done

- **Model code is not contained.** `bin/bench.js` runs a controller with full access to the computer. It needs a sandbox before any
  model's code is run without being read.
- There is no time limit on a controller. One that never returns hangs its thread.
- Sensors are exact, apart from the mass. Noise could come in a later version.

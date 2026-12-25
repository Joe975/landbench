# LandBench: how it works

- `sim/craft.js`: the vehicles, the tower, the ground, and what a controller is told (`brief`).
- `sim/body.js`: one stage as a rigid body in 0.01 s steps, and how a landing ends. It knows nothing about who is flying.
- `sim/trial.js`: what a trial may contain, and what is wrong with one. `sim/fly.js`: one landing (`Flight`),
  50 commands a second, which can keep a tape.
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

## Code nobody has read

`bin/contain.js` flies the sim out here and keeps the controller in a container (`bin/guest.js`). One line of JSON goes in with the
sensors of every landing in the group, and one line comes back for each. So the code cannot reach the sim, its score or other landings.

- The container has no network, a read-only disk, no privileges, one CPU and 768 MB. Node is pinned, because another version could round a
  sine differently.
- Inside it, each landing has its own JavaScript world without a clock, and `Math.random` gives the same numbers every time. That
  keeps results repeatable. It is not what keeps the code in: the container is.
- **Hanging:** an answer that takes more than 5 s costs that landing its controller, and the group is flown again without it. After five
  of those the group is given up on.
- The same landings come out as when trusted code flies, to the last digit (`test/contain.test.js`). 360 landings take 23 s, not 3 s.

## A model's run

`bin/model.js` holds the conversation, `bin/brief.js` has every word the model is told, `bin/providers.js` talks to the provider and works
out the cost. Everything is saved as it happens: what was asked, each reply, each version of the code, and the scored flights.

## The site

`site/` is plain files with no build step. `.github/workflows/site.yml` copies `sim/` in beside them, so the
fault desk flies the bench's own sim in the page. `site/data.json` comes from `bin/results.js`.

- Scores and flight paths come from the hidden landings. Their seeds, wind and events are left out.
- Each model's scores are the averages of its three runs. The paths, the landings to watch and the code in `site/code/` are from the run in the middle by score.
- The twelve landings to watch come from a public set (`salt: "show"`), flown for each model in the sandbox.
- The site is about models (Joe's call): `controllers/` is not on it.
- The fault desk flies the code each model was scored on, from `site/code/`. `site/cage.js` keeps it in a worker, inside a frame with no origin
  and no network. A copy of the sim flies with it in there and only the commands come out; the page flies those again with its own sim, so the
  code cannot touch the result. A message for every step took Safari's engine 20 seconds a landing. Code that is quiet for 5 seconds is cut off. A browser may round a sine differently
  from the bench, so a close landing can end differently there: of 96 saved landings, 95 end the same in Chromium, 93 in WebKit, 92 in Firefox.

## Not done

- Sensors are exact, apart from the mass. Noise could come in a later version.

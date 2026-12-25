# LandBench: progress

## Done

- 25 December 2026: the sim, checked against the game; trials with events; nine scenarios; the reference autopilot, flying on sensors
  alone (81 of 100); a simple starter controller (14); the runner; tests.
- Measured the same day, 40 aborts at each height above the arms. The reference sets the booster down upright every time from 1 to 25 m
  and 38 of 40 from 50 m. It sets the ship down every time from 6 m up, 36 of 40 from 3 m, and 20 of 40 from 1 m.
- Later that day: the reference autopilot caught up with the game's (goes round the tower, crosses to a zone after an abort). 82.3 of
  100, from 80.8, on 100 seeds of each; 82.6, from 80.5, on seeds with `--salt=holdout`. The strong wind booster gained most (83 to 97). The low
  fuel booster lost some (73 to 66), because it now leaves earlier and has not the fuel to get anywhere.
- The sandbox (`bin/contain.js`) and the model loop (`bin/model.js`). No model is scored yet. Two Claude Haiku 5.5 runs were stopped by hand:
  the first because the loop capped a reply at 64,000 tokens and the model spent them all thinking (the cap is now the model's own,
  128,000), the second because Joe changed what the model is told.
- Joe's three trials, flown by the house controllers on 100 days for each stage, with no wind:

  | | Autopilot, booster | Autopilot, ship | Simple, booster | Simple, ship |
  |---|---|---|---|---|
  | Ideal | 100 | 100 | 100 | 3 |
  | One centre engine never lights | 100 | 100 | 0 | 2 |
  | 30 km/h gust, 1 s before landing | 100 | 100 | 100 | 3 |

  The gust changed no result: at 1 s the stage is about 1 m above the arms (the simple ship, 7 m). At 60 km/h it cost the autopilot 1 of 200.
  So Joe agreed a bigger one: 90 km/h from 5 m above the arms. The autopilot catches all 200, the simple controller 15 of 100 boosters and no ships.
- `scenarios/told.js`: the three trials a model is told about and practises on. It is scored on the nine.

## Next

- [ ] Agree the mock-up of the results page: webcast look, and a fault desk with a tappable engine cluster and a vertical timeline.
- [ ] Settle the catch limits, then the full set of models, three runs each. OpenAI and Gemini need adding to `bin/providers.js`.
- [ ] The site: the table, the trial builder, the Godot scene playing tapes, Copy trial, Copy link, Submit.
- [ ] The GitHub issue form, and the Action that checks a trial and flies every saved controller through it.
- [ ] VR: the PC game opens trials and tapes. Then WebXR, measured on a Quest.

## To know

- The catch limits in `sim/craft.js` are guesses, and they set how hard the bench is. Settle them before publishing scores.

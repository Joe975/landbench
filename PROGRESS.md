# LandBench: progress

## Done

- 25 December 2026: the sim, checked against the game; trials with events; nine scenarios; the reference autopilot, flying on sensors
  alone (81 of 100); a simple starter controller (14); the runner; tests.
- Measured the same day, 40 aborts at each height above the arms. The reference sets the booster down upright every time from 1 to 25 m
  and 38 of 40 from 50 m. It sets the ship down every time from 6 m up, 36 of 40 from 3 m, and 20 of 40 from 1 m.
- Later that day: the reference autopilot caught up with the game's (goes round the tower, crosses to a zone after an abort). 82.3 of
  100, from 80.8, on 100 seeds of each; 82.6, from 80.5, on seeds with `--salt=holdout`. The strong wind booster gained most (83 to 97). The low
  fuel booster lost some (73 to 66), because it now leaves earlier and has not the fuel to get anywhere.
- The sandbox (`bin/contain.js`) and the model loop (`bin/model.js`). Two early Claude Haiku 5.5 runs were stopped by hand:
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

- **First scores,** 25 December 2026, one run each, high effort, the official salt. Live as early results at https://joe975.github.io/landbench/ (Joe agreed).

  | | Score | First try | Booster | Ship | Caught | Cost |
  |---|---|---|---|---|---|---|
  | Claude Opus 5.6 | 86.1 | 84.4 | 96.7 | 75.6 | 270 | $1.59 |
  | Reference autopilot | 83.3 | | 79.3 | 87.3 | 261 | |
  | GPT-6.3 Astra | 82.0 | 7.2 | 89.6 | 74.4 | 266 | $1.66 |
  | Gemini 4 Neon | 80.6 | 5.5 | 83.9 | 77.3 | 288 | $2.63 |
  | Gemini 4 Hydrogen | 80.6 | 1.3 | 83.3 | 77.8 | 286 | $1.41 |
  | Claude Sonnet 5.6 | 74.7 | 74.7 | 79.4 | 70.0 | 263 | $0.56 |
  | GPT-6.2 Sol | 73.3 | 3.0 | 78.9 | 67.8 | 264 | $0.89 |
  | GPT-6 Luna | 23.8 | 5.6 | 12.9 | 34.7 | 78 | $0.12 |
  | Simple controller | 14.2 | | 26.7 | 1.7 | 51 | |
  | Claude Haiku 5.5 | 8.0 | 2.4 | 1.3 | 14.7 | 0 | $0.94 |

  Opus is the first to beat the autopilot. Its first version earned 98.3 in practice and its second 100. The second was caught less (270, from 283)
  but hit the tower less too (13, from 48): short of fuel, it now leaves for open ground. The ship seldom gets there (low fuel 9.5, everything at once 31).
  Sonnet's first version earned 100 of 100 in practice, so practice ended there. It is perfect on six scenarios for the booster and four for the ship.
  It loses its points on aborts (30 and 0), the booster losing two engines beside the tower (0), and the ship on low fuel (15).
  Aborts split the models: the GPT and Gemini ones except Astra (71 and 75) score 10 or less. Neon and Hydrogen are caught most often.
  Luna used all ten rounds; its best practice was 55, in round 8.
  Haiku spent its first reply thinking and wrote no code. It stopped after round 7, at its $0.85 cost cap. Opus, GPT and Gemini had $12.

## Next

- [ ] Three told trials are too easy for a strong model: practice was perfect at once. Decide whether that is fine (the score is then a
  first try) or practice should be harder.
- [ ] Run Haiku again with the $12 cap the others had. Its $0.85 cap stopped it after 7 rounds.
- [ ] Settle the catch limits, then the full set of models, three runs each.
- [ ] With the next version of the sim: round the engine positions in `sim/craft.js`. Their last digit differs between browsers and the bench, and
  Opus's code picks between engine pairs that tie exactly, so it can light another pair there. It changes scores, so fly everyone again.
- [ ] The rest of the site: Copy trial, Copy link, Submit, and the Godot scene playing tapes. The table, the landings and the fault desk are live, models only.
- [ ] The GitHub issue form, and the Action that checks a trial and flies every saved controller through it.
- [ ] VR: the PC game opens trials and tapes. Then WebXR, measured on a Quest.

## To know

- The catch limits in `sim/craft.js` are guesses, and they set how hard the bench is. The site says so. If they change, fly every saved controller again.

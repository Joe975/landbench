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

- **Three runs each,** 25 December 2026, high effort, up to ten practice rounds, a $12 cap, the official salt. Live at
  https://joe975.github.io/landbench/ (Joe agreed). Averages of three runs:

  | | Score | Runs | First try | Caught of 360 | Cost of a run |
  |---|---|---|---|---|---|
  | Gemini 4 Neon | 86.1 | 80.6, 87.6, 90.2 | 4.7 | 285 | $2.92 |
  | Claude Opus 5.6 | 85.0 | 86.1, 92.0, 76.9 | 84.5 | 281 | $1.23 |
  | Reference autopilot | 83.3 | | | 261 | |
  | GPT-6.3 Astra | 82.4 | 82.0, 82.8, 82.5 | 5.8 | 278 | $1.68 |
  | Gemini 4 Hydrogen | 81.9 | 80.6, 80.4, 84.8 | 2.7 | 277 | $1.93 |
  | Claude Sonnet 5.6 | 77.1 | 74.7, 77.3, 79.2 | 71.6 | 266 | $0.83 |
  | GPT-6.2 Sol | 74.1 | 73.3, 65.7, 83.4 | 19.7 | 257 | $0.64 |
  | GPT-6 Luna | 34.7 | 23.8, 60.3, 20.0 | 4.5 | 122 | $0.12 |
  | Claude Haiku 5.5 | 34.0 | 17.3, 59.9, 24.7 | 3.4 | 101 | $1.11 |
  | Simple controller | 14.2 | | | 51 | |
  | Muse Glimmer 1.5 (local) | 14.0 | 7.7, 20.7, 13.7 | 7.6 | 24 | |
  | Qwen3.8 Flash Next (local) | 8.7 | 9.8, 9.3, 6.9 | 6.9 | 0 | |
  | Qwen4 35B (local) | 8.4 | 9.1, 9.7, 6.3 | 5.2 | 5 | |

  Neon and Opus are 1.1 apart and their runs overlap, so three runs do not settle which is better. The same goes for Astra and Hydrogen, and for
  Luna and Haiku, whose runs differ by 40 points. Opus and Sonnet are the only ones whose first try flies: the others get there in practice.
  Practice was perfect for every scored version of Opus in at most two replies, and those versions still differ by 15 points on the hidden landings.
  Haiku's first run, stopped by its $0.85 cap after 7 rounds with a score of 8.0, is replaced by three with the $12 cap.
- **Local models** (`provider: "local"` in `bin/providers.js`): Qwen4 35B, Muse Glimmer 1.5 and Qwen3.8 Flash Next, asked for by Joe. Text only,
  131,072 tokens of context for everything, high effort, each model's own sampling settings. Their earlier thinking is not sent back, for want of room.
  Run on 25 and 26 December 2026, three runs each, and on the site.
  Qwen4 35B caught 14 of 1,080, all in its third run. It seldom brakes in time, and practice did not help. Four of its 33 replies ran out of room before the code was whole.
  Muse Glimmer 1.5 caught 73 of 1,080, all in its second run, whose sixth version earned 38.3 in practice. That run was paused and carried on
  (`--resume`): a local model's conversation is all in the saved files.
  Qwen3.8 Flash Next caught none of 1,080 and set one ship down. Its best version, in the first run, brakes but typically still hits the ground at 14 m/s.
  Half of its 32 replies (16) ran out of room before the code was whole, all from the sixth reply on, so it really had about five tries a run. A run took a little over two hours.

## Next

- [ ] Three told trials are too easy for a strong model: practice was perfect at once. Decide whether that is fine (the score is then a
  first try) or practice should be harder.
- [x] Finish the three local models, three runs each, and add them to the site.
- [ ] Settle the catch limits. If they change, every saved controller has to fly again.
- [ ] With the next version of the sim: round the engine positions in `sim/craft.js`. Their last digit differs between browsers and the bench, and
  Opus's code picks between engine pairs that tie exactly, so it can light another pair there. It changes scores, so fly everyone again.
- [ ] With the next version of the sim, decide whether wasted fuel should cost points. Hovering is free now: a usual catch keeps about 30 t (booster) or 12 t
  (ship), enough for 35 s or 25 s more. The site shows fuel left and hover time (Joe asked), outside the score. Scoring it means telling the models, so a rerun.
- [ ] The rest of the site: Copy trial, Copy link, Submit, and the Godot scene playing tapes. The table, the landings and the fault desk are live, models only.
- [ ] The GitHub issue form, and the Action that checks a trial and flies every saved controller through it.
- [ ] VR: the PC game opens trials and tapes. Then WebXR, measured on a Quest.

## To know

- The catch limits in `sim/craft.js` are guesses, and they set how hard the bench is. The site says so. If they change, fly every saved controller again.

# LandBench: progress

## Done

- 25 December 2026: the sim, checked against the game; trials with events; nine scenarios; the reference autopilot, flying on sensors
  alone (81 of 100); a simple starter controller (14); the runner; tests.
- Measured the same day, 40 aborts at each height above the arms. The reference sets the booster down upright every time from 1 to 25 m
  and 38 of 40 from 50 m. It sets the ship down every time from 6 m up, 36 of 40 from 3 m, and 20 of 40 from 1 m.
- Later that day: the reference autopilot caught up with the game's (goes round the tower, crosses to a zone after an abort). 82.3 of
  100, from 80.8, on 100 seeds of each; 82.6, from 80.5, on seeds with `--salt=holdout`. The strong wind booster gained most (83 to 97). The low
  fuel booster lost some (73 to 66), because it now leaves earlier and has not the fuel to get anywhere.

## Next

- [ ] A sandbox for model code: no files, no network, a time limit.
- [ ] The model loop: brief, first try, ten practice rounds, cost of each run. One cheap model end to end, then the full set.
- [ ] The site: the table, the trial builder, the Godot scene playing tapes, Copy trial, Copy link, Submit.
- [ ] The GitHub issue form, and the Action that checks a trial and flies every saved controller through it.
- [ ] VR: the PC game opens trials and tapes. Then WebXR, measured on a Quest.

## To know

- The catch limits in `sim/craft.js` are guesses, and they set how hard the bench is. Settle them before publishing scores.

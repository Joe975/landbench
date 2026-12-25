# LandBench

Read PROGRESS.md, DESIGN.md and IMPLEMENTATION.md, then `git log --oneline -20`.

- `node --test` before every commit (6 s). `node bin/bench.js` for the table (3 s).
- This repo is public. No keys, no private paths, no official salt.
- A change to `sim/`, `scenarios/` or the autopilot that alters results is deliberate or it is a bug. If deliberate:
  `UPDATE=1 node --test test/bench.test.js`, and say so in the commit. Once scores are published it also needs a new version.
- No dependencies in `sim/` and `controllers/`, and nothing that only Node has.
- Code a model wrote runs in two places only: `bin/contain.js`, and the locked frame of `site/cage.js` in a visitor's browser (Joe agreed,
  25 December 2026). Never import it, never use `--trust` on it, and never loosen the frame.
- `bin/model.js` spends money. Ask Joe before running a model he has not agreed to.
- A push to `main` updates the public site. After a new run or a change to the sim, run `bin/results.js` first.
- The official salt and raw runs are kept outside the repo. Never commit them.

# LandBench: design

## Intent

Models write flight software and the sim flies it. Nobody steers, and no model is called during a landing.

- Both stages count: the booster (13 engines, falling tail first) and the ship (3 engines, belly first, must flip).
- The same code meets ordinary days and bad ones, and is not told which it is having.
- Anyone can open the site, build a bad day, and watch any model's code meet it, at once. A good trial can be copied, shared, and sent
  in as a GitHub issue to join the published ones.

It works if the score separates models, the same code always gets the same score, and a model that does well really is better at
control, not at guessing what the sim likes.

## Decisions

- **Two scores for each model:** a first try written without flying it, and a final version after ten practice rounds, scored on seeds
  it has not seen. The final one is the headline.
- **The best version in practice is the final one,** not the last. A model that breaks its code in the tenth round is not marked down for it.
- **Practice covers six scenarios.** The other three (all at once, a fault nobody mentioned, the abort) are met only when it is scored. The
  brief says that aborts happen and that there may be faults it does not list.
- **The scenarios are hard in different ways.** One fault on a mild day is easy, because the booster has engines and fuel to spare.
  Timing and fuel are what make a fault matter.
- **Community trials have their own table,** so the headline does not move with every submission.
- **After an abort, saving the tower is the job.** Two zones of empty ground are worth full points.
- **The official seeds are private** (`--salt`). Everything else is public.

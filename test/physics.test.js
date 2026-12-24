// The body here is a copy of the one in the game. These flights were recorded there (tools/record_from_game.gd): fed the same
// commands and the same wind, this one must go to the same place. It is put back on the game's path every second, because a
// stage that falls tail first with nobody steering is unstable: the last digit of a number grows into metres.
import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { Body } from "../sim/body.js";
import { squared, sub, len, angle } from "../sim/vec.js";

for (const stage of ["booster", "ship"]) {
  test(`the ${stage} flies as it does in the game`, () => {
    const seen = JSON.parse(readFileSync(new URL(`./fixtures/${stage}.json`, import.meta.url)));
    const body = new Body(stage, { ...seen.start, attitude: squared(seen.start) });
    const states = new Map(seen.states.map((state) => [state.after, state]));
    const worst = { place: 0, speed: 0, nose: 0, spin: 0, fuel: 0 };
    const note = (key, value) => { worst[key] = Math.max(worst[key], value); };
    seen.commands.forEach(([lit, throttle, gx, gz, fx, fy, fz, wx, wz], i) => {
      body.wind = [wx, 0, wz];
      body.step({ engines: body.engines.map((_, e) => Boolean(lit & (1 << e))), throttle, gimbal: [gx, gz], fins: [fx, fy, fz] });
      const state = states.get(i + 1);
      if (!state) return;
      note("place", len(sub(body.position, state.position)));
      note("speed", len(sub(body.velocity, state.velocity)));
      note("nose", angle(body.attitude.y, state.y));
      note("spin", len(sub(body.spin, state.spin)));
      note("fuel", Math.abs(body.fuel - state.fuel));
      Object.assign(body, { position: [...state.position], velocity: [...state.velocity], attitude: squared(state), spin: [...state.spin], fuel: state.fuel });
    });
    if (process.env.SHOW) console.log(stage, worst);
    assert.ok(states.size > 25, "most of a landing was recorded");
    for (const [key, most] of Object.entries({ place: 0.02, speed: 0.02, nose: 0.0002, spin: 0.0002, fuel: 5 })) {
      assert.ok(worst[key] < most, `${key} was ${worst[key]} from the game's after a second`);
    }
  });
}

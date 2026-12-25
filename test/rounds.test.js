import test from "node:test";
import assert from "node:assert/strict";
import { versions, settled } from "../bin/rounds.js";

test("the best version in practice is scored, and practice ends when nothing can beat it", () => {
  const turns = [{ turn: 0 }, { turn: 1, practice: 3.7 }, { turn: 2, practice: 60 }, { turn: 3, practice: 60 }, { turn: 4, practice: 12 }];
  assert.equal(versions(turns).first.turn, 1, "a reply without code is not a first try");
  assert.equal(versions(turns).best.turn, 2, "level: the earlier one");
  assert.equal(settled(turns), false);
  assert.equal(settled([...turns, { turn: 5, practice: 100 }]), true);
  assert.deepEqual(versions([{ turn: 0 }]), { first: null, best: null });
  assert.equal(settled([]), false);
});

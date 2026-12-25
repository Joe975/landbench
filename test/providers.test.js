import test from "node:test";
import assert from "node:assert/strict";
import { anthropicCost } from "../bin/providers.js";

test("a reply costs what the price list says, cached and long prompts included", () => {
  const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, `${a} is not ${b}`);
  const usage = { input_tokens: 1000, cache_creation_input_tokens: 10000, cache_read_input_tokens: 80000, output_tokens: 20000 };
  near(anthropicCost("claude-haiku-5-5", usage), (1000 * 0.1 + 10000 * 0.125 + 80000 * 0.01 + 20000 * 0.5) / 1e6);
  near(anthropicCost("claude-haiku-5-5", { ...usage, cache_read_input_tokens: 100000 }), (1000 * 0.5 + 10000 * 0.625 + 100000 * 0.05 + 20000 * 2.5) / 1e6);
  near(anthropicCost("claude-sonnet-5-6", { ...usage, cache_read_input_tokens: 200000 }), (1000 * 2 + 10000 * 2.5 + 200000 * 0.1 + 20000 * 10) / 1e6);
});

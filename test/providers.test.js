import test from "node:test";
import assert from "node:assert/strict";
import { sofar } from "../bin/rounds.js";
import { cost, openai, gemini, local, talk } from "../bin/providers.js";

const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, `${a} is not ${b}`);
/** A provider that answers from a list and remembers what it was sent. */
const fake = (...answers) => {
  const sent = [];
  return { sent, send: async (method, url, headers, body) => { sent.push({ method, url, body: structuredClone(body) }); return answers.shift(); } };
};

test("a reply costs what the price list says, cached and long prompts included", () => {
  const usage = { input_tokens: 1000, cache_creation_input_tokens: 10000, cache_read_input_tokens: 80000, output_tokens: 20000 };
  near(cost("claude-haiku-5-5", usage), (1000 * 0.1 + 10000 * 0.125 + 80000 * 0.01 + 20000 * 0.5) / 1e6);
  near(cost("claude-haiku-5-5", { ...usage, cache_read_input_tokens: 100000 }), (1000 * 0.5 + 10000 * 0.625 + 100000 * 0.05 + 20000 * 2.5) / 1e6);
  near(cost("claude-sonnet-5-6", { ...usage, cache_read_input_tokens: 200000 }), (1000 * 2 + 10000 * 2.5 + 200000 * 0.1 + 20000 * 10) / 1e6);
  near(cost("gpt-6.3-astra", { ...usage, cache_read_input_tokens: 300000 }), (1000 * 16 + 10000 * 20 + 300000 * 0.8 + 20000 * 60) / 1e6);
});

test("GPT: thinking goes back as it came, and cached tokens are not paid for twice", async () => {
  const thought = { type: "reasoning", id: "r1", encrypted_content: "xyz" }, said = { type: "message", role: "assistant", phase: "final_answer", content: [{ type: "output_text", text: "code" }] };
  const event = (type, response) => ({ status: 200, text: `event: x\ndata: {"type":"response.created"}\n\ndata: ${JSON.stringify({ type, response })}\n\n` });
  const usage = { input_tokens: 1000, input_tokens_details: { cached_tokens: 600, cache_write_tokens: 300 }, output_tokens: 50, output_tokens_details: { reasoning_tokens: 40 } };
  const { sent, send } = fake(event("response.completed", { status: "completed", model: "m", output: [thought, said], usage }),
    event("response.incomplete", { status: "incomplete", incomplete_details: { reason: "max_output_tokens" }, output: [thought], usage }));
  const say = openai("gpt-6.2-sol", "system", "high", { most: 128000 }, { send, secret: "k" }), one = await say("first"), two = await say("second");
  assert.equal(one.text, "code"); near(one.dollars, (100 * 2 + 300 * 2.5 + 600 * 0.1 + 50 * 10) / 1e6);
  assert.deepEqual(sent[1].body.input, [{ role: "user", content: "first" }, thought, said, { role: "user", content: "second" }]);
  assert.deepEqual([two.text, two.stop], ["", "max_output_tokens"]);
});

test("Gemini: waits for the reply, pays for its thinking, and carries the conversation on", async () => {
  const ok = (reply) => ({ status: 200, text: JSON.stringify(reply) }), usage = { total_input_tokens: 1000, total_cached_tokens: 400, total_output_tokens: 20, total_thought_tokens: 30 };
  const done = (id) => ok({ id, status: "completed", usage, steps: [{ type: "thought", signature: "s" }, { type: "model_output", content: [{ type: "text", text: "co" }] }, { type: "model_output", content: [{ type: "text", text: "de" }] }] });
  const { sent, send } = fake(ok({ id: "a", status: "in_progress" }), done("a"), done("b"));
  const say = gemini("gemini-4-neon", "system", "high", { most: 128000 }, { send, secret: "k", wait: 1 }), one = await say("first"); await say("second");
  assert.equal(one.text, "code"); near(one.dollars, (600 * 3 + 400 * 0.15 + 50 * 15) / 1e6);
  assert.ok(sent[1].method === "GET" && sent[1].url.endsWith("/a"));
  assert.deepEqual([sent[0].body.previous_interaction_id, sent[2].body.previous_interaction_id, sent[2].body.system_instruction], [undefined, "a", "system"]);
});

test("a local model: the thinking is left out, a cut reply is called cut, and a full context ends the talk", async () => {
  const stream = (...parts) => ({ status: 200, text: [...parts.map((p) => `data: ${JSON.stringify(p)}`), "data: [DONE]"].join("\n\n") }), delta = (d, finish_reason = null) => ({ model: "m", choices: [{ delta: d, finish_reason }] });
  const usage = { choices: [], usage: { prompt_tokens: 100, completion_tokens: 20 } };
  const { sent, send } = fake(stream(delta({ reasoning_content: "hmm" }), delta({ content: "co" }), delta({ content: "de" }), delta({}, "stop"), usage), stream(delta({ reasoning_content: "hmm" }), delta({}, "length"), usage),
    { status: 400, text: '{"error":{"type":"exceed_context_size_error","message":"the request exceeds the available context size"}}' }, { status: 200, text: `data: ${JSON.stringify(delta({ content: "half" }))}` });
  const say = local("qwen4-35b-a3b", "system", "high", {}, { send, url: "http://x/v1" });
  assert.deepEqual(await say("first"), { text: "code", stop: "stop", model: "m", usage: { input_tokens: 100, output_tokens: 20 }, dollars: 0 });
  assert.deepEqual([(await say("second")).stop, (await say("third")).stop], ["length", "context_full"]);
  assert.deepEqual(sent[1].body.messages, [{ role: "system", content: "system" }, { role: "user", content: "first" }, { role: "assistant", content: "code" }, { role: "user", content: "second" }]);
  assert.equal(sent[0].body.reasoning_effort, "high");
  await assert.rejects(say("fourth"), /did not finish/);
});

test("a stopped local run carries on with the same conversation it would have had", async () => {
  const ok = (content) => ({ status: 200, text: `data: ${JSON.stringify({ model: "m", choices: [{ delta: { content }, finish_reason: "stop" }] })}` });
  const whole = fake(ok("one"), ok("two"), ok("three")), a = local("qwen4-35b-a3b", "system", "high", {}, { send: whole.send, url: "u" });
  for (const text of ["q0", "q1", "q2"]) await a(text);
  const files = { "0-asked.md": "q0", "0-reply.md": "one", "1-asked.md": "q1", "1-reply.md": "two", "2-asked.md": "q2" };
  const { history, message } = sofar([{ turn: 0 }, { turn: 1 }], (name) => files[name]), rest = fake(ok("three"));
  assert.equal((await local("qwen4-35b-a3b", "system", "high", {}, { history, send: rest.send, url: "u" })(message)).text, "three");
  assert.deepEqual(rest.sent[0], whole.sent[2]);
  assert.throws(() => talk("claude-opus-5-6", "system", "high", history), /Only a local/);
});

test("a request the provider turns down stops the run", async () => {
  const { send } = fake({ status: 401, text: "no" });
  await assert.rejects(gemini("gemini-4-neon", "s", "high", { most: 1 }, { send, secret: "k" })("hi"), /401/);
});

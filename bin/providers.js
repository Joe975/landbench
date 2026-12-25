// Talk to a model with its own provider's key, and say what each reply cost.
import { existsSync, readFileSync } from "node:fs";
import { request as plain } from "node:http";
import { request } from "node:https";
import { homedir } from "node:os";
import { join } from "node:path";
import { setTimeout as delay } from "node:timers/promises";

/** An environment variable wins. Otherwise the one named key from ~/.config/llm.env. */
function key(name, file = join(homedir(), ".config", "llm.env")) {
  if (process.env[name]) return process.env[name];
  const line = existsSync(file) && readFileSync(file, "utf8").split(/\r?\n/).find((l) => l.startsWith(`${name}=`) && l.length > name.length + 1);
  if (!line) throw new Error(`Set ${name}, or put it in ${file}`);
  return line.slice(name.length + 1).trim().replace(/^(['"])(.*)\1$/, "$2");
}

/** The most a reply may hold (thinking counts), and US dollars for a million tokens, checked 25 December 2026. `read` is what a cached token costs, and `write`
 * one being cached, as a share of a new one. Beyond `long.over` tokens of prompt the whole request costs more. Everyone gets 128,000 tokens:
 * it is the most Claude and GPT can do, and Gemini could do more. */
const PRICES = {
  "claude-haiku-5-5": { provider: "anthropic", most: 128000, input: 0.1, output: 0.5, read: 0.1, write: 1.25, long: { over: 100000, input: 0.5, output: 2.5 } },
  "claude-sonnet-5-6": { provider: "anthropic", most: 128000, input: 2, output: 10, read: 0.05, write: 1.25 },
  "claude-opus-5-6": { provider: "anthropic", most: 128000, input: 4, output: 20, read: 0.05, write: 1.25 },
  "gpt-6-luna": { provider: "openai", most: 128000, input: 0.1, output: 0.5, read: 0.1, write: 1.25, long: { over: 272000, input: 0.2, output: 0.75 } },
  "gpt-6.2-sol": { provider: "openai", most: 128000, input: 2, output: 10, read: 0.05, write: 1.25, long: { over: 272000, input: 4, output: 15 } },
  "gpt-6.3-astra": { provider: "openai", most: 128000, input: 8, output: 40, read: 0.05, write: 1.25, long: { over: 272000, input: 16, output: 60 } },
  "gemini-4-hydrogen": { provider: "gemini", most: 128000, input: 1.5, output: 7.5, read: 0.05, write: 1 },
  "qwen4-35b-a3b": { provider: "local", input: 0, output: 0, sampling: { temperature: 1, top_p: 0.95, top_k: 20, min_p: 0 } },
  "qwen3.8-flash-next": { provider: "local", input: 0, output: 0, sampling: { temperature: 1, top_p: 0.95, top_k: 20, min_p: 0 } },
  "muse-glimmer-1.5-30b": { provider: "local", input: 0, output: 0, sampling: { temperature: 1, top_p: 0.95, top_k: 64, min_p: 0 } },
  "gemini-4-neon": { provider: "gemini", most: 128000, input: 3, output: 15, read: 0.05, write: 1 },
};

/** `usage` as Anthropic counts it: new, cached and being cached apart, and thinking inside the output. */
export function cost(model, usage) {
  const price = PRICES[model];
  const written = usage.cache_creation_input_tokens ?? 0, read = usage.cache_read_input_tokens ?? 0;
  const rate = price.long && usage.input_tokens + written + read > price.long.over ? price.long : price;
  return ((usage.input_tokens + price.write * written + price.read * read) * rate.input + usage.output_tokens * rate.output) / 1e6;
}

/** One HTTPS call, for as long as it takes: fetch gives up on a model that thinks for five minutes. */
const call = (method, url, headers, body) => new Promise((ok, fail) => {
  const req = (url.startsWith("http:") ? plain : request)(url, { method, headers: { "content-type": "application/json", ...headers } }, (res) => {
    let text = "";
    res.setEncoding("utf8").on("data", (part) => { text += part; }).on("error", fail).on("end", () => ok({ status: res.statusCode, text }));
  });
  req.on("socket", (socket) => socket.setKeepAlive(true, 30000)).on("error", fail).end(body && JSON.stringify(body));
});
/** Busy servers get four more tries. Anything else stops the run. */
async function insist(send, ...what) {
  for (let attempt = 1; ; attempt++) {
    const { status, text } = await send(...what);
    if (status < 300) return text;
    if (attempt === 5 || (status !== 429 && status < 500)) throw new Error(`The provider answered ${status}: ${text.slice(0, 400)}`);
    await delay(attempt * 15000);
  }
}

async function anthropic(model, system, effort, price) {
  const { default: Anthropic } = await import("@anthropic-ai/sdk");
  const client = new Anthropic({ apiKey: key("ANTHROPIC_API_KEY") }), messages = [];
  return async (text) => {
    messages.push({ role: "user", content: text });
    const reply = await client.messages.stream({
      model, max_tokens: price.most, system, messages, thinking: { type: "adaptive" }, output_config: { effort }, cache_control: { type: "ephemeral" },
    }, { timeout: 3600000 }).finalMessage();
    // Thinking goes back as it came: the conversation is only ever added to.
    messages.push({ role: "assistant", content: reply.content });
    return {
      text: reply.content.filter((block) => block.type === "text").map((block) => block.text).join("\n"),
      stop: reply.stop_reason, model: reply.model, usage: reply.usage, dollars: cost(model, reply.usage),
    };
  };
}

/** OpenAI's Responses API, streamed so that the line stays open. Nothing is stored there: the whole conversation goes each time, thinking included. */
export function openai(model, system, effort, price, { send = call, secret = key("OPENAI_API_KEY") } = {}) {
  const input = [];
  return async (text) => {
    input.push({ role: "user", content: text });
    const stream = await insist(send, "POST", "https://api.openai.com/v1/responses", { authorization: `Bearer ${secret}` },
      { model, instructions: system, input, reasoning: { effort }, max_output_tokens: price.most, store: false, stream: true });
    const events = stream.split("\n").filter((l) => l.startsWith("data: {")).map((l) => JSON.parse(l.slice(6)));
    const reply = events.findLast((e) => ["response.completed", "response.incomplete", "response.failed"].includes(e.type))?.response;
    if (!reply || reply.status === "failed") throw new Error(`OpenAI did not finish: ${JSON.stringify(reply?.error ?? events.at(-1))?.slice(0, 400)}`);
    input.push(...reply.output);
    const said = reply.output.flatMap((item) => (item.type === "message" ? item.content : [])), refused = said.some((c) => c.type === "refusal");
    const { input_tokens: all, output_tokens, input_tokens_details: of = {}, output_tokens_details: out = {} } = reply.usage;
    const read = of.cached_tokens ?? 0, written = of.cache_write_tokens ?? 0;
    const usage = { input_tokens: all - read - written, cache_read_input_tokens: read, cache_creation_input_tokens: written, output_tokens, thinking_tokens: out.reasoning_tokens };
    return {
      text: said.filter((c) => c.type === "output_text").map((c) => c.text).join("\n"),
      stop: refused ? "refusal" : reply.incomplete_details?.reason ?? reply.status, model: reply.model, usage, dollars: cost(model, usage),
    };
  };
}

/** Gemini's Interactions API. A reply over 65,536 tokens has to run in the background, which makes Google keep the conversation. */
export function gemini(model, system, effort, price, { send = call, secret = key("GEMINI_API_KEY"), wait = 10000 } = {}) {
  const url = "https://generativelanguage.googleapis.com/v1beta/interactions", headers = { "x-goog-api-key": secret, "api-revision": "2026-05-20" };
  let before;
  return async (text) => {
    let reply = JSON.parse(await insist(send, "POST", url, headers, {
      model, system_instruction: system, input: text, background: true, store: true, ...(before && { previous_interaction_id: before }),
      generation_config: { thinking_level: effort, max_output_tokens: price.most },
    }));
    while (["in_progress", "queued"].includes(reply.status)) {
      await delay(wait);
      reply = JSON.parse(await insist(send, "GET", `${url}/${reply.id}`, headers));
    }
    if (!["completed", "incomplete"].includes(reply.status)) throw new Error(`Gemini ended as ${reply.status}: ${JSON.stringify(reply.error ?? reply).slice(0, 400)}`);
    before = reply.id;
    const { total_input_tokens: all = 0, total_cached_tokens: read = 0, total_output_tokens: said = 0, total_thought_tokens: thought = 0 } = reply.usage;
    const usage = { input_tokens: all - read, cache_read_input_tokens: read, output_tokens: said + thought, thinking_tokens: thought };
    return {
      text: (reply.steps ?? []).filter((s) => s.type === "model_output").flatMap((s) => s.content ?? []).filter((c) => c.type === "text").map((c) => c.text).join(""),
      stop: reply.status, model: reply.model ?? model, usage, dollars: cost(model, usage),
    };
  };
}

/** A model on this computer, behind any server that speaks OpenAI's chat completions (LANDBENCH_LOCAL, else port 1234). A reply may fill what is left
 * of its context, and is sampled as the model's own page says. Its thinking is not sent back, because the context could not hold it. Once the conversation itself is too long, the reply says so. */
export function local(model, system, effort, price, { history = [], send = call, url = process.env.LANDBENCH_LOCAL ?? "http://127.0.0.1:1234/v1" } = {}) {
  const messages = [{ role: "system", content: system }, ...history.flatMap(({ asked, reply }) => [{ role: "user", content: asked }, { role: "assistant", content: reply }])];
  return async (text) => {
    messages.push({ role: "user", content: text });
    const { status, text: stream } = await send("POST", `${url}/chat/completions`, {}, { model, messages, ...price.sampling, reasoning_effort: effort, stream: true, stream_options: { include_usage: true } });
    const none = { input_tokens: 0, output_tokens: 0 };
    if (status === 400 && /context/i.test(stream)) return { text: "", stop: "context_full", model, usage: none, dollars: 0 };
    if (status >= 300) throw new Error(`The local server answered ${status}: ${stream.slice(0, 400)}`);
    const parts = stream.split("\n").filter((l) => l.startsWith("data: {")).map((l) => JSON.parse(l.slice(6))), choices = parts.flatMap((p) => p.choices ?? []);
    const said = choices.map((c) => c.delta?.content ?? "").join(""), stop = choices.findLast((c) => c.finish_reason)?.finish_reason;
    if (!stop) throw new Error(`The local server did not finish: ${stream.slice(-400)}`);
    messages.push({ role: "assistant", content: said });
    const used = parts.findLast((p) => p.usage)?.usage;
    const usage = used ? { input_tokens: used.prompt_tokens, output_tokens: used.completion_tokens } : none;
    return { text: said, stop, model: parts.find((p) => p.model)?.model ?? model, usage, dollars: 0 };
  };
}

/** A conversation: a function that sends a message and returns the reply. `history` is what was said before a stop. */
export function talk(model, system, effort, history = []) {
  const price = PRICES[model];
  if (!price) throw new Error(`No price is known for ${model}. Known: ${Object.keys(PRICES).join(", ")}`);
  // The others need their thinking back as it came, and it is not saved.
  if (history.length && price.provider !== "local") throw new Error("Only a local model's run can be carried on");
  if (price.provider === "local") return local(model, system, effort, price, { history });
  return { anthropic, openai, gemini }[price.provider](model, system, effort, price);
}

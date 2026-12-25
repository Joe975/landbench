// Talk to a model with its own provider's key, and say what each reply cost. One so far.
import { existsSync, readFileSync } from "node:fs";
import { homedir } from "node:os";
import { join } from "node:path";

/** An environment variable wins. Otherwise the one named key from ~/.config/llm.env. */
function key(name, file = join(homedir(), ".config", "llm.env")) {
  if (process.env[name]) return process.env[name];
  const line = existsSync(file) && readFileSync(file, "utf8").split(/\r?\n/).find((l) => l.startsWith(`${name}=`) && l.length > name.length + 1);
  if (!line) throw new Error(`Set ${name}, or put it in ${file}`);
  return line.slice(name.length + 1).trim().replace(/^(['"])(.*)\1$/, "$2");
}

/** The most a reply may hold (the model's own limit: thinking counts), and US dollars for a million tokens, checked 25 December 2026. `read` is what a cached token costs, as a share
 * of a new one. Beyond `long.over` tokens of prompt the whole request costs more. */
const PRICES = {
  "claude-haiku-5-5": { provider: "anthropic", most: 128000, input: 0.1, output: 0.5, read: 0.1, long: { over: 100000, input: 0.5, output: 2.5 } },
  "claude-sonnet-5-6": { provider: "anthropic", most: 128000, input: 2, output: 10, read: 0.05 },
  "claude-opus-5-6": { provider: "anthropic", most: 128000, input: 4, output: 20, read: 0.05 },
};

export function anthropicCost(model, usage) {
  const price = PRICES[model];
  const written = usage.cache_creation_input_tokens ?? 0, read = usage.cache_read_input_tokens ?? 0;
  const rate = price.long && usage.input_tokens + written + read > price.long.over ? price.long : price;
  return ((usage.input_tokens + 1.25 * written + price.read * read) * rate.input + usage.output_tokens * rate.output) / 1e6;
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
      stop: reply.stop_reason, model: reply.model, usage: reply.usage, dollars: anthropicCost(model, reply.usage),
    };
  };
}

/** A conversation: a function that sends a message and returns the reply. */
export function talk(model, system, effort) {
  const price = PRICES[model];
  if (!price) throw new Error(`No price is known for ${model}. Known: ${Object.keys(PRICES).join(", ")}`);
  return { anthropic }[price.provider](model, system, effort, price);
}

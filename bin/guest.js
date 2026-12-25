// Runs inside the container (bin/contain.js starts it) and flies nothing: it holds the controllers, is told what their sensors
// read, and says what they command. The sim and the scores stay outside. One line of JSON in, one line out for each flight.
import vm from "node:vm";
import { createInterface } from "node:readline";

/** Each flight has a world of its own, so nothing learnt in one reaches another. No files, network, clock or real chance. */
async function open(files, brief) {
  const context = vm.createContext({}, { codeGeneration: { wasm: false } });
  const drive = vm.runInContext(`(() => {
    const { parse, stringify } = JSON;
    let seed = 1;
    Math.random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 4294967296; };
    for (const name of ["Date", "WebAssembly", "SharedArrayBuffer", "Atomics"]) delete globalThis[name];
    globalThis.console = Object.fromEntries(["log", "info", "warn", "error", "debug"].map((name) => [name, () => {}]));
    return (Controller) => {
      let controller = null;
      return { make: (text) => { controller = new Controller(parse(text)); }, step: (text) => stringify(controller?.step(parse(text))) ?? "null" };
    };
  })()`, context);
  const load = async (name) => {
    const module = new vm.SourceTextModule(files[name], { context, identifier: name });
    await module.link((from) => {
      if (from === "../sim/vec.js" && files.vec) return load("vec");
      throw new Error("A controller is one file: it cannot import anything");
    });
    return module;
  };
  const module = await load("main");
  await module.evaluate();
  const { Controller } = module.namespace;
  if (typeof Controller !== "function") throw new Error("The file does not export a class called Controller");
  const controller = drive(Controller);
  return { controller, start: () => controller.make(JSON.stringify(brief)) };
}

const say = (value) => process.stdout.write(`${JSON.stringify(value)}\n`);
const words = (error) => { try { return String(error?.message ?? error).slice(0, 200); } catch { return "An error that cannot be read"; } };
const flights = new Map();
let files = null;

for await (const line of createInterface({ input: process.stdin, crlfDelay: Infinity })) {
  const message = JSON.parse(line);
  if (message.files) files = message.files;
  for (const [id, brief] of message.start ?? []) {
    try {
      const flight = await open(files, brief);
      flight.start();
      flights.set(id, flight.controller);
      say([id]);
    } catch (error) { say([id, null, words(error)]); }
  }
  for (const [id, sensors] of message.step ?? []) {
    try { process.stdout.write(`[${id},${flights.get(id)?.step(JSON.stringify(sensors)) ?? "null"}]\n`); } catch (error) { say([id, null, words(error)]); }
  }
}

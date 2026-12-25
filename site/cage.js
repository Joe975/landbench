// Where a model's code runs in a visitor's browser. It flies the whole landing in here, with a copy of the sim, and only its commands come out.
// The page then flies those commands with its own sim, so the code cannot touch the result, and nothing it says is shown.
// The frame has no origin of its own: none of the site's cookies or storage, and no way into the page. Its policy allows no network.
// The code sits in a worker inside it, so code that hangs does not hang the page, and taking the frame away ends it.
export const SANDBOX = "allow-scripts";
export const POLICY = "default-src 'none'; script-src 'unsafe-inline' blob:; worker-src blob:";

/** The same world as bin/guest.js gives it: no clock, and chance that is the same every time. Commands leave a few seconds of flight at a time. */
const WORKER = `(() => {
let seed = 1;
Math.random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 4294967296; };
for (const name of ["Date", "WebAssembly", "SharedArrayBuffer", "Atomics"]) delete globalThis[name];
for (const name of ["log", "info", "warn", "error", "debug"]) console[name] = () => {};
const { parse, stringify } = JSON;
const words = (error) => { try { return String(error?.message ?? error).slice(0, 200); } catch { return "An error that cannot be read"; } };
onmessage = async ({ data: { sim, code, brief, trial }, ports: [port] }) => {
  onmessage = null;
  const send = port.postMessage.bind(port), { Flight } = await import(sim), flight = new Flight(parse(trial));
  let controller = null, said = [];
  try { const { Controller } = await import(code); controller = new Controller(parse(brief)); send("[{}]"); } catch (error) { send(stringify([{ error: words(error) }])); }
  while (!flight.over) {
    const sensors = stringify(flight.sense());
    let answer;
    try { answer = { command: parse(stringify(controller?.step(parse(sensors))) ?? "null") }; } catch (error) { answer = { error: words(error) }; }
    flight.command(answer.command, answer.error);
    if (said.push(answer) === 100) { send(stringify(said)); said = []; }
  }
  send(stringify(said));
};
})();`;
const FRAME = `<!DOCTYPE html><meta http-equiv="Content-Security-Policy" content="${POLICY}"><script>
onmessage = ({ data: { worker, files, code, brief, trial }, ports }) => {
  onmessage = null; // Not a module worker: Chromium does not start one from a frame with no origin.
  const url = (text) => URL.createObjectURL(new Blob([text], { type: "text/javascript" })), made = {};
  const link = (name) => (made[name] ??= url(files[name].replace(/"\\.\\/([a-z]+)\\.js"/g, (_, other) => '"' + link(other) + '"')));
  new Worker(url(worker)).postMessage({ sim: link("fly"), code: url(code), brief, trial }, ports);
};</script>`;

/** Every file of the sim, by name, from the one that flies. `read` gives the text of a file. */
export async function parts(read, name = "fly", files = {}) {
  files[name] = "";
  files[name] = await read(name);
  for (const [, other] of files[name].matchAll(/"\.\/([a-z]+)\.js"/g)) if (!(other in files)) await parts(read, other, files);
  return files;
}

/** Put code in a frame of its own, to fly one trial. `start` and `ask` give its next answer, or null when none comes in time. */
export async function cage(code, files, trial, { patience = 5000, signal } = {}) {
  const frame = document.createElement("iframe"), { port1: port, port2 } = new MessageChannel(), waiting = [];
  frame.setAttribute("sandbox", SANDBOX); frame.hidden = true; frame.srcdoc = FRAME;
  await new Promise((ok) => { frame.onload = ok; document.body.append(frame); });
  let wake = () => {};
  port.onmessage = ({ data }) => { try { waiting.push(...JSON.parse(data)); } catch { /* Nonsense is no answer. */ } wake(); };
  const close = () => { frame.remove(); port.close(); wake(); };
  signal?.addEventListener("abort", close);
  const next = async () => {
    if (!waiting.length) await new Promise((ok) => { const timer = setTimeout(ok, patience); wake = () => { clearTimeout(timer); ok(); }; });
    const answer = waiting.shift();
    return answer ? { command: answer.command, error: typeof answer.error === "string" ? answer.error : undefined } : null;
  };
  return { close, ask: next, start: (brief) => { frame.contentWindow.postMessage({ worker: WORKER, files, code, brief: JSON.stringify(brief), trial: JSON.stringify(trial) }, "*", [port2]); return next(); } };
}

/** Fly a landing with whoever answers. Code that stops answering is not asked again. */
export async function pilot(flight, brief, { start, ask }, signal) {
  const SILENT = "The code stopped answering", begun = await start(brief);
  let quiet = !begun;
  if (begun?.error) flight.blame(begun.error);
  while (!flight.over && !signal?.aborted) {
    const sensors = flight.sense(), answer = quiet ? null : await ask(sensors);
    if (!answer) quiet = true;
    flight.command(answer?.command, answer ? answer.error : SILENT);
  }
  return flight.result();
}

import { flown } from "./live.js";
import { desk, cluster } from "./desk.js";
const $ = (id) => document.getElementById(id), esc = (s) => String(s).replace(/[&<>"']/g, (c) => `&#${c.charCodeAt(0)};`);
const still = matchMedia("(prefers-reduced-motion:reduce)").matches;
const TAU = Math.PI * 2, on = (r, a, x = 60, y = 60) => [x + r * Math.sin(a), y - r * Math.cos(a)].map((v) => v.toFixed(2)).join(",");
// The webcast's dial: a gauge open at the bottom.
const gauge = (r) => `M${on(r, -2.1)}A${r},${r} 0 1 1 ${on(r, 2.1)}`;
const dial = (inside, name) => `<svg class="dial" viewBox="0 0 120 120" ${name}><circle cx="60" cy="60" r="55" fill="#0a1214" fill-opacity=".62"/><path d="${gauge(53)}" fill="none" stroke="#fff" stroke-opacity=".3" stroke-width="4"/><path class="g" d="${gauge(53)}" fill="none" stroke="#fff" stroke-width="4" pathLength="100" stroke-dasharray="0 200"/>${inside}</svg>`;
const names = (l) => { const n = l.map((e) => e + 1).sort((a, b) => a - b); return n.length < 2 ? n.join("") : n.slice(0, -1).join(", ") + " and " + n.at(-1); };
const avg = (e, of) => e.runs.reduce((sum, r) => sum + of(r), 0) / e.runs.length, caught = (e) => avg(e, (r) => r.caught);
const NAMES = { engine_out: (l) => `Engine${l.length > 1 ? "s" : ""} ${names(l)} out`, no_light: (l) => `Engine ${l.map((e) => e + 1).join(" and ")} will not light`, wind: (l) => `Gust, ${Math.round(l[0] * 3.6)} km/h`, tower_abort: () => "Tower abort", gimbal_stick: () => "Steering sticks", weak_engines: () => "Weak engines", ignition: () => "Ignition" };

const START = (D) => {
  const title = Object.fromEntries(D.scenarios.map((s) => [s.id, s.title])), name = Object.fromEntries(D.entries.map((e) => [e.id, e.name]));
  const models = D.entries.slice().sort((a, b) => b.score - a.score || caught(b) - caught(a));
  /** Who to show beside a model: the leader, or for the leader the runner-up. */
  const rival = (id) => (models.find((e) => e.id !== id) ?? models[0]).id;

  // 1. The broadcast
  let now = 0, playing = !still, rate = 1, before = 0, R = null, long = 0;
  const feeds = [models[0].id, rival(models[0].id)].map((id, i) => ({ id, box: $("f" + i), pod: $("p" + i) }));
  /** What happens in a flight, for the timeline and the captions. Things that happen together share a line. */
  const story = (f) => { const by = new Map(); for (const [t, e, v] of f.log) { const k = t + e; by.has(k) ? by.get(k).l.push(v) : by.set(k, { t, e, l: [v] }); }
    return [...by.values()].map(({ t, e, l }) => ({ t, text: NAMES[e]?.(l) ?? e, bad: e !== "ignition" })).concat({ t: (f.rows.length - 1) * 0.25, text: { caught: "Caught", down: "Down", lost: "Lost", struck: f.reason.startsWith("Hit") ? "Impact" : "Missed" }[f.outcome], end: true }); };
  const load = () => {
    for (const f of feeds) {
      f.flight = R.flights[f.id]; f.story = story(f.flight); f.box.querySelector("select").value = f.id;
      const dots = cluster(R.stage).map((c) => `<circle class="e" cx="${c.x.toFixed(1)}" cy="${c.y.toFixed(1)}" r="${c.r}"/>`).join("");
      const read = (label, unit) => `<text x="60" y="38" class="u">${label}</text><text class="n" x="60" y="70"></text><text x="60" y="88" class="u">${unit}</text>`;
      f.pod.innerHTML = [dial(dots, 'role="img" aria-label="Engines lit"'), dial(read("Speed", "km/h"), ""), dial(read("Altitude", "m"), "")].join("");
      f.dials = [...f.pod.children].map((d) => ({ g: d.querySelector(".g"), n: d.querySelector(".n"), e: [...d.querySelectorAll(".e")] }));
      f.top = { thrust: R.stage === "booster" ? 33 : 7.5 };
    }
    long = Math.max(...feeds.map((f) => (f.flight.rows.length - 1) * 0.25)) + 4; $("time").max = long; now = Math.min(now, long);
    $("d-out").innerHTML = feeds.map((f) => `<b>${esc(name[f.id])}:</b> ${esc(f.flight.reason.charAt(0).toLowerCase() + f.flight.reason.slice(1).split(/[:,]/)[0])}, ${f.flight.points} points`).join("<br>");
    $("sub").textContent = `${R.own ? "Your own landing" : title[R.scenario]}, ${R.stage}`; panel.lit(feeds[0].flight.log.find((l) => l[1] === "ignition")?.[2]);
    $("what").textContent = (R.own ? "Flown just now in your browser, by the code each model was scored on. " : "") + `Wind ${Math.round(R.wind.speed * 3.6)} km/h, fuel ${Math.round(R.fuel * 100)}% of normal. The code is not told what will go wrong.`;
  };
  const set = (d, share, text) => { d.g.setAttribute("stroke-dasharray", `${clamp(share, 0, 1) * 100} 200`); if (d.n) d.n.textContent = text; };
  let half = 330; const RAD = 760, LANE = [26, 52], arcAt = (lane, dx) => { const r = RAD - (LANE[lane] - LANE[0]), a = dx / r; return [r * Math.sin(a), LANE[0] + RAD - r * Math.cos(a), a]; };
  const line = (lane, a, b, style) => { const r = RAD - (LANE[lane] - LANE[0]), [x0, y0] = arcAt(lane, a), [x1, y1] = arcAt(lane, b); return b > a ? `<path d="M${x0},${y0}A${r},${r} 0 0 1 ${x1},${y1}" fill="none" stroke="#fff" ${style}/>` : ""; };
  const draw = () => {
    const front = R.events.some((e) => e.do === "tower_abort"), PX = clamp(half / 19, 9, 17), wideNow = $("arc").clientWidth / 2; if (wideNow && Math.abs(wideNow - half) > 1) { half = wideNow; $("arc").setAttribute("viewBox", `${-half} 0 ${half * 2} 84`); }
    $("time").value = now; const w = Math.floor(now), hh = [0, Math.floor(w / 60), w % 60].map((v) => String(v).padStart(2, "0")).join(":");
    if ($("clock").dataset.t !== hh) { $("clock").dataset.t = hh; $("clock").lastElementChild.innerHTML = [...hh].map((c) => `<i${c === ":" ? ' class="s"' : ""}>${c}</i>`).join(""); }
    let arc = ""; const ride = [0, 0];
    feeds.forEach((f, lane) => {
      const t = paint(f.box.querySelector("canvas"), f.flight, R.stage, front, now); if (!t) return;
      const [E, S, A] = f.dials, dead = new Set(f.flight.log.filter(([at, e]) => (e === "engine_out" || e === "no_light") && now >= at).map((l) => l[2]));
      E.e.forEach((c, k) => { const lit = (t.mask >> k) & 1 && !dead.has(k); c.setAttribute("fill", lit ? "#fff" : dead.has(k) ? "none" : "#5d6b6e"); c.setAttribute("stroke", dead.has(k) ? "#ff7a45" : "none"); c.setAttribute("stroke-width", dead.has(k) ? 2.4 : 0); });
      set(E, t.thrust / f.top.thrust); set(S, t.speed / (R.stage === "booster" ? 1250 : 420), Math.round(t.speed)); set(A, t.height / (R.stage === "booster" ? 2600 : 1500), Math.round(t.height)); ride[lane] = t.height;
      const said = f.story.filter((s) => !s.end && s.bad && now >= s.t && now < s.t + 3.5).at(-1), call = f.box.querySelector(".call");
      const text = t.done ? `${esc(f.flight.outcome === "caught" ? "Caught" : f.flight.reason.split(/[:,]/)[0])}<small>${f.flight.points} point${f.flight.points === 1 ? "" : "s"}</small>` : said ? esc(said.text) : "";
      if (text && call.dataset.x !== text) { call.dataset.x = text; call.innerHTML = text; } call.classList.toggle("on", !!text);
      const begin = -now * PX, end = (f.story.at(-1).t - now) * PX;
      arc += line(lane, -half, half, 'stroke-opacity=".22" stroke-width="1.5"') + line(lane, Math.max(begin, -half), Math.min(0, end), `stroke-width="${lane ? 1.8 : 2.6}"`);
      let taken = -999;
      for (const s of f.story) {
        const dx = (s.t - now) * PX; if (Math.abs(dx) > half - 5) continue;
        const [x, y, a] = arcAt(lane, dx), past = s.t <= now, wide = s.text.length * 7.2, fade = clamp((half - 12 - Math.abs(dx)) / 40, 0, 1), clear = dx - wide / 2 > taken + 6;
        arc += `<g transform="translate(${x.toFixed(1)},${y.toFixed(1)}) rotate(${(a * 57.3).toFixed(2)})" opacity="${fade.toFixed(2)}"><circle r="5.5" fill="#0a1214" stroke="#fff" stroke-opacity="${past ? 1 : 0.6}" stroke-width="1.6"/>${past ? '<circle r="1.8" fill="#fff"/>' : ""}${clear ? `<text y="${lane ? 20 : -11}" fill-opacity="${past ? 0.62 : 1}">${esc(s.text)}</text>` : ""}</g>`;
        if (clear) taken = dx + wide / 2;
      }
      if (now * PX > 0 && end > 0) { const [x, y] = arcAt(lane, 0); arc += `<rect x="${x - 1}" y="${y - 6}" width="2" height="12" fill="#fff"/>`; }
    });
    $("arc").innerHTML = arc; panel.ride(ride);
  };
  const label = () => { $("play").textContent = playing ? "Pause" : now >= long ? "Replay" : "Play"; };
  const tick = (t) => { if (!playing) return; now = Math.min(now + (clamp(t - before, 0, 100) / 1000) * rate, long); before = t; draw(); if (now >= long) { playing = false; label(); } else requestAnimationFrame(tick); };
  const go = () => { playing = true; before = performance.now(); label(); requestAnimationFrame(tick); };
  // Whatever is set on the desk is flown at once by the models in both feeds, and shown from three seconds before it matters.
  let flying = null;
  const fly = async (trial, at) => {
    flying?.abort(); const { signal } = (flying = new AbortController()), flights = R.trial === trial ? R.flights : {};
    playing = false; label(); $("d-out").textContent = "Flying it now";
    try { await Promise.all([...new Set(feeds.map((f) => f.id))].filter((id) => !flights[id]).map(async (id) => { const flight = await flown(id, trial, signal); if (!signal.aborted) flights[id] = flight; })); }
    catch (error) { if (!signal.aborted) { console.error(error); $("d-out").textContent = "This browser could not fly it: " + error.message; } return; }
    if (signal.aborted) return;
    R = { own: true, trial, seed: trial.seed, stage: trial.stage, events: trial.events, wind: trial.wind, fuel: trial.fuel, flights }; $("pick").value = "own";
    if (at !== undefined) { const reach = flights[feeds[0].id].rows.findIndex((r) => r[2] - (trial.stage === "booster" ? 63.7 : 89.9) <= (at ?? 1e9)); now = at === null ? 0 : Math.max((reach < 0 ? 0 : reach) * 0.25 - 3, 0); }
    load(); draw(); go();
  };
  const panel = desk(({ stage, events, wind, fuel, at }) => fly({ landbench: 1, name: "Your own landing", stage, seed: R.seed ?? 42, fuel, wind: { speed: wind, from: R.wind.from }, events }, at));
  /** Show the feeds as they are now set. A landing of your own may still have to be flown. */
  const swapped = () => { mark(); if (R.own) fly(R.trial); else { load(); draw(); if (!playing) go(); } };
  for (const f of feeds) { const s = f.box.querySelector("select"); s.innerHTML = models.map((e) => `<option value="${e.id}">${esc(e.name)}</option>`).join(""); s.addEventListener("change", () => { f.id = s.value; swapped(); }); }
  $("pick").innerHTML = D.replays.map((r, i) => `<option value="${i}">${esc(title[r.scenario])}, ${r.stage}</option>`).join("") + '<option value="own" disabled>Your own landing</option>';
  const watch = (i) => { flying?.abort(); $("pick").value = i; R = D.replays[i]; now = 0; panel.set(R); load(); draw(); if (!playing) go(); };
  $("pick").addEventListener("change", (e) => watch(+e.target.value));
  $("play").addEventListener("click", () => { if (playing) { playing = false; label(); return; } if (now >= long) now = 0; go(); });
  $("rate").addEventListener("click", () => { rate = { 1: 2, 2: 4, 4: 1 }[rate]; $("rate").textContent = rate + "x"; });
  $("time").addEventListener("input", (e) => { playing = false; now = +e.target.value; label(); draw(); });
  const first = Math.max(D.replays.findIndex((r) => r.scenario === "engine-out" && r.stage === "booster"), 0);
  $("pick").value = first; R = D.replays[first]; if (still) now = 13; panel.set(R); load(); draw(); label(); if (playing) go();
  addEventListener("resize", () => { draw(); shots(1); });

  // 2. The scoreboard: the engine dial again, with a landing for every engine
  $("head").textContent = `${models[0].name} leads with ${models[0].score.toFixed(0)} of 100`;
  // The leaderboard. Picking a row puts that code in the left feed, against the best of the others.
  $("lead").innerHTML = `<thead><tr><th class="rk"></th><th class="who">Code by</th><th class="pts">Score</th><th class="opt">First try</th><th class="opt">Booster</th><th class="opt">Ship</th><th class="opt">Caught</th><th class="opt">Cost</th><th><span class="sr">Watch</span></th></tr></thead><tbody>${models.map((e, i) => `<tr data-id="${e.id}"><td class="rk">${i + 1}</td><td class="who">${esc(e.name)}<small>Runs: ${e.runs.map((r) => r.score.toFixed(0)).join(", ")}</small></td><td class="pts"><div class="meter"><b>${e.score.toFixed(0)}</b><i style="--v:${e.score}%">${e.runs.map((r) => `<s style="left:${r.score}%"></s>`).join("")}</i></div></td><td class="opt num">${avg(e, (r) => r.first).toFixed(0)}</td><td class="opt num">${e.booster.toFixed(0)}</td><td class="opt num">${e.ship.toFixed(0)}</td><td class="opt num">${caught(e).toFixed(0)}</td><td class="opt num">${avg(e, (r) => r.dollars) ? "$" + avg(e, (r) => r.dollars).toFixed(2) : "Local"}</td><td><button>Watch</button></td></tr>`).join("")}</tbody>`;
  const mark = () => { for (const r of $("lead").querySelectorAll("tr[data-id]")) r.classList.toggle("on", r.dataset.id === feeds[0].id); };
  $("lead").addEventListener("click", (ev) => {
    const id = ev.target.closest("button")?.closest("tr")?.dataset.id; if (!id) return;
    feeds[0].id = id; feeds[1].id = rival(id);
    now = 0; $("replay").scrollIntoView({ behavior: still ? "auto" : "smooth" }); swapped();
  });
  mark(); const local = models.filter((e) => !avg(e, (r) => r.dollars)).map((e) => e.name); if (local.length) $("local").textContent = ` ${new Intl.ListFormat("en-GB").format(local)} ran on one graphics card, compressed to fit it and with less room to think, so the full model${local.length > 1 ? "s" : ""} could score higher.`;
  const dot = (o, r, k, n, w) => { const [x, y] = on(r, (TAU * (k + 0.5)) / n).split(","); return o === "caught" ? `<circle cx="${x}" cy="${y}" r="${w}" fill="#fff"/>` : o === "down" ? `<circle cx="${x}" cy="${y}" r="${w}" fill="#5cc8ff"/>` : `<circle cx="${x}" cy="${y}" r="${w - 0.5}" fill="none" stroke="#ff7a45" stroke-width="1"/>`; };
  const rank = { caught: 0, down: 1, lost: 2, struck: 3 };
  const face = (v, inside) => `<circle cx="60" cy="60" r="55" fill="#152125"/><path d="${gauge(56)}" fill="none" stroke="#fff" stroke-opacity=".22" stroke-width="3.5"/><path d="${gauge(56)}" fill="none" stroke="#fff" stroke-width="3.5" pathLength="100" stroke-dasharray="${v} 200"/>${inside}<text class="score" x="60" y="${inside ? 69 : 72}">${v.toFixed(0)}</text>`;
  $("board").innerHTML = models.map((e) => `<div class="crew"><div class="who"><h3>${esc(e.name)}</h3><svg class="total" viewBox="0 0 120 120" role="img" aria-label="${e.score} out of 100">${face(e.score, "")}</svg><p>${e.runs.reduce((sum, r) => sum + r.caught, 0)} of ${(e.runs.length * 360).toLocaleString("en")} caught</p></div><div class="nine">${D.scenarios.map((s) => {
    const mine = e.ends[s.id].map((l) => l.flatMap((n, k) => Array(n).fill(Object.keys(rank)[k]))), v = (e.cells[s.id][0] + e.cells[s.id][1]) / 2;
    const tip = `${title[s.id]}: booster ${e.cells[s.id][0].toFixed(0)}, ship ${e.cells[s.id][1].toFixed(0)}`;
    return `<figure data-tip="${esc(tip)}"><svg viewBox="0 0 120 120" role="img" aria-label="${esc(tip)}">${face(v, mine[0].map((p, k) => dot(p, 46.5, k, mine[0].length, 2.1)).join("") + mine[1].map((p, k) => dot(p, 37, k, mine[1].length, 1.7)).join(""))}</svg><figcaption>${esc(s.title)}</figcaption></figure>`; }).join("")}</div></div>`).join("");
  $("tab").innerHTML = `<thead><tr><th>Model</th><th>Score</th>${D.scenarios.map((s) => `<th>${esc(s.title)}</th>`).join("")}</tr></thead><tbody>${models.map((e) => `<tr><td>${esc(e.name)}</td><td>${e.score.toFixed(1)}</td>${D.scenarios.map((s) => `<td>${e.cells[s.id].map((v) => v.toFixed(0)).join(" / ")}</td>`).join("")}</tr>`).join("")}</tbody><caption style="caption-side:bottom;text-align:left;padding-top:8px;color:var(--dim)">Booster / ship</caption>`;
  const spare = (v) => (v ? `<td class="fuel"><b>${v.left.toFixed(0)} t</b><i style="--v:${(100 * v.left) / v.start}%"></i></td><td>${v.hover.toFixed(0)} s</td>` : '<td colspan="2">No catches</td>');
  const full = (stage) => Math.round(Math.max(...models.map((e) => e.spare[stage]?.start ?? 0)));
  $("spare").innerHTML = `<h3>Fuel left, and time spent hovering</h3><p class="lead">For a typical catch that began with normal fuel: about ${full("booster")} t for the booster and ${full("ship")} t for the ship. Hovering is any time below 5 m/s, so it includes the last moments before the catch. Neither changes the score, unless the fuel runs out.</p><table><thead><tr><th>Model</th><th>Booster fuel left</th><th>Hover</th><th>Ship fuel left</th><th>Hover</th></tr></thead><tbody>${models.map((e) => `<tr><td>${esc(e.name)}</td>${spare(e.spare.booster)}${spare(e.spare.ship)}</tr>`).join("")}</tbody></table>`;
  // Practice: a small chart for each model, all on the same scale.
  const W = 260, H = 130, most = Math.max(...models.flatMap((e) => e.runs.flatMap((r) => r.turns.map((q) => q.turn))), 1), x = (n) => 34 + (n * (W - 48)) / most, y = (v) => H - 26 - (v * (H - 40)) / 100;
  $("practice").innerHTML = `<h3>What practice did</h3><p class="lead">Points on the three trials each model was told about, after each round, with a line for each run. The filled dot is the version that was scored. A missing dot means the reply held no code. Practice stops at 100.</p><div class="runs">${models.map((e) => {
    const lines = e.runs.map((r, i) => ({ i, r, ok: r.turns.filter((q) => q.practice !== null) })).sort((a, b) => (a.i === e.middle) - (b.i === e.middle)), best = ({ r, ok }) => ok.find((q) => q.turn === r.scored_turn);
    return `<figure><figcaption>${esc(e.name)}<b>${(lines.reduce((sum, l) => sum + best(l).practice, 0) / lines.length).toFixed(0)}</b></figcaption><svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(e.name)}, practice: ${lines.map((l) => l.ok.map((q) => q.practice.toFixed(0)).join(", ")).join("; ")}">${[0, 50, 100].map((v) => `<line x1="34" x2="${W - 14}" y1="${y(v)}" y2="${y(v)}" stroke="#fff" stroke-opacity=".18"/><text x="27" y="${y(v) + 4}" text-anchor="end">${v}</text>`).join("")}${lines.map((l) => { const ink = l.i === e.middle ? "#fff" : "#8fa3a8";
      return `<polyline fill="none" stroke="${ink}" stroke-width="${l.i === e.middle ? 2 : 1.4}" points="${l.ok.map((q) => x(q.turn) + "," + y(q.practice)).join(" ")}"/>${l.ok.map((q) => `<circle data-tip="Scored ${l.r.score.toFixed(0)}. ${q.turn ? "Round " + q.turn : "First reply"}: ${q.practice.toFixed(1)}" cx="${x(q.turn)}" cy="${y(q.practice)}" r="${q === best(l) ? 5 : 3}" fill="${q === best(l) ? ink : "#0a1113"}" stroke="${ink}" stroke-width="1.6"/>`).join("")}`; }).join("")}<text x="${x(0)}" y="${H - 6}" text-anchor="middle">First</text><text x="${x(most)}" y="${H - 6}" text-anchor="middle">${most}</text></svg></figure>`; }).join("")}</div>`;

  // 3. The long exposure
  let stage = 1, find = [], run = 0; const word = { caught: "Caught", down: "Set down on open ground", lost: "Lost on open ground", struck: "Hit something, or missed the arms" };
  $("scn").innerHTML = '<option value="">All nine scenarios</option>' + D.scenarios.map((s) => `<option value="${s.id}">${esc(s.title)}</option>`).join("");
  $("shots").innerHTML = models.map((e) => `<div class="shot"><div><h3>${esc(e.name)}</h3><p></p></div><canvas role="img"></canvas></div>`).join("");
  const boxes = [...$("shots").children];
  const shots = (part) => models.forEach((e, i) => { const l = e.paths.filter((p) => p.b === stage && (!$("scn").value || p.s === $("scn").value)).sort((a, b) => rank[b.o] - rank[a.o]), n = l.filter((p) => p.o === "caught").length;
    find[i] = expose(boxes[i].querySelector("canvas"), l, part); boxes[i].querySelector("p").innerHTML = `${n} <small>of ${l.length} caught</small>`; boxes[i].querySelector("canvas").setAttribute("aria-label", `${n} of ${l.length} caught`); });
  const trace = () => { const mine = ++run, from = performance.now(); if (still) return shots(1); const step = (t) => { if (mine !== run) return; const k = clamp((t - from) / 1500, 0.02, 1); shots(k); if (k < 1) requestAnimationFrame(step); }; requestAnimationFrame(step); };
  $("stages").addEventListener("click", (ev) => { const b = ev.target.dataset.b; if (!b) return; stage = +b; for (const q of $("stages").children) q.setAttribute("aria-pressed", q.dataset.b === b); trace(); });
  $("scn").addEventListener("change", trace); shots(1);
  new IntersectionObserver((l, o) => { if (l[0].isIntersecting) { o.disconnect(); trace(); } }, { threshold: 0.25 }).observe($("shots"));
  document.addEventListener("pointermove", (ev) => {
    let t = ev.target.closest?.("[data-tip]")?.dataset.tip; const i = boxes.findIndex((b) => b.contains(ev.target));
    if (i >= 0) { const r = boxes[i].querySelector("canvas").getBoundingClientRect(), p = find[i]?.(ev.clientX - r.left, ev.clientY - r.top); if (p) t = `${title[p.s]}: ${word[p.o]}, ${p.z} points`; }
    const b = $("tip"); b.style.display = t ? "block" : "none"; if (t) { b.textContent = t; b.style.left = Math.min(ev.clientX + 14, innerWidth - 260) + "px"; b.style.top = Math.min(ev.clientY + 16, innerHeight - 60) + "px"; }
  });
  document.fonts?.ready.then(() => draw());
};
fetch("data.json").then((r) => r.json()).then(START).catch((e) => { $("head").textContent = "The results did not load: " + e.message; console.error(e); });

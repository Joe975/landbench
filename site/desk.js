// The fault desk: tap engines on the cluster, and set them against a timeline that runs down to the catch.
import { CRAFT } from "./live.js";
const $ = (id) => document.getElementById(id);
const TOP = { booster: 2400, ship: 1330 }, TICKS = [0, 10, 30, 100, 300, 1000, 2000], EXTRA = [["gust", "Gust"], ["stick", "Steering sticks"], ["abort", "Tower abort"]];
/** The last hundred metres get half the height: that is where it is won or lost. */
const share = (h, top) => Math.log(1 + h / 15) / Math.log(1 + top / 15), height = (s, top) => 15 * (Math.exp(s * Math.log(1 + top / 15)) - 1);
/** Where each engine sits, seen from below, from the sim's own numbers. */
export const cluster = (stage) => { const { engines } = CRAFT[stage], big = stage === "ship"; return engines.map(([x, z]) => ({ x: 60 + x * (big ? 18 : 12.4), y: 60 + z * (big ? 18 : 12.4), r: big ? 11.5 : 5.6 })); };
const list = (n) => n.length < 2 ? n.join("") : n.slice(0, -1).join(", ") + " and " + n.at(-1);

export function desk(changed) {
  let stage = "booster", moments = [], picked = null, lights = 950;
  const moment = (h, engines = [], more = {}) => ({ h, engines: new Set(engines), ...more });
  const dead = (m) => new Set(moments.filter((q) => q.h >= m.h).flatMap((q) => [...q.engines]));
  const words = (m) => { const n = [...m.engines].sort((a, b) => a - b).map((e) => e + 1), out = []; if (n.length) out.push(`Engine${n.length > 1 ? "s" : ""} ${list(n)} ${m.h > lights ? "will not light" : n.length > 1 ? "die" : "dies"}`); for (const [k, w] of EXTRA) if (m[k]) out.push(w); return out.join(", ") || "Nothing yet"; };
  const picture = (gone, now) => cluster(stage).map((c, i) => `<circle cx="${c.x.toFixed(1)}" cy="${c.y.toFixed(1)}" r="${c.r}" ${now.has(i) ? 'fill="#ff7a45"' : gone.has(i) ? 'fill="none" stroke="#ff7a45" stroke-width="2.4"' : 'fill="#fff"'}/>`).join("");
  const show = () => {
    for (const b of $("d-stage").children) b.setAttribute("aria-pressed", b.dataset.s === stage);
    const m = picked, gone = m ? dead(m) : new Set();
    $("d-title").textContent = m ? `${Math.round(m.h)} m above the arms` : "No moment picked";
    $("d-help").textContent = m ? "Tap an engine to make it die here." : "Tap the timeline to add a moment.";
    $("d-cluster").innerHTML = `<circle cx="60" cy="60" r="55" fill="#0a1214"/><circle cx="60" cy="60" r="53" fill="none" stroke="#fff" stroke-opacity=".3" stroke-width="3"/>${picture(gone, m?.engines ?? new Set())}` + (m ? cluster(stage).map((c, i) => { const was = gone.has(i) && !m.engines.has(i); return `<circle class="hit" data-e="${i}" cx="${c.x.toFixed(1)}" cy="${c.y.toFixed(1)}" r="${Math.max(c.r + 1.6, 7.4)}" ${was ? "" : 'role="button" tabindex="0"'} aria-pressed="${m.engines.has(i)}" aria-label="Engine ${i + 1}${was ? ", already dead" : ""}"/>`; }).join("") : "");
    for (const b of $("d-more").children) { b.disabled = !m; if (b.dataset.k) b.setAttribute("aria-pressed", !!m?.[b.dataset.k]); }
    line();
  };
  const line = () => {
    const box = $("d-line"), H = box.clientHeight, top = TOP[stage], y = (h) => 14 + (1 - share(Math.min(h, top), top)) * (H - 34);
    let at = moments.slice().sort((a, b) => b.h - a.h).map((m) => ({ m, y: y(m.h), at: y(m.h) }));
    // Push neighbours apart, then back up from the bottom.
    for (let i = 1; i < at.length; i++) at[i].at = Math.max(at[i].at, at[i - 1].at + 60);
    for (let i = at.length - 1, floor = H - 26; i >= 0; i--, floor -= 60) at[i].at = Math.max(Math.min(at[i].at, floor), 26);
    $("d-rail").innerHTML = `<svg width="100%" height="${H}" aria-hidden="true"><line x1="66" x2="66" y1="${y(top)}" y2="${y(0)}" stroke="#fff" stroke-opacity=".3" stroke-width="2"/><line x1="66" x2="66" y1="${y(lights)}" y2="${y(0)}" stroke="#fff" stroke-width="3"/>${TICKS.filter((t) => t < top).map((t) => `<line x1="60" x2="72" y1="${y(t)}" y2="${y(t)}" stroke="#fff" stroke-opacity=".6"/><text x="50" y="${y(t) + 4.5}" text-anchor="end">${t ? t.toLocaleString("en") + " m" : "Catch"}</text>`).join("")}<circle cx="66" cy="${y(lights)}" r="4.5" fill="#0a1113" stroke="#fff" stroke-width="2"/>${at.some((a) => Math.abs(a.at - y(lights)) < 44) ? "" : `<text x="100" y="${y(lights) + 4.5}" class="soft">Engines light</text>`}${at.map((a) => `<path d="M66,${a.y}C84,${a.y} 80,${a.at} 98,${a.at}" fill="none" stroke="#ff7a45" stroke-width="2"/><circle cx="66" cy="${a.y}" r="${a.m === picked ? 7 : 5}" fill="#ff7a45" stroke="#0a1113" stroke-width="2"/>`).join("")}</svg><i class="ride" id="d-a"></i><i class="ride" id="d-b"></i>`;
    const keep = $("d-chips"), have = new Map([...keep.children].map((c) => [c.m, c]));
    for (const { m, at: where } of at) {
      let c = have.get(m); have.delete(m);
      if (!c) { c = document.createElement("div"); c.m = m; c.className = "chip"; c.tabIndex = 0; c.setAttribute("role", "slider"); c.setAttribute("aria-orientation", "vertical"); c.setAttribute("aria-valuemin", 0); keep.append(c); }
      c.setAttribute("aria-valuemax", top); c.setAttribute("aria-valuenow", Math.round(m.h)); c.setAttribute("aria-valuetext", `${Math.round(m.h)} metres above the arms`); c.setAttribute("aria-label", words(m)); c.classList.toggle("on", m === picked); c.style.top = where + "px";
      c.innerHTML = `<svg viewBox="0 0 120 120" aria-hidden="true"><circle cx="60" cy="60" r="55" fill="#0a1214"/>${picture(dead(m), m.engines)}</svg><span><b>${Math.round(m.h)} m</b>${words(m)}</span>`;
    }
    for (const c of have.values()) c.remove();
    line.y = y;
  };
  const events = () => moments.flatMap((m) => { const when = { above_arms: Math.round(m.h * 10) / 10 }; return [...m.engines].map((engine) => ({ when, do: "engine_out", engine })).concat(m.gust ? [{ when, do: "wind", over: 1, seconds: 5, ...(typeof m.gust === "object" ? m.gust : { speed: 28, from: 210 }) }] : [], m.stick ? [{ when, do: "gimbal_stick", seconds: 1.5 }] : [], m.abort ? [{ when, do: "tower_abort" }] : []); });
  const say = () => { show(); changed({ stage, events: events(), wind: +$("d-wind").value / 3.6, fuel: +$("d-fuel").value / 100, at: picked?.h ?? null }); };
  const reads = () => { $("d-wind-n").textContent = $("d-wind").value + " km/h"; $("d-fuel-n").textContent = $("d-fuel").value + "%"; };

  $("d-more").innerHTML = EXTRA.map(([k, w]) => `<button data-k="${k}">${w}</button>`).join("") + '<button data-x="1">Remove</button>';
  $("d-stage").addEventListener("click", (e) => { const s = e.target.dataset.s; if (!s || s === stage) return; stage = s; for (const m of moments) { m.h = Math.min(m.h, TOP[s]); for (const n of [...m.engines]) if (n >= CRAFT[s].engines.length) m.engines.delete(n); } say(); });
  const tap = (el) => { const n = el?.dataset?.e; if (n === undefined || !picked || el.getAttribute("role") !== "button") return; picked.engines.has(+n) ? picked.engines.delete(+n) : picked.engines.add(+n); say(); $("d-cluster").querySelector(`[data-e="${n}"]`)?.focus({ focusVisible: false }); };
  $("d-cluster").addEventListener("click", (e) => tap(e.target));
  $("d-cluster").addEventListener("keydown", (e) => { if (e.key === "Enter" || e.key === " ") { e.preventDefault(); tap(e.target); } });
  $("d-more").addEventListener("click", (e) => { const { k, x } = e.target.dataset; if (!picked) return; if (x) { moments = moments.filter((m) => m !== picked); picked = moments[0] ?? null; } else if (k) picked[k] = !picked[k]; else return; say(); });
  for (const id of ["d-wind", "d-fuel"]) { $(id).addEventListener("input", reads); $(id).addEventListener("change", say); }
  // Drag a moment, or tap the rail to add one.
  const box = $("d-line"), read = (e) => { const H = box.clientHeight, y = e.clientY - box.getBoundingClientRect().top; return height(Math.min(Math.max(1 - (y - 14) / (H - 34), 0), 1), TOP[stage]); };
  let held = null;
  box.addEventListener("pointerdown", (e) => { const c = e.target.closest(".chip"); if (c) { held = { m: c.m, y: e.clientY, off: line.y(c.m.h) + box.getBoundingClientRect().top - e.clientY, moved: false }; picked = c.m; c.setPointerCapture(e.pointerId); show(); return; }
    if (moments.length >= 6) return; const m = moment(read(e)); moments.push(m); picked = m; show(); });
  box.addEventListener("pointermove", (e) => { if (!held) return; if (Math.abs(e.clientY - held.y) > 3) held.moved = true; if (held.moved) { held.m.h = read({ clientY: e.clientY + held.off }); show(); } });
  const drop = () => { if (held?.moved) say(); held = null; }; box.addEventListener("pointerup", drop); box.addEventListener("pointercancel", drop);
  box.addEventListener("keydown", (e) => { const c = e.target.closest(".chip"); if (!c) return; const d = { ArrowUp: 1, ArrowDown: -1 }[e.key]; if (d) { e.preventDefault(); picked = c.m; c.m.h = height(Math.min(Math.max(share(c.m.h, TOP[stage]) + d * 0.015, 0), 1), TOP[stage]); say(); } else if (e.key === "Delete") { moments = moments.filter((m) => m !== c.m); picked = moments[0] ?? null; say(); } else if (e.key === "Enter" || e.key === " ") { e.preventDefault(); picked = c.m; show(); } });
  new ResizeObserver(line).observe(box);

  return {
    /** Show a landing from the bench on the desk. */
    set(r) { stage = r.stage; const by = new Map(); for (const e of r.events) { const h = e.when.above_arms; if (!by.has(h)) by.set(h, moment(h)); const m = by.get(h); if (e.do === "engine_out") m.engines.add(e.engine); if (e.do === "wind") m.gust = { speed: e.speed, from: e.from }; if (e.do === "tower_abort") m.abort = true; }
      moments = [...by.values()]; picked = moments[0] ?? null; $("d-wind").value = Math.round(r.wind.speed * 3.6); $("d-fuel").value = Math.round(r.fuel * 100); reads(); show(); },
    lit(h) { if (h && Math.abs(h - lights) > 5) { lights = h; show(); } },
    /** Both stages, riding down the timeline. */
    ride(heights) { if (!line.y) return; ["d-a", "d-b"].forEach((id, i) => { const el = $(id); if (el) el.style.top = line.y(Math.max(heights[i] - CRAFT[stage].catch_height, 0)) + "px"; }); },
  };
}

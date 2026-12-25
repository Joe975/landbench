// What goes wrong in the landing being watched: the engines that die, against a timeline that runs down to the catch.
import { CRAFT } from "./sim/craft.js";
const $ = (id) => document.getElementById(id);
const TOP = { booster: 2400, ship: 1330 }, TICKS = [0, 10, 30, 100, 300, 1000, 2000], EXTRA = [["gust", "Gust"], ["stick", "Steering sticks"], ["abort", "Tower abort"]];
/** The last hundred metres get half the height: that is where it is won or lost. */
const share = (h, top) => Math.log(1 + h / 15) / Math.log(1 + top / 15);
/** Where each engine sits, seen from below, from the sim's own numbers. */
export const cluster = (stage) => { const { engines } = CRAFT[stage], big = stage === "ship"; return engines.map(([x, z]) => ({ x: 60 + x * (big ? 18 : 12.4), y: 60 + z * (big ? 18 : 12.4), r: big ? 11.5 : 5.6 })); };
const list = (n) => n.length < 2 ? n.join("") : n.slice(0, -1).join(", ") + " and " + n.at(-1);

/** `other` is told which stage was picked. */
export function desk(other) {
  let stage = "booster", moments = [], picked = null, lights = 950;
  const dead = (m) => new Set(moments.filter((q) => q.h >= m.h).flatMap((q) => [...q.engines]));
  const words = (m) => { const n = [...m.engines].sort((a, b) => a - b).map((e) => e + 1), out = []; if (n.length) out.push(`Engine${n.length > 1 ? "s" : ""} ${list(n)} ${n.length > 1 ? "die" : "dies"}`); for (const [k, w] of EXTRA) if (m[k]) out.push(w); return out.join(", "); };
  const picture = (gone, now) => cluster(stage).map((c, i) => `<circle cx="${c.x.toFixed(1)}" cy="${c.y.toFixed(1)}" r="${c.r}" ${now.has(i) ? 'fill="#ff7a45"' : gone.has(i) ? 'fill="none" stroke="#ff7a45" stroke-width="2.4"' : 'fill="#fff"'}/>`).join("");
  const show = () => {
    for (const b of $("d-stage").children) b.setAttribute("aria-pressed", b.dataset.s === stage);
    const m = picked;
    $("d-title").textContent = m ? `${Math.round(m.h)} m above the arms` : "Nothing breaks";
    $("d-help").textContent = m ? words(m) : "Every engine works all the way down.";
    $("d-cluster").innerHTML = `<circle cx="60" cy="60" r="55" fill="#0a1214"/><circle cx="60" cy="60" r="53" fill="none" stroke="#fff" stroke-opacity=".3" stroke-width="3"/>${picture(m ? dead(m) : new Set(), m?.engines ?? new Set())}`;
    line();
  };
  const line = () => {
    const box = $("d-line"), H = box.clientHeight, top = TOP[stage], y = (h) => 14 + (1 - share(Math.min(h, top), top)) * (H - 34);
    const at = moments.map((m) => ({ m, y: y(m.h), at: y(m.h) }));
    // Push neighbours apart, then back up from the bottom.
    for (let i = 1; i < at.length; i++) at[i].at = Math.max(at[i].at, at[i - 1].at + 60);
    for (let i = at.length - 1, floor = H - 26; i >= 0; i--, floor -= 60) at[i].at = Math.max(Math.min(at[i].at, floor), 26);
    $("d-rail").innerHTML = `<svg width="100%" height="${H}" aria-hidden="true"><line x1="66" x2="66" y1="${y(top)}" y2="${y(0)}" stroke="#fff" stroke-opacity=".3" stroke-width="2"/><line x1="66" x2="66" y1="${y(lights)}" y2="${y(0)}" stroke="#fff" stroke-width="3"/>${TICKS.filter((t) => t < top).map((t) => `<line x1="60" x2="72" y1="${y(t)}" y2="${y(t)}" stroke="#fff" stroke-opacity=".6"/><text x="50" y="${y(t) + 4.5}" text-anchor="end">${t ? t.toLocaleString("en") + " m" : "Catch"}</text>`).join("")}<circle cx="66" cy="${y(lights)}" r="4.5" fill="#0a1113" stroke="#fff" stroke-width="2"/>${at.some((a) => Math.abs(a.at - y(lights)) < 44) ? "" : `<text x="100" y="${y(lights) + 4.5}" class="soft">Engines light</text>`}${at.map((a) => `<path d="M66,${a.y}C84,${a.y} 80,${a.at} 98,${a.at}" fill="none" stroke="#ff7a45" stroke-width="2"/><circle cx="66" cy="${a.y}" r="${a.m === picked ? 7 : 5}" fill="#ff7a45" stroke="#0a1113" stroke-width="2"/>`).join("")}</svg><i class="ride" id="d-a"></i><i class="ride" id="d-b"></i>`;
    $("d-chips").innerHTML = at.map(({ m, at: where }, i) => `<button class="chip${m === picked ? " on" : ""}" data-i="${i}" aria-pressed="${m === picked}" style="top:${where}px"><svg viewBox="0 0 120 120" aria-hidden="true"><circle cx="60" cy="60" r="55" fill="#0a1214"/>${picture(dead(m), m.engines)}</svg><span><b>${Math.round(m.h)} m</b>${words(m)}</span></button>`).join("");
    line.y = y;
  };
  $("d-stage").addEventListener("click", (e) => { const s = e.target.dataset.s; if (s && s !== stage) other(s); });
  $("d-chips").addEventListener("click", (e) => { const i = e.target.closest(".chip")?.dataset.i; if (i === undefined) return; picked = moments[+i]; show(); $("d-chips").children[+i].focus({ focusVisible: false }); });
  new ResizeObserver(line).observe($("d-line"));

  return {
    /** Show a landing. */
    set(r) {
      const by = new Map(); stage = r.stage;
      for (const e of r.events) { const h = e.when.above_arms; if (!by.has(h)) by.set(h, { h, engines: new Set() }); const m = by.get(h); if (e.do === "engine_out") m.engines.add(e.engine); if (e.do === "wind") m.gust = true; if (e.do === "gimbal_stick") m.stick = true; if (e.do === "tower_abort") m.abort = true; }
      moments = [...by.values()].sort((a, b) => b.h - a.h); picked = moments[0] ?? null; $("d-wind").textContent = Math.round(r.wind.speed * 3.6) + " km/h"; $("d-fuel").textContent = Math.round(r.fuel * 100) + "%"; show();
    },
    lit(h) { if (h && Math.abs(h - lights) > 5) { lights = h; show(); } },
    /** Both stages, riding down the timeline. */
    ride(heights) { if (!line.y) return; ["d-a", "d-b"].forEach((id, i) => { const el = $(id); if (el) el.style.top = line.y(Math.max(heights[i] - CRAFT[stage].catch_height, 0)) + "px"; }); },
  };
}

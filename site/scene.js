// The picture in each feed. Everything is worked out from the time, so the slider can go anywhere.
const TOWER = -23, ARMS = 128, HULL = 4.5;
const mix = (a, b, k) => a + (b - a) * k, clamp = (v, a, b) => Math.min(Math.max(v, a), b);
const hash = (n) => { const s = Math.sin(n * 127.1 + 11.7) * 43758.5453; return s - Math.floor(s); };
const rgb = (a, b, k) => `rgb(${a.map((v, i) => Math.round(mix(v, b[i], k))).join(",")})`;

/** A soft round blob, made once for each colour. */
const blobs = {};
function blob(colour) {
  if (blobs[colour]) return blobs[colour];
  const c = document.createElement("canvas"); c.width = c.height = 128;
  const g = c.getContext("2d"), f = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  for (const [at, a] of [[0, 1], [0.35, 0.62], [0.7, 0.16], [1, 0]]) f.addColorStop(at, `rgba(${colour},${a})`);
  g.fillStyle = f; g.fillRect(0, 0, 128, 128);
  return (blobs[colour] = c);
}
const puff = (g, colour, x, y, rx, ry, alpha) => { if (alpha <= 0.004) return; g.globalAlpha = alpha; g.drawImage(blob(colour), x - rx, y - ry, rx * 2, ry * 2); g.globalAlpha = 1; };

function backdrop(g, W, H, cam, wide) {
  const high = clamp(cam.y / 2300, 0, 1), base = cam.py(0), sky = g.createLinearGradient(0, Math.min(base - cam.s * 420, 0), 0, Math.max(base, H));
  sky.addColorStop(0, rgb([74, 104, 118], [38, 74, 104], high)); sky.addColorStop(0.62, rgb([128, 150, 156], [84, 122, 142], high)); sky.addColorStop(1, rgb([222, 200, 168], [122, 148, 156], high));
  g.fillStyle = sky; g.fillRect(0, 0, W, H);
  // Low sun over the water.
  puff(g, "255,232,190", W * (wide ? 0.76 : 0.82), base - 18, W * 0.62, H * 0.42, clamp(1 - cam.y / 700, 0, 1) * 0.85);
  // Cloud, so that the fall can be seen.
  for (let k = 0; k < 74; k++) {
    const y = 235 + k * 36, sy = cam.py(y), far = 0.45 + hash(k) * 0.75;
    if (sy < -130 || sy > H + 130) continue;
    const x = W / 2 + ((hash(k + 90) - 0.5) * 420 - cam.x * far) * cam.s, r = (26 + hash(k + 40) * 60) * cam.s;
    puff(g, "236,240,238", x, sy, r * 1.9, r * 0.34, 0.2 + hash(k + 7) * 0.26); puff(g, "236,240,238", x + r * 0.5, sy - r * 0.12, r, r * 0.3, 0.22);
  }
  if (base > H + 4) return;
  // Water, flats, and the pad.
  const far = 15 * cam.s, sea = g.createLinearGradient(0, base - far, 0, base);
  sea.addColorStop(0, "#d9d3c0"); sea.addColorStop(1, "#7d8f90"); g.fillStyle = sea; g.fillRect(0, base - far * 0.55, W, far * 0.56);
  const land = g.createLinearGradient(0, base, 0, base + 70 * cam.s); land.addColorStop(0, "#5a5a4a"); land.addColorStop(0.3, "#37392f"); land.addColorStop(1, "#14181a");
  g.fillStyle = land; g.fillRect(0, base, W, H - base);
  for (let k = 0; k < 26; k++) { const x = W / 2 + ((hash(k + 300) - 0.5) * 900 - cam.x) * cam.s, w = (14 + hash(k + 330) * 50) * cam.s; g.fillStyle = k % 3 ? "#4d5140" : "#a8a690"; g.globalAlpha = k % 3 ? 0.9 : 0.35; g.fillRect(x, base + (1 + hash(k + 360) * 22) * cam.s, w, Math.max(1, 0.9 * cam.s)); }
  g.globalAlpha = 1; g.fillStyle = "#8b8d85"; g.fillRect(cam.px(-52), base, 118 * cam.s, 2.4 * cam.s);
}

function tower(g, cam, front, open) {
  const { px, py, s } = cam, C = front ? 0 : TOWER, half = 5, L = px(C - half), R = px(C + half);
  if (R < -80 || L > cam.W + 200) return;
  g.fillStyle = "#1b2426"; g.fillRect(L, py(146), R - L, 146 * s);
  g.strokeStyle = "#5b686a"; g.lineWidth = Math.max(0.9, 0.5 * s); g.beginPath();
  for (let h = 0; h < 144; h += 12) { g.moveTo(L, py(h)); g.lineTo(R, py(h + 12)); g.moveTo(R, py(h)); g.lineTo(L, py(h + 12)); g.moveTo(L, py(h)); g.lineTo(R, py(h)); }
  g.stroke(); g.strokeStyle = "#8c999a"; g.lineWidth = Math.max(1.2, 0.9 * s); g.strokeRect(L, py(146), R - L, 146 * s);
  g.fillStyle = "#6f7c7e"; g.fillRect(px(C) - 0.4 * s, py(158), 0.8 * s, 12 * s);
  if (front) { const o = open ? 17 : 6.4; g.fillStyle = "#39464a"; g.fillRect(px(-o - 2.5), py(ARMS + 1), 2 * (o + 2.5) * s, 2 * s); g.fillStyle = "#9aa7a8"; for (const k of [-1, 1]) g.fillRect(px(k * o) - 1.5 * s, py(ARMS + 3), 3 * s, 6 * s); }
  else arm(g, cam, "#2b373a", 1.4);
}
function arm(g, { px, py, s }, colour, up = 0) {
  const a = px(TOWER + 5), b = px(TOWER + 38), y = py(ARMS + up);
  g.fillStyle = colour; g.beginPath(); g.moveTo(a, y - 3 * s); g.lineTo(b, y - 0.6 * s); g.lineTo(b, y + 1.4 * s); g.lineTo(a, y + 6 * s); g.fill();
  g.strokeStyle = "#8d9b9d"; g.lineWidth = Math.max(0.8, 0.35 * s); g.stroke();
}

function booster(g) {
  const steel = g.createLinearGradient(-HULL, 0, HULL, 0);
  for (const [k, c] of [[0, "#4c5356"], [0.24, "#a7adac"], [0.38, "#f6f2e6"], [0.52, "#b3b6b2"], [0.8, "#6e7678"], [1, "#363d40"]]) steel.addColorStop(k, c);
  g.fillStyle = "#15191b"; g.fillRect(-4.3, 0, 8.6, 3.4); g.fillStyle = "#4b5254"; for (let x = -3.6; x < 4; x += 1.6) g.fillRect(x, -0.9, 0.9, 1.6);
  g.fillStyle = steel; g.fillRect(-HULL, 3, HULL * 2, 66);
  g.fillStyle = "#0003"; for (let y = 9; y < 69; y += 6) g.fillRect(-HULL, y, HULL * 2, 0.28);
  g.fillStyle = "#8f9693"; g.fillRect(-HULL - 1, 4, 1.5, 22); g.fillStyle = "#4a5154"; g.fillRect(HULL - 0.5, 4, 1.5, 22);
  g.fillStyle = "#23292b"; g.fillRect(-HULL, 68.6, HULL * 2, 3.6); g.fillStyle = "#9aa19f"; for (let x = -4; x < 4.4; x += 1.5) g.fillRect(x, 69.2, 0.5, 2.4);
  g.fillStyle = "#2a3032"; g.fillRect(-HULL - 5, 61, 5, 2.2); g.fillRect(HULL, 61, 5, 2.2); g.fillRect(-1.8, 60.4, 3.6, 3.4);
}
function ship(g, belly) {
  g.save(); g.scale(belly, 1);
  const skin = g.createLinearGradient(-HULL, 0, HULL, 0);
  for (const [k, c] of [[0, "#70777a"], [0.16, "#f1ede2"], [0.34, "#b9bcb8"], [0.44, "#7f8688"], [0.5, "#1d2224"], [1, "#0c0f10"]]) skin.addColorStop(k, c);
  g.fillStyle = "#14181a"; g.beginPath(); g.moveTo(HULL - 1, 1); g.lineTo(HULL + 4.2, 1.5); g.lineTo(HULL + 4.2, 9); g.lineTo(HULL - 1, 15); g.fill();
  g.beginPath(); g.moveTo(HULL - 1.4, 39); g.lineTo(HULL + 2.4, 39.5); g.lineTo(HULL + 1.6, 43); g.lineTo(HULL - 2, 47); g.fill();
  g.fillStyle = "#4b5254"; for (const x of [-2.6, -0.6, 1.4]) g.fillRect(x, -1.2, 1.3, 2);
  g.fillStyle = skin; g.beginPath(); g.moveTo(-HULL, 0.5); g.lineTo(-HULL, 37); g.bezierCurveTo(-HULL, 45, -2.2, 50.5, 0, 52); g.bezierCurveTo(2.2, 50.5, HULL, 45, HULL, 37); g.lineTo(HULL, 0.5); g.fill();
  g.restore();
}

/** One feed at one moment. `flight` comes from the data file, `now` is seconds. */
function paint(canvas, flight, stage, front, now) {
  const dpr = Math.min(devicePixelRatio || 1, 2), W = canvas.clientWidth, H = canvas.clientHeight;
  if (!W) return null;
  if (canvas.width !== Math.round(W * dpr)) canvas.width = Math.round(W * dpr);
  if (canvas.height !== Math.round(H * dpr)) canvas.height = Math.round(H * dpr);
  const g = canvas.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const rows = flight.rows, last = rows.length - 1, q = Math.min(now / 0.25, last), i = Math.min(Math.floor(q), last), k = q - i, A = rows[i], B = rows[Math.min(i + 1, last)];
  const m = A.map((v, j) => mix(v, B[j], k)), done = now / 0.25 >= last, since = now - last * 0.25;
  const X = front ? m[1] : m[0], Y = m[2], nx = front ? m[5] : m[3], ny = m[4], n = Math.hypot(nx, ny) || 1, ux = nx / n, uy = ny / n;
  const speed = done ? 0 : Math.hypot(...[0, 1, 2].map((j) => (B[j] - A[j]) / 0.25));
  // The camera follows the stage, then settles on the tower. The overlay hides the bottom of the picture on a wide screen.
  const wide = innerWidth > 900, hidden = wide ? 190 : 0, view = Math.max(H - hidden, 1), near = clamp(1 - (Y - 90) / 330, 0, 1), span = mix(150, stage === "booster" ? 192 : 200, near), s = view / span;
  const settle = near * near * (3 - 2 * near), room = (W / s) * 0.3, cy = Math.max(Y + 24, span * 0.5 - 8);
  let cx = mix(X, front ? 0 : TOWER * 0.42, settle); cx = clamp(cx, X - room, X + room);
  const shake = !done && m[7] > 0.3 ? Math.min(m[7] / 30, 1) * 0.7 : 0;
  const cam = { W, x: cx + Math.sin(now * 47) * shake * 0.4, y: cy + Math.sin(now * 61) * shake * 0.4, s };
  cam.px = (x) => W / 2 + (x - cam.x) * s; cam.py = (y) => view / 2 - (y - cam.y) * s;
  const { px, py } = cam;
  backdrop(g, W, H, cam, wide);
  if (front) for (const [x0, x1, name] of [[-330, -150, "Zone B"]]) { g.fillStyle = "#5cc8ff66"; g.fillRect(px(x0), py(0), (x1 - x0) * s, 3 * s); g.fillStyle = "#fff"; g.font = "600 14px Barlow,sans-serif"; g.textAlign = "center"; g.fillText(name, px((x0 + x1) / 2), py(0) + 3 * s + 18); }
  const aborted = flight.log.some(([t, e]) => e === "tower_abort" && now >= t);
  tower(g, cam, front, aborted);

  // Smoke left in the air, and steam thrown out along the ground.
  const drift = (j) => rows[j][front ? 1 : 0];
  for (let j = Math.max(0, i - 26); j <= i; j++) {
    const r = rows[j], age = now - j * 0.25; if (r[7] < 0.3 || age < 0) continue;
    const size = 5 + Math.sqrt(r[7]) * 1.4 + age * 4.5, fade = clamp(1 - age / 6.5, 0, 1), jx = drift(j), below = 14 + Math.sqrt(r[7]) * 7;
    puff(g, "226,222,216", px(jx + (hash(j) - 0.5) * 6), py(r[2] - below + age * 2.5), size * s, size * s, 0.15 * fade);
    if (r[2] < 170) for (const d of [-1, 1]) { const out = 8 + age * 15 + hash(j + d) * 14, w = (9 + age * 5.5) * s; puff(g, "206,196,180", px(jx + d * out), py(3 + age * 1.6), w * 1.3, w * 0.62, 0.3 * fade * clamp(1.25 - r[2] / 170, 0, 1) * Math.min(Math.sqrt(r[7]) / 2.4, 1)); }
  }

  // The stage and its flame.
  const lit = A[6].toString(2).replaceAll("0", "").length, belly = rows[0][front ? 5 : 3] >= 0 ? 1 : -1, wreck = done && flight.reason.startsWith("Hit");
  const place = () => { g.translate(px(X), py(Y)); g.rotate(Math.atan2(ux, uy)); g.scale(s, -s); };
  if (!done && m[7] > 0.2) {
    g.save(); place(); g.globalCompositeOperation = "lighter";
    const flick = 0.93 + 0.14 * hash(Math.floor(now * 30)), len = (8 + 8.5 * Math.sqrt(m[7])) * flick, w = 1.5 + Math.sqrt(lit) * 1.05;
    for (const [c, l, r, a] of [["255,96,40", 1.25, 2.1, 0.55], ["255,150,84", 1, 1.35, 0.75], ["255,226,196", 0.68, 0.85, 0.95], ["214,232,255", 0.34, 0.62, 1]]) { g.save(); g.translate(0, -len * l * 0.42); g.scale(1, 1); puff(g, c, 0, 0, w * r, len * l * 0.62, a); g.restore(); }
    for (let d = 1; d < 5; d++) puff(g, "255,240,225", 0, -d * w * 1.25, w * 0.5, w * 0.32, 0.6 / d);
    g.restore(); g.globalCompositeOperation = "source-over";
    puff(g, "255,170,110", px(X - ux * 8), py(Y - uy * 8), 46 * s, 46 * s, 0.2 * Math.min(Math.sqrt(m[7]) / 3, 1));
  }
  if (!wreck || since < 0.18) { g.save(); place(); g.scale(1, Math.max(n, 0.2)); stage === "booster" ? booster(g) : ship(g, belly); g.restore(); }
  if (!front) arm(g, cam, "#4a585b", -1.2);
  if (wreck) {
    const t = Math.max(since, 0), grow = 1 - Math.exp(-t * 2.6), up = Math.min(t, 6) * 7;
    for (let b = 0; b < 26; b++) {
      const a = hash(b) * Math.PI, r = grow * (14 + hash(b + 50) * 42), bx = X + ux * 20 + Math.cos(a) * r, by = Math.max(Y + uy * 20 * hash(b + 9) + Math.sin(a) * r * 0.8 + up * hash(b + 20), 3), w = (9 + hash(b + 70) * 13) * (0.5 + grow) * s;
      puff(g, "44,40,38", px(bx), py(by), w * 1.6, w * 1.6, 0.5 * clamp(t * 1.4, 0, 1)); g.globalCompositeOperation = "lighter"; puff(g, b % 3 ? "255,120,40" : "255,214,150", px(bx), py(by), w, w, 0.75 * clamp(1.5 - t * 0.42, 0, 1)); g.globalCompositeOperation = "source-over";
    }
  }
  // A lens: darker toward the edges.
  const v = g.createRadialGradient(W / 2, view / 2, Math.min(W, view) * 0.6, W / 2, view / 2, Math.max(W, view) * 0.85); v.addColorStop(0, "#0000"); v.addColorStop(1, "#0004"); g.fillStyle = v; g.fillRect(0, 0, W, H);
  return { mask: done ? 0 : A[6], speed: speed * 3.6, height: Y, thrust: done ? 0 : m[7], fuel: m[8], done, since };
}

/** A long exposure: every path as a line of light. `shown` runs from 0 to 1 while it draws. */
function expose(canvas, list, shown) {
  const dpr = Math.min(devicePixelRatio || 1, 2), W = canvas.clientWidth, H = canvas.clientHeight; canvas.width = W * dpr; canvas.height = H * dpr;
  const g = canvas.getContext("2d"); g.scale(dpr, dpr);
  const s = (H - 34) / 430, cam = { W, x: 70, y: 0, s }; cam.px = (x) => W * 0.5 + (x - cam.x) * s; cam.py = (y) => H - 34 - y * s;
  const sky = g.createLinearGradient(0, 0, 0, H); sky.addColorStop(0, "#07121c"); sky.addColorStop(0.72, "#173041"); const land = 1 - 34 / H; sky.addColorStop(land - 0.001, "#5d5a57"); sky.addColorStop(land, "#0c1214"); sky.addColorStop(1, "#070b0c"); g.fillStyle = sky; g.fillRect(0, 0, W, H);
  for (let k = 0; k < 70; k++) { g.globalAlpha = 0.15 + hash(k) * 0.5; g.fillStyle = "#fff"; g.fillRect(hash(k + 500) * W, hash(k + 600) * H * 0.6, 1.2, 1.2); } g.globalAlpha = 1;
  tower(g, cam, false, false);
  g.globalCompositeOperation = "lighter"; g.lineJoin = g.lineCap = "round";
  const colour = { caught: "255,244,226", down: "92,200,255", lost: "255,122,69", struck: "255,122,69" }, thin = list.length > 60 ? 0.2 : 0.75;
  for (const p of list) {
    const pts = p.p.map(([a, h]) => [cam.px(a), cam.py(h)]), end = Math.max(2, Math.ceil(pts.length * shown));
    g.beginPath(); g.moveTo(...pts[0]); for (let j = 1; j < end; j++) { const [x0, y0] = pts[j - 1], [x1, y1] = pts[j]; g.quadraticCurveTo(x0, y0, (x0 + x1) / 2, (y0 + y1) / 2); } g.lineTo(...pts[end - 1]);
    g.strokeStyle = `rgba(${colour[p.o]},${0.13 * thin})`; g.lineWidth = 7; g.stroke(); g.strokeStyle = `rgba(${colour[p.o]},${thin})`; g.lineWidth = 1.3; g.stroke();
    if (shown >= 1) puff(g, colour[p.o], ...pts.at(-1), 6, 6, 0.9 * Math.min(thin * 1.6, 1));
  }
  g.globalCompositeOperation = "source-over"; arm(g, cam, "#4a585b", -1.2);
  return (x, y) => { let best = null, near = 12; for (const p of list) for (const [a, h] of p.p) { const d = Math.hypot(cam.px(a) - x, cam.py(h) - y); if (d < near) { near = d; best = p; } } return best; };
}

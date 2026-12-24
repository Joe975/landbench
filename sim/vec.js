// Small vector maths. Vectors are [x, y, z]; an attitude is its three body axes in site axes: { x, y, z }.
export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const len = (a) => Math.sqrt(dot(a, a));
export const unit = (a) => { const n = len(a); return n > 0 ? scale(a, 1 / n) : [0, 0, 0]; };
export const clamp = (v, lo, hi) => Math.min(Math.max(v, lo), hi);
export const lerp = (a, b, f) => a + (b - a) * f;
export const smoothstep = (lo, hi, v) => { const f = clamp((v - lo) / (hi - lo), 0, 1); return f * f * (3 - 2 * f); };
export const limit = (a, most) => { const n = len(a); return n > most ? scale(a, most / n) : a; };
/** The angle between two vectors, radians. */
export const angle = (a, b) => Math.atan2(len(cross(a, b)), dot(a, b));

/** Body axes to site axes. */
export const toSite = (att, v) => [
  att.x[0] * v[0] + att.y[0] * v[1] + att.z[0] * v[2],
  att.x[1] * v[0] + att.y[1] * v[1] + att.z[1] * v[2],
  att.x[2] * v[0] + att.y[2] * v[1] + att.z[2] * v[2]];
/** Site axes to body axes. */
export const toBody = (att, v) => [dot(att.x, v), dot(att.y, v), dot(att.z, v)];

/** Turn `v` by `by` radians about the unit vector `axis` (right-handed). */
export function turn(v, axis, by) {
  const c = Math.cos(by), s = Math.sin(by), k = dot(axis, v) * (1 - c), w = cross(axis, v);
  return [v[0] * c + w[0] * s + axis[0] * k, v[1] * c + w[1] * s + axis[1] * k, v[2] * c + w[2] * s + axis[2] * k];
}

/** Square an attitude up again, trusting its nose. */
export function squared({ x, y }) {
  const nose = unit(y), side = unit(sub(x, scale(nose, dot(nose, x))));
  return { x: side, y: nose, z: cross(side, nose) };
}

export const turned = (att, axis, by) => squared({ x: turn(att.x, axis, by), y: turn(att.y, axis, by) });

/** An attitude as a quaternion [x, y, z, w]. */
export function quaternion({ x, y, z }) {
  const trace = x[0] + y[1] + z[2];
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    return [(y[2] - z[1]) / s, (z[0] - x[2]) / s, (x[1] - y[0]) / s, s / 4];
  }
  if (x[0] > y[1] && x[0] > z[2]) {
    const s = Math.sqrt(1 + x[0] - y[1] - z[2]) * 2;
    return [s / 4, (y[0] + x[1]) / s, (z[0] + x[2]) / s, (y[2] - z[1]) / s];
  }
  if (y[1] > z[2]) {
    const s = Math.sqrt(1 + y[1] - x[0] - z[2]) * 2;
    return [(y[0] + x[1]) / s, s / 4, (z[1] + y[2]) / s, (z[0] - x[2]) / s];
  }
  const s = Math.sqrt(1 + z[2] - x[0] - y[1]) * 2;
  return [(z[0] + x[2]) / s, (z[1] + y[2]) / s, s / 4, (x[1] - y[0]) / s];
}

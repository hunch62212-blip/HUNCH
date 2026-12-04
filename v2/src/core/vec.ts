// Small allocation-free vector and quaternion helpers. Frames: world y up; body x forward, y up, z right.
export interface V3 { x: number; y: number; z: number }
export interface Q4 { x: number; y: number; z: number; w: number }

export const v3 = (x = 0, y = 0, z = 0): V3 => ({ x, y, z });
export const q4 = (x = 0, y = 0, z = 0, w = 1): Q4 => ({ x, y, z, w });

export function vset(o: V3, x: number, y: number, z: number): V3 { o.x = x; o.y = y; o.z = z; return o; }
export function vcopy(o: V3, a: V3): V3 { o.x = a.x; o.y = a.y; o.z = a.z; return o; }
export function vadd(o: V3, a: V3, b: V3): V3 { o.x = a.x + b.x; o.y = a.y + b.y; o.z = a.z + b.z; return o; }
export function vsub(o: V3, a: V3, b: V3): V3 { o.x = a.x - b.x; o.y = a.y - b.y; o.z = a.z - b.z; return o; }
export function vscale(o: V3, a: V3, s: number): V3 { o.x = a.x * s; o.y = a.y * s; o.z = a.z * s; return o; }
export function vaddScaled(o: V3, a: V3, b: V3, s: number): V3 { o.x = a.x + b.x * s; o.y = a.y + b.y * s; o.z = a.z + b.z * s; return o; }
export const vdot = (a: V3, b: V3): number => a.x * b.x + a.y * b.y + a.z * b.z;
export const vlen = (a: V3): number => Math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
export function vcross(o: V3, a: V3, b: V3): V3 {
  const x = a.y * b.z - a.z * b.y, y = a.z * b.x - a.x * b.z, z = a.x * b.y - a.y * b.x;
  o.x = x; o.y = y; o.z = z; return o;
}
export function vnorm(o: V3, a: V3): V3 {
  const l = vlen(a);
  return l > 1e-12 ? vscale(o, a, 1 / l) : vset(o, 0, 0, 0);
}

/** o = q * v * q^-1 */
export function qrot(o: V3, q: Q4, v: V3): V3 {
  const { x: qx, y: qy, z: qz, w: qw } = q;
  const tx = 2 * (qy * v.z - qz * v.y), ty = 2 * (qz * v.x - qx * v.z), tz = 2 * (qx * v.y - qy * v.x);
  o.x = v.x + qw * tx + (qy * tz - qz * ty);
  o.y = v.y + qw * ty + (qz * tx - qx * tz);
  o.z = v.z + qw * tz + (qx * ty - qy * tx);
  return o;
}
/** o = q^-1 * v * q (world -> body) */
export function qrotInv(o: V3, q: Q4, v: V3): V3 {
  const qx = -q.x, qy = -q.y, qz = -q.z, qw = q.w;
  const tx = 2 * (qy * v.z - qz * v.y), ty = 2 * (qz * v.x - qx * v.z), tz = 2 * (qx * v.y - qy * v.x);
  o.x = v.x + qw * tx + (qy * tz - qz * ty);
  o.y = v.y + qw * ty + (qz * tx - qx * tz);
  o.z = v.z + qw * tz + (qx * ty - qy * tx);
  return o;
}
export function qmul(o: Q4, a: Q4, b: Q4): Q4 {
  const x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  const y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  const z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  const w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  o.x = x; o.y = y; o.z = z; o.w = w; return o;
}
export function qaxis(o: Q4, ax: number, ay: number, az: number, angle: number): Q4 {
  const s = Math.sin(angle / 2);
  o.x = ax * s; o.y = ay * s; o.z = az * s; o.w = Math.cos(angle / 2); return o;
}
export function qnorm(o: Q4, a: Q4): Q4 {
  const l = Math.hypot(a.x, a.y, a.z, a.w) || 1;
  o.x = a.x / l; o.y = a.y / l; o.z = a.z / l; o.w = a.w / l; return o;
}
/** Yaw about world y, positive turning left (from +x toward -z). */
export function qyaw(q: Q4): number {
  // forward vector x_b in world
  const fx = 1 - 2 * (q.y * q.y + q.z * q.z), fz = 2 * (q.x * q.z - q.w * q.y);
  return Math.atan2(-fz, fx);
}
/** Pitch: nose-up positive. */
export function qpitch(q: Q4): number {
  const fy = 2 * (q.x * q.y + q.w * q.z);
  return Math.asin(Math.max(-1, Math.min(1, fy)));
}
/** Roll: right side down positive (rotation about body x). */
export function qroll(q: Q4): number {
  // body z (right) in world, its y component
  const ry = 2 * (q.y * q.z - q.w * q.x);
  const uy = 1 - 2 * (q.x * q.x + q.z * q.z);
  return Math.atan2(-ry, uy);
}
/** Quaternion from yaw (about world y), then pitch (about body z, nose up), then roll (about body x, right down). */
const _qa = q4(), _qb = q4(), _qc = q4();
export function qfromYPR(o: Q4, yaw: number, pitch: number, roll: number): Q4 {
  qaxis(_qa, 0, 1, 0, yaw);
  qaxis(_qb, 0, 0, 1, pitch);
  qmul(_qc, _qa, _qb);
  qaxis(_qa, 1, 0, 0, roll);
  return qmul(o, _qc, _qa);
}
export const wrapPi = (a: number): number => a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));
export const clamp = (x: number, lo: number, hi: number): number => (x < lo ? lo : x > hi ? hi : x);
export const lerp = (a: number, b: number, t: number): number => a + (b - a) * t;
export const smoothstep = (e0: number, e1: number, x: number): number => {
  const t = clamp((x - e0) / (e1 - e0), 0, 1);
  return t * t * (3 - 2 * t);
};

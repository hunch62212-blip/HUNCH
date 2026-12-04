// Integer-hash gradient noise. Uses only 32-bit integer multiplies and float math that GLSL ES 3.0 has too, so the
// terrain shader's copy (app/render/shaders) gives the same micro relief the wheels feel.
export function hash2(ix: number, iz: number, seed: number): number {
  let h = Math.imul(ix | 0, 0x27d4eb2d) ^ Math.imul(iz | 0, 0x165667b1) ^ Math.imul(seed | 0, 0x1b873593);
  h = Math.imul(h ^ (h >>> 15), 0x85ebca6b);
  h = Math.imul(h ^ (h >>> 13), 0xc2b2ae35);
  return (h ^ (h >>> 16)) >>> 0;
}

/** Uniform [0, 1) from a cell hash. */
export const hash01 = (ix: number, iz: number, seed: number): number => hash2(ix, iz, seed) / 4294967296;

const GX = [1, -1, 1, -1, 1, -1, 0, 0];
const GZ = [1, 1, -1, -1, 0, 0, 1, -1];

function grad(ix: number, iz: number, seed: number, dx: number, dz: number): number {
  const k = hash2(ix, iz, seed) & 7;
  return GX[k]! * dx + GZ[k]! * dz;
}

/** 2-D gradient noise, roughly in [-1, 1]. */
export function gnoise(x: number, z: number, seed: number): number {
  const ix = Math.floor(x), iz = Math.floor(z);
  const fx = x - ix, fz = z - iz;
  const ux = fx * fx * fx * (fx * (fx * 6 - 15) + 10);
  const uz = fz * fz * fz * (fz * (fz * 6 - 15) + 10);
  const a = grad(ix, iz, seed, fx, fz), b = grad(ix + 1, iz, seed, fx - 1, fz);
  const c = grad(ix, iz + 1, seed, fx, fz - 1), d = grad(ix + 1, iz + 1, seed, fx - 1, fz - 1);
  return (a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz) * 0.9;
}

/** Fractal sum of `oct` octaves, amplitude-normalised to about [-1, 1]. */
export function fbm(x: number, z: number, oct: number, seed: number, lac = 2.03, gain = 0.5): number {
  let s = 0, a = 1, norm = 0, f = 1;
  for (let o = 0; o < oct; o++) {
    s += a * gnoise(x * f, z * f, seed + o * 131);
    norm += a;
    a *= gain;
    f *= lac;
  }
  return s / norm;
}

/** Sub-grid relief (m) shared with the terrain shader: two octaves of gradient noise. */
export function micro(x: number, z: number, amp: number, scale: number, seed: number): number {
  return amp * (0.7 * gnoise(x / scale, z / scale, seed + 7) + 0.3 * gnoise(x / (scale * 0.41), z / (scale * 0.41), seed + 11));
}

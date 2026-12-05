// Terrain cast shadow over the whole map for one sun direction: for each texel, march toward the sun across the
// heightfield and compare the steepest horizon slope with the sun's elevation. The result is a soft light fraction
// (0 shadow .. 255 lit), with a penumbra a few times the solar disc so it filters well. Used by horizon.worker.ts and
// the tests; plain TypeScript.

export interface HeightGrid { n: number; spacing: number; half: number; h: Float32Array; maxH: number }

function heightAt(g: HeightGrid, x: number, z: number): number {
  const n = g.n;
  let fx = (x + g.half) / g.spacing, fz = (z + g.half) / g.spacing;
  if (fx < 0) fx = 0; else if (fx > n - 1.001) fx = n - 1.001;
  if (fz < 0) fz = 0; else if (fz > n - 1.001) fz = n - 1.001;
  const ix = fx | 0, iz = fz | 0, tx = fx - ix, tz = fz - iz, i = iz * n + ix, h = g.h;
  const a = h[i]!, b = h[i + 1]!, c = h[i + n]!, d = h[i + n + 1]!;
  return a + (b - a) * tx + (c - a) * tz + (a - b - c + d) * tx * tz;
}

/** Light fraction per texel (row-major, res x res, covering the map); sun = unit vector toward the sun. */
export function horizonMask(g: HeightGrid, res: number, sx: number, sy: number, sz: number, out: Uint8Array = new Uint8Array(res * res)): Uint8Array {
  const hor = Math.hypot(sx, sz);
  if (sy < -0.01 || hor < 1e-6) { out.fill(sy < 0 ? 0 : 255); return out; }
  const ux = sx / hor, uz = sz / hor, tanE = sy / hor;
  const soft = 0.012; // penumbra half-width in slope (about 0.7 deg)
  const cell = (2 * g.half) / res, step0 = Math.max(g.spacing, cell * 0.75);
  for (let j = 0; j < res; j++) {
    const z = -g.half + (j + 0.5) * cell;
    for (let i = 0; i < res; i++) {
      const x = -g.half + (i + 0.5) * cell;
      const h0 = heightAt(g, x, z) + 0.15;
      const reach = (g.maxH - h0) / Math.max(tanE + soft, 0.004);
      let best = -1e9, d = step0;
      while (d < reach && d < 2500) {
        const px = x + ux * d, pz = z + uz * d;
        if (px < -g.half || px > g.half || pz < -g.half || pz > g.half) break;
        const s = (heightAt(g, px, pz) - h0) / d;
        if (s > best) { best = s; if (best > tanE + soft) break; }
        d = d * 1.07 + step0 * 0.25;
      }
      const lit = (tanE - best) / (2 * soft) + 0.5;
      out[j * res + i] = lit <= 0 ? 0 : lit >= 1 ? 255 : (lit * 255) | 0;
    }
  }
  return out;
}

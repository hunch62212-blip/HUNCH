// Force-angle tip-over margin (Papadopoulos and Rey, ICRA 1996) over the support polygon of the loaded wheels.
// The margin is the smallest angle the net non-contact force at the CoM can turn before its line of action leaves
// the polygon; it goes negative when the rover is tipping.
import type { RoverDyn } from './rover.ts';

const LEFT = [0, 2, 4], RIGHT = [1, 3, 5];
const poly = new Int32Array(4);

/** fx, fy, fz: net non-contact force on the CoM (gravity minus m a); any scale. Returns radians. */
export function tipMargin(dyn: RoverDyn, cx: number, cy: number, cz: number, fx: number, fy: number, fz: number): number {
  let lf = -1, lr = -1, rf = -1, rr = -1;
  for (const i of LEFT) if (dyn.W[i]! > 1) { if (lf < 0) lf = i; lr = i; }
  for (const i of RIGHT) if (dyn.W[i]! > 1) { if (rf < 0) rf = i; rr = i; }
  if (lf < 0 || rf < 0) return -1;
  poly[0] = rf; poly[1] = lf; poly[2] = lr; poly[3] = rr; // counter-clockwise seen from above
  const fl = Math.sqrt(fx * fx + fy * fy + fz * fz) || 1;
  const ux = -fx / fl, uy = -fy / fl, uz = -fz / fl;
  const P = dyn.cp;
  let best = Infinity;
  for (let e = 0; e < 4; e++) {
    const a = poly[e]!, b = poly[(e + 1) & 3]!;
    if (a === b) continue;
    const axp = P[3 * a]!, ayp = P[3 * a + 1]!, azp = P[3 * a + 2]!;
    let ex = P[3 * b]! - axp, ey = P[3 * b + 1]! - ayp, ez = P[3 * b + 2]! - azp;
    const el = Math.sqrt(ex * ex + ey * ey + ez * ez);
    if (el < 1e-6) continue;
    ex /= el; ey /= el; ez /= el;
    const qx = axp - cx, qy = ayp - cy, qz = azp - cz;
    const qa = qx * ex + qy * ey + qz * ez;
    const lx = qx - ex * qa, ly = qy - ey * qa, lz = qz - ez * qa;
    const fa = fx * ex + fy * ey + fz * ez;
    const px = fx - ex * fa, py = fy - ey * fa, pz = fz - ez * fa;
    const ll = Math.sqrt(lx * lx + ly * ly + lz * lz), pl = Math.sqrt(px * px + py * py + pz * pz);
    if (ll < 1e-9 || pl < 1e-9) return 0;
    const c = Math.max(-1, Math.min(1, (lx * px + ly * py + lz * pz) / (ll * pl)));
    // side test: is the force line through the CoM on the inner side of the edge?
    const wx = cx - axp, wy = cy - ayp, wz = cz - azp;
    const side = (ey * wz - ez * wy) * ux + (ez * wx - ex * wz) * uy + (ex * wy - ey * wx) * uz;
    const th = (side >= 0 ? 1 : -1) * Math.acos(c);
    if (th < best) best = th;
  }
  return best;
}

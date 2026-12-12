// Body coordinates are forward, up, right. These offsets are shared by
// navigation, the engineering overlay and the first-person lens.
import { SN } from '../params/sensors.ts';
import { G } from '../params/vehicle.ts';

export const NOSE = G.bodyLength / 2 + 0.1;
export const BEAMS = [
  { x: 1, z: -G.bodyWidth / 2 - 0.15, dx: 0, dz: -1 },
  { x: 1, z: G.bodyWidth / 2 + 0.15, dx: 0, dz: 1 },
  // Offset the rear module to leave the belly cargo passage clear.
  { x: -G.bodyLength / 2 - 0.2, z: G.halfTrack, dx: -1, dz: 0 },
] as const;
const ct = Math.cos(SN.camTilt), st = Math.sin(SN.camTilt);
const hf = Math.tan(SN.camHfov / 2);
export const VFOV = 2 * Math.atan(hf / SN.camAspect);
export const NEAR_GROUND = SN.camHeight / Math.tan(VFOV / 2 - SN.camTilt);

/** Project a body-space point through the rectangular lens. Range is
 * horizontal distance from the nose, as on the navigation map. */
export function inLens(x: number, y: number, z: number, range: number, night: boolean): boolean {
  const a = x - NOSE, b = y - SN.camHeight;
  const depth = ct * a + st * b;
  if (a <= 0 || a * a + z * z > range * range || depth <= 0) return false;
  if (Math.abs(z) > depth * hf || Math.abs(ct * b - st * a) > depth * hf / SN.camAspect) return false;
  if (!night) return true;
  const h = y - (G.deckUnderY + 0.2);
  return ct * a + st * h >= Math.cos(SN.lampHalfAngle) * Math.hypot(a, h, z);
}

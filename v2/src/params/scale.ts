// Full-scale rover (Moon) and VEX V5 prototype (Earth bench) as two profiles of one design, linked by K and Froude
// similarity. Froude number Fr = v^2 / (g L) is held equal, so with g_p = gEarth and g_f = gMoon:
//   length  L_p / L_f = 1 / K                      speed  v_p / v_f = sqrt(g_p L_p / (g_f L_f))
//   time    t_p / t_f = sqrt((L_p / L_f) / (g_p / g_f))   accel a_p / a_f = g_p / g_f
// Masses are not geometric (the prototype is printed plastic and VEX parts), so mass, force, torque and power ratios
// below are the geometric-similarity reference only; the prototype's real masses come from the rollup.
import { cited, derived, SRC, vals } from './types.ts';

const K = 8.16;
const gMoon = 1.62;
const gEarth = 9.80665;

export const SCALE = {
  K: cited(K, '-', SRC.USER, '1:8.16 prototype for every print; the 12.192 m module prints 1.494 m'),
  gMoon: cited(gMoon, 'm/s^2', SRC.IAU),
  gEarth: cited(gEarth, 'm/s^2', 'standard gravity (CGPM 1901)'),
  gRatio: derived(gEarth / gMoon, '-', 'gEarth / gMoon'),
  protoPackWh: cited(128, 'Wh', 'V1 PROTO_PACK (LiFePO4 4S 10 Ah, rover_bom.js)', 'dock coupling reference pack'),
  packRatio: derived(150000 / 128, '-', '150 kWh / 128 Wh', 'V1 convention: 1 W or Wh at the prototype dock = packRatio W or Wh at full scale'),
} as const;

export const S = vals(SCALE);

export interface ScaleFactors {
  readonly length: number; readonly time: number; readonly speed: number; readonly accel: number; readonly angRate: number;
  readonly massGeom: number; readonly force: number; readonly torque: number; readonly power: number; readonly energy: number;
}

/** Prototype / full-scale ratios for each quantity under Froude similarity with different gravity. */
export function froudeFactors(k = S.K, gFull = S.gMoon, gProto = S.gEarth): ScaleFactors {
  const length = 1 / k;
  const accel = gProto / gFull;
  const time = Math.sqrt(length / accel);
  const speed = length / time;
  const massGeom = length ** 3;
  const force = massGeom * accel;
  const torque = force * length;
  const power = force * speed;
  return { length, time, speed, accel, angRate: 1 / time, massGeom, force, torque, power, energy: power * time };
}

export const FROUDE = froudeFactors();

/** V1 used same-gravity Froude scaling (speed x sqrt(K)); kept for comparison in SCALE.md. */
export const V1_SPEED_FACTOR = 1 / Math.sqrt(K);

export type Quantity = keyof ScaleFactors;
export const toProto = (fullValue: number, q: Quantity): number => fullValue * FROUDE[q];
export const toFull = (protoValue: number, q: Quantity): number => protoValue / FROUDE[q];

/** Froude number of a speed over a length in a gravity field (dimensionless). */
export const froudeNumber = (v: number, L: number, g: number): number => (v * v) / (g * L);

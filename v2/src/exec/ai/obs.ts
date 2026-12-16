// Observation vector and action mapping for the learned driver. One source of truth: the Python trainer reads
// OBS_DIM and OBS_NAMES from the env server, and the TS policy runtime uses the same buildObs / actionToCommand.
// All values are scaled to about [-1, 1]; the scale constants are [ASSUMED] (chosen so typical values use the range).
import { clamp } from '../../core/vec.ts';
import { MI } from '../../params/mission.ts';
import { D } from '../../params/vehicle.ts';
import type { Executive } from '../executive.ts';
import { rel } from '../nav.ts';
import type { Sim } from '../sim.ts';

export const SCAN_N = 9;
/** half-width of the hazard scan fan (rad) and its range (m) [ASSUMED] */
const SCAN_HALF = (75 * Math.PI) / 180, SCAN_RANGE = 15;
const REMAIN_SCALE = 20, CTE_SCALE = 2, GUARD_SCALE = 30, TILT_SCALE = 0.5;

export const OBS_NAMES: readonly string[] = [
  'kappa', 'remain', 'cte', 'speed', 'tip', 'pitch', 'roll', 'soc', 'loaded', 'guard', 'rough', 'fxSpeed', 'grip',
  ...Array.from({ length: SCAN_N }, (_, i) => `scan${i}`),
];
export const OBS_DIM = OBS_NAMES.length;

const tmp = { a: 0, b: 0 };

/** Limits of the drive for the current load: top speed (m/s) and tightest curvature (1/m). */
export function limits(loaded: boolean): { vmax: number; kmax: number } {
  return { vmax: loaded ? D.speedLoaded : D.speedEmpty, kmax: 1 / (loaded ? MI.turnRadiusLoaded : MI.minTurnRadius) };
}

const sat = (x: number): number => (Number.isFinite(x) ? clamp(x, -1, 1) : 1);

/** Fill `out` (length OBS_DIM) from the sim's state, at the same pose the executive's path follower sees. */
export function buildObs(sim: Sim, out: Float32Array): Float32Array {
  const ex: Executive = sim.exec, se = sim.sys.sensors, p = sim.phys.pose, fx = sim.sys.health.fx;
  const loaded = sim.phys.lift.carried >= 0, { vmax, kmax } = limits(loaded), fol = ex.fol;
  out[0] = sat(fol.kappa / kmax);
  out[1] = sat(fol.remain / REMAIN_SCALE);
  out[2] = sat(fol.cte / CTE_SCALE);
  out[3] = sat(se.speed / vmax);
  out[4] = sat(ex.tipF);
  out[5] = sat(p.pitch / TILT_SCALE);
  out[6] = sat(p.roll / TILT_SCALE);
  out[7] = sat(ex.world.soc);
  out[8] = loaded ? 1 : 0;
  out[9] = sat(ex.guardFree / GUARD_SCALE);
  out[10] = sat(ex.hazards.rough / GUARD_SCALE);
  out[11] = sat(fx.speedLimit / vmax);
  out[12] = sat(ex.grip());
  // hazard scan: nearest rock edge (m, 0..SCAN_RANGE) per bearing bin, 1 = clear
  for (let i = 0; i < SCAN_N; i++) out[13 + i] = 1;
  const hz = ex.hazards, h = hz.h;
  for (let i = 0; i < hz.n; i++) {
    const o = 3 * i;
    const q = rel(se.x, se.z, se.yaw, h[o]!, h[o + 2]!, tmp);
    const d = Math.hypot(q.a, q.b) - h[o + 1]!;
    if (d > SCAN_RANGE || q.a <= 0) continue;
    const ang = Math.atan2(q.b, q.a);
    if (Math.abs(ang) > SCAN_HALF) continue;
    const bin = Math.min(SCAN_N - 1, Math.floor(((ang + SCAN_HALF) / (2 * SCAN_HALF)) * SCAN_N));
    const v = Math.max(0, d) / SCAN_RANGE;
    if (v < out[13 + bin]!) out[13 + bin] = v;
  }
  return out;
}

/**
 * Map a policy action to a drive command. a[0] is the speed fraction (negative means stop), a[1] the curvature
 * fraction of the tightest turn; w = v * kappa, the same relation the scripted follower uses. NaN becomes a stop.
 */
export function actionToCommand(a: ArrayLike<number>, loaded = false): { kind: 'drive'; v: number; w: number } {
  const { vmax, kmax } = limits(loaded);
  const s = Number.isFinite(a[0]!) ? clamp(a[0]!, 0, 1) : 0, c = Number.isFinite(a[1]!) ? clamp(a[1]!, -1, 1) : 0;
  const v = s * vmax;
  return { kind: 'drive', v, w: v * c * kmax };
}

// The scripted path follower's (v, w) as an action in the learned driver's action space: the imitation label (DAgger).
import type { Sim } from '../sim.ts';
import { limits } from './obs.ts';

/** [speed fraction, curvature fraction] of the scripted follower's latest command; [0, 0] when it is not driving. */
export function expertAction(sim: Sim): [number, number] {
  const ex = sim.exec;
  if (ex.expertT < 0 || ex.t - ex.expertT > 0.5) return [0, 0];
  const { vmax, kmax } = limits(sim.phys.lift.carried >= 0);
  const s = ex.expertV / vmax;
  const c = ex.expertV > 1e-6 ? ex.expertW / (ex.expertV * kmax) : 0;
  return [Math.max(0, Math.min(1, s)), Math.max(-1, Math.min(1, c))];
}

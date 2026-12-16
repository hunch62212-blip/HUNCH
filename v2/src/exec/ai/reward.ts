// Step reward and termination for the driving task. All weights are [ASSUMED] shaping constants.
import type { Sim } from '../sim.ts';
import type { Scenario } from './scenarios.ts';

export interface Snap { dist: number; tip: number; soc: number; fault: boolean; pinned: boolean }

/** reward per metre of progress toward the goal [ASSUMED] */
export const W_PROGRESS = 1;
/** penalty per unit of tip margin below TIP_SOFT, per step [ASSUMED] */
export const W_TIP = 5;
/** tip margin (1 = flat, 0 = tipping) below which the rover is penalised [ASSUMED] */
export const TIP_SOFT = 0.5;
/** penalty per unit of battery state of charge spent [ASSUMED] */
export const W_ENERGY = 5;
/** one-off penalty for a fault, E-STOP or safe mode [ASSUMED] */
export const R_FAULT = -50;
/** time penalty per step [ASSUMED] */
export const R_STEP = -0.01;
/** goal radius (m): success inside it */
export const GOAL_R = 2;

export function snapOf(sim: Sim, scn: Scenario): Snap {
  const w = sim.world();
  return {
    dist: Math.hypot(w.x - scn.goal.x, w.z - scn.goal.z), tip: sim.exec.tipF, soc: w.soc,
    fault: w.estop || w.mode === 'safe', pinned: w.pinned >= 0 && w.carrying < 0,
  };
}

export function stepReward(prev: Snap, cur: Snap): number {
  let r = R_STEP + W_PROGRESS * (prev.dist - cur.dist) - W_ENERGY * Math.max(0, prev.soc - cur.soc);
  r -= W_TIP * Math.max(0, TIP_SOFT - cur.tip);
  if (cur.fault && !prev.fault) r += R_FAULT;
  return r;
}

/** Episode end: success within GOAL_R of the goal; failure on a fault or after maxS seconds. */
export function done(cur: Snap, scn: Scenario, tS: number): { done: boolean; success: boolean } {
  if (cur.dist <= GOAL_R) return { done: true, success: true };
  if (cur.fault || tS >= scn.maxS) return { done: true, success: false };
  return { done: false, success: false };
}

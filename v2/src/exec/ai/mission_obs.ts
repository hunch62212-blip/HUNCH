// Phase 2: the mission decider's observation and action space. It picks WHICH mission to start (or to hold); it never
// drives and never bypasses a precondition: every choice goes through Sim.submit with source 'judge', so the command
// preconditions (E-STOP latched, a mission already running, no cargo left, no free port, low reserve ...) refuse illegal
// choices exactly as they refuse the operator's. FDIR, E-STOP and survival stay in charge.
import { MISSION_IDS, type MissionId } from '../commands.ts';
import type { Result } from '../executive.ts';
import type { Sim } from '../sim.ts';

/** Action index 0 is "hold" (submit nothing); index i >= 1 starts MISSION_IDS[i-1]. */
export const MISSION_ACTIONS: readonly ('hold' | MissionId)[] = ['hold', ...MISSION_IDS];
export const MISSION_OBS_NAMES: readonly string[] = ['soc', 'toSunset', 'toSunrise', 'docked', 'carrying', 'nextCargo', 'freePort', 'berthed', 'held'];
export const MISSION_OBS_DIM = MISSION_OBS_NAMES.length;
/** time scales for toSunset / toSunrise (s): one lunar day is about 14.75 Earth days [ASSUMED]; berth count scale = habitat ports [ASSUMED] */
const DAY_S = 14.75 * 86400, PORTS = 6;
const sat = (x: number): number => (Number.isNaN(x) ? 0 : Math.max(-1, Math.min(1, x)));

/** Fill `out` (length MISSION_OBS_DIM) from the executive's read-only world. Always finite and in [-1, 1]. */
export function missionObs(sim: Sim, out: Float32Array): Float32Array {
  const w = sim.exec.world;
  out[0] = sat(w.soc);
  out[1] = sat(w.toSunset / DAY_S);
  out[2] = sat(w.toSunrise / DAY_S);
  out[3] = w.docked ? 1 : 0;
  out[4] = w.carrying >= 0 ? 1 : 0;
  out[5] = w.nextCargo >= 0 ? 1 : 0;
  out[6] = w.freePort >= 0 ? 1 : 0;
  out[7] = sat(w.berthed / PORTS);
  out[8] = w.held ? 1 : 0;
  return out;
}

/** Submit the chosen mission. Hold, NaN, non-integers and out-of-range indices submit nothing and are reported as refused. */
export function applyDecision(sim: Sim, action: number): Result {
  if (!Number.isInteger(action) || action <= 0 || action >= MISSION_ACTIONS.length) return { accepted: false, reason: 'hold' };
  return sim.submit({ kind: 'mission', id: MISSION_ACTIONS[action] as MissionId }, 'judge');
}

/** The scripted top-level rule the learner imitates: haul with CY while there is cargo, a free port and charge; else go to the dock. */
export function scriptedDecision(sim: Sim): number {
  const w = sim.exec.world;
  if (w.mission !== '' || w.estop || w.safeReason !== '' || w.survival) return 0;
  if (w.nextCargo >= 0 && w.freePort >= 0 && w.soc > 0.25) return MISSION_ACTIONS.indexOf('CY');
  return w.docked ? 0 : MISSION_ACTIONS.indexOf('RTD');
}

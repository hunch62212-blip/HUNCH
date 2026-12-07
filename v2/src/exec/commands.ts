// The command vocabulary and its declarative preconditions. Every command, from the UI, a test or the executive
// itself, goes through Executive.submit and gets {accepted, reason}. Each precondition is a named predicate on the
// read-only World with the text the operator sees when it fails; they are unit-tested one by one.
import { MI } from '../params/mission.ts';
import type { World } from './world.ts';

export const MISSION_IDS = ['M1', 'M2', 'M3', 'M4', 'M5', 'M6', 'M7', 'M8', 'M9', 'M10', 'M11', 'NP', 'RTD', 'CY'] as const;
export type MissionId = (typeof MISSION_IDS)[number];

export type Command =
  | { kind: 'drive'; v: number; w: number }
  | { kind: 'stop' }
  | { kind: 'estop' }
  | { kind: 'reset' }
  | { kind: 'mission'; id: MissionId }
  | { kind: 'abort' }
  | { kind: 'hold' }
  | { kind: 'resume' }
  | { kind: 'lift'; s: number }
  | { kind: 'arm'; op: 'pick' | 'place' }
  | { kind: 'scout'; mode: 'lead' | 'hold' | 'recall' | 'parked' }
  | { kind: 'survival'; mode: 'auto' | 'on' | 'off' }
  | { kind: 'fault'; op: 'inject' | 'repair'; id: string; inst?: string }
  /** swap the line-replaceable unit behind a detected fault (key 'mode:instance'), or cancel the swap under way */
  | { kind: 'maint'; op: 'swap' | 'cancel'; key?: string }
  /** radiator dust covers: auto policy, forced open, forced shut */
  | { kind: 'covers'; mode: 'auto' | 'open' | 'closed' }
  /** one electrodynamic dust shield cleaning cycle on the radiators */
  | { kind: 'eds' };
export type CommandKind = Command['kind'];

/** Where a command comes from: over the Earth/relay link, the local E-stop radio, the sim harness (judge/tests). */
export type Source = 'operator' | 'local' | 'judge' | 'exec';

export interface Pre { readonly id: string; readonly text: string; readonly ok: (w: World) => boolean }

const pre = (id: string, text: string, ok: (w: World) => boolean): Pre => ({ id, text, ok });

export const PRE = {
  noEstop: pre('noEstop', 'E-stop is latched: reset it first', (w) => !w.estop),
  noSafe: pre('noSafe', 'rover is in safe mode: reset it first', (w) => w.mode !== 'safe'),
  noSurvival: pre('noSurvival', 'survival mode is on (pack below the threshold or commanded)', (w) => !w.survival),
  noMission: pre('noMission', 'a mission is running: abort it first', (w) => w.mission === ''),
  mission: pre('mission', 'no mission is running', (w) => w.mission !== ''),
  held: pre('held', 'the mission is not on hold', (w) => w.held),
  notHeld: pre('notHeld', 'the mission is already on hold', (w) => !w.held),
  standing: pre('standing', 'the rover must be standing still', (w) => w.stopped),
  driveOk: pre('driveOk', 'drive stopped: a fault response or a maintenance swap holds the rover', (w) => !w.fx.driveStop && !w.fx.holdStop),
  reserve: pre('reserve', `pack at or below the ${MI.reserveSoc * 100} % reserve: return to the dock (RTD) first`, (w) => w.soc > MI.reserveSoc),
  carrying: pre('carrying', 'not carrying a module: pick one up first (M3)', (w) => w.carrying >= 0),
  empty: pre('empty', 'already carrying a module: berth it first (M5)', (w) => w.carrying < 0 && w.pinned < 0),
  cargoLeft: pre('cargoLeft', 'no belly cargo left on the pad row', (w) => w.nextCargo >= 0),
  portFree: pre('portFree', 'every habitat port is taken', (w) => w.freePort >= 0),
  liftOk: pre('liftOk', 'lift inhibited by a fault', (w) => !w.fx.liftInhibit),
  armIdle: pre('armIdle', 'the arm is busy', (w) => !w.armBusy),
  scoutAlive: pre('scoutAlive', 'the scout battery is flat', (w) => w.scoutMode !== 'dead'),
  resetNeeded: pre('resetNeeded', 'nothing to reset: no E-stop or safe stop is latched', (w) => w.estop || w.safeReason !== ''),
  notDocked: pre('notDocked', 'already coupled to the power dock', (w) => !w.docked),
  causeClear: pre('causeClear', 'the drive-stop fault is still active: repair it first', (w) => !w.fx.driveStop),
} as const satisfies Record<string, Pre>;
export type PreId = keyof typeof PRE;

const MOVE: readonly PreId[] = ['noEstop', 'noSafe', 'noSurvival', 'driveOk'];
const START: readonly PreId[] = [...MOVE, 'noMission'];

export const COMMAND_PRE: { readonly [K in CommandKind]: readonly PreId[] } = {
  drive: [...START],
  stop: [],
  estop: [],
  reset: ['resetNeeded', 'standing', 'causeClear'],
  mission: [],
  abort: ['mission'],
  hold: ['mission', 'notHeld'],
  resume: ['mission', 'held'],
  lift: ['noEstop', 'noSafe', 'noMission', 'standing', 'liftOk'],
  arm: ['noEstop', 'noSafe', 'noMission', 'standing', 'armIdle'],
  scout: ['scoutAlive'],
  survival: [],
  fault: [],
  maint: [],
  covers: [],
  eds: [],
};

export interface MissionDef { readonly id: MissionId; readonly title: string; readonly text: string; readonly pre: readonly PreId[] }

export const MISSIONS: readonly MissionDef[] = [
  { id: 'M1', title: 'Drive to staging', text: 'Plan and drive from the start area to the staging point (pad + 215 m, outside the ejecta ring).', pre: [...START, 'reserve'] },
  { id: 'M2', title: 'Line up on cargo', text: 'Drive to the next module in manifest order, line up on its axis with fiducials and straddle it.', pre: [...START, 'reserve', 'empty', 'cargoLeft'] },
  { id: 'M3', title: 'Pick up cargo', text: 'M2, then lower the carriage onto the pins, lift the module and hold for the stability check.', pre: [...START, 'reserve', 'empty', 'cargoLeft', 'liftOk'] },
  { id: 'M4', title: 'Transport to the habitat', text: 'Carry the module to the approach point of the first free port (40 m off the face).', pre: [...START, 'reserve', 'carrying', 'portFree'] },
  { id: 'M5', title: 'Berth at the port', text: 'Line up on the port, trim the lift, push into the bellows, capture, latch, leak-check, open the hatch, hand over, back out.', pre: [...START, 'reserve', 'carrying', 'portFree', 'liftOk'] },
  { id: 'M6', title: 'Full logistics cycle', text: 'Every module on the pad row to a port in manifest order, then park on the power dock.', pre: [...START, 'reserve', 'empty', 'cargoLeft', 'portFree', 'liftOk'] },
  { id: 'M7', title: 'Dead-reckoning check', text: 'Drive a 2 km loop without fiducials and report the estimate error against the 5 % limit.', pre: [...START, 'reserve'] },
  { id: 'M8', title: 'Box cargo cycle', text: 'Pick up the 20 ft box (CC-20B) and berth it.', pre: [...START, 'reserve', 'empty', 'portFree', 'liftOk'] },
  { id: 'M9', title: 'Scout lead', text: 'Send the scout ahead on a 400 m leg; its hazards go into the rover map and the planner avoids them.', pre: [...START, 'reserve', 'scoutAlive'] },
  { id: 'M10', title: 'Fault on the move', text: 'Drive a 300 m leg, lose the front-left hub controller on the way; FDIR detects it, applies the response and the rover arrives.', pre: [...START, 'reserve'] },
  { id: 'M11', title: 'Container haul', text: 'Deadlift the 20 ft container (CC-20B) off the ground, haul it to the drop-off next to the solar power dock, lower it onto its skids, back out and drive back to the start.', pre: [...START, 'reserve', 'empty', 'liftOk'] },
  { id: 'NP', title: 'Night park', text: 'Park on the power dock and sleep through the night; if the dock cannot be reached before sunset, stop and survive the night in place.', pre: [...START] },
  { id: 'RTD', title: 'Return to dock', text: 'Drive to the power dock and couple for charging.', pre: [...START, 'notDocked'] },
  { id: 'CY', title: 'Full round (one cycle)', text: 'One complete delivery round: pick up the next module on the pad row, carry it to a free habitat port, berth and hand it over, then drive back and park on the power dock to charge.', pre: [...START, 'reserve', 'empty', 'cargoLeft', 'portFree', 'liftOk'] },
];

export const missionDef = (id: string): MissionDef | undefined => MISSIONS.find((m) => m.id === id);

/** First failing precondition of the list, or null. */
export function check(ids: readonly PreId[], w: World): Pre | null {
  for (const id of ids) { const p = PRE[id]; if (!p.ok(w)) return p; }
  return null;
}

/** Preconditions of a command (missions add their own list). */
export function preOf(c: Command): readonly PreId[] {
  if (c.kind === 'mission') return missionDef(c.id)?.pre ?? START;
  return COMMAND_PRE[c.kind];
}

export function describe(c: Command): string {
  switch (c.kind) {
    case 'drive': return `drive v ${c.v.toFixed(2)} w ${c.w.toFixed(3)}`;
    case 'mission': return `mission ${c.id}`;
    case 'lift': return `lift ${c.s.toFixed(2)} m`;
    case 'arm': return `arm ${c.op}`;
    case 'scout': return `scout ${c.mode}`;
    case 'survival': return `survival ${c.mode}`;
    case 'fault': return `fault ${c.op} ${c.id}${c.inst ? ':' + c.inst : ''}`;
    case 'maint': return `maintenance ${c.op}${c.key ? ' ' + c.key : ''}`;
    case 'covers': return `radiator covers ${c.mode}`;
    case 'eds': return 'dust shield cycle';
    default: return c.kind;
  }
}

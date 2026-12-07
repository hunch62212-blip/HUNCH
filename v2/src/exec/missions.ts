// Mission programs as plain data: each mission is a list of tasks the executive's state machine runs in order.
// Targets are named, not precomputed, so a program reads the world when its task starts (which cargo is next, which
// port is free) and a program snapshot is just JSON.
import { CARGO_MANIFEST } from '../params/cargo.ts';
import { MI } from '../params/mission.ts';
import type { Site, XZ } from '../physics/terrain.ts';
import type { MissionId } from './commands.ts';

/** Where a goto ends: a fixed map point, or the approach point of the current cargo / port / dock. */
export type Goal = { at: 'point'; x: number; z: number } | { at: 'cargo' } | { at: 'port' } | { at: 'dock' } | { at: 'drop' } | { at: 'start' };

export type Task =
  | { k: 'goto'; goal: Goal; speed?: number; inject?: { atM: number; id: string; inst: string } }
  | { k: 'select'; cargo: string } // pick the cargo for the next line-up ('next' = manifest order)
  | { k: 'line' } | { k: 'straddle' } | { k: 'pick' } | { k: 'exit' }
  | { k: 'berth' }
  | { k: 'place' } | { k: 'clear' } // set the carried module down on the ground; reverse off it
  | { k: 'park' }
  | { k: 'sleep' } | { k: 'strand' }
  | { k: 'act'; op: 'scout-lead' | 'scout-recall' | 'scan-off' | 'scan-on' | 'mark' | 'report' }
  | { k: 'wait'; s: number };
export type TaskKind = Task['k'];

const along = (o: XZ, site: Site, dt: number, dl: number): Goal =>
  ({ at: 'point', x: o.x + site.t.x * dt + site.l.x * dl, z: o.z + site.t.z * dt + site.l.z * dl });

const pickup = (cargo: string): Task[] => [{ k: 'select', cargo }, { k: 'goto', goal: { at: 'cargo' } }, { k: 'line' }, { k: 'straddle' }, { k: 'pick' }];
const deliver = (): Task[] => [{ k: 'exit' }, { k: 'goto', goal: { at: 'port' } }, { k: 'berth' }];
const toDock = (): Task[] => [{ k: 'goto', goal: { at: 'dock' } }, { k: 'park' }];

export interface ProgramContext {
  site: Site;
  /** current pose estimate (legs of M7, M9, M10 start here) */
  x: number; z: number;
  /** cargo ids still on the ground, in manifest order */
  ground: readonly string[];
  /** night-park plan says the dock cannot be reached before sunset */
  stranded: boolean;
  /** already coupled to the power dock */
  docked: boolean;
}

/** The task list of a mission. */
export function program(id: MissionId, c: ProgramContext): Task[] {
  const s = c.site, here: XZ = { x: c.x, z: c.z };
  switch (id) {
    case 'M1': return [{ k: 'goto', goal: { at: 'point', x: s.staging.x, z: s.staging.z } }];
    case 'M2': return [{ k: 'select', cargo: 'next' }, { k: 'goto', goal: { at: 'cargo' } }, { k: 'line' }, { k: 'straddle' }];
    case 'M3': return pickup('next');
    case 'M4': return [{ k: 'exit' }, { k: 'goto', goal: { at: 'port' } }];
    case 'M5': return [{ k: 'goto', goal: { at: 'port' } }, { k: 'berth' }];
    case 'M6': {
      const t: Task[] = [];
      for (const cid of CARGO_MANIFEST.map((m) => m.id)) if (c.ground.includes(cid)) t.push(...pickup(cid), ...deliver());
      return [...t, ...toDock()];
    }
    case 'M7': return [
      { k: 'act', op: 'scan-off' }, { k: 'act', op: 'mark' },
      { k: 'goto', goal: along(here, s, 500, 20) }, { k: 'goto', goal: along(here, s, 1000, 0) },
      { k: 'goto', goal: along(here, s, 500, -20) }, { k: 'goto', goal: { at: 'point', x: here.x, z: here.z } },
      { k: 'act', op: 'report' }, { k: 'act', op: 'scan-on' },
    ];
    case 'M8': return [...pickup('CC-20B'), ...deliver()];
    case 'M9': return [{ k: 'act', op: 'mark' }, { k: 'act', op: 'scout-lead' }, { k: 'goto', goal: along(here, s, 400, 0), speed: 2 },
      { k: 'act', op: 'scout-recall' }, { k: 'act', op: 'report' }];
    case 'M10': return [{ k: 'act', op: 'mark' }, { k: 'goto', goal: along(here, s, 300, 0), inject: { atM: 100, id: 'mc', inst: 'FL' } }, { k: 'act', op: 'report' }];
    case 'M11': return [...pickup('CC-20B'), { k: 'exit' }, { k: 'goto', goal: { at: 'drop' } },
      { k: 'place' }, { k: 'clear' }, { k: 'goto', goal: { at: 'start' }, speed: MI.returnSpeed }];
    case 'NP': return c.docked ? [{ k: 'sleep' }] : c.stranded ? [{ k: 'strand' }] : [...toDock(), { k: 'sleep' }];
    case 'RTD': return toDock();
    case 'CY': {
      // one full round: the first module still on the pad row (manifest order), its port, home to the dock
      const cid = CARGO_MANIFEST.map((m) => m.id).find((id) => c.ground.includes(id));
      return cid ? [...pickup(cid), ...deliver(), ...toDock()] : toDock();
    }
  }
}

/** Human-readable task line for the timeline and the judge view. */
export function taskText(t: Task): string {
  switch (t.k) {
    case 'goto': return t.goal.at === 'point' ? `drive to (${t.goal.x.toFixed(0)}, ${t.goal.z.toFixed(0)})` : `drive to the ${t.goal.at === 'drop' ? 'drop-off' : t.goal.at === 'start' ? 'start area' : t.goal.at + ' approach'}`;
    case 'select': return `select cargo ${t.cargo}`;
    case 'act': return t.op;
    case 'wait': return `wait ${t.s} s`;
    default: return t.k;
  }
}

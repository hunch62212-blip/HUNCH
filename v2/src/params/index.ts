// Registry of every parameter group: docs generation, the assumptions panel, HUD tooltips and the params hash all
// read this list, so a new group shows up everywhere once it is added here.
import type { AnyParam, GroupInfo } from './types.ts';
import { SCALE } from './scale.ts';
import { EARTH, MOON, REGOLITH, SUN, SUN_DERIVED } from './env.ts';
import { TERRAIN, WORLD, WORLD_DERIVED } from './world.ts';
import { BALLAST, DRIVE, GEOM, LIFT, LIFT_DERIVED, PORT } from './vehicle.ts';
import { MASS } from './mass.ts';
import { BATTERY, DOCK_POWER, LOADS, POWER_DERIVED } from './power.ts';
import { THERMAL } from './thermal.ts';
import { COMMS } from './comms.ts';
import { SENSORS } from './sensors.ts';
import { MISSION } from './mission.ts';
import { CARGO_PARAMS } from './cargo.ts';
import { MATERIALS, STRENGTH_DERIVED } from './strength.ts';
import { PROTO_POWER, ROLLUP_DERIVED } from './rollup.ts';
import { PROTO } from './vex.ts';
import { PHYS } from './physics.ts';
import { ARM, SCOUT } from './aux.ts';

export const GROUPS: readonly GroupInfo[] = [
  { id: 'scale', title: 'Scale and profiles', group: SCALE },
  { id: 'moon', title: 'Moon', group: MOON },
  { id: 'sun', title: 'Sun model', group: { ...SUN, ...SUN_DERIVED } },
  { id: 'earth', title: 'Earth link', group: EARTH },
  { id: 'regolith', title: 'Regolith (Bekker / Janosi)', group: REGOLITH },
  { id: 'world', title: 'Site layout', group: { ...WORLD, ...WORLD_DERIVED } },
  { id: 'terrain', title: 'Procedural terrain', group: TERRAIN },
  { id: 'geom', title: 'Vehicle geometry', group: GEOM },
  { id: 'drive', title: 'Drive and traction', group: DRIVE },
  { id: 'ballast', title: 'Auto counterbalance', group: BALLAST },
  { id: 'lift', title: 'Belly carry lift', group: { ...LIFT, ...LIFT_DERIVED } },
  { id: 'port', title: 'Habitat port (berthing)', group: PORT },
  { id: 'mass', title: 'Mass properties', group: MASS },
  { id: 'physics', title: 'Contact and solver model', group: PHYS },
  { id: 'battery', title: 'Battery', group: { ...BATTERY, ...POWER_DERIVED } },
  { id: 'loads', title: 'Electrical loads', group: LOADS },
  { id: 'dock', title: 'Power dock (prototype units)', group: DOCK_POWER },
  { id: 'thermal', title: 'Thermal', group: THERMAL },
  { id: 'comms', title: 'Comms', group: COMMS },
  { id: 'sensors', title: 'Sensors', group: SENSORS },
  { id: 'mission', title: 'Mission executive and navigation', group: MISSION },
  { id: 'scout', title: 'Scout robot (SCOUT-1)', group: SCOUT },
  { id: 'arm', title: 'Arm kit (ACM handling)', group: ARM },
  { id: 'cargo', title: 'Cargo', group: CARGO_PARAMS },
  { id: 'materials', title: 'Materials and strength inputs', group: { ...MATERIALS, ...STRENGTH_DERIVED } },
  { id: 'proto_power', title: 'Prototype power', group: { ...PROTO_POWER, ...ROLLUP_DERIVED } },
  { id: 'proto', title: 'VEX V5 prototype', group: PROTO },
];

export interface FlatParam { readonly group: string; readonly key: string; readonly p: AnyParam }

export function allParams(): FlatParam[] {
  const out: FlatParam[] = [];
  for (const g of GROUPS) for (const key of Object.keys(g.group)) out.push({ group: g.id, key, p: g.group[key]! });
  return out;
}

/** Canonical JSON of every parameter value (stable key order), hashed into run reports and replays. */
export function paramsCanonical(): string {
  return JSON.stringify(allParams().map(({ group, key, p }) => [group, key, p.value]));
}

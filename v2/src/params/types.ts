// Typed parameter records. Every number the simulator uses lives in one of these, with its unit, where it came from and
// how much to trust it. Values are SI inside the sim (m, kg, s, N, W, J, K, rad); conversions happen only at the UI edge.

export type Confidence = 'measured' | 'cited' | 'derived' | 'assumed';

export interface Param<T = number> {
  readonly value: T;
  /** SI unit of `value` (display conversions live in units.ts). */
  readonly unit: string;
  readonly confidence: Confidence;
  /** Where the value comes from: a document, datasheet, file, decision or the formula it is derived by. */
  readonly source: string;
  readonly note: string;
}

export type AnyParam = Param<unknown>;
export type Group = { readonly [k: string]: AnyParam };
export type Vals<G extends Group> = { readonly [K in keyof G]: G[K]['value'] };

export interface GroupInfo {
  readonly id: string;
  readonly title: string;
  readonly group: Group;
}

const mk = <T>(confidence: Confidence) => (value: T, unit: string, source: string, note = ''): Param<T> =>
  Object.freeze({ value, unit, confidence, source, note });

/** A number from a document, datasheet or the team's design files. */
export const cited = <T = number>(value: T, unit: string, source: string, note = ''): Param<T> => mk<T>('cited')(value, unit, source, note);
/** A number computed from other parameters; `source` names the formula. */
export const derived = <T = number>(value: T, unit: string, source: string, note = ''): Param<T> => mk<T>('derived')(value, unit, source, note);
/** A number measured on hardware or in a recorded run. */
export const measured = <T = number>(value: T, unit: string, source: string, note = ''): Param<T> => mk<T>('measured')(value, unit, source, note);
/** An engineering estimate or tuning value with no source. Listed in ASSUMPTIONS.md. */
export const assumed = <T = number>(value: T, unit: string, note: string, source = 'engineering estimate'): Param<T> =>
  mk<T>('assumed')(value, unit, source, note);

/** Plain, frozen value object for hot paths (no record lookups per tick). */
export function vals<G extends Group>(g: G): Vals<G> {
  const out: Record<string, unknown> = {};
  for (const k of Object.keys(g)) out[k] = g[k]!.value;
  return Object.freeze(out) as Vals<G>;
}

/** Source strings, kept short so the generated tables stay readable. */
export const SRC = {
  V1: 'AEGIS-V1 src/sim/config.js',
  CAD: 'team CAD (public/team/js/rocker_bogie.js GEO) x K',
  BC: 'V1 BELLY_CARRY (Fusion AEGIS_PROTO_v1_9, docs/changes/BELLY_CARRY.md)',
  USER: 'user decision (Nov 2026)',
  SPEC: 'AEGIS-V2 rebuild brief (docs/agent-prompts/REBUILD_PROMPT.md)',
  REQ: 'docs/REQUIREMENTS.md',
  RAT: 'docs/DESIGN_RATIONALE.md',
  WONG: 'Wong, Theory of Ground Vehicles; Carrier et al., Lunar Sourcebook ch.9',
  IAU: 'NASA lunar fact sheet / IAU',
  OUSTER: 'Ouster OS1 rev7 datasheet',
  VEX: 'VEX V5 product specifications',
  PROTO: 'CLAUDE.md prototype directives',
  V1HEALTH: 'AEGIS-V1 src/sim/health.js',
  V1DOCK: 'AEGIS-V1 POWER_DOCK (docs/LUNAR_CHARGING.md)',
} as const;

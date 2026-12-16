// Randomised M1-style driving scenarios for training: same seed and level always give the same scenario.
// Level 0: smooth ground, level 1: rocks, level 2: rocks and a larger start offset.
import type { SimOptions } from '../sim.ts';
import { siteLayout } from '../../physics/terrain.ts';

export interface Scenario { opts: SimOptions; goal: { x: number; z: number }; maxS: number }

/** Small deterministic generator (mulberry32) so a scenario depends only on (seed, level). */
function rng(seed: number): () => number {
  let a = (seed ^ 0x9e3779b9) >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Start jitter (m lateral, rad yaw) per level and the time limit (s): the staging run is ~270 m at 1 m/s. [ASSUMED] */
const LATERAL = [0, 3, 12] as const, YAW = [0, 0.1, 0.5] as const, MAX_S = 900;

export function makeScenario(seed: number, level: 0 | 1 | 2): Scenario {
  const site = siteLayout(() => 0), r = rng(seed * 7 + level), lat = (r() * 2 - 1) * LATERAL[level], dy = (r() * 2 - 1) * YAW[level];
  const start = { x: site.start.x + site.l.x * lat, z: site.start.z + site.l.z * lat, yaw: site.heading + dy };
  return { opts: { seed, rocks: level > 0, start }, goal: { x: site.staging.x, z: site.staging.z }, maxS: MAX_S };
}

// npm run golden [-- ID ...]: runs each golden scenario headless and writes replays/<id>.json:
// the sim options, the command log, a state hash every CHECK_S (or the scenario's checkS) of sim time and the final hash and report.
// tests/fast/golden.test.ts (short ones) and tests/slow/golden.test.ts (all) replay the logs and compare every hash.
// Regenerate only after an intended behaviour change, and say why in CHANGES.md.
import { writeFileSync, mkdirSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import type { MissionId } from '../src/exec/commands.ts';
import { Sim, type LoggedCommand, type SimOptions } from '../src/exec/sim.ts';

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');

export interface Scenario { id: string; title: string; opts: SimOptions; missions: MissionId[]; maxS: number; fast: boolean; checkS?: number }
export interface Golden {
  id: string; title: string; opts: SimOptions; missions: MissionId[];
  log: LoggedCommand[]; checkpoints: { tick: number; hash: string }[];
  final: { tick: number; t: number; hash: string; ok: boolean; mission: string; report: Record<string, unknown> };
}

export const CHECK_S = 30;
const S1 = { seed: 1 } as const;
export const SCENARIOS: Scenario[] = [
  { id: 'M1', title: 'drive to staging', opts: S1, missions: ['M1'], maxS: 300, fast: true },
  { id: 'M2', title: 'line up and straddle the first module', opts: S1, missions: ['M2'], maxS: 600, fast: true },
  { id: 'M3', title: 'pick up the first module', opts: S1, missions: ['M3'], maxS: 1500, fast: false },
  { id: 'M4', title: 'pick up, then carry to the port approach', opts: S1, missions: ['M3', 'M4'], maxS: 5000, fast: false },
  { id: 'M5', title: 'pick up, carry and berth inside the capture window', opts: S1, missions: ['M3', 'M4', 'M5'], maxS: 5000, fast: false },
  { id: 'CY', title: 'full round: one module to a port, then back to the dock', opts: S1, missions: ['CY'], maxS: 8000, fast: false },
  { id: 'M6', title: 'full logistics cycle, then park on the dock', opts: S1, missions: ['M6'], maxS: 30000, fast: false },
  { id: 'M7', title: 'dead reckoning over a 2 km loop', opts: S1, missions: ['M7'], maxS: 3000, fast: false },
  { id: 'M8', title: 'box cargo: pick CC-20B and berth it', opts: S1, missions: ['M8'], maxS: 6000, fast: false },
  { id: 'M9', title: 'scout lead with hazard sharing and replanning', opts: S1, missions: ['M9'], maxS: 2000, fast: false },
  { id: 'M10', title: 'hub controller lost on the move, rover still arrives', opts: S1, missions: ['M10'], maxS: 2000, fast: false },
  { id: 'NP', title: 'night park in place on the demo sun, dock out of reach', opts: { seed: 1, sun: 'demo', phase0: 0.45 }, missions: ['NP'], maxS: 900, fast: true },
  { id: 'NP-real', title: 'return to dock, then park through the real 354 h lunar night', opts: S1, missions: ['RTD', 'NP'], maxS: 3_000_000, fast: false, checkS: 3600 },
];

/** Runs a scenario: each mission is submitted when the last one ends (local source, no link delay). */
export async function record(sc: Scenario): Promise<Golden> {
  const sim = await Sim.create(sc.opts);
  const checkpoints: Golden['checkpoints'] = [];
  const every = Math.round((sc.checkS ?? CHECK_S) * 120);
  let next = every, ok = true;
  const until = (pred: () => boolean, maxS: number): boolean => {
    const end = sim.tick + Math.round(maxS * 120);
    while (sim.tick < end && !pred()) {
      sim.step();
      if (sim.tick >= next) { checkpoints.push({ tick: sim.tick, hash: sim.hash() }); next = sim.tick + every; }
    }
    return pred();
  };
  for (const id of sc.missions) {
    const r = sim.submit({ kind: 'mission', id }, 'local');
    if (!r.accepted) throw new Error(`${sc.id}: ${id} refused: ${r.reason}`);
    if (!until(() => sim.exec.mission === '', sc.maxS)) { ok = false; break; }
    if (sim.exec.report.result !== undefined && sim.exec.report.result !== 'done') ok = false;
  }
  return {
    id: sc.id, title: sc.title, opts: sc.opts, missions: sc.missions, log: sim.log, checkpoints,
    final: { tick: sim.tick, t: +sim.t.toFixed(3), hash: sim.hash(), ok, mission: sim.exec.mission, report: JSON.parse(JSON.stringify(sim.exec.report)) as Record<string, unknown> },
  };
}

/** Replays a golden file; returns the first mismatch, or null when every checkpoint and the final hash agree. */
export async function verify(g: Golden): Promise<string | null> {
  const sim = await Sim.create(g.opts);
  sim.replay(g.log);
  for (const cp of [...g.checkpoints, { tick: g.final.tick, hash: g.final.hash }]) {
    while (sim.tick < cp.tick) sim.step();
    if (sim.tick !== cp.tick) return `tick ${sim.tick} overshot checkpoint ${cp.tick}`;
    const h = sim.hash();
    if (h !== cp.hash) return `hash differs at tick ${cp.tick} (t ${(cp.tick / 120).toFixed(1)} s): ${h} != ${cp.hash}`;
  }
  return null;
}

export const goldenPath = (id: string): string => join(ROOT, 'replays', `${id}.json`);

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const want = process.argv.slice(2);
  mkdirSync(join(ROOT, 'replays'), { recursive: true });
  for (const sc of SCENARIOS.filter((s) => !want.length || want.includes(s.id))) {
    const t0 = performance.now();
    const g = await record(sc);
    writeFileSync(goldenPath(sc.id), `${JSON.stringify(g)}\n`);
    console.log(`${sc.id.padEnd(8)} ${g.final.ok ? 'ok  ' : 'FAIL'} sim ${g.final.t.toFixed(0).padStart(8)} s  ${g.checkpoints.length} checkpoints  ${((performance.now() - t0) / 1000).toFixed(1)} s wall  ${g.final.hash}`);
  }
}

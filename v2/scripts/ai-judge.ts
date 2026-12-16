// Scripted autonomy vs a learned policy on identical seeds.
//   node scripts/ai-judge.ts --weights policy.json --seeds 0..50 --missions M1,M2,CY [--level 0] [--max-s 900] [--out ../docs/ai/LEARNED_DRIVER_RESULTS.md]
// Per seed the missions run in sequence on one Sim (like tests/lib/missions.ts) with the same scenario for both drivers.
// The learned policy only replaces the follower's speed/curvature; the executive, guard, FDIR and watchdog are unchanged.
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { Sim } from '../src/exec/sim.ts';
import type { MissionId } from '../src/exec/commands.ts';
import { loadPolicy, type Policy } from '../src/exec/ai/policy.ts';
import { makeScenario } from '../src/exec/ai/scenarios.ts';

const arg = (k: string, d: string): string => { const i = process.argv.indexOf(`--${k}`); return i >= 0 ? process.argv[i + 1]! : d; };
const [a, b] = arg('seeds', '0..2').split('..').map(Number) as [number, number];
const missions = arg('missions', 'M1').split(',') as MissionId[];
const level = Number(arg('level', '0')) as 0 | 1 | 2;
const maxS = Number(arg('max-s', '900'));
const out = arg('out', '../docs/ai/LEARNED_DRIVER_RESULTS.md');
const policy: Policy = loadPolicy(JSON.parse(readFileSync(arg('weights', 'policy.json'), 'utf8')));

interface Row { ok: boolean; timeS: number; kWh: number; minTip: number; faults: number }

async function runSeed(seed: number, driver: 'scripted' | 'learned'): Promise<Map<string, Row>> {
  const sim = await Sim.create(makeScenario(seed, level).opts);
  if (driver === 'learned') sim.setPolicy(policy);
  let faults = 0, minTip = 1;
  sim.bus.on('fault', (d) => { if (d.active) faults++; });
  const rows = new Map<string, Row>();
  for (const id of missions) {
    const f0 = faults; minTip = 1;
    const accepted = sim.submit({ kind: 'mission', id }, 'local').accepted;
    const t0 = sim.t;
    let ok = false;
    if (accepted) {
      const end = sim.t + maxS;
      while (sim.exec.mission !== '' && sim.t < end) {
        sim.advance(1);
        minTip = Math.min(minTip, sim.exec.tipF);
      }
      ok = sim.exec.mission === '' && sim.exec.report.result === 'done';
      if (sim.exec.mission !== '') sim.submit({ kind: 'estop' } as never, 'local');
    }
    rows.set(id, { ok, timeS: sim.t - t0, kWh: Number(sim.exec.report.loadKWh ?? 0), minTip, faults: faults - f0 });
    if (!ok) break; // later missions depend on this one
  }
  return rows;
}

const seeds: number[] = [];
for (let s = a; s < b; s++) seeds.push(s);
const lines = ['# Learned driver vs scripted autonomy', '', `Seeds ${a}..${b} (${seeds.length}), level ${level}, time limit ${maxS} s per mission. Same scenario per seed for both drivers.`, '',
  '| mission | driver | success | mean time (s) | mean energy (kWh) | min tip margin | faults |', '|---|---|---|---|---|---|---|'];
const all = new Map<string, Row[]>();
for (const driver of ['scripted', 'learned'] as const) for (const seed of seeds) {
  for (const [id, r] of await runSeed(seed, driver)) { const k = `${id}|${driver}`; all.set(k, [...(all.get(k) ?? []), r]); }
}
const mean = (xs: number[]): number => (xs.length ? xs.reduce((p, c) => p + c, 0) / xs.length : NaN);
for (const id of missions) for (const driver of ['scripted', 'learned'] as const) {
  const rs = all.get(`${id}|${driver}`) ?? [];
  const okN = rs.filter((r) => r.ok).length;
  lines.push(`| ${id} | ${driver} | ${okN}/${seeds.length} | ${mean(rs.filter((r) => r.ok).map((r) => r.timeS)).toFixed(0)} | ${mean(rs.filter((r) => r.ok).map((r) => r.kWh)).toFixed(2)} | ${rs.length ? Math.min(...rs.map((r) => r.minTip)).toFixed(2) : 'n/a'} | ${rs.reduce((p, r) => p + r.faults, 0)} |`);
}
mkdirSync(dirname(out), { recursive: true });
writeFileSync(out, lines.join('\n') + '\n');
console.log(lines.join('\n'));

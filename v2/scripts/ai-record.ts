// Record expert (scripted follower) demonstrations for behaviour cloning.
//   node scripts/ai-record.ts --seeds 0..N --level L --out data/expert.bin [--max-steps S]
// Seeds are a half-open range a..b. Each row is Float32 [obs(OBS_DIM)..., speedFrac, curvFrac]; data/expert.json is the header
// {obsDim, n, seeds, level}. One row per policy step (12 ticks); parked macro-steps are skipped.
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { Sim } from '../src/exec/sim.ts';
import { OBS_DIM, buildObs } from '../src/exec/ai/obs.ts';
import { expertAction } from '../src/exec/ai/expert.ts';
import { done, snapOf } from '../src/exec/ai/reward.ts';
import { makeScenario } from '../src/exec/ai/scenarios.ts';

const HOLD = 12;
const arg = (k: string, d: string): string => { const i = process.argv.indexOf(`--${k}`); return i >= 0 ? process.argv[i + 1]! : d; };
const [a, b] = arg('seeds', '0..1').split('..').map(Number) as [number, number];
const level = Number(arg('level', '0')) as 0 | 1 | 2;
const out = arg('out', 'data/expert.bin');
const maxSteps = Number(arg('max-steps', '100000'));
const seeds: number[] = [];
for (let s = a; s < b; s++) seeds.push(s);

const rows: number[] = [];
const obs = new Float32Array(OBS_DIM);
let n = 0;
for (const seed of seeds) {
  const scn = makeScenario(seed, level);
  const sim = await Sim.create(scn.opts);
  sim.submit({ kind: 'mission', id: 'M1' }, 'local'); sim.step();
  for (let k = 0; k < maxSteps; k++) {
    buildObs(sim, obs);
    const act = expertAction(sim);
    for (const v of obs) rows.push(v);
    rows.push(act[0], act[1]); n++;
    for (let t = 0, g = 0; t < HOLD && g < 100000; g++) { const m = sim.macro; sim.step(); if (sim.macro === m) t++; }
    if (done(snapOf(sim, scn), scn, sim.t).done) break;
  }
}
mkdirSync(dirname(out), { recursive: true });
writeFileSync(out, Buffer.from(new Float32Array(rows).buffer));
writeFileSync(out.replace(/\.bin$/, '') + '.json', JSON.stringify({ obsDim: OBS_DIM, n, seeds, level }));
console.log(`recorded ${n} rows from ${seeds.length} seeds -> ${out}`);

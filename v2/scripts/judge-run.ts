// Independent headless M6 trial. Each process gets a fresh world and energy ledger.
import assert from 'node:assert/strict';
import { CARGO_MANIFEST } from '../src/params/cargo.ts';
import { MI } from '../src/params/mission.ts';
import { P } from '../src/params/vehicle.ts';
import { runMissions } from '../tests/lib/missions.ts';

const seed = Number(process.argv[2] ?? 1);
assert.ok(Number.isSafeInteger(seed) && seed >= 0 && seed <= 0xffffffff);
const {sim, runs} = await runMissions(['M6'], MI.cycleLimit, {seed});
const r = runs[0]!;
const rep = r.report;
console.log(JSON.stringify({seed, delivered: sim.world().berthed, parked: sim.world().docked, ...rep}, null, 2));
assert.equal(rep.result, 'done');
assert.equal(sim.world().berthed, CARGO_MANIFEST.length);
assert.ok(sim.world().docked && Number(rep.dockOffset) < 0.1);
assert.ok(Number(rep.elapsedS) > 0 && Math.abs(r.t - Number(rep.elapsedS)) < 0.02);
assert.ok(Number(rep.pathM) > 9000 && Number(rep.loadKWh) > 0);
for (const {id} of CARGO_MANIFEST) {
  const value = (field: string) => Math.abs(Number(rep[id + '.' + field]));
  assert.ok(value('lateralMm') <= P.captureLat * 1000 && value('verticalMm') <= P.captureLat * 1000);
  assert.ok(value('yawDeg') <= P.captureYaw * 180 / Math.PI);
  assert.ok(value('peakN') > 0 && value('peakN') <= MI.dockContactLimit);
}

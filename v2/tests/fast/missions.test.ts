// Short missions end to end on the generated map: M1, M2, M3 then M4 and M5 (pick, carry, berth), a refused
// mission with its reason, and a stranded night park on the demo sun.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { MI } from '../../src/params/mission.ts';
import { P as PT } from '../../src/params/vehicle.ts';
import { Sim } from '../../src/exec/sim.ts';
import { runMissions, why } from '../lib/missions.ts';

test('M1 drives to staging', async () => {
  const { runs: [r] } = await runMissions(['M1'], 300);
  assert.ok(r!.ok, why(r!)); assert.equal(r!.report.result, 'done', why(r!));
});

test('M2 lines up and straddles the first module', async () => {
  const { sim, runs: [r] } = await runMissions(['M2'], 600);
  assert.equal(r!.report.result, 'done', why(r!));
  assert.ok(Math.abs(Number(r!.report.lineLat)) < 0.05, `line-up lateral ${r!.report.lineLat}`);
  assert.equal(sim.world().carrying, -1);
});

test('M3 picks up, M4 carries to the port approach, M5 berths inside the capture window', async () => {
  const { sim, runs } = await runMissions(['M3', 'M4', 'M5'], 1500);
  for (const r of runs) assert.equal(r.report.result, 'done', why(r));
  const cap = runs[2]!.events.find((e) => e.includes('"captured"'));
  assert.ok(cap, why(runs[2]!));
  const lat = Number(/lat (-?[\d.]+) mm/.exec(cap)![1]) / 1000;
  assert.ok(Math.abs(lat) <= PT.captureLat, cap);
  assert.equal(sim.world().berthed, 1);
  assert.equal(sim.world().carrying, -1);
});

test('a mission is refused with the reason the operator sees', async () => {
  const sim = await Sim.create({ seed: 1 });
  const r = sim.submit({ kind: 'mission', id: 'M4' }, 'local');
  assert.equal(r.accepted, false); assert.match(r.reason, /not carrying a module/);
  assert.match(sim.submit({ kind: 'mission', id: 'M5' }, 'local').reason, /not carrying/);
  sim.submit({ kind: 'survival', mode: 'on' }, 'local');
  sim.advance(1);
  assert.match(sim.submit({ kind: 'mission', id: 'M1' }, 'local').reason, /survival/);
});

test('night park on the demo sun with the dock out of reach: stops and survives the night in place', async () => {
  const { runs: [r] } = await runMissions(['NP'], 900, { sun: 'demo', phase0: 0.45 });
  assert.equal(r!.report.result, 'done', why(r!));
  assert.equal(r!.report.survived, true, why(r!));
  assert.ok(Number(r!.report.minSoc) > MI.reserveSoc, why(r!));
});

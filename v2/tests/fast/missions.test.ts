// Short missions end to end on the generated map: M1, M2, M3 then M4 and M5 (pick, carry, berth), a refused
// mission with its reason, and a stranded night park on the demo sun.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { MI } from '../../src/params/mission.ts';
import { P as PT } from '../../src/params/vehicle.ts';
import { Sim } from '../../src/exec/sim.ts';
import { W } from '../../src/params/world.ts';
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
  const { sim, runs } = await runMissions(['M3', 'M4', 'M5'], 5000);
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

test('leaving the charging bay: backs straight out of the dust shed without touching its walls', async () => {
  const { sim } = await runMissions(['RTD'], 4000);
  assert.ok(sim.sys.dock.coupled, 'docked');
  const s = sim.site;
  assert.ok(sim.submit({ kind: 'mission', id: 'M1' }, 'local').accepted);
  let worst = Infinity;
  sim.runUntil((m) => {
    const p = m.phys.pose, dx = p.x - s.dock.x, dz = p.z - s.dock.z;
    const c = Math.abs(Math.cos(p.yaw - s.heading)), n = Math.abs(Math.sin(p.yaw - s.heading));
    // footprint half extents 2.55 m long x 2.5 m wide, projected on the shed axes
    const along = Math.abs(dx * s.t.x + dz * s.t.z) - (2.55 * c + 2.5 * n);
    const gap = W.shedHalfW - W.shedWallT / 2 - Math.abs(dx * s.l.x + dz * s.l.z) - (2.5 * c + 2.55 * n);
    if (along < W.shedHalfL && Math.abs(dx * s.l.x + dz * s.l.z) < W.shedHalfW) worst = Math.min(worst, gap);
    return m.exec.mission === '';
  }, 4000);
  assert.equal(sim.exec.report.result, 'done');
  assert.ok(worst > 0.5, `closest wall gap ${worst.toFixed(2)} m`);
});

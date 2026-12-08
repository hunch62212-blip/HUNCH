// Long missions end to end: the full logistics cycle (M6), dead reckoning (M7), box cargo (M8),
// fault on the move (M10), and return to dock followed by a night park over the real 354 h lunar night.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { CARGO_MANIFEST } from '../../src/params/cargo.ts';
import { MI } from '../../src/params/mission.ts';
import { Sim } from '../../src/exec/sim.ts';
import { runMissions, why } from '../lib/missions.ts';

test('M6 full logistics cycle: every module berthed, then parked on the dock', async () => {
  const { sim, runs: [r] } = await runMissions(['M6'], 30000);
  assert.equal(r!.report.result, 'done', why(r!));
  assert.equal(sim.world().berthed, CARGO_MANIFEST.length);
  assert.equal(sim.world().docked, true);
  assert.ok(Number(r!.report.dockOffset) < 0.1, why(r!));
});

test('CY haul: one press moves every module, charging only at the end', async () => {
  const { sim, runs: [r] } = await runMissions(['CY'], 30000);
  assert.equal(r!.report.result, 'done', why(r!));
  assert.equal(sim.world().berthed, CARGO_MANIFEST.length);
  assert.equal(sim.world().docked, true);
  assert.ok(Number(r!.report.dockOffset) < 0.1, why(r!));
});

test('CY with the pack at the charging level: one module, then the dock charges', async () => {
  const sim = await Sim.create({ seed: 1 });
  const E = sim.sys.power.bat.E, full = sim.sys.power.bat.stored() / sim.sys.power.bat.soc() / E.length;
  E.fill(0.24 * full);
  assert.ok(sim.submit({ kind: 'mission', id: 'CY' }, 'local').accepted);
  sim.runUntil((s) => s.exec.mission === '', 8000);
  assert.equal(sim.exec.report.result, 'done', JSON.stringify(sim.exec.report));
  assert.equal(sim.world().berthed, 1);
  assert.equal(sim.world().docked, true);
  sim.advance(60);
  assert.equal(sim.sys.power.bat.charging, true);
  assert.ok(sim.sys.dock.deliveredW > 0, 'dock delivering');
});

test('M7 dead reckoning over a 2 km loop stays inside the 5 % limit', async () => {
  const { runs: [r] } = await runMissions(['M7'], 3000);
  assert.equal(r!.report.result, 'done', why(r!));
  assert.ok(Number(r!.report.distance) > 1900);
  assert.equal(r!.report.drOk, true, why(r!));
});

test('M8 box cargo: pick CC-20B and berth it', async () => {
  const { runs: [r] } = await runMissions(['M8'], 6000);
  assert.equal(r!.report.result, 'done', why(r!));
  assert.ok(r!.events.some((e) => e.includes('"captured"')));
});

test('M11 container haul: deadlift CC-20B, set it down at the drop-off, return to the start', async () => {
  const { sim, runs: [r] } = await runMissions(['M11'], 8000);
  assert.equal(r!.report.result, 'done', why(r!));
  const c = sim.phys.cargo.find((q) => q.id === 'CC-20B')!;
  assert.equal(c.phase, 'ground');
  const d = sim.site.drop;
  assert.ok(Math.hypot(c.x - d.x, c.z - d.z) < 6, `container ${Math.hypot(c.x - d.x, c.z - d.z).toFixed(1)} m from the drop-off`);
});

test('M10 hub controller lost on the move: detected, responded to, the rover arrives', async () => {
  const { runs: [r] } = await runMissions(['M10'], 2000);
  assert.equal(r!.report.faultDetected, true, why(r!));
  assert.equal(r!.report.arrived, true, why(r!));
});

test('RTD then night park through the real lunar night on the dock', async () => {
  const { sim, runs } = await runMissions(['RTD', 'NP'], 3_000_000);
  assert.equal(runs[0]!.report.result, 'done', why(runs[0]!));
  assert.equal(runs[1]!.report.result, 'done', why(runs[1]!));
  assert.equal(runs[1]!.report.nightParkOk, true, why(runs[1]!));
  assert.ok(Number(runs[1]!.report.minSoc) >= MI.nightParkMinSoc);
  assert.ok(sim.macro > 1000, 'night taken in macro-steps');
});

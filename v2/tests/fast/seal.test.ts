import { test } from 'node:test';
import assert from 'node:assert/strict';
import { P } from '../../src/params/vehicle.ts';
import { Sim } from '../../src/exec/sim.ts';
import { pressureLoss } from '../../src/systems/port.ts';
import { siteLayout, TestGround } from '../../src/physics/terrain.ts';

test('outer wipe and inner seal: pressure loss grows with time and contamination', () => {
  const loss = pressureLoss(P.sealDust, P.leakCheckS);
  assert.equal(pressureLoss(1, 0), 0);
  assert.ok(pressureLoss(0, P.leakCheckS) < loss && loss < P.maxLoss);
  assert.ok(pressureLoss(1, P.leakCheckS) > P.maxLoss);
  assert.ok(pressureLoss(NaN, P.leakCheckS) > P.maxLoss);
});

test('contaminated port retains cargo and inhibits hatch across restore and reset', async () => {
  const ground = new TestGround(), site = siteLayout(() => 0);
  const sim = await Sim.create({ ground, site });
  const p = sim.sys.ports, events: string[] = [];
  sim.bus.on('berth', e => events.push(e.kind));
  p.dust[0] = 1;
  const snap = p.snapshot();
  p.dust[0] = 0;
  p.restore(snap);
  assert.equal(p.dust[0], 1);
  sim.phys.lift.carried = 0;
  p.state[0] = 3; // latched
  p.step(P.leakCheckS, sim.phys);
  p.step(P.hatchS + 1, sim.phys);
  sim.exec.step(0, 1 / 120);
  assert.equal(sim.exec.mode, 'safe');
  sim.submit({kind: 'reset'}, 'local');
  sim.exec.step(1, 1 / 120);
  assert.equal(sim.exec.mode, 'safe');
  assert.equal(p.stateOf(0), 'seal-failed');
  assert.equal(sim.phys.lift.carried, 0);
  assert.deepEqual(events, ['seal-failed']);
});

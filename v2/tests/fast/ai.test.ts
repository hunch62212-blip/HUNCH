// Learned driver: observation/action spec, env, policy runtime and the executive seam.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Sim } from '../../src/exec/sim.ts';
import { OBS_DIM, OBS_NAMES, actionToCommand, buildObs } from '../../src/exec/ai/obs.ts';
import { D } from '../../src/params/vehicle.ts';

test('obs length equals OBS_DIM and names match', async () => {
  const sim = await Sim.create({ seed: 1 });
  const o = buildObs(sim, new Float32Array(OBS_DIM));
  assert.equal(o.length, OBS_DIM);
  assert.equal(OBS_NAMES.length, OBS_DIM);
});

test('obs is finite on a fresh sim and after driving', async () => {
  const sim = await Sim.create({ seed: 1 });
  const o = new Float32Array(OBS_DIM);
  assert.ok(buildObs(sim, o).every(Number.isFinite));
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  sim.advance(20);
  assert.ok(buildObs(sim, o).every((x) => Number.isFinite(x) && Math.abs(x) <= 1.0001));
});

test('actionToCommand clamps 5 to the max speed', () => {
  const c = actionToCommand([5, 0], false);
  assert.equal(c.kind, 'drive');
  assert.ok(Math.abs(c.v - D.speedEmpty) < 1e-9);
});

test('actionToCommand(NaN) gives v=0,w=0', () => {
  const c = actionToCommand([NaN, NaN], false);
  assert.equal(c.v, 0);
  assert.equal(c.w, 0);
});

import { expertAction } from '../../src/exec/ai/expert.ts';

test('expert action stays in [-1,1] while M1 drives and the rover moves', async () => {
  const sim = await Sim.create({ seed: 1 });
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  let moving = 0;
  for (let i = 0; i < 40; i++) {
    sim.advance(1);
    const a = expertAction(sim);
    assert.ok(a.every((x) => Number.isFinite(x) && Math.abs(x) <= 1.0001), `bad action ${a}`);
    if (a[0]! > 0.05) moving++;
  }
  assert.ok(moving > 5, 'expert never commanded speed');
});

test('scripted driver completes M1 on seed 1 within 300 s (baseline for the learned driver)', async () => {
  const sim = await Sim.create({ seed: 1 });
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  assert.ok(sim.runUntil((s) => s.exec.mission === '', 300));
});

import { done, snapOf, stepReward, type Snap } from '../../src/exec/ai/reward.ts';
import { makeScenario } from '../../src/exec/ai/scenarios.ts';

const snap = (o: Partial<Snap> = {}): Snap => ({ dist: 100, tip: 1, soc: 0.8, fault: false, pinned: false, ...o });

test('same seed gives identical scenario, different seeds differ', () => {
  assert.deepEqual(makeScenario(7, 2), makeScenario(7, 2));
  assert.notDeepEqual(makeScenario(7, 2).opts.start, makeScenario(8, 2).opts.start);
  assert.equal(makeScenario(3, 0).opts.rocks, false);
  assert.equal(makeScenario(3, 1).opts.rocks, true);
});

test('reward is higher closer to goal', () => {
  assert.ok(stepReward(snap({ dist: 100 }), snap({ dist: 99 })) > stepReward(snap({ dist: 100 }), snap({ dist: 100 })));
  assert.ok(stepReward(snap({ dist: 100 }), snap({ dist: 101 })) < 0);
});

test('tilt below margin gives negative reward', () => {
  assert.ok(stepReward(snap(), snap({ tip: 0.1 })) < stepReward(snap(), snap({ tip: 0.9 })));
  assert.ok(stepReward(snap(), snap({ fault: true })) < 0);
});

test('done true on goal within 2 m, false at 50 m, failure on fault or timeout', async () => {
  const scn = makeScenario(1, 0);
  assert.deepEqual(done(snap({ dist: 1.9 }), scn, 10), { done: true, success: true });
  assert.deepEqual(done(snap({ dist: 50 }), scn, 10), { done: false, success: false });
  assert.deepEqual(done(snap({ dist: 50, fault: true }), scn, 10), { done: true, success: false });
  assert.deepEqual(done(snap({ dist: 50 }), scn, scn.maxS + 1), { done: true, success: false });
  const sim = await Sim.create(scn.opts);
  assert.ok(snapOf(sim, scn).dist > 100);
});

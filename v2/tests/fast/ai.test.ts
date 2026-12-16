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

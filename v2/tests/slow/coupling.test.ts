import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Sim } from '../../src/exec/sim.ts';

test('M8 contaminated collar aborts the autonomous delivery before opening', async () => {
  const sim = await Sim.create({seed: 1, dirtySeal: true});
  const events: string[] = [];
  sim.bus.on('berth', e => events.push(e.kind));
  assert.ok(sim.submit({kind:'mission', id:'M8'}, 'local').accepted);
  assert.ok(sim.runUntil(s => s.exec.mission === '', 6000));
  sim.advance(60);
  assert.equal(sim.exec.report.result, 'abort');
  assert.equal(sim.exec.mode, 'safe');
  assert.equal(sim.world().berthed, 0);
  assert.ok(sim.phys.lift.carried >= 0);
  assert.ok(events.includes('latched') && events.includes('seal-failed'));
  assert.ok(!events.includes('hatch-open') && !events.includes('leak-ok'));
});

test('one pod: secure the carrier, retain it through transit and hand it to the port', async () => {
  const sim = await Sim.create({seed: 1, singlePod: true});
  assert.equal(sim.phys.cargo.length, 1);
  assert.equal(sim.phys.cargo[0]!.type, 'single');
  for (const id of ['M3','M4','M5'] as const) {
    assert.ok(sim.submit({kind:'mission', id}, 'local').accepted);
    let lost = false;
    assert.ok(sim.runUntil(s => {
      if (id === 'M4' && s.phys.lift.carried !== 0) lost = true;
      return s.exec.mission === '';
    }, 5000));
    assert.equal(lost, false);
    assert.equal(sim.exec.report.result, 'done', JSON.stringify(sim.exec.report));
    if (id !== 'M5') assert.equal(sim.phys.lift.carried, 0);
    if (id === 'M4') assert.ok(Number(sim.exec.report.pathM) > 1800);
  }
  assert.equal(sim.phys.cargo[0]!.phase, 'berthed');
  assert.equal(sim.exec.report['CP-01.port'], 1);
});

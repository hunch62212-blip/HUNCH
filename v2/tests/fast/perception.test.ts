import assert from 'node:assert/strict';
import { test } from 'node:test';
import { Frame, HazardMap } from '../../src/exec/nav.ts';
import { TestGround } from '../../src/physics/terrain.ts';
import { SN } from '../../src/params/sensors.ts';
import { BEAMS, inLens, NOSE } from '../../src/systems/optics.ts';
import { Sim } from '../../src/exec/sim.ts';
import { F, FRAME_LEN, packFrame } from '../../src/app/worker/frame.ts';

test('perception: lens rejects rear, peripheral, near and distant rocks and marks only visible cells', () => {
  const g = new TestGround(), f = new Frame(), map = new HazardMap(80);
  for (const [x, z] of [[20, 0], [-20, 0], [8, 18], [4, 0], [45, 0]] as const) g.addRock(x, z, 0.7, 1);
  map.scan(g, f, 1);
  assert.equal(map.n, 1);
  assert.equal(map.h[0], 20);
  assert.equal(map.isSeen(18, 2), true);
  assert.equal(map.isSeen(-18, 2), false);
  assert.equal(map.isSeen(2, 2), false);
  f.set(0, 0, Math.PI, 0, 0, Math.PI);
  map.scan(g, f, 1);
  assert.equal(map.n, 2);
  assert.equal(map.isSeen(-18, 2), true);
  assert.equal(map.isSeen(18, 2), true, 'past observations persist');
});

test('perception: attitude, terrain and intervening boulders affect visibility', () => {
  const g = new TestGround(), f = new Frame(), map = new HazardMap(80);
  g.addRock(22, 0, 0.8, 1);
  map.scan(g, f, 1, false, true, 0, 1);
  assert.equal(map.n, 0);
  g.heightAt = (x) => x >= 10 && x <= 12 ? 6 : 0;
  map.scan(g, f, 1);
  assert.equal(map.n, 0); assert.equal(map.isSeen(22, 2), false);
  g.heightAt = () => 0;
  g.addRock(14, 0, 2.5, 4);
  map.scan(g, f, 1);
  assert.equal(map.n, 1); assert.equal(map.h[0], 14);
});

test('perception: night restricts depth to the headlamp, dust shortens range, offline clears current returns', () => {
  const g = new TestGround(), f = new Frame(), map = new HazardMap(80);
  g.addRock(11, 0, 0.8, 1); g.addRock(29, 0, 0.8, 1);
  assert.equal(inLens(NOSE + 7, 1, 7, SN.nightRange, false), true);
  assert.equal(inLens(NOSE + 7, 1, 7, SN.nightRange, true), false);
  map.scan(g, f, 1, true);
  assert.equal(map.range, SN.nightRange); assert.equal(map.n, 1);
  map.scan(g, f, 0.4); assert.equal(map.n, 1);
  map.scan(g, f, 1); assert.equal(map.n, 2);
  map.scan(g, f, 0); assert.equal(map.range, 0); assert.ok(map.rough > 1e6);
  assert.equal(map.n, 2, 'losing the camera preserves the map');
});

test('perception: first returns on left, right and rear survive a camera outage without revealing the surroundings', () => {
  const g = new TestGround(), f = new Frame(), map = new HazardMap(80);
  for (const m of BEAMS) {
    for (const d of [3.7, 2]) g.addRock(m.x + d * m.dx, m.z + d * m.dz, 0.5, 1.05);
  }
  g.addRock(-4, -3, 0.55, 1);
  map.scan(g, f, 0, true);
  assert.equal(map.n, 3);
  assert.ok(map.proximity.every((d) => Math.abs(d - 1.5) < 1e-6));
  assert.ok(!map.seen.some(Boolean));
  assert.ok(Math.abs(map.h[2]! - (BEAMS[0].z - 1.5)) < 1e-6, 'report surface, not hidden centre');
  assert.ok(map.h[1]! < 0.5, 'no access to the hidden rock radius');
  const restored = new HazardMap(80);
  restored.restore(map.snapshot(), map.seen);
  assert.deepEqual(restored.proximity, map.proximity);
  map.scan(g, f, 1, false, false);
  assert.ok(map.proximity.every((d) => d > SN.tofRange));
  map.clear(); assert.equal(map.n, 0);
});

test('perception: switching the camera off disables depth and visual odometry, then reacquires', async () => {
  const sim = await Sim.create({ seed: 1 }), f = new Float64Array(FRAME_LEN);
  sim.advance(0.5);
  sim.sys.input.cameraOn = false;
  sim.advance(0.5); packFrame(sim, f, []);
  assert.equal(f[F.depthRange], 0); assert.equal(f[F.cameraOn], 0);
  assert.equal(sim.sys.sensors.beta, 0);
  sim.sys.input.cameraOn = true;
  sim.advance(0.5); packFrame(sim, f, []);
  assert.ok(f[F.depthRange]! > 0); assert.equal(f[F.cameraOn], 1);
  assert.ok(Number.isFinite(sim.sys.sensors.speed));
});

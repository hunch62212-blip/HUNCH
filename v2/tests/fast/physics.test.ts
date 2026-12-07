import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Bus } from '../../src/core/bus.ts';
import type { SimEvents } from '../../src/core/events.ts';
import { Hasher } from '../../src/core/hash.ts';
import { ENV } from '../../src/params/env.ts';
import { MASS_BASE } from '../../src/params/mass.ts';
import { D, G, L as LIFT } from '../../src/params/vehicle.ts';
import { PhysicsWorld, type PhysOptions } from '../../src/physics/physworld.ts';
import type { DriveCmd } from '../../src/physics/rover.ts';
import { sinkage, WheelSoil } from '../../src/physics/soil.ts';
import { generateTerrain, TestGround } from '../../src/physics/terrain.ts';

const cmd = (v = 0, accel = 0.5, extra: Partial<DriveCmd> = {}): DriveCmd => ({ vL: v, vR: v, accel, brake: false, estop: false, ...extra });
const run = (w: PhysicsWorld, c: DriveCmd, seconds: number): void => { for (let i = 0; i < Math.round(seconds * 120); i++) w.step(c); };
const flat = (opts: Partial<PhysOptions> = {}, g = new TestGround()): Promise<PhysicsWorld> =>
  PhysicsWorld.create(g, { start: { x: 0, z: 0, yaw: 0 }, collide: false, ...opts });
const mg = MASS_BASE.mass * ENV.g;

test('terrain generation is deterministic per seed', () => {
  const h = (seed: number): string => {
    const t = generateTerrain({ seed, n: 256 });
    const k = new Hasher().arr(t.h);
    if (t.rocks) k.arr(t.rocks.x).arr(t.rocks.r);
    return k.hex();
  };
  assert.equal(h(11), h(11));
  assert.notEqual(h(11), h(12));
});

test('Bekker sinkage: about 2.5 cm empty and 6.2 cm loaded per wheel', () => {
  const empty = sinkage(mg / 6), loaded = sinkage(((MASS_BASE.mass + 14940) * ENV.g) / 6);
  assert.ok(Math.abs(empty - 0.025) < 0.004, `empty ${empty}`);
  assert.ok(Math.abs(loaded - 0.062) < 0.006, `loaded ${loaded}`);
  const s = new WheelSoil();
  s.load(empty + (mg / 6) / D.tyreK, 0, 1, false);
  assert.ok(Math.abs(s.W - mg / 6) / (mg / 6) < 0.01, 'tyre + soil in series reproduces the load');
});

test('Rapier heightfield patch matches the ground (row/column orientation)', async () => {
  const g = new TestGround(); g.slopeX = 0.05; g.slopeZ = -0.12; g.base = 3;
  const w = await PhysicsWorld.create(g, { start: { x: 0, z: 0, yaw: 0 }, collide: true });
  for (const [x, z] of [[10, -20], [-30, 15], [25, 30], [-12.4, -33.3]] as const) {
    const y = w.castDown(x, z);
    assert.ok(Math.abs(y - g.heightAt(x, z)) < 1e-3, `(${x}, ${z}) ray ${y} vs ground ${g.heightAt(x, z)}`);
  }
});

test('settles on flat ground: weight carried, bogie loads balanced, sinkage plausible', async () => {
  const w = await flat();
  run(w, cmd(0, 0.5, { brake: true }), 4);
  const W = w.rover.W;
  const sum = W.reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(sum - mg) / mg < 0.01, `sum ${sum} vs ${mg}`);
  for (let i = 0; i < 6; i++) assert.ok(Math.abs(W[i]! - mg / 6) / (mg / 6) < 0.3, `wheel ${i} ${W[i]}`);
  assert.ok(Math.abs(W[2]! - W[4]!) / W[2]! < 0.05 && Math.abs(W[3]! - W[5]!) / W[3]! < 0.05, 'bogie wheels share load');
  assert.ok(Math.abs(w.pose.vy) < 1e-3 && Math.abs(w.pose.pitch) < 0.02 && Math.abs(w.pose.roll) < 0.01);
  for (let i = 0; i < 6; i++) assert.ok(w.rover.sink[i]! > 0.015 && w.rover.sink[i]! < 0.04, `sink ${w.rover.sink[i]}`);
  assert.ok(w.pose.tip > (25 * Math.PI) / 180, `tip margin ${w.pose.tip}`);
});

test('drives straight to the commanded speed and E-stop stops at the brake cap', async () => {
  const w = await flat();
  run(w, cmd(0), 1);
  run(w, cmd(2.0, 0.5), 10); // asks for 2 m/s at 0.5 m/s^2: the drive holds both caps
  assert.ok(Math.abs(w.pose.speed - D.speedCap) < 0.08, `speed ${w.pose.speed} capped at ${D.speedCap}`);
  assert.ok(Math.abs(w.pose.yaw) < 0.02, `yaw drift ${w.pose.yaw}`);
  assert.ok(w.rover.elecW > 0, 'drive draws power');
  const x0 = w.pose.x, v0 = w.pose.speed;
  let t = 0;
  while (w.pose.speed > 0.02 && t < 10) { w.step(cmd(2.0, 0.5, { estop: true })); t += 1 / 120; }
  const decel = v0 / t, dist = w.pose.x - x0;
  assert.ok(decel > 0.6 && decel < 1.1, `decel ${decel}`);
  assert.ok(dist < (v0 * v0) / (2 * 0.6) + 0.1, `stopping distance ${dist}`); // + brake application lag
  run(w, cmd(2.0, 0.5, { estop: true }), 2);
  assert.ok(Math.abs(w.pose.speed) < 0.02 && w.rover.holding, 'brakes hold after the E-stop');
});

test('skid-steer turns left for a faster right side', async () => {
  const w = await flat();
  run(w, cmd(0), 0.5);
  run(w, { vL: 0.3, vR: 0.7, accel: 0.3, brake: false, estop: false }, 16); // inside the 1 m/s speed cap
  assert.ok(w.pose.yawRate > 0.05, `yaw rate ${w.pose.yawRate}`);
  assert.ok(w.pose.yaw > 0.3, `yaw ${w.pose.yaw}`);
});

test('climbs a 0.35 m rock with one front wheel', async () => {
  const g = new TestGround();
  g.addRock(6, -G.halfTrack, 0.5, 0.35);
  const w = await flat({}, g);
  run(w, cmd(0), 0.5);
  let maxRoll = 0;
  for (let i = 0; i < 120 * 24; i++) { w.step(cmd(1.0, 0.3)); maxRoll = Math.max(maxRoll, Math.abs(w.pose.roll)); }
  assert.ok(w.pose.x > 12, `progress ${w.pose.x}`);
  assert.ok(maxRoll > 0.01, 'the body felt the rock');
  assert.ok(w.pose.tip > 0.3, 'stable after the rock');
});

test('tip margin shrinks on a side slope', async () => {
  const a = await flat();
  run(a, cmd(0, 0.5, { brake: true }), 3);
  const g = new TestGround(); g.slopeZ = (12 * Math.PI) / 180;
  const b = await flat({}, g);
  run(b, cmd(0, 0.5, { brake: true }), 3);
  const drop = a.pose.tip - b.pose.tip;
  assert.ok(drop > 0.15 && drop < 0.26, `margin drop ${drop} rad for a 12 deg slope`);
});

test('determinism: same inputs give the same hash; snapshot/restore replays exactly', async () => {
  const g = generateTerrain({ seed: 5, n: 256 });
  const mk = (): Promise<PhysicsWorld> => PhysicsWorld.create(g, { start: { x: 0, z: 0, yaw: 0.3 }, collide: true });
  const a = await mk(), b = await mk();
  const script = (w: PhysicsWorld, from: number, to: number): void => {
    for (let i = from; i < to; i++) w.step(cmd(i < 400 ? 1.5 : 0.5, 0.5, { vR: i < 400 ? 1.5 : 1.0 }));
  };
  script(a, 0, 600); script(b, 0, 600);
  assert.equal(a.hash().hex(), b.hash().hex());
  const snap = a.snapshot();
  script(a, 600, 900);
  const h1 = a.hash().hex();
  a.restore(snap);
  script(a, 600, 900);
  assert.equal(a.hash().hex(), h1);
});

test('belly carry: aligned pad gives pins, lift transfers the load, lowering releases it', async () => {
  const bus = new Bus<SimEvents>();
  const kinds: string[] = [];
  bus.on('capture', (e) => kinds.push(e.kind));
  const w = await flat({ cargo: [{ id: 'M1', type: 'cyl40', x: 0, z: 0, yaw: 0 }] }, new TestGround());
  // a fresh world with the bus
  const wb = await PhysicsWorld.create(new TestGround(), { start: { x: 0.03, z: -0.02, yaw: 0.01 }, collide: false, cargo: [{ id: 'M1', type: 'cyl40', x: 0, z: 0, yaw: 0 }] }, bus);
  assert.equal(w.cargo.length, 1);
  run(wb, cmd(0, 0.5, { brake: true }), 2);
  wb.setLiftTarget(LIFT.stroke);
  run(wb, cmd(0, 0.5, { brake: true }), 16);
  assert.deepEqual(kinds, ['pins']);
  wb.setLiftTarget(0);
  run(wb, cmd(0, 0.5, { brake: true }), 16);
  assert.deepEqual(kinds, ['pins', 'lifted']);
  assert.ok(Math.abs(wb.pose.mass - (MASS_BASE.mass + 14940)) < 1, `mass ${wb.pose.mass}`);
  const W = wb.rover.W.reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(W - wb.pose.mass * ENV.g) / (wb.pose.mass * ENV.g) < 0.02, 'wheels carry rover + module');
  assert.ok(Math.abs(wb.lift.s) < 1e-9 && wb.cargo[0]!.phase === 'carried');
  wb.setLiftTarget(LIFT.stroke);
  run(wb, cmd(0, 0.5, { brake: true }), 16);
  assert.deepEqual(kinds, ['pins', 'lifted', 'contact', 'lowered', 'released']);
  assert.equal(wb.cargo[0]!.phase, 'ground');
  assert.ok(Math.abs(wb.pose.mass - MASS_BASE.mass) < 1);
});

test('belly carry: a pad outside the capture window is a miss', async () => {
  const bus = new Bus<SimEvents>();
  const kinds: string[] = [];
  bus.on('capture', (e) => kinds.push(e.kind));
  const w = await PhysicsWorld.create(new TestGround(), { start: { x: 0, z: 0.15, yaw: 0 }, collide: false, cargo: [{ id: 'M1', type: 'cyl40', x: 0, z: 0, yaw: 0 }] }, bus);
  run(w, cmd(0, 0.5, { brake: true }), 1);
  w.setLiftTarget(LIFT.stroke);
  run(w, cmd(0, 0.5, { brake: true }), 16);
  assert.deepEqual(kinds, ['miss']);
  assert.equal(w.lift.pinned, -1);
});

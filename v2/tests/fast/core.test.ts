import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Rng, RngStreams } from '../../src/core/rng.ts';
import { Hasher, fnv1a32 } from '../../src/core/hash.ts';
import { DT, StepClock, ticksFor } from '../../src/core/clock.ts';
import { Bus } from '../../src/core/bus.ts';
import type { SimEvents } from '../../src/core/events.ts';
import { RingTable } from '../../src/core/ring.ts';
import { q4, qfromYPR, qpitch, qroll, qrot, qrotInv, qyaw, v3, wrapPi } from '../../src/core/vec.ts';

test('rng: same seed, same sequence; snapshot/restore is exact', () => {
  const a = new Rng(42), b = new Rng(42);
  for (let i = 0; i < 1000; i++) assert.equal(a.u32(), b.u32());
  a.normal();
  const s = a.state();
  const seq = [a.next(), a.normal(), a.normal(), a.int(100)];
  a.setState(s);
  assert.deepEqual([a.next(), a.normal(), a.normal(), a.int(100)], seq);
});

test('rng: distribution sanity (uniform mean/var, normal mean/var, power law bounds)', () => {
  const r = new Rng(7);
  let s = 0, s2 = 0, n = 0, m = 0, m2 = 0;
  const N = 100000;
  for (let i = 0; i < N; i++) {
    const u = r.next(); assert.ok(u >= 0 && u < 1); s += u; s2 += u * u;
    const g = r.normal(); n += g; m2 += g * g; m++;
  }
  assert.ok(Math.abs(s / N - 0.5) < 0.01);
  assert.ok(Math.abs(s2 / N - 1 / 3) < 0.01);
  assert.ok(Math.abs(n / m) < 0.02);
  assert.ok(Math.abs(m2 / m - 1) < 0.03);
  for (let i = 0; i < 1000; i++) { const x = r.powerLaw(0.3, 3, 2.5); assert.ok(x >= 0.3 - 1e-12 && x <= 3 + 1e-12); }
});

test('rng streams: independent of creation order and of draws on other streams', () => {
  const A = new RngStreams(99), B = new RngStreams(99);
  A.get('terrain'); A.get('sensors').next();
  const x = A.get('faults').next();
  const y = B.get('faults').next();
  assert.equal(x, y);
  assert.notEqual(new RngStreams(99).get('a').next(), new RngStreams(99).get('b').next());
  const snap = A.snapshot();
  const after = A.get('terrain').next();
  A.restore(snap);
  assert.equal(A.get('terrain').next(), after);
});

test('hash: FNV-1a reference vectors; floats by exact bits; -0 folds to 0', () => {
  assert.equal(fnv1a32(''), 0x811c9dc5);
  assert.equal(fnv1a32('a'), 0xe40c292c);
  assert.equal(fnv1a32('foobar'), 0xbf9cf968);
  const h = (x: number): string => new Hasher().f64(x).hex();
  assert.equal(h(0), h(-0));
  assert.notEqual(h(1), h(1 + Number.EPSILON));
  assert.equal(new Hasher().arr([1, 2, 3]).hex().length, 16);
});

test('clock: whole ticks, carry-over, clamp, alpha', () => {
  const c = new StepClock(8);
  assert.equal(c.advance(1 / 60), 2);
  assert.equal(c.advance(DT * 0.5), 0);
  assert.equal(c.advance(DT * 0.5), 1);
  assert.equal(c.advance(1, 100), 8); // clamped, rest dropped
  assert.ok(c.dropped > 0);
  c.advance(DT * 0.25);
  assert.ok(c.alpha() > 0.2 && c.alpha() < 0.3);
  assert.equal(ticksFor(354 * 3600), 354 * 3600 * 120);
});

test('bus: typed events, sim-time stamps, unsubscribe, bounded log', () => {
  const bus = new Bus<SimEvents>(3);
  const seen: string[] = [];
  const off = bus.on('mode', (e, t) => seen.push(`${e.from}->${e.to}@${t}`));
  bus.now = 1.5;
  bus.emit('mode', { from: 'idle', to: 'auto', reason: 'test' });
  off();
  bus.emit('mode', { from: 'auto', to: 'idle', reason: 'test' });
  assert.deepEqual(seen, ['idle->auto@1.5']);
  for (let i = 0; i < 5; i++) bus.emit('log', { level: 'info', text: String(i) });
  assert.equal(bus.log.length, 3);
  assert.deepEqual(bus.since('log').map((e) => e.text), ['2', '3', '4']);
});

test('ring table wraps and reads oldest first', () => {
  const r = new RingTable(3, 2);
  for (let i = 0; i < 5; i++) r.push([i, i * 10]);
  assert.equal(r.count, 3);
  assert.deepEqual([r.get(0, 0), r.get(1, 0), r.get(2, 1)], [2, 3, 40]);
  assert.equal(r.last(1), 40);
});

test('quaternions: yaw/pitch/roll round trip and rotate/inverse (property)', () => {
  const rng = new Rng(3), q = q4(), v = v3(), w = v3(), u = v3(0.3, -1.2, 2.5);
  for (let i = 0; i < 500; i++) {
    const yaw = rng.range(-Math.PI, Math.PI), pitch = rng.range(-1.4, 1.4), roll = rng.range(-1.4, 1.4);
    qfromYPR(q, yaw, pitch, roll);
    assert.ok(Math.abs(wrapPi(qyaw(q) - yaw)) < 1e-9, 'yaw');
    assert.ok(Math.abs(qpitch(q) - pitch) < 1e-9, 'pitch');
    assert.ok(Math.abs(qroll(q) - roll) < 1e-9, 'roll');
    qrot(v, q, u); qrotInv(w, q, v);
    assert.ok(Math.abs(w.x - u.x) + Math.abs(w.y - u.y) + Math.abs(w.z - u.z) < 1e-12);
  }
  // positive yaw turns the nose from +x toward -z (left); positive roll drops the right side
  qfromYPR(q, Math.PI / 2, 0, 0); qrot(v, q, v3(1, 0, 0)); assert.ok(Math.abs(v.z + 1) < 1e-12);
  qfromYPR(q, 0, 0, 0.3); qrot(v, q, v3(0, 0, 1)); assert.ok(v.y < 0);
});

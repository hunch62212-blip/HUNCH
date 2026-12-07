// App-layer pure modules: render frame packing and seqlock, CDLOD selection, quality tiers and governor, horizon mask,
// copilot command parsing, and the zero-allocation claim for the per-frame paths. No browser needed.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { F, FRAME_LEN, FrameInterp, FrameReader, FrameWriter, lerpFrame, sabBytes } from '../../src/app/worker/frame.ts';
import { CdlodSelector, morphK, MORPH_START } from '../../src/app/render/cdlod.ts';
import { detectTier, Governor, GOVERNOR, refreshFromFrames, tierIndex, TIERS } from '../../src/app/render/quality.ts';
import { horizonMask, type HeightGrid } from '../../src/app/worker/horizon.ts';
import { toCommand } from '../../src/app/ai/copilot.ts';

test('frame: lerp blends positions, wraps angles, keeps the quaternion unit and on the short arc', () => {
  const a = new Float64Array(FRAME_LEN), b = new Float64Array(FRAME_LEN), o = new Float64Array(FRAME_LEN);
  a[F.x] = 0; b[F.x] = 10; a[F.qw] = 1; b[F.qw] = -1; // same rotation, opposite sign
  lerpFrame(a, b, 0.25, o);
  assert.equal(o[F.x], 2.5);
  assert.ok(Math.abs(Math.hypot(o[F.qx]!, o[F.qy]!, o[F.qz]!, o[F.qw]!) - 1) < 1e-12);
  assert.ok(Math.abs(Math.abs(o[F.qw]!) - 1) < 1e-12, 'short arc: no swing through zero');
});

test('frame: seqlock writer/reader hands over whole frames, once each', () => {
  const sab = new SharedArrayBuffer(sabBytes());
  const w = new FrameWriter(sab), r = new FrameReader(sab);
  const src = new Float64Array(FRAME_LEN), dst = new Float64Array(FRAME_LEN);
  assert.equal(r.read(dst), false, 'nothing published yet');
  for (let k = 1; k <= 5; k++) {
    src.fill(k); w.publish(src);
    assert.equal(r.read(dst), true);
    assert.ok(dst.every((v) => v === k));
    assert.equal(r.read(dst), false, 'same frame not read twice');
  }
});

test('frame: interpolation does not blend across a sim time jump (restart)', () => {
  const it = new FrameInterp();
  it.incoming[F.t] = 100; it.incoming[F.x] = 50; it.push(0);
  it.incoming[F.t] = 0; it.incoming[F.x] = 0; it.push(16);
  assert.equal(it.sample(24)[F.x], 0);
});

test('cdlod: every selected node meets its edge neighbours within one level; morph is 0 near and 1 at range', () => {
  const sel = new CdlodSelector({ half: 1024, levels: 7, finestRange: 64, minY: 0, maxY: 60, maxNodes: 4000 });
  for (const [cx, cy, cz] of [[0, 4, 0], [300, 20, -500], [-1000, 200, 1000]] as const) {
    const n = sel.select(cx, cy, cz);
    assert.ok(n > 0 && n < 4000);
    let area = 0;
    for (let i = 0; i < n; i++) area += sel.nodes[4 * i + 2]! ** 2;
    assert.ok(Math.abs(area - 2048 * 2048) < 1, 'nodes tile the whole map without overlap');
    for (let i = 0; i < n; i++) {
      const ax = sel.nodes[4 * i]!, az = sel.nodes[4 * i + 1]!, as = sel.nodes[4 * i + 2]!, al = sel.nodes[4 * i + 3]!;
      for (let j = i + 1; j < n; j++) {
        const bx = sel.nodes[4 * j]!, bz = sel.nodes[4 * j + 1]!, bs = sel.nodes[4 * j + 2]!, bl = sel.nodes[4 * j + 3]!;
        const touchX = (ax + as === bx || bx + bs === ax) && Math.min(az + as, bz + bs) > Math.max(az, bz);
        const touchZ = (az + as === bz || bz + bs === az) && Math.min(ax + as, bx + bs) > Math.max(ax, bx);
        if (touchX || touchZ) assert.ok(Math.abs(al - bl) <= 1, `levels ${al} and ${bl} meet at (${ax},${az})/(${bx},${bz})`);
      }
    }
  }
  assert.equal(morphK(MORPH_START * 100 - 1, 100), 0);
  assert.equal(morphK(100, 100), 1);
  assert.equal(morphK(500, 100), 1);
});

test('quality: M1 Air starts on high, phones low, Intel UHD medium, discrete ultra', () => {
  const base = { platform: 'MacIntel', ua: 'Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7)', touchPoints: 0, cores: 8 };
  assert.equal(TIERS[detectTier({ ...base, gpu: 'ANGLE (Apple, ANGLE Metal Renderer: Apple M1, Unspecified Version)' })]!.name, 'high');
  assert.equal(TIERS[detectTier({ ...base, gpu: 'ANGLE (Apple, ANGLE Metal Renderer: Apple M3 Max, Unspecified Version)' })]!.name, 'ultra');
  assert.equal(TIERS[detectTier({ ...base, gpu: 'ANGLE (Apple, ANGLE Metal Renderer: Apple M4, Unspecified Version)' })]!.name, 'max');
  assert.equal(TIERS[detectTier({ gpu: 'Apple GPU', platform: 'iPhone', ua: 'Mozilla/5.0 (iPhone; CPU iPhone OS 18_0 like Mac OS X) Mobile', touchPoints: 5, cores: 6 })]!.name, 'low');
  assert.equal(TIERS[detectTier({ gpu: 'ANGLE (Intel, Intel(R) UHD Graphics 620 Direct3D11)', platform: 'Win32', ua: 'Windows', touchPoints: 0, cores: 4 })]!.name, 'medium');
  assert.equal(TIERS[detectTier({ gpu: 'ANGLE (NVIDIA, NVIDIA GeForce RTX 3060 Direct3D11)', platform: 'Win32', ua: 'Windows', touchPoints: 0, cores: 12 })]!.name, 'ultra');
  assert.equal(TIERS[detectTier({ gpu: 'Google SwiftShader', platform: 'Linux', ua: 'X11', touchPoints: 0, cores: 4 })]!.name, 'low');
  // feature cuts only: every tier keeps the horizon mask; pixel density is never a tier setting
  for (const t of TIERS) { assert.ok(t.horizon >= 512); assert.ok(!('pixelRatio' in t)); }
});

test('governor: drops after 2 slow seconds, raises after 12 fast, and bars a tier that bounces', () => {
  const g = new Governor(tierIndex('high'));
  const run = (fps: number, secs: number): void => { for (let i = 0; i < fps * secs; i++) g.sample(1000 / fps); };
  run(60, 5); assert.equal(g.tier, tierIndex('high'), 'steady 60: no change');
  run(40, 3); assert.equal(g.tier, tierIndex('medium'), 'slow: drops one');
  run(60, 16); assert.equal(g.tier, tierIndex('high'), 'fast for 12+ windows: raises');
  run(40, 3); assert.equal(g.tier, tierIndex('medium'), 'bounced');
  run(60, 60); assert.equal(g.tier, tierIndex('medium'), 'barred from the tier it bounced off');
  run(60, GOVERNOR.barS); assert.ok(g.tier >= tierIndex('high'), 'bar expires');
  const off = new Governor(1); off.enabled = false; for (let i = 0; i < 600; i++) off.sample(50);
  assert.equal(off.tier, 1, 'disabled governor holds the tier');
  assert.equal(refreshFromFrames(Array(90).fill(8.33)), 120);
  assert.equal(refreshFromFrames(Array(90).fill(16.7)), 60);
});

test('horizon: flat ground is lit, a wall shades the ground behind it from a low sun', () => {
  const n = 129, spacing = 4, half = ((n - 1) * spacing) / 2;
  const h = new Float32Array(n * n);
  const g: HeightGrid = { n, spacing, half, h, maxH: 0 };
  const flat = horizonMask(g, 64, 1, 0.1, 0);
  assert.ok(flat.every((v) => v === 255));
  for (let j = 0; j < n; j++) for (let i = 60; i < 64; i++) h[j * n + i] = 30; // wall at x near -16..-4 m, sun to +x
  g.maxH = 30;
  const m = horizonMask(g, 64, -1, 0.1, 0); // sun toward -x: shadow falls on the +x side of the wall
  const at = (x: number): number => m[32 * 64 + Math.floor(((x + half) / (2 * half)) * 64)]!;
  assert.ok(at(40) < 30, `shadow behind the wall (${at(40)})`);
  assert.ok(at(-150) > 225, 'sunward side lit');
  const night = horizonMask(g, 16, 0, -0.5, 1);
  assert.ok(night.every((v) => v === 0));
});

test('copilot: tool input becomes a command only when complete and in range', () => {
  assert.deepEqual(toCommand({ kind: 'mission', mission: 'M1', reason: '' }), { kind: 'mission', id: 'M1' });
  assert.equal(toCommand({ kind: 'mission', mission: 'M99', reason: '' }), null);
  assert.equal(toCommand({ kind: 'mission', reason: '' }), null);
  assert.deepEqual(toCommand({ kind: 'lift', lift: 0.5, reason: '' }), { kind: 'lift', s: 0.5 });
  assert.equal(toCommand({ kind: 'lift', lift: 2, reason: '' }), null);
  assert.deepEqual(toCommand({ kind: 'hold', reason: '' }), { kind: 'hold' });
  assert.equal(toCommand({ kind: 'fault', reason: '' }), null, 'the copilot cannot inject faults');
  assert.equal(toCommand({ kind: 'drive', reason: '' }), null);
  assert.deepEqual(toCommand({ kind: 'covers', covers: 'closed', reason: '' }), { kind: 'covers', mode: 'closed' });
  assert.equal(toCommand({ kind: 'covers', covers: 'half', reason: '' }), null);
  assert.deepEqual(toCommand({ kind: 'eds', reason: '' }), { kind: 'eds' });
  assert.deepEqual(toCommand({ kind: 'maint', maint: 'swap', fault: 'mc:FL', reason: '' }), { kind: 'maint', op: 'swap', key: 'mc:FL' });
  assert.equal(toCommand({ kind: 'maint', maint: 'swap', reason: '' }), null, 'a swap needs the fault key');
  assert.deepEqual(toCommand({ kind: 'maint', maint: 'cancel', reason: '' }), { kind: 'maint', op: 'cancel' });
});

test('per-frame paths allocate nothing (lerp, interp, cdlod select, governor)', { skip: typeof globalThis.gc !== 'function' && 'needs --expose-gc' }, () => {
  const gc = globalThis.gc as () => void;
  const a = new Float64Array(FRAME_LEN), b = new Float64Array(FRAME_LEN), o = new Float64Array(FRAME_LEN);
  a[F.qw] = 1; b[F.qw] = 1;
  const it = new FrameInterp();
  const sel = new CdlodSelector({ half: 1024, levels: 7, finestRange: 64, minY: 0, maxY: 60, maxNodes: 4000 });
  const gov = new Governor(2);
  // constant arguments: a computed double argument from this (unoptimised) harness would be boxed by the caller
  const frame = (): void => {
    lerpFrame(a, b, 0.3, o);
    it.incoming[F.t] = 1.5; it.push(1000.5); it.sample(1008.5);
    sel.select(-40.5, 5, 12.5);
    gov.sample(16.7);
  };
  for (let k = 0; k < 60000; k++) frame(); // warm up the JIT
  gc();
  const before = process.memoryUsage().heapUsed;
  for (let k = 0; k < 20000; k++) frame();
  const grown = process.memoryUsage().heapUsed - before;
  assert.ok(grown < 64 * 1024, `heap grew ${grown} bytes over 20000 frames`);
});

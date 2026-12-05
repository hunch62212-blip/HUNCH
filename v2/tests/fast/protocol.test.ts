// Link protocol: protocol.yaml -> TS, C++ and Python codecs. All three must pass the same vectors (made by the
// generator's independent reference codec) and stay wire-compatible with the V1 firmware and Pi code.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { crc16, decode, encode, encodeFrame, encodeVelocity, MAX_LEN, MSG, StreamParser, WATCHDOG_MS, type MsgName } from '../../src/core/link.gen.ts';
import { PR } from '../../src/params/vex.ts';
import { loadSpec, outputs, parseYaml } from '../../scripts/gen-protocol.ts';

const ROOT = resolve(import.meta.dirname, '../..');
const vec = JSON.parse(readFileSync(join(ROOT, 'protocol/vectors.json'), 'utf8')) as {
  crc_check: { data: number[]; crc: number };
  valid: { name: MsgName; id: number; values: Record<string, number>; frame: number[] }[];
  invalid: { why: string; frame: number[] }[];
  stream: { bytes: number[]; frames: { id: number; payload: number[] }[]; errors: number };
};
const has = (cmd: string, arg = '--version'): boolean => spawnSync(cmd, [arg], { stdio: 'ignore' }).status === 0;

test('protocol: generated files match protocol.yaml (npm run protocol leaves no diff)', () => {
  for (const [rel, text] of Object.entries(outputs())) assert.equal(readFileSync(join(ROOT, rel), 'utf8'), text, `${rel} is stale`);
});

test('protocol: spec agrees with the params (header, terminator, CRC poly, watchdog) and the standard CRC check', () => {
  const { frame } = loadSpec();
  assert.equal(frame.h0, PR.header0); assert.equal(frame.h1, PR.header1);
  assert.equal(frame.term, PR.terminator); assert.equal(frame.poly, PR.crcPoly);
  assert.equal(WATCHDOG_MS, PR.watchdog * 1000);
  assert.equal(crc16(new Uint8Array(vec.crc_check.data)), 0x29b1, 'CRC-16/CCITT-FALSE check value');
  assert.equal(vec.crc_check.crc, frame.check);
});

test('protocol: yaml subset parser handles flow maps, lists, hex and comments', () => {
  assert.deepEqual(parseYaml('a:\n  b: 0x1F # c\n  l: [x:u8, "q # r"]\nm:\n  - {id: 2, s: [ ]}\n'), { a: { b: 31, l: ['x:u8', 'q # r'] }, m: [{ id: 2, s: [] }] });
});

test('protocol: TS codec passes every vector, rejects bad frames, and resyncs a dirty stream', () => {
  for (const v of vec.valid) {
    const p = new StreamParser(), got = p.feed(v.frame);
    assert.equal(got.length, 1, v.name); assert.equal(p.errors, 0);
    assert.deepEqual(decode(got[0]!.id, got[0]!.payload), { name: v.name, values: v.values });
    assert.deepEqual([...encode(v.name, v.values)], v.frame, `${v.name} encode`);
  }
  for (const v of vec.invalid) { const p = new StreamParser(); assert.equal(p.feed(v.frame).length, 0, v.why); assert.ok(p.errors > 0); }
  const p = new StreamParser(), got = p.feed(vec.stream.bytes);
  assert.deepEqual(got.map((f) => ({ id: f.id, payload: [...f.payload] })), vec.stream.frames);
  assert.equal(p.errors, vec.stream.errors);
  assert.deepEqual([...encodeVelocity({ vx: 1.5, wz: -0.25 })], [...encode('velocity', { vx: 1.5, wz: -0.25 })]);
  assert.equal(decode(MSG.velocity, new Uint8Array(7)), null, 'wrong length');
  assert.equal(decode(0x7e, new Uint8Array(0)), null, 'unknown id');
  assert.throws(() => encodeFrame(1, new Uint8Array(MAX_LEN + 1)), RangeError);
});

test('protocol: byte-at-a-time and split feeds give the same frames', () => {
  const a = new StreamParser(), b = new StreamParser();
  const one = vec.stream.bytes.flatMap((x) => a.feed([x]));
  const half = vec.stream.bytes.length >> 1;
  const two = [...b.feed(vec.stream.bytes.slice(0, half)), ...b.feed(vec.stream.bytes.slice(half))];
  assert.deepEqual(one, two);
  assert.equal(a.errors, b.errors);
});

test('protocol: Python codec passes the same vectors and matches V1 vexlink.py', { skip: !has('python3') && 'no python3' }, () => {
  const r = spawnSync('python3', ['protocol/test/test_link.py'], { cwd: ROOT, encoding: 'utf8' });
  assert.equal(r.status, 0, r.stdout + r.stderr);
});

test('protocol: C++ codec compiles warning-free, passes the vectors and matches V1 link.h', { skip: !has('c++') && 'no C++ compiler' }, () => {
  const dir = mkdtempSync(join(tmpdir(), 'aegis-link-')), exe = join(dir, 'test_link');
  try {
    const c = spawnSync('c++', ['-std=c++17', '-Wall', '-Wextra', '-Werror', 'protocol/gen/test_link.cpp', '-o', exe], { cwd: ROOT, encoding: 'utf8' });
    assert.equal(c.status, 0, c.stderr);
    const r = spawnSync(exe, [], { encoding: 'utf8' });
    assert.equal(r.status, 0, r.stdout);
  } finally { rmSync(dir, { recursive: true, force: true }); }
});

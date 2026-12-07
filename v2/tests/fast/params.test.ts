import { test } from 'node:test';
import assert from 'node:assert/strict';
import { allParams, GROUPS, paramsCanonical } from '../../src/params/index.ts';
import { MASS_BASE } from '../../src/params/mass.ts';
import { G } from '../../src/params/vehicle.ts';
import { strengthChecks } from '../../src/params/strength.ts';
import { FAULT_MODES, LRUS, SPARES } from '../../src/params/faults.ts';
import { staleDocs } from '../../scripts/gen-docs.ts';

const CONF = new Set(['measured', 'cited', 'derived', 'assumed']);

test('every parameter is a complete record', () => {
  const seen = new Set<string>();
  for (const { group, key, p } of allParams()) {
    const id = `${group}.${key}`;
    assert.ok(!seen.has(id), `duplicate ${id}`);
    seen.add(id);
    assert.ok(CONF.has(p.confidence), `${id} confidence`);
    assert.ok(p.unit.length > 0, `${id} unit`);
    assert.ok(p.source.length > 0, `${id} source`);
    const vs: unknown[] = Array.isArray(p.value) ? p.value : [p.value];
    for (const v of vs) if (typeof v === 'number') assert.ok(Number.isFinite(v), `${id} is not finite`);
    if (p.confidence === 'assumed') assert.ok((p.note || p.source).length > 3, `${id} needs a reason`);
  }
  assert.ok(GROUPS.length >= 20);
});

test('rover is 5000 kg with its centre of mass inside the support polygon', () => {
  assert.ok(Math.abs(MASS_BASE.mass - 5000) < 0.5, `mass ${MASS_BASE.mass}`);
  const [x, y, z] = MASS_BASE.com;
  assert.ok(x > G.xRear && x < G.xFront, `com x ${x}`);
  assert.ok(Math.abs(z) < G.halfTrack, `com z ${z}`);
  assert.ok(y > 1 && y < 4, `com y ${y}`);
  for (const i of MASS_BASE.inertia) assert.ok(i > 0);
});

test('strength: every load path has SF >= 2 (fails the build otherwise)', () => {
  for (const c of strengthChecks()) {
    assert.ok(c.required >= 2, `${c.id} required factor`);
    assert.ok(c.sf >= c.required, `${c.id} (${c.item}) SF ${c.sf.toFixed(2)} < ${c.required}`);
  }
});

test('fault table: 21 LRUs, every fault mode names a real LRU and has operator steps; every LRU has a spares entry', () => {
  assert.equal(LRUS.length, 21);
  for (const l of LRUS) assert.ok(SPARES[l.id], `no spares entry for ${l.id}`);
  const ids = new Set(LRUS.map((l) => l.id));
  for (const f of FAULT_MODES) {
    assert.ok(ids.has(f.lru), `${f.id} -> ${f.lru}`);
    assert.ok(f.operator.length > 0 && f.detect.length > 0 && f.response.length > 0, f.id);
    assert.ok(f.instances.length > 0, f.id);
  }
});

test('generated docs are current (run npm run docs)', () => {
  assert.deepEqual(staleDocs(), []);
});

test('params hash input is stable', () => {
  assert.equal(paramsCanonical(), paramsCanonical());
  assert.ok(paramsCanonical().length > 1000);
});

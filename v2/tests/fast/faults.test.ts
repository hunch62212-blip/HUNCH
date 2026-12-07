import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Bus } from '../../src/core/bus.ts';
import type { SimEvents } from '../../src/core/events.ts';
import { RngStreams } from '../../src/core/rng.ts';
import { FAULT_MODES, LRUS, SPARES } from '../../src/params/faults.ts';
import { Effects, Health, type HealthContext } from '../../src/systems/health.ts';

const ALL: HealthContext = { moving: true, lifting: true, docked: true, carrying: true };
const W: Record<string, number> = { FL: 0, FR: 1, ML: 2, MR: 3, RL: 4, RR: 5 };
const H: Record<string, number> = { FL: 0, FR: 1, RL: 2, RR: 3 };

/** What a single detected instance must do to the effects (redundant pairs only lose the failed side). */
const EXPECT: Record<string, (e: Effects, inst: string) => boolean> = {
  mc: (e, i) => e.wheelState[W[i]!] === 1 && e.speedFactor === 0.5,
  seize: (e, i) => e.wheelState[W[i]!] === 2 && e.speedLimit === 0.3 && e.noLoadedPivot,
  idler_seize: (e, i) => e.wheelState[W[i]!] === 2 && e.speedLimit === 1,
  cool: (e, i) => e.hubCoolFail[H[i]!] === 1 && e.torqueScale[W[i]!] === 0.5,
  enc: (e, i) => e.encOk[W[i]!] === 0,
  lift: (e) => e.liftInhibit,
  bat: (e, i) => e.stringOpen[Number(i) - 1] === 1 && !e.driveStop,
  runaway: (e, i) => e.stringOpen[Number(i) - 1] === 1 && e.batLouverOpen && e.driveStop,
  pdu: (e) => !e.busDown && e.warning === 1,
  imd: (e) => e.returnRequest,
  fc: (e) => e.holdStop && !e.driveStop,
  seu: (e) => e.holdStop,
  imu: (e) => e.imuOk && e.caution === 1,
  sun: (e) => !e.sunOk,
  lidar: (e) => !e.lidarOk && e.speedLimit === 1,
  ldust: (e) => e.lidarRange === 0.4 && Number.isFinite(e.speedLimit),
  cam: (e) => !e.camOk && !e.lidarOk && e.speedLimit === 1,
  cdust: (e) => e.fiducialScale === 2,
  com: (e) => e.radioOk,
  htr: (e) => e.heatersOk,
  louver: (e) => e.vaultLouverStuck === 1,
  pin: (e) => !e.pinOk && e.decelScale === 0.5,
  lcell: (e) => e.loadCellOk,
  estop: (e) => !e.eslOk && e.critical === 1,
  hb: (e) => !e.hbOk && e.critical === 1,
  coupler: (e) => !e.couplerOk,
  cover: (e) => e.coverStuck === 1,
};

/** Both sides of a redundant pair failed. */
const BOTH: Record<string, (e: Effects) => boolean> = {
  pdu: (e) => e.busDown && e.driveStop,
  fc: (e) => e.driveStop,
  imu: (e) => !e.imuOk && e.speedLimit === 0.5,
  com: (e) => !e.radioOk,
  htr: (e) => !e.heatersOk,
};

const run = (h: Health, t0: number, sec: number, ctx = ALL, dt = 0.01): number => {
  let t = t0;
  for (let i = 0; i < Math.round(sec / dt); i++) { t += dt; h.step(t, dt, ctx); }
  return t;
};

test('every fault mode has an expected effect', () => {
  for (const m of FAULT_MODES) assert.ok(EXPECT[m.id], `no expectation for ${m.id}`);
});

test('inject every fault instance: detected after detectS, effect applied, event raised, repair clears', () => {
  for (const m of FAULT_MODES) for (const inst of m.instances) {
    const bus = new Bus<SimEvents>(), h = new Health(new RngStreams(1).get('f'), bus);
    assert.ok(h.inject(m.id, inst).accepted);
    assert.equal(h.inject(m.id, inst).accepted, false, 'second injection refused');
    let t = run(h, 0, Math.max(0, m.detectS - 0.05));
    const f = h.find(m.id, inst)!;
    if (m.detectS > 0.06) assert.ok(!f.detected, `${f.key} detected early`);
    t = run(h, t, 0.1);
    assert.ok(f.detected || (m.id === 'seu' && !f.active), `${f.key} not detected`);
    if (m.id !== 'seu') {
      assert.ok(bus.since('fault').some((e) => e.id === m.id && e.instance === inst && e.active), `${f.key} event`);
      assert.ok(EXPECT[m.id]!(h.fx, inst), `${f.key} effect`);
      assert.ok(h.repair(m.id, inst).accepted);
      h.step(t + 0.01, 0.01, ALL);
      const clean = new Effects();
      for (const k of Object.keys(clean) as (keyof Effects)[]) {
        const a = h.fx[k], b = clean[k];
        if (ArrayBuffer.isView(a)) assert.deepEqual([...(a as Uint8Array)], [...(b as Uint8Array)], `${f.key} repaired: ${k}`);
        else if (typeof a !== 'function') assert.ok(Object.is(a, b), `${f.key} repaired: ${k} = ${String(a)}`);
      }
    }
  }
});

test('redundant pairs: losing both sides applies the severe response', () => {
  for (const id of Object.keys(BOTH)) {
    const h = new Health(new RngStreams(1).get('f'));
    const m = FAULT_MODES.find((x) => x.id === id)!;
    for (const i of m.instances) h.inject(id, i);
    run(h, 0, m.detectS + 0.2);
    assert.ok(BOTH[id]!(h.fx), `${id} both sides`);
  }
  const h = new Health(new RngStreams(1).get('f'));
  h.inject('lcell', '1'); h.inject('lcell', '2');
  run(h, 0, 1.2);
  assert.equal(h.fx.loadCellOk, false, 'two load cells out');
});

test('symptoms gate detection: a dead hub controller is found only once the rover drives', () => {
  const h = new Health(new RngStreams(1).get('f'));
  h.inject('mc', 'FL');
  const still: HealthContext = { moving: false, lifting: false, docked: false, carrying: false };
  let t = run(h, 0, 5, still);
  assert.ok(!h.find('mc', 'FL')!.detected && h.fx.wheelState[0] === 1, 'acts before it is detected');
  t = run(h, t, 0.6);
  assert.ok(h.find('mc', 'FL')!.detected);
  // the single-event upset clears itself after its hold
  h.inject('seu');
  run(h, t, 4);
  assert.ok(!h.find('seu')!.active);
});

test('random failures from MTBF are seeded: same seed, same faults', () => {
  const draw = (seed: number): string => {
    const h = new Health(new RngStreams(seed).get('faults'));
    h.mtbfScale = 2e4;
    run(h, 0, 3600, ALL, 1);
    return h.active().map((f) => f.key).join(',');
  };
  const a = draw(7);
  assert.ok(a.length > 0, 'some faults drawn');
  assert.equal(draw(7), a);
  assert.notEqual(draw(8), a);
});

test('maintenance: a swap needs a detected fault, a standing rover, the dock for dock units and a spare; it holds the rover for the repair time', () => {
  const STAND: HealthContext = { moving: false, lifting: false, docked: false, carrying: false };
  const DOCKED: HealthContext = { ...STAND, docked: true };
  const h = new Health(new RngStreams(1).get('f'), new Bus<SimEvents>());
  const mc = LRUS.findIndex((l) => l.id === 'MC'), whl = LRUS.findIndex((l) => l.id === 'WHL');
  h.inject('mc', 'FL');
  assert.equal(h.startSwap('mc:FL', true, false).accepted, false, 'not detected yet');
  run(h, 0, 1);
  assert.equal(h.startSwap('mc:FL', false, false).accepted, false, 'rover moving');
  assert.ok(h.startSwap('mc:FL', true, false).accepted, 'field swap from the kit');
  assert.equal(h.startSwap('mc:FL', true, false).accepted, false, 'one swap at a time');
  let t = run(h, 1, 60, STAND, 1);
  assert.ok(h.fx.holdStop, 'rover held during the swap');
  assert.ok(h.find('mc', 'FL')!.active, 'still failed mid-swap');
  t = run(h, t, LRUS[mc]!.minutes * 60, STAND, 1);
  assert.ok(!h.find('mc', 'FL')!.active && !h.fx.holdStop, 'fixed and released');
  assert.equal(h.kit[mc], SPARES.MC!.kit - 1, 'kit spare used');
  // the kit is empty now: a second MC failure in the field has no spare; at the dock it comes from the depot
  h.inject('mc', 'FR'); t = run(h, t, 1, { ...STAND, moving: true }, 0.1);
  if (SPARES.MC!.kit === 1) assert.equal(h.startSwap('mc:FR', true, false).accepted, false, 'no kit spare');
  // a seized wheel end is a dock repair; one swap also clears the cooling fault on the same wheel
  h.inject('seize', 'RL'); h.inject('cool', 'RL');
  t = run(h, t, 40, { ...STAND, moving: true }, 0.1);
  assert.equal(h.startSwap('seize:RL', true, false).accepted, false, 'dock repair refused in the field');
  t = run(h, t, 1, DOCKED, 0.1);
  assert.equal(h.kit[mc], SPARES.MC!.kit, 'docking restocks the kit from the depot');
  assert.ok(h.startSwap('seize:RL', true, true).accepted);
  t = run(h, t, LRUS[whl]!.minutes * 60 + 1, DOCKED, 1);
  assert.ok(!h.find('seize', 'RL')!.active && !h.find('cool', 'RL')!.active, 'wheel-end swap clears both faults');
  assert.equal(h.depot[whl], SPARES.WHL!.depot - 1);
  // moving abandons a swap and keeps the spare; snapshot round-trips the swap and the spares
  assert.ok(h.startSwap('mc:FR', true, true).accepted);
  const h2 = new Health(new RngStreams(1).get('f')); h2.restore(h.snapshot());
  assert.deepEqual(h2.snapshot(), h.snapshot());
  run(h, t, 1, { ...DOCKED, moving: true }, 0.1);
  assert.equal(h.maint, null, 'abandoned when the rover moved');
  assert.ok(h.find('mc', 'FR')!.active);
});

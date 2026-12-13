// Executive layer: every command precondition, the mode lattice, the state machine's exit-to-safe paths, the command
// bus (link delay, refusal on arrival, local E-stop bypass), replay determinism, snapshot/restore and macro-steps.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { CM } from '../../src/params/comms.ts';
import { COMMAND_PRE, MISSIONS, PRE, type PreId, check } from '../../src/exec/commands.ts';
import { Hsm } from '../../src/exec/hsm.ts';
import { MODE_IDS, type ModeFlags, resolveMode } from '../../src/exec/modes.ts';
import { Sim } from '../../src/exec/sim.ts';
import { newWorld, type World } from '../../src/exec/world.ts';
import { Effects } from '../../src/systems/health.ts';

/** For each precondition: a change that makes it pass and one that makes it fail (from a fresh world). */
const CASES: { [K in PreId]: [(w: World) => void, (w: World) => void] } = {
  noEstop: [() => {}, (w) => { w.estop = true; }],
  noSafe: [() => {}, (w) => { w.mode = 'safe'; }],
  noSurvival: [() => {}, (w) => { w.survival = true; }],
  noMission: [() => {}, (w) => { w.mission = 'M1'; }],
  mission: [(w) => { w.mission = 'M1'; }, () => {}],
  held: [(w) => { w.held = true; }, () => {}],
  notHeld: [() => {}, (w) => { w.held = true; }],
  standing: [() => {}, (w) => { w.stopped = false; }],
  driveOk: [() => {}, (w) => { w.fx.driveStop = true; }],
  reserve: [() => {}, (w) => { w.soc = 0.1; }],
  carrying: [(w) => { w.carrying = 0; }, () => {}],
  empty: [() => {}, (w) => { w.carrying = 0; }],
  cargoLeft: [(w) => { w.nextCargo = 1; }, () => {}],
  portFree: [(w) => { w.freePort = 2; }, () => {}],
  liftOk: [() => {}, (w) => { w.fx.liftInhibit = true; }],
  armIdle: [() => {}, (w) => { w.armBusy = true; }],
  resetNeeded: [(w) => { w.estop = true; }, () => {}],
  notDocked: [() => {}, (w) => { w.docked = true; }],
  causeClear: [() => {}, (w) => { w.fx.driveStop = true; }],
};

test('every precondition passes and fails on its own condition, with an operator-readable reason', () => {
  assert.deepEqual(Object.keys(CASES).sort(), Object.keys(PRE).sort());
  for (const [id, [pass, fail]] of Object.entries(CASES) as [PreId, (typeof CASES)[PreId]][]) {
    const a = newWorld(new Effects()); pass(a);
    assert.equal(PRE[id].ok(a), true, `${id} should pass`);
    const b = newWorld(new Effects()); fail(b);
    assert.equal(PRE[id].ok(b), false, `${id} should fail`);
    assert.ok(PRE[id].text.length > 10, `${id} has a reason`);
  }
});

test('check() returns the first failing precondition in list order', () => {
  const w = newWorld(new Effects());
  w.estop = true; w.soc = 0.05;
  assert.equal(check(['reserve', 'noEstop'], w)?.id, 'reserve');
  assert.equal(check(['noEstop', 'reserve'], w)?.id, 'noEstop');
  assert.equal(check([], w), null);
  for (const m of MISSIONS) for (const p of m.pre) assert.ok(p in PRE, `${m.id}: ${p}`);
  for (const l of Object.values(COMMAND_PRE)) for (const p of l) assert.ok(p in PRE);
});

test('mode lattice: the highest-ranked active condition wins (property test over all flag sets)', () => {
  const keys: (keyof ModeFlags)[] = ['estop', 'safe', 'survival', 'commsLost', 'manual', 'hold', 'nightpark', 'mission'];
  for (let bits = 0; bits < 1 << keys.length; bits++) {
    const f = Object.fromEntries(keys.map((k, i) => [k, !!(bits & (1 << i))])) as unknown as ModeFlags;
    const m = resolveMode(f);
    assert.ok(MODE_IDS.includes(m));
    // nothing ranked above the result is active
    const active: Record<string, boolean> = {
      estop: f.estop, safe: f.safe, survival: f.survival, commsloss: f.manual && f.commsLost, hold: f.mission && f.hold,
      nightpark: f.mission && f.nightpark, auto: f.mission, manual: f.manual, idle: true,
    };
    assert.equal(active[m], true, `${m} must be active for ${bits}`);
    for (const above of MODE_IDS.slice(0, MODE_IDS.indexOf(m))) assert.equal(active[above], false, `${above} outranks ${m} (${bits})`);
  }
});

test('state machine: entry precondition, guard on a parent and timeout all exit to the fail state with the reason', () => {
  const ctx = { ok: true, blocked: false };
  const defs = [
    { id: 'idle', parent: null, text: '' },
    { id: 'failed', parent: null, text: '' },
    { id: 'm', parent: null, text: '', guard: (c: typeof ctx) => (c.blocked ? 'blocked' : null) },
    { id: 'a', parent: 'm', text: '', timeout: () => 1, run: () => '' },
    { id: 'b', parent: 'm', text: '', pre: (c: typeof ctx) => (c.ok ? null : 'pre failed') },
  ];
  assert.throws(() => new Hsm('t', [...defs, defs[0]!], 'idle', 'failed'), /duplicate state idle/);
  const h = new Hsm('t', defs, 'idle', 'failed');
  h.go(ctx, 'a', 'start', 0);
  h.step(ctx, 0.5, 0.5); assert.equal(h.state, 'a');
  h.step(ctx, 1.01, 0.5); assert.equal(h.state, 'failed'); assert.match(h.reason, /timed out/);
  h.go(ctx, 'a', 'again', 2); ctx.blocked = true;
  h.step(ctx, 2.1, 0.1); assert.equal(h.state, 'failed'); assert.equal(h.reason, 'blocked');
  ctx.blocked = false; ctx.ok = false;
  h.go(ctx, 'b', 'enter b', 3); assert.equal(h.state, 'failed'); assert.equal(h.reason, 'pre failed');
});

test('the executive state list has an exit-to-safe path from every state (fail state reachable by timeout or guard)', async () => {
  const sim = await Sim.create({ seed: 3, n: 129, rocks: false });
  const states = sim.exec.hsm.states();
  assert.ok(states.length > 20);
  for (const d of states) for (let p: string | null = d.parent; p; p = sim.exec.hsm.def(p).parent) assert.ok(states.some((s) => s.id === p));
  // every state that runs can leave to the fail state: its own timeout, or a guard on it or an ancestor
  const H = sim.exec.hsm;
  const guarded = (id: string | null): boolean => { for (let p = id; p; p = H.def(p).parent) if (H.def(p).guard) return true; return false; };
  const bad = states.filter((s) => s.run && s.id !== 'idle' && s.id !== 'failed' && !s.timeout && !guarded(s.id)).map((s) => s.id);
  assert.deepEqual(bad, []);
});

test('command bus: operator commands take the link delay, are re-checked on arrival; the local E-stop bypasses the link', async () => {
  const sim = await Sim.create({ seed: 1 });
  const r = sim.submit({ kind: 'mission', id: 'M1' }, 'operator');
  assert.equal(r.accepted, true);
  assert.equal(sim.exec.mission, '');
  sim.advance(CM.oneWayDelay - 0.2);
  assert.equal(sim.exec.mission, '', 'not before the one-way delay');
  sim.advance(0.5);
  assert.equal(sim.exec.mission, 'M1');
  // refused with a reason: a second mission while one runs
  const r2 = sim.submit({ kind: 'mission', id: 'M7' }, 'operator');
  assert.equal(r2.accepted, false); assert.match(r2.reason, /mission is running/);
  sim.advance(3);
  const e = sim.submit({ kind: 'estop' }, 'local');
  assert.equal(e.accepted, true);
  sim.advance(0.3);
  assert.equal(sim.world().estop, true, 'E-stop latched within the radio latency, not the 2.6 s link');
  assert.equal(sim.exec.mission, '');
  const m = sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  assert.equal(m.accepted, false); assert.match(m.reason, /E-stop/);
  // reset needs the rover standing
  sim.runUntil((s) => s.world().stopped, 30);
  assert.equal(sim.submit({ kind: 'reset' }, 'local').accepted, true);
  sim.advance(0.1);
  assert.equal(sim.world().estop, false);
  // faults only from the judge console
  assert.equal(sim.submit({ kind: 'fault', op: 'inject', id: 'mc', inst: 'FL' }, 'operator').accepted, false);
});

test('replay: the command log reproduces the run bit for bit (state hash)', async () => {
  const a = await Sim.create({ seed: 7 });
  a.submit({ kind: 'mission', id: 'M1' }, 'local');
  a.advance(8);
  a.submit({ kind: 'hold' }, 'operator');
  a.advance(5);
  a.submit({ kind: 'resume' }, 'operator');
  a.advance(10);
  const b = await Sim.create({ seed: 7 });
  b.replay(a.log);
  b.advance(a.t);
  assert.equal(b.tick, a.tick);
  assert.equal(b.hash(), a.hash());
  const c = await Sim.create({ seed: 8 });
  c.replay(a.log); c.advance(a.t);
  assert.notEqual(c.hash(), a.hash(), 'a different seed is a different run');
});

test('snapshot/restore: a restored sim continues to the same state hash', async () => {
  const s = await Sim.create({ seed: 5 });
  s.submit({ kind: 'mission', id: 'M1' }, 'local');
  s.advance(6);
  const snap = s.snapshot();
  s.advance(6);
  const h1 = s.hash();
  s.restore(snap);
  s.advance(6);
  assert.equal(s.hash(), h1);
});

test('macro-steps asleep on the dock match fine steps within tolerance', async () => {
  const s = await Sim.create({ seed: 1 });
  s.submit({ kind: 'mission', id: 'RTD' }, 'local');
  assert.ok(s.runUntil((x) => x.exec.mission === '', 2400), 'RTD completes'); // 1 m/s speed cap
  assert.equal(s.world().docked, true);
  assert.equal(s.submit({ kind: 'mission', id: 'RTD' }, 'local').accepted, false, 'RTD refused when docked');
  s.submit({ kind: 'mission', id: 'NP' }, 'local');
  s.runUntil((x) => x.exec.hsm.state === 'sleep' && x.canMacro(), 30);
  assert.equal(s.exec.hsm.state, 'sleep');
  const snap = s.snapshot(), t0 = s.t;
  s.advance(1200);
  assert.ok(s.macro > 10, 'took macro-steps');
  const coarse = s.world().soc;
  s.restore(snap);
  s.canMacro = () => false;
  s.advance(1200);
  assert.equal(Math.round(s.t), Math.round(t0 + 1200));
  assert.ok(Math.abs(s.world().soc - coarse) < 1e-3, `soc fine ${s.world().soc} vs macro ${coarse}`);
});

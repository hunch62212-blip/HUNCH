// Learned driver: observation/action spec, env, policy runtime and the executive seam.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Sim, POLICY_TICKS } from '../../src/exec/sim.ts';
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

import { done, snapOf, stepReward, type Snap } from '../../src/exec/ai/reward.ts';
import { makeScenario } from '../../src/exec/ai/scenarios.ts';

const snap = (o: Partial<Snap> = {}): Snap => ({ dist: 100, tip: 1, soc: 0.8, fault: false, pinned: false, ...o });

test('same seed gives identical scenario, different seeds differ', () => {
  assert.deepEqual(makeScenario(7, 2), makeScenario(7, 2));
  assert.notDeepEqual(makeScenario(7, 2).opts.start, makeScenario(8, 2).opts.start);
  assert.equal(makeScenario(3, 0).opts.rocks, false);
  assert.equal(makeScenario(3, 1).opts.rocks, true);
});

test('reward is higher closer to goal', () => {
  assert.ok(stepReward(snap({ dist: 100 }), snap({ dist: 99 })) > stepReward(snap({ dist: 100 }), snap({ dist: 100 })));
  assert.ok(stepReward(snap({ dist: 100 }), snap({ dist: 101 })) < 0);
});

test('tilt below margin gives negative reward', () => {
  assert.ok(stepReward(snap(), snap({ tip: 0.1 })) < stepReward(snap(), snap({ tip: 0.9 })));
  assert.ok(stepReward(snap(), snap({ fault: true })) < 0);
});

test('done true on goal within 2 m, false at 50 m, failure on fault or timeout', async () => {
  const scn = makeScenario(1, 0);
  assert.deepEqual(done(snap({ dist: 1.9 }), scn, 10), { done: true, success: true });
  assert.deepEqual(done(snap({ dist: 50 }), scn, 10), { done: false, success: false });
  assert.deepEqual(done(snap({ dist: 50, fault: true }), scn, 10), { done: true, success: false });
  assert.deepEqual(done(snap({ dist: 50 }), scn, scn.maxS + 1), { done: true, success: false });
  const sim = await Sim.create(scn.opts);
  assert.ok(snapOf(sim, scn).dist > 100);
});

import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';
import { OBS_DIM as DIM } from '../../src/exec/ai/obs.ts';

/** Spawn the env server and return a request function (one JSON line out, one back). */
function envServer() {
  const p = spawn(process.execPath, ['scripts/ai-env.ts'], { cwd: fileURLToPath(new URL('../..', import.meta.url)), stdio: ['pipe', 'pipe', 'inherit'] });
  const rl = createInterface({ input: p.stdout });
  const waiting: ((l: string) => void)[] = [];
  rl.on('line', (l) => waiting.shift()?.(l));
  const req = (o: object): Promise<any> => new Promise((res) => { waiting.push((l) => res(JSON.parse(l))); p.stdin.write(JSON.stringify(o) + '\n'); });
  return { req, close: async () => { await req({ op: 'close' }); p.stdin.end(); } };
}

test('env: reset then step returns obs of OBS_DIM', async () => {
  const s = envServer();
  const r = await s.req({ op: 'reset', seed: 1, level: 0 });
  assert.equal(r.obs.length, DIM);
  const x = await s.req({ op: 'step', action: [1, 0] });
  assert.equal(x.obs.length, DIM);
  assert.equal(x.tick - r.tick, 12);
  assert.equal(typeof x.reward, 'number');
  assert.equal(x.done, false);
  await s.close();
});

test('env: same seed and actions give the same hash twice', async () => {
  const run = async () => {
    const s = envServer();
    await s.req({ op: 'reset', seed: 2, level: 1 });
    let x: any;
    for (let i = 0; i < 30; i++) x = await s.req({ op: 'step', action: [0.8, i % 2 ? 0.2 : -0.2] });
    await s.close();
    return x.hash;
  };
  assert.equal(await run(), await run());
});

test('env: NaN action is treated as stop', async () => {
  const s = envServer();
  await s.req({ op: 'reset', seed: 1, level: 0 });
  let x: any;
  for (let i = 0; i < 40; i++) x = await s.req({ op: 'step', action: [1, 0] });
  const moving = x.obs[3];
  assert.ok(moving > 0.1, `rover should be moving, speed obs ${moving}`);
  for (let i = 0; i < 80; i++) x = await s.req({ op: 'step', action: [null, null] });
  assert.ok(Math.abs(x.obs[3]) < 0.05, `rover should have stopped, speed obs ${x.obs[3]}`);
  await s.close();
});

test('env: estop mid-episode keeps speed at 0 despite drive actions', async () => {
  const s = envServer();
  await s.req({ op: 'reset', seed: 1, level: 0 });
  for (let i = 0; i < 30; i++) await s.req({ op: 'step', action: [1, 0] });
  await s.req({ op: 'estop' });
  let x: any;
  for (let i = 0; i < 100; i++) x = await s.req({ op: 'step', action: [1, 0] });
  assert.ok(Math.abs(x.obs[3]) < 0.25, `rover should be braked to a rock, speed obs ${x.obs[3]}`);
  assert.equal(x.done, true);
  assert.equal(x.success, false);
  await s.close();
});

import { execFileSync } from 'node:child_process';
import { mkdtempSync, readFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

test('recorder writes n rows of obsDim+2 floats', () => {
  const dir = mkdtempSync(join(tmpdir(), 'ai-rec-'));
  const out = join(dir, 'expert.bin');
  execFileSync(process.execPath, ['scripts/ai-record.ts', '--seeds', '0..2', '--level', '0', '--max-steps', '20', '--out', out],
    { cwd: fileURLToPath(new URL('../..', import.meta.url)), stdio: 'inherit' });
  const hdr = JSON.parse(readFileSync(join(dir, 'expert.json'), 'utf8'));
  const bin = readFileSync(out);
  assert.equal(hdr.obsDim, DIM);
  assert.deepEqual(hdr.seeds, [0, 1]);
  assert.ok(hdr.n > 0 && hdr.n <= 40);
  assert.equal(bin.byteLength, hdr.n * (DIM + 2) * 4);
  const f = new Float32Array(bin.buffer, bin.byteOffset, bin.byteLength / 4);
  assert.ok(f.every(Number.isFinite));
  // the scripted follower drives forward once under way
  assert.ok(Array.from({ length: hdr.n }, (_, i) => f[i * (DIM + 2) + DIM]!).some((v) => v > 0.2));
});

import { loadPolicy } from '../../src/exec/ai/policy.ts';

test('policy matches python outputs within 1e-5 on fixture', () => {
  const fx = JSON.parse(readFileSync(fileURLToPath(new URL('../fixtures/policy_parity.json', import.meta.url)), 'utf8'));
  const p = loadPolicy(fx.policy);
  const out = new Float32Array(2);
  for (let i = 0; i < fx.inputs.length; i++) {
    p.act(Float32Array.from(fx.inputs[i]), out);
    assert.ok(Math.abs(out[0]! - fx.outputs[i][0]) < 1e-5 && Math.abs(out[1]! - fx.outputs[i][1]) < 1e-5, `row ${i}: ${out} vs ${fx.outputs[i]}`);
  }
});

test('act output is clamped to [-1,1] and NaN input gives finite output', () => {
  const big = { obsDim: 2, hidden: [2], layers: [{ w: [[100, 0], [0, 100]], b: [0, 0] }, { w: [[100, 100], [-100, -100]], b: [0, 0] }] };
  const p = loadPolicy(big);
  const out = new Float32Array(2);
  p.act(Float32Array.from([1, 1]), out);
  assert.ok(out[0]! <= 1 && out[0]! >= -1 && out[1]! <= 1 && out[1]! >= -1);
  p.act(Float32Array.from([NaN, Infinity]), out);
  assert.ok(Number.isFinite(out[0]!) && Number.isFinite(out[1]!));
});

// --- executive seam: a learned policy drives the mission follower through Sim.setPolicy ---
import type { Policy } from '../../src/exec/ai/policy.ts';

const constPolicy = (v: number, k: number): Policy => ({ obsDim: OBS_DIM, act: (_o, out) => { out[0] = v; out[1] = k; } });
const speedOf = (s: Sim): number => Math.abs(buildObs(s, new Float32Array(OBS_DIM))[3]!);

test('learned mode with a zero policy stops the rover', async () => {
  const sim = await Sim.create({ seed: 1 });
  sim.setPolicy(constPolicy(0, 0));
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  sim.advance(60);
  assert.ok(speedOf(sim) < 0.02, `speed obs ${speedOf(sim)}`);
});

test('a forward policy drives; clearing it returns to scripted driving', async () => {
  const sim = await Sim.create({ seed: 1 });
  sim.setPolicy(constPolicy(1, 0));
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  sim.advance(30);
  assert.ok(speedOf(sim) > 0.05, 'learned policy moves the rover');
  sim.setPolicy(null);
  assert.equal(sim.exec.actionOverride, null);
});

test('estop still stops with a learned policy active', async () => {
  const sim = await Sim.create({ seed: 1 });
  sim.setPolicy(constPolicy(1, 0));
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  sim.advance(20);
  sim.submit({ kind: 'estop' } as never, 'operator');
  sim.advance(10);
  assert.ok(speedOf(sim) < 0.25, `speed obs ${speedOf(sim)}`);
  assert.equal(sim.world().mode, 'estop');
});

test('a dead heartbeat still trips the watchdog with a learned policy active', async () => {
  const sim = await Sim.create({ seed: 1 });
  sim.setPolicy(constPolicy(1, 0));
  sim.submit({ kind: 'mission', id: 'M1' }, 'local');
  sim.advance(10);
  assert.ok(sim.submit({ kind: 'fault', op: 'inject', id: 'hb', inst: '-' }, 'judge').accepted);
  sim.advance(10);
  assert.equal(sim.world().mode, 'estop');
  assert.ok(speedOf(sim) < 0.25);
});

// --- judge harness ---
import { spawnSync } from 'node:child_process';
import { writeFileSync as wf } from 'node:fs';

test('judge on 2 seeds writes a table with both rows', () => {
  const dir = mkdtempSync(join(tmpdir(), 'judge-'));
  const fx = JSON.parse(readFileSync(fileURLToPath(new URL('../fixtures/policy_parity.json', import.meta.url)), 'utf8'));
  wf(join(dir, 'p.json'), JSON.stringify(fx.policy));
  const cwd = fileURLToPath(new URL('../..', import.meta.url));
  const r = spawnSync('node', ['scripts/ai-judge.ts', '--weights', join(dir, 'p.json'), '--seeds', '0..2', '--missions', 'M1', '--max-s', '60', '--out', join(dir, 'r.md')], { cwd, encoding: 'utf8', timeout: 120000 });
  assert.equal(r.status, 0, r.stderr);
  const md = readFileSync(join(dir, 'r.md'), 'utf8');
  assert.match(md, /\| M1 \| scripted \|/);
  assert.match(md, /\| M1 \| learned \|/);
});

import { MISSION_ACTIONS, MISSION_OBS_DIM, applyDecision, missionObs, scriptedDecision } from '../../src/exec/ai/mission_obs.ts';

test('mission decider: an illegal mission choice is refused by the command preconditions', async () => {
  const sim = await Sim.create(makeScenario(1, 0).opts);
  const m1 = MISSION_ACTIONS.indexOf('M1'), m2 = MISSION_ACTIONS.indexOf('M2');
  assert.equal(applyDecision(sim, m1).accepted, true);
  sim.step();
  const r = applyDecision(sim, m2); // a mission is already running
  assert.equal(r.accepted, false);
  assert.ok(r.reason.length > 0);
  assert.equal(sim.exec.mission, 'M1', 'the running mission was not replaced');
  assert.equal(applyDecision(sim, 999).accepted, false, 'out of range is refused, not thrown');
  assert.equal(applyDecision(sim, Number.NaN).accepted, false, 'NaN is a hold');
  assert.equal(applyDecision(sim, 0).accepted, false, 'index 0 is hold: nothing submitted');
});

test('mission decider: never overrides E-STOP or survival', async () => {
  const sim = await Sim.create(makeScenario(2, 0).opts);
  sim.submit({ kind: 'estop' }, 'operator');
  sim.advance(2);
  assert.equal(sim.exec.mode, 'estop');
  const r = applyDecision(sim, MISSION_ACTIONS.indexOf('M1'));
  assert.equal(r.accepted, false, `a mission start must not clear E-STOP (${r.reason})`);
  assert.equal(sim.exec.mode, 'estop');
  const o = missionObs(sim, new Float32Array(MISSION_OBS_DIM));
  assert.ok(o.every((x) => Number.isFinite(x) && x >= -1 && x <= 1), 'mission obs is finite and in [-1,1]');
});

test('mission decider: same seed and same decider give the same decisions and hash', async () => {
  const run = async (): Promise<{ log: string[]; hash: string }> => {
    const sim = await Sim.create(makeScenario(3, 0).opts);
    const log: string[] = [];
    for (let k = 0; k < 6; k++) {
      const a = scriptedDecision(sim), r = applyDecision(sim, a);
      log.push(`${sim.t.toFixed(1)}:${a}:${r.accepted}`);
      sim.runUntil((s) => s.exec.mission === '', 120);
      sim.advance(1);
    }
    return { log, hash: String(sim.hash()) };
  };
  const a = await run(), b = await run();
  assert.deepEqual(a.log, b.log);
  assert.equal(a.hash, b.hash);
});

test('learned policy is not asked during macro-steps (parked asleep)', async () => {
  const s = await Sim.create({ seed: 1 });
  s.submit({ kind: 'mission', id: 'RTD' }, 'local');
  assert.ok(s.runUntil((x) => x.exec.mission === '', 2400));
  s.submit({ kind: 'mission', id: 'NP' }, 'local');
  s.runUntil((x) => x.exec.hsm.state === 'sleep' && x.canMacro(), 30);
  let calls = 0;
  s.setPolicy({ obsDim: OBS_DIM, act: (_o, out) => { calls++; out[0] = 0; out[1] = 0; } });
  const m0 = s.macro, k0 = s.tick;
  s.advance(1200);
  const fine = (s.tick - k0) - (s.macro - m0) * 60 * 120; // 120 Hz ticks that were not macro-steps
  assert.ok(s.macro - m0 > 10, 'took macro-steps');
  assert.ok(calls <= Math.ceil(fine / POLICY_TICKS) + 1, `calls ${calls} must follow fine ticks ${fine}, not macro time`);
});

test('same seed and same weights give the same state hash twice', async () => {
  const fx = JSON.parse(readFileSync(new URL('../fixtures/policy_parity.json', import.meta.url), 'utf8'));
  const run = async (): Promise<string> => {
    const s = await Sim.create(makeScenario(5, 0).opts);
    s.setPolicy(loadPolicy(fx.policy));
    s.submit({ kind: 'mission', id: 'M1' }, 'local');
    s.advance(30);
    return String(s.hash());
  };
  assert.equal(await run(), await run());
});

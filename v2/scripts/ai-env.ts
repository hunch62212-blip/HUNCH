// Headless env server for the learned driver: one JSON object per line on stdin, one reply per line on stdout.
//   {op:'reset', seed, level}   -> {obs}
//   {op:'step', action:[s,c]}   -> {obs, reward, done, success, tick, hash}   (holds the action 12 ticks = 10 Hz)
//   {op:'expert'}               -> {action:[s,c]}  the scripted follower's action for the current state (DAgger label)
//   {op:'estop'}                -> {ok}            operator E-STOP (test and fault injection)
//   {op:'close'}                -> {ok}, then exits
// The action is applied through Executive.actionOverride inside the mission follower, so the fx limit, obstacle guard,
// mixer, FDIR, E-STOP and the watchdog stay in charge. Macro-steps (parked, physics frozen) are stepped through without
// counting toward the 12 ticks: the policy is never asked while parked.
import { createInterface } from 'node:readline';
import { Sim } from '../src/exec/sim.ts';
import { OBS_DIM, OBS_NAMES, buildObs } from '../src/exec/ai/obs.ts';
import { expertAction } from '../src/exec/ai/expert.ts';
import { done, snapOf, stepReward, type Snap } from '../src/exec/ai/reward.ts';
import { makeScenario, type Scenario } from '../src/exec/ai/scenarios.ts';

const HOLD = 12, MACRO_GUARD = 100000;
let sim: Sim | null = null, scn: Scenario | null = null, prev: Snap | null = null, finished = { done: false, success: false };
const obs = new Float32Array(OBS_DIM);
const out = (o: object): void => { process.stdout.write(JSON.stringify(o) + '\n'); };
const obsArr = (): number[] => Array.from(buildObs(sim!, obs));

async function handle(m: any): Promise<object | null> {
  switch (m.op) {
    case 'reset': {
      scn = makeScenario(m.seed | 0, (m.level | 0) as 0 | 1 | 2);
      sim = await Sim.create(scn.opts);
      sim.submit({ kind: 'mission', id: 'M1' }, 'local');
      sim.step();
      prev = snapOf(sim, scn); finished = { done: false, success: false };
      return { obs: obsArr(), obsDim: OBS_DIM, names: OBS_NAMES, tick: sim.tick };
    }
    case 'step': {
      if (!sim || !scn || !prev) return { error: 'no episode: reset first' };
      const a = Array.isArray(m.action) ? m.action : [0, 0];
      sim.exec.actionOverride = [Number(a[0] ?? NaN), Number(a[1] ?? NaN)];
      for (let n = 0, guard = 0; n < HOLD && guard < MACRO_GUARD; guard++) {
        const mac = sim.macro;
        sim.step();
        if (sim.macro === mac) n++;
      }
      const cur = snapOf(sim, scn), r = stepReward(prev, cur);
      finished = done(cur, scn, sim.t);
      prev = cur;
      return { obs: obsArr(), reward: r, done: finished.done, success: finished.success, tick: sim.tick, hash: sim.hash() };
    }
    case 'expert': return sim ? { action: expertAction(sim) } : { error: 'no episode' };
    case 'estop': sim?.submit({ kind: 'estop' }, 'operator'); return { ok: true };
    case 'close': out({ ok: true }); process.exit(0); return null;
    default: return { error: `unknown op ${String(m.op)}` };
  }
}

const rl = createInterface({ input: process.stdin });
let chain: Promise<void> = Promise.resolve();
rl.on('line', (line) => {
  chain = chain.then(async () => {
    try { const r = await handle(JSON.parse(line)); if (r) out(r); } catch (e) { out({ error: String(e) }); }
  });
});
rl.on('close', () => { void chain.then(() => process.exit(0)); });

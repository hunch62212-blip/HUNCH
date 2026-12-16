// Headless env server for the phase-2 mission decider (JSON lines on stdio, like ai-env.ts).
//   {op:'reset', seed, level}  -> {obs, obsDim, actions}
//   {op:'step', action:int}    -> {obs, reward, done, success, accepted, reason, t, hash}
//   {op:'expert'}              -> {action:int}   the scripted top-level rule (BC label)
//   {op:'close'}               -> {ok}
// One step = one decision: the chosen mission is submitted (source 'judge', so preconditions apply) and the sim runs
// until the executive is idle again (at most EPOCH_S); a refused or hold choice advances HOLD_S so time still moves.
import { createInterface } from 'node:readline';
import { Sim } from '../src/exec/sim.ts';
import { MISSION_ACTIONS, MISSION_OBS_DIM, applyDecision, missionObs, scriptedDecision } from '../src/exec/ai/mission_obs.ts';
import { makeScenario } from '../src/exec/ai/scenarios.ts';

const EPOCH_S = 1200, HOLD_S = 60, HORIZON_S = 6 * 3600;
let sim: Sim | null = null, berthed = 0;
const obs = new Float32Array(MISSION_OBS_DIM);
const out = (o: object): void => { process.stdout.write(JSON.stringify(o) + '\n'); };
const obsArr = (): number[] => Array.from(missionObs(sim!, obs));

async function handle(m: any): Promise<object | null> {
  switch (m.op) {
    case 'reset':
      sim = await Sim.create(makeScenario(m.seed | 0, (m.level | 0) as 0 | 1 | 2).opts);
      sim.step(); berthed = 0;
      return { obs: obsArr(), obsDim: MISSION_OBS_DIM, actions: MISSION_ACTIONS };
    case 'step': {
      if (!sim) return { error: 'no episode: reset first' };
      const t0 = sim.t, r = applyDecision(sim, Number(m.action));
      if (r.accepted) sim.runUntil((s) => s.exec.mission === '', EPOCH_S); else sim.advance(HOLD_S);
      const w = sim.exec.world, gained = w.berthed - berthed;
      berthed = w.berthed;
      const success = w.nextCargo < 0 && w.carrying < 0 && w.docked;
      const bad = w.estop || w.safeReason !== '';
      const reward = gained + (success ? 2 : 0) - (bad ? 5 : 0) - 0.0005 * (sim.t - t0);
      const done = success || bad || sim.t > HORIZON_S;
      return { obs: obsArr(), reward, done, success, accepted: r.accepted, reason: r.reason, t: sim.t, hash: sim.hash() };
    }
    case 'expert': return sim ? { action: scriptedDecision(sim) } : { error: 'no episode' };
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

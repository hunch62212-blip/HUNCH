# Learned Driver and Mission Decider Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Train a small neural policy (observation in, drive command out; later mission step out) on Colab and run it in the V2 sim, judged against the scripted autonomy.

**Architecture:** A TypeScript headless env (stdio JSON lines) wraps `Sim`; a Python package trains by imitation (DAgger) then PPO; weights export to JSON and a pure-TS forward pass runs behind an executive seam. The policy only emits commands the sim already accepts, so FDIR, E-STOP and the watchdog stay in charge.

**Tech Stack:** TypeScript (Node type stripping, `node:test`), Python 3.10+ (PyTorch, stable-baselines3, pytest), Google Colab.

**Spec:** `docs/superpowers/specs/2026-12-15-learned-driver-design.md`

## Global Constraints
- Sim code stays deterministic: fixed 120 Hz step, seeded `RngStreams`, no `Math.random`/wall clock in `v2/src/**` (enforced by `npm run lint:layers`).
- Policy runs at 10 Hz (every 12 ticks); no DOM/Three in `v2/src/ai/`.
- Policy output is `{kind:'drive', v, w}` via `Sim.submit(cmd, 'judge')` only; never touches `exec.drive`/FDIR directly.
- Network is small (<= 2 M params); weights file is JSON.
- Colab: 2 CPU cores, sessions time-limited; checkpoint to Drive at least every 10 min.
- Record behaviour changes in `CHANGES.md`; unsourced values tagged `[ASSUMED]`.
- Verification before done: `cd v2 && npm run test:quick`, and `pytest v2/ai/tests` for Python.

## Review Focus
- Policy emits NaN/Inf/out-of-range v,w: clamp to the limits in `src/params`, treat NaN as stop.
- E-STOP or safe mode while the learned driver is active: sim stops; the policy must not re-command drive (refused by `noEstop`/`noSafe`).
- Night/parked periods run as 60 s macro-steps with physics frozen: env must not ask the policy during macro-steps.
- Python and TS observation normalisation differ: parity test on a fixture.
- Colab disconnect mid-training: training resumes from the last checkpoint with the same seeds.
- Same seed and same weights must give the same state hash twice.

---

## File Structure
- `v2/src/ai/obs.ts`: observation vector and action mapping (single source of truth).
- `v2/src/ai/policy.ts`: JSON weights loader and MLP forward pass.
- `v2/src/ai/expert.ts`: scripted (v, w) from the existing planner, used for baseline and BC labels.
- `v2/src/ai/reward.ts`, `v2/src/ai/scenarios.ts`: score and randomised scenarios.
- `v2/scripts/ai-env.ts`: stdio JSON-lines env server. `v2/scripts/ai-record.ts`, `v2/scripts/ai-judge.ts`.
- `v2/ai/` Python: `env.py`, `bc.py`, `dagger.py`, `ppo.py`, `export.py`, `colab/train.ipynb`, `tests/`.
- Modify `v2/src/exec/executive.ts`: driver seam. Tests in `v2/tests/fast/ai.test.ts`.

### Task 1: Observation and action spec
**Files:** Create `v2/src/ai/obs.ts`; Test `v2/tests/fast/ai.test.ts`
**Interfaces:**
- Produces: `OBS_DIM: number`; `buildObs(sim: Sim, out: Float32Array): Float32Array` (path-lookahead a,b, cte, kappa, remain, hazard scan of N rays, speed, tip, pitch, roll, soc, loaded, tick-rate-free); `actionToCommand(a: ArrayLike<number>): {kind:'drive', v:number, w:number}` (a in [-1,1], scaled to limits, NaN to 0, clamped); `OBS_NAMES: string[]`.
- [ ] Write failing tests: `obs length equals OBS_DIM`, `obs is finite on a fresh sim`, `actionToCommand clamps 5 to the max v`, `actionToCommand(NaN) gives v=0,w=0`.
- [ ] Run `cd v2 && node --test tests/fast/ai.test.ts`; expect FAIL (module missing).
- [ ] Implement `obs.ts` reading `sim.exec` world/hazard map/path follower state (no allocation per call); scale each field to roughly [-1,1] with constants in the file, tagged `[ASSUMED]`.
- [ ] Run tests; expect PASS. Run `npm run lint:layers`.
- [ ] Commit `v2/src/ai/obs.ts v2/tests/fast/ai.test.ts`.

### Task 2: Scripted expert driver
**Files:** Create `v2/src/ai/expert.ts`; Test `ai.test.ts`
**Interfaces:** Consumes Task 1. Produces `expertAction(sim: Sim): [number, number]` (normalised action in [-1,1], using `followPath` + `governSpeed` + `guardAhead` from `src/exec/nav.ts`, the same values the mission follower uses).
- [ ] Test `expert drives M1-style goal: reaches a goal 50 m away on seed 1 within 300 s` and `expert action stays in [-1,1]`.
- [ ] Run; expect FAIL. Implement by factoring the (v,w) computation out of `executive.ts` into a callable that `expert.ts` and the executive both use (no behaviour change; golden tests must still pass: `npm run test:quick`).
- [ ] Run tests PASS. Commit.

### Task 3: Scenarios and reward
**Files:** Create `v2/src/ai/scenarios.ts`, `v2/src/ai/reward.ts`; Test `ai.test.ts`
**Interfaces:** Produces `makeScenario(seed: number, level: 0|1|2): {opts: SimOptions, goal:{x:number,z:number}, maxS:number}` (level raises rock density/slope; uses `SimOptions` `rocks`, `start`); `stepReward(prev: Snap, cur: Snap): number` and `type Snap` (progress to goal, energy, tip margin, collision/fault flags); `done(cur: Snap, scn): {done:boolean, success:boolean}`.
- [ ] Tests: `same seed gives identical scenario`, `reward is higher closer to goal`, `tilt below margin gives negative reward`, `done true on goal within 2 m`.
- [ ] Implement; weights are named constants tagged `[ASSUMED]` in `reward.ts`. PASS. Commit.

### Task 4: Headless env server
**Files:** Create `v2/scripts/ai-env.ts`; Test `ai.test.ts` (spawns it)
**Interfaces:** Protocol, one JSON object per line over stdin/stdout. Requests `{op:'reset', seed, level}` -> `{obs:number[]}`; `{op:'step', action:[v,w]}` -> `{obs, reward, done, success, tick, hash}`; `{op:'close'}`. Each `step` holds the action for 12 ticks, skips macro-steps (no policy call while parked).
- [ ] Tests: `reset then step returns obs of OBS_DIM`, `same seed and actions give same hash twice`, `estop mid-episode keeps speed at 0 despite drive actions`, `NaN action is treated as stop`.
- [ ] Implement over `readline`; use `sim.submit(cmd,'judge')`. PASS. Commit.

### Task 5: Expert recorder
**Files:** Create `v2/scripts/ai-record.ts`; Test `ai.test.ts`
**Interfaces:** `node scripts/ai-record.ts --seeds 0..N --level L --out data/expert.bin` writes Float32 rows `[obs..., a_v, a_w]` plus `data/expert.json` header `{obsDim, n, seeds}`.
- [ ] Test `recorder writes n rows of obsDim+2 floats` on 2 seeds; implement; PASS. Commit.

### Task 6: Python env wrapper
**Files:** Create `v2/ai/env.py`, `v2/ai/tests/test_env.py`
**Interfaces:** `class AegisEnv(gymnasium.Env)` with `__init__(self, level:int=0, node:str='node')`, `reset(seed=None)`, `step(action)`; spawns `node v2/scripts/ai-env.ts`; `observation_space=Box(-1,1,(OBS_DIM,))`, `action_space=Box(-1,1,(2,))`.
- [ ] Tests: `test_reset_shape`, `test_deterministic_hash_for_same_seed`, `test_close_kills_process`. Run `pytest v2/ai/tests/test_env.py`; FAIL then PASS after implementing. Commit.

### Task 7: Behaviour cloning
**Files:** Create `v2/ai/bc.py`, `v2/ai/tests/test_bc.py`
**Interfaces:** `train_bc(data_path:str, out_ckpt:str, epochs:int=30, hidden:tuple=(128,128)) -> float` (final val MSE); MLP tanh output.
- [ ] Tests: `test_bc_fits_linear_toy` (val MSE < 0.01 on synthetic data), `test_bc_saves_checkpoint`. Implement; PASS. Commit.

### Task 8: DAgger loop
**Files:** Create `v2/ai/dagger.py`, test `test_dagger.py`
**Interfaces:** `dagger(rounds:int, seeds_per_round:int, level:int, ckpt:str) -> list[float]` (success rate per round): rollout current policy in `AegisEnv`, query `expert` action each step via env op `{op:'expert'}` (add to Task 4 server), aggregate, retrain.
- [ ] Test `test_dagger_success_rate_not_worse_after_round` on 1 round, 4 seeds, level 0. Implement; PASS. Commit.

### Task 9: Export and TS forward pass
**Files:** Create `v2/ai/export.py`, `v2/src/ai/policy.ts`; Fixture `v2/tests/fixtures/policy_parity.json`
**Interfaces:** `export_json(ckpt:str, out:str)`; `loadPolicy(json: PolicyJson): {act(obs: Float32Array, out: Float32Array): void}` (allocation-free).
- [ ] Tests: TS `policy matches python outputs within 1e-5 on fixture`, `act output is clamped to [-1,1]`; Python `test_export_roundtrip`. Implement; PASS. Commit.

### Task 10: Executive seam (learned driver mode)
**Files:** Modify `v2/src/exec/executive.ts` (the mission follower speed/curvature computation, ~lines 363-480); Test `ai.test.ts`
**Interfaces:** `SimOptions.driver?: 'scripted'|'learned'` and `Executive.setPolicy(p: Policy|null)`; when set, the follower's (v,w) comes from `p.act(buildObs(...))` every 12 ticks, still passed through `guardAhead`, tilt/fx limits and the existing DriveCmd path. Default behaviour unchanged.
- [ ] Tests: `golden hashes unchanged with no policy` (`npm run test:quick`), `learned mode with a zero policy stops the rover`, `estop still stops with a learned policy active`, `comms loss still triggers its response`.
- [ ] Implement; PASS. Commit; add `CHANGES.md` entry.

### Task 11: Judge harness
**Files:** Create `v2/scripts/ai-judge.ts`; Output `docs/ai/LEARNED_DRIVER_RESULTS.md`
**Interfaces:** `node scripts/ai-judge.ts --weights policy.json --seeds 0..49 --missions M1,M2,...,CY` runs scripted vs learned on identical seeds; table of success, time, energy, min tip margin, faults.
- [ ] Test `judge on 2 seeds writes a table with both rows`; implement; PASS. Commit.

### Task 12: Colab notebook and checkpointing
**Files:** Create `v2/ai/colab/train.ipynb`, `v2/ai/ppo.py`, `v2/ai/tests/test_ppo.py`
**Interfaces:** `train_ppo(ckpt_in:str, ckpt_dir:str, steps:int, level:int, n_envs:int=2) -> str` (SB3 PPO initialised from BC weights, writes `ckpt_dir/step_*.zip` every 10 min, `resume=True` continues).
- [ ] Tests: `test_ppo_runs_1000_steps`, `test_ppo_resumes_from_checkpoint` (same step counter continues). Notebook cells: mount Drive, install Node + `npm ci` in `v2`, run DAgger then PPO, export JSON. Run notebook end to end on Colab once; note results in `STATUS.md`. Commit.

### Task 13: Phase 2 mission decider
**Files:** Create `v2/src/ai/mission_obs.ts`, `v2/ai/mission_env.py`, `v2/ai/mission_train.py`; Test `ai.test.ts`
**Interfaces:** `missionObs(sim): Float32Array` (soc, toSunset, toSunrise, docked, carrying, nextCargo, freePort, berthed, held); discrete action = index into allowed `MissionId`s plus `hold`; submitted via `sim.submit({kind:'mission',id},'judge')`, so command preconditions reject illegal choices.
- [ ] Tests: `illegal mission choice is refused by preconditions`, `decider never overrides survival/estop`, `same seed same decisions`. Train by BC from the CY scripted order, then PPO; add to judge. PASS. Commit.

## Self-review notes
Spec coverage: env wrapper (4,6), BC+DAgger (5,7,8), PPO (12), export+TS (9), allowlist/safety (10), judge (11), phase 2 (13), Colab (12). Types: `OBS_DIM`, `buildObs`, `actionToCommand`, `Policy.act` are used with the same names throughout.

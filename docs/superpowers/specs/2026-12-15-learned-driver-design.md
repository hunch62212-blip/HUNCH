# Learned driver and mission decider (AEGIS-V2)

Date: 2026-12-15. Status: approved in conversation, design only, nothing built.

## Intent
A small neural policy trained from scratch whose only job is: take the rover's data (observation vector) and output a decision (drive command, later a mission step). No language model. Purpose: "our own AI drives the rover" for HUNCH/NASA, and to match or beat the scripted autonomy on hard terrain.

## Goals
- Phase 1 driving policy: observation (pose, goal, local height/hazard scan, tilt, slope, wheel state, SOC) -> (speed, turn rate) at 10 Hz.
- Phase 2 mission decider: picks among existing mission steps (haul, dock, charge 25->80 %, wait night) from SOC, time, position.
- Judged on the same seeds as the scripted autonomy over M1-M10 and CY; ship only if it matches or beats it.

## Non-goals / anti-goals
- Not an LLM; not inside the 120 Hz physics loop; no change to FDIR, E-STOP or the 250 ms watchdog.
- Anti-goal: a policy that scores well but bypasses the command allowlist or the safety layer.

## Constraints
- Sim is TypeScript, deterministic, 120 Hz, seeded, headless under Node (v2/src/exec/sim.ts). Keep src/sim-style purity: no DOM/Three in sim code.
- Training on Google Colab (Python + PyTorch; Node installed in the runtime to run the sim). Sessions are time-limited and 2-core CPU, so checkpoint often. Sim stepping, not the GPU, is the bottleneck.
- Network small (thousands to a few million params); exported as a weights file run in TypeScript at inference.
- Every behaviour change recorded in CHANGES.md; unsourced values tagged [ASSUMED].

## Approaches
1. Imitation (DAgger) from the scripted autonomy, then RL fine-tune. Chosen: fast to a working driver, safe baseline to beat, RL only adds on top.
2. Pure RL from scratch. Rejected: slow, reward-hacking risk, no baseline.
3. Port the sim to Python/JAX for massive parallel training. Rejected for now: huge cost, second physics to keep honest; revisit if Node throughput is too low.

## Design
1. Env wrapper: headless Sim exposed over a pipe/socket (obs in, command out, reset(seed, scenario)), reward = progress, energy, tilt margin, collisions, faults.
2. Data + BC: record scripted runs, train policy, DAgger rounds.
3. RL fine-tune on randomised terrain/rocks/slopes (PPO, small MLP or 1D-CNN scan encoder).
4. Export weights (JSON/ONNX) and run in v2 behind a mode switch; output goes through the same command allowlist as the operator console.
5. Phase 2: mission decider over macro-actions, trained the same way.
6. Judge harness: same seeds, scripted vs learned, report in docs.

## Left to the builder
Exact observation layout, reward weights, network shape, PPO hyperparameters, socket vs stdio protocol, export format.

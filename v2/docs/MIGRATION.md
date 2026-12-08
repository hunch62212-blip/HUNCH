# Migrating from AEGIS-V1 to AEGIS-V2

V2 is a clean-room rebuild of the browser simulator in `v2/`. The goal is the same as V1: a 5,000 kg six-wheel rocker-bogie rover lifts a 12.192 x 3.0 m module from below, carries it across regolith, berths it at a habitat port, and parks through the 354 h lunar night on a solar dock. V1 (`src/`, `tests/`) is untouched and still runs. Firmware (`firmware/`), CAD (`cad/`) and team assets (`public/team/`) are shared and not part of either sim.

## What changed in approach

| area | V1 | V2 |
|---|---|---|
| language | JavaScript | TypeScript strict, run by Node type stripping (no build step for tests) |
| structure | one `src/sim` folder | six layers `params -> core -> physics -> systems -> exec -> app`, enforced by `lint:layers` |
| parameters | constants in `config.js`, `[ASSUMED]` tags in comments | typed records `{value, unit, confidence, source, note}`; PARAMS, ASSUMPTIONS, SCALE, ROLLUP, STRENGTH, FAULT_PROCEDURES, JUDGE_QA, MODES generated and checked by `docs:check` |
| determinism | fixed step, partial | 120 Hz, named seeded RNG streams, no wall clock in sim code, snapshot/restore, command-log replay, golden hashes for M1-M10 and night park |
| executive | generator functions that `yield` per tick | one hierarchical state machine: every state has preconditions, a timeout and an exit-to-safe; mode lattice; command bus answers `{accepted, reason}` |
| threading | sim on the main thread | sim in a worker; frames over SharedArrayBuffer (seqlock) with a postMessage fallback; render interpolates |
| graphics | one quality level | four tiers (low, medium, high, ultra) that cut features (shadows, draw range, terrain detail, rock count), never pixel density; a governor drops a tier after 2 slow seconds and climbs back after 12 fast ones; CDLOD terrain |
| link protocol | hand-written in C++ and Python | `protocol/protocol.yaml` generates TS, C++17 and Python codecs and shared test vectors; wire-identical to V1 `link.h` and `vexlink.py` (tested) |
| tests | headless scripts, full cycle 25+ min | `node:test`; `test:quick` about 30 s of CPU, `test:long` about 35 s (the 354 h night uses 60 s macro-steps while asleep on the dock) |

## Feature map

| V1 module | V2 home | status |
|---|---|---|
| `rover.js`, `dynamics.js`, `terramechanics.js` | `physics/rover.ts`, `linkage.ts`, `soil.ts`, `stability.ts` | ported, rebuilt (Bekker soil, quasi-static rocker-bogie, tip margin) |
| `acmCarry.js`, `cargoContact.js`, `actuators.js` | `physics/physworld.ts` belly lift | ported |
| `autonomy.js`, `autonomyArm.js`, `planner.js` | `exec/executive.ts`, `missions.ts`, `nav.ts` | ported as an HSM; missions M1-M10, NP, RTD |
| `health.js` | `systems/health.ts`, `params/faults.ts` | ported; 21 LRUs with unique codes |
| `powerDock.js`, `chargingParams.js` | `systems/power.ts`, `dock.ts` | ported; energy ledger balances to about 1e-12 kWh |
| `thermal.js` | `systems/thermal.ts` | ported |
| `commsLink.js`, `commands.js` | `systems/comms.ts`, `exec/commands.ts` | ported; 2.6 s delay and loss of signal |
| `sensors.js`, `lidarParams.js` | `systems/sensors.ts`, `params/sensors.ts` | ported |
| `scout.js` | `systems/scout.ts` | ported, then removed 2026-12-07 (user request) |
| `arm.js` | `systems/arm.ts` | ported (arm kit, M8) |
| `terrain.js`, `rockShapes.js` | `physics/terrain.ts`, `app/render/rocks.ts` | ported |
| `render/*`, `ui/hud.js` | `app/render/*`, `app/ui/*` | rebuilt: CDLOD terrain, tiers, governor, horizon-mask shadows, simple HUD with overlay toggles, judge panel, report export (md and csv) |
| `ai/copilot.js` | `app/ai/copilot.ts` | rebuilt: proposes commands as cards the operator sends; key in session storage only, never in the repo |
| `slam.js` | `exec/nav.ts` dead reckoning | partial: no SLAM map; M7 checks dead-reckoning drift instead |
| `orbitalMap.js`, `memoryStore.js`, `telemetry.js` | none | not ported (orbital overview, persisted memory, telemetry stream) |
| `src/prototype/viewer.js` | none | not ported; the prototype is covered by `params/vex.ts`, docs/SCALE.md and the link codecs |

## Go / no-go

Criteria for making V2 the default simulator, and where each stands on 2026-12-04:

| criterion | status |
|---|---|
| `typecheck`, `lint:layers`, `test:quick` pass | go |
| `test:long` passes (M6 cycle, M7-M10, real lunar night, long golden replays) | go when the run in STATUS.md is green |
| `docs:check` and `protocol` leave no diff | go |
| golden replays reproduce bit for bit | go (Node on Apple silicon; other platforms not yet checked) |
| missions M1-M6 and NP run from the UI, refusals show the reason | go (checked in the browser preview) |
| 60 fps on the baseline M1 Air 8 GB at the high tier | likely: high costs about 1 ms of CPU per frame on an M4; not yet measured on a real M1 Air |
| feature parity with V1 | no-go items: orbital map, telemetry stream, prototype viewer, SLAM map |

**Recommendation: go for demos and judging, with V1 kept as a fallback** until the baseline machine is measured and the four unported features are either ported or dropped on purpose. Nothing in V1 needs to be deleted to switch: V2 lives in `v2/` and runs on its own port (5174).

## How to switch

```bash
cd v2 && npm install && npm run dev
```

Open http://127.0.0.1:5174. URL options: `?seed=N`, `?sun=demo`, `?tier=low|medium|high|ultra`, `?governor=off`.

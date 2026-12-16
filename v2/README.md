# AEGIS-V2: lunar cargo rover simulator (NASA HUNCH)

AEGIS-V2 is a clean-room rebuild of the AEGIS-V1 browser simulator in the repository root. The goal has not changed: a 5,000 kg six-wheel rocker-bogie rover lifts a 12.192 x 3.0 m habitat module from below, carries it under its belly across regolith, berths it at a habitat port, and spends the 354 h lunar night parked on a solar power dock. A 1:8.16 VEX V5 prototype mirrors it on the bench. V1 is untouched; V2 changes the approach (see DECISIONS.md).

[HUNCH mission guide, trial results and validation gaps](docs/HUNCH_REVIEW.md)

## Run

```bash
cd v2 && npm install && npm run dev
```

Open http://127.0.0.1:5174. Quality starts on Auto. Press **U** for the frame counter and quality selector. For a fixed cinematic view open [Ultra](http://127.0.0.1:5174/?tier=ultra) or [Max](http://127.0.0.1:5174/?tier=max). Max increases terrain density, shadow coverage, track resolution and ambient occlusion quality. Return to Auto if the frame rate suffers.

Chase stays behind the rover. Press **C** twice from Chase for the low three-quarter Hero view. The camera grade, star exposure, blue shadow fill, rear markers and cargo-bay lighting are display effects. They do not change sunlight, sensor reach, power consumption or vehicle geometry in the physics simulation.

## Camera and sensing

Press **C** to cycle Chase → Nose → Hero → Free → Top. Nose uses the body attitude and a 100° horizontal lens pitched 12° down. The black borders preserve the lens framing. Use **U** for the full HUD and **O** then **Hazard map** to see sensor coverage. Navigation shows depth reach and the left, right and rear ranges in metres. A dash means no return in range.

The cyan outline shows nominal coverage on level ground. Actual rock detections use a 10 Hz geometric scan, pitch, roll, terrain and rock visibility. The nose cannot see the ground immediately below it. A dark scene limits depth to an assumed 12 m headlamp cone. Daylight reach is at most 40 m. The map retains earlier observations through an outage. A camera fault also removes visual odometry, so position updates fall back to encoders and heading sensors.

The three 4 m proximity sensors use proposed low mounts at 0.55 m and a 6° half-angle. The rear mount sits on the right to clear cargo. Each sensor reports the first rock surface in its beam. It cannot establish clearance across the whole rover. No dedicated forward rangefinder or cliff detector is assumed.

These are simulated observations from scene geometry. The renderer does not run a vision algorithm on pixels. Rock depth after detection is idealised. The range beams do not model terrain interception, equipment or cargo. The close alignment filter approximates visibility under the belly. Sensor placement, effective range and field of view still need prototype measurements.

## Scripts

| script | what it does |
|---|---|
| `dev`, `build`, `preview` | Vite dev server, production build, preview of the build |
| `typecheck` | `tsc --noEmit`, strict |
| `lint:layers` | fails when a module imports a layer above it, or sim code touches the DOM, Three.js, `Date.now` or `Math.random` |
| `test:quick` | typecheck + layer lint + fast tests (under 60 s) |
| `test:long` | long autonomy runs, golden replays, 354 h night park |
| `docs`, `docs:check` | regenerate generated docs, or fail if any is stale |
| `protocol` | regenerate the TS, C++ and Python link codecs from `protocol/protocol.yaml` |
| `golden` | re-record golden replay hashes (justify the change in CHANGES.md) |

## Learned driver (experimental)

A small neural policy (not an LLM) that turns observations into a decision. Phase 1 drives (speed fraction, curvature fraction at 10 Hz); phase 2 picks the next mission. It only emits commands the sim already accepts, so FDIR, E-STOP and the 250 ms watchdog stay in charge. It is judged against the scripted autonomy on the same seeds.

- Code: `src/exec/ai/` (obs, expert, reward, scenarios, policy, mission_obs); switch with `Sim.setPolicy(policy | null)`.
- Training: `ai/` (Python, venv `ai/.venv`): behaviour cloning, DAgger, PPO, export to JSON. Run on Colab with `ai/colab/train.ipynb` (not yet run there).
- Judge: `node scripts/ai-judge.ts --weights <json> --seeds 1000..1020`; writes `../docs/ai/LEARNED_DRIVER_RESULTS.md` (now only a local M1 smoke run).
- Tests: `tests/fast/ai.test.ts`, `ai/.venv/bin/python -m pytest ai/tests -q`.
- Design and plan: `docs/superpowers/specs/2026-12-15-learned-driver-design.md`.

## Layers

`params -> core -> physics -> systems -> exec -> app`. A layer imports only layers to its left. Everything left of `app` runs headless in Node and in the sim worker; only `app` touches the DOM and Three.js.

## Key numbers (generated)

<!-- GEN:key-numbers -->
| quantity | value | confidence |
|---|---|---|
| Rover mass | 5000 kg | cited (user decision) |
| Cargo module | 12.192 x 3.0 m, 14940 kg | cited |
| Pack | 150 kWh, 400 V, 4 strings | cited |
| Hub torque peak / brake | 8400 / 13500 N m | cited |
| Speed empty / loaded | 1 / 0.8 m/s | cited (V1 operator decision) |
| Lift stroke / carried axis height | 0.88 m / 2.282 m | derived |
| Prototype scale | 1:8.16 | cited |
| Assumed values | 365 of 519 | see docs/ASSUMPTIONS.md |
<!-- /GEN:key-numbers -->

## Documents

DECISIONS.md, TEST_MAP.md, and in `docs/`: PARAMS, ASSUMPTIONS, SCALE, ROLLUP, STRENGTH, FAULT_PROCEDURES, JUDGE_QA, MODES (generated), MIGRATION.

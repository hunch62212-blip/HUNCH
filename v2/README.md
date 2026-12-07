# AEGIS-V2: lunar cargo rover simulator (NASA HUNCH)

AEGIS-V2 is a clean-room rebuild of the AEGIS-V1 browser simulator in the repository root. The goal has not changed: a 5,000 kg six-wheel rocker-bogie rover lifts a 12.192 x 3.0 m habitat module from below, carries it under its belly across regolith, berths it at a habitat port, and spends the 354 h lunar night parked on a solar power dock. A 1:8.16 VEX V5 prototype mirrors it on the bench. V1 is untouched; V2 changes the approach (see DECISIONS.md).

## Run

```bash
cd v2 && npm install && npm run dev
```

Open http://127.0.0.1:5174. Quality starts at the tier that fits the machine and the governor adjusts it; the FPS counter is always on.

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
| Assumed values | 362 of 517 | see docs/ASSUMPTIONS.md |
<!-- /GEN:key-numbers -->

## Documents

DECISIONS.md, TEST_MAP.md, and in `docs/`: PARAMS, ASSUMPTIONS, SCALE, ROLLUP, STRENGTH, FAULT_PROCEDURES, JUDGE_QA, MODES (generated), MIGRATION.

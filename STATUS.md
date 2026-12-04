# Status

Update this at the end of each session. Keep it short (under ~40 lines). Decisions and history go in `CHANGES.md` / `docs/changes/`, not here.

Last updated: 2026-12-03

## Current state
- Branch `docs/v5-drive-pods-spec`, last commit `0e2b9b2` (V5 drive pod spec; skills removed to cut tokens). Sim base: K=8.16 lunar fidelity pass (`7729e75`).
- Uncommitted work in progress (not yet committed):
  - Fusion CAD scripts (`cad/fusion/*`), see `docs/changes/FUSION1.md`
  - Charging interface, see `docs/CHARGING_DESIGN.md`, `docs/changes/CHARGING.md`, `src/sim/chargingParams.js`
  - LiDAR OS1 model, see `docs/LIDAR_OS1.md`, `docs/changes/LIDAR.md`, `src/sim/lidarParams.js`, `tests/unit_lidar.mjs`
  - Edits to `src/sim/{config,health,powerDock,rover,sensors,thermal}.js`
- Test status: `npm run test:quick` 30/30 pass (2026-11-24). Arm/ACM tests are now in the long set. Not run: `test:long`, arm tests.

- 2026-11-23: Fusion `AEGIS_PROTO_v1_9` belly-carry rebuild done (see `docs/changes/BELLY_CARRY.md`); unsaved in Fusion. Branch `update/sim-changes`, nothing pushed. `BELLY_CARRY` in `config.js` is data only.

- 2026-12-02: prototype package (branch `proto/rocker-bogie-package`): VEX avoidance firmware, `pi/` stack and lab waypoint UI, `ai/waypoint_llm`, print manifest, `prototype.html`, `docs/prototype/MANUAL.md`. Host/sim tests pass; nothing run on Brain, Pi, LiDAR or motors. See CHANGES #41.

- 2026-12-03 (branch `feat/fps-floor`): M1-M6 buttons fixed (natural LOS no longer queues missions; test `los_mission`); render cost cuts + FPS counter; render interpolation + damped suspension drawing; see CHANGES.md. Live-page render edits not visually verified by me.

- 2026-12-03 judge pass: drive/track/scale/pack numbers made consistent, PROS 4 motor API, Nav2 footprint, `docs/DESIGN_RATIONALE.md`.

## Open issues / next steps
- Decide night survival at 150 kWh (36 % of pack, long `fdir` test asserts 25 %): dock overnight, RHUs, bigger pack, or relax. Write a V5-battery power budget for the VEX build (PROTOTYPE_POWER_BUDGET is the old 12 V build). Compile `v5_drive` on a Brain.
- Not done: lift S-curve retune (kept the min-jerk curve), slip-nav (`NAV.slip`) stays off, belly-carry axial capture.
- Prototype: compile on a Brain (`make_pros_project.sh`), measure V5 motor for `v5_clamp.scad`, confirm track 0.554 m with the spin test, pick LiDAR model, check COBS on USB serial.
- Belly carry: strength is hand calculation only; sim still carries by ring clamps (pin capture enforced laterally/yaw only, axial open); team 3D model has no carriage/pad; Fusion doc unsaved.
- Run tests and commit the uncommitted work above in logical chunks.
- (add items here)

## Housekeeping
- Project skills trimmed on 2026-11-22; unused ones are in `.claude/skills-disabled/` (move back to re-enable).
- Vercel, Playwright and frontend-design plugins are off for this project.

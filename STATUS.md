# Status

Update this at the end of each session. Keep it short (under ~40 lines). Decisions and history go in `CHANGES.md` / `docs/changes/`, not here.

Last updated: 2026-12-02

## Current state
- Branch `docs/v5-drive-pods-spec`, last commit `0e2b9b2` (V5 drive pod spec; skills removed to cut tokens). Sim base: K=8.16 lunar fidelity pass (`7729e75`).
- Uncommitted work in progress (not yet committed):
  - Fusion CAD scripts (`cad/fusion/*`), see `docs/changes/FUSION1.md`
  - Charging interface, see `docs/CHARGING_DESIGN.md`, `docs/changes/CHARGING.md`, `src/sim/chargingParams.js`
  - LiDAR OS1 model, see `docs/LIDAR_OS1.md`, `docs/changes/LIDAR.md`, `src/sim/lidarParams.js`, `tests/unit_lidar.mjs`
  - Edits to `src/sim/{config,health,powerDock,rover,sensors,thermal}.js`
- Test status: `npm run test:quick` 30/30 pass (2026-11-24). Arm/ACM tests are now in the long set. Not run: `test:long`, arm tests.

- 2026-11-23: Fusion `AEGIS_PROTO_v1_9` belly-carry rebuild done (see `docs/changes/BELLY_CARRY.md`); unsaved in Fusion. Branch `update/sim-changes`, nothing pushed. `BELLY_CARRY` in `config.js` is data only.

## Open issues / next steps
- Belly carry: strength is hand calculation only; sim still carries by ring clamps (pin capture enforced laterally/yaw only, axial open); team 3D model has no carriage/pad; Fusion doc unsaved.
- Run tests and commit the uncommitted work above in logical chunks.
- (add items here)

## Housekeeping
- Project skills trimmed on 2026-11-22; unused ones are in `.claude/skills-disabled/` (move back to re-enable).
- Vercel, Playwright and frontend-design plugins are off for this project.

# Status

Update this at the end of each session. Keep it short (under ~40 lines). Decisions and history go in `CHANGES.md` / `docs/changes/`, not here.

Last updated: 2026-11-22

## Current state
- Branch `main`, last commit `7729e75` (lunar fidelity pass: K=8.16 scale, mass model, thermal, comms, dock gate).
- Uncommitted work in progress (not yet committed):
  - Fusion CAD scripts (`cad/fusion/*`), see `docs/changes/FUSION1.md`
  - Charging interface, see `docs/CHARGING_DESIGN.md`, `docs/changes/CHARGING.md`, `src/sim/chargingParams.js`
  - LiDAR OS1 model, see `docs/LIDAR_OS1.md`, `docs/changes/LIDAR.md`, `src/sim/lidarParams.js`, `tests/unit_lidar.mjs`
  - Edits to `src/sim/{config,health,powerDock,rover,sensors,thermal}.js`
- Test status: not re-run this session. Run `npm run test:quick` (or the `sim-verify` skill) before committing.

## Open issues / next steps
- Run tests and commit the uncommitted work above in logical chunks.
- (add items here)

## Housekeeping
- Project skills trimmed on 2026-11-22; unused ones are in `.claude/skills-disabled/` (move back to re-enable).
- Vercel, Playwright and frontend-design plugins are off for this project.

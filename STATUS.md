# Status

Update this at the end of each session. Keep it short (under ~40 lines). Decisions and history go in `CHANGES.md` / `docs/changes/`, not here.

Last updated: 2026-12-13

## Current state
- 2026-12-15 (`feat/v2-rebuild`): V2 learned driver built end to end, all local. TS: `v2/src/exec/ai/` (obs, expert, reward, scenarios, policy, mission_obs), `Sim.setPolicy`, `Executive.actionOverride` (E-STOP, FDIR, watchdog stay in charge). Python (`v2/ai/`, venv `v2/ai/.venv`): env, BC, DAgger, PPO, export, mission decider (BC). Judge: `node scripts/ai-judge.ts`. Local smoke: BC policy 3/3 on M1, same time as scripted. **Not done: the Colab run** (`v2/ai/colab/train.ipynb` untested on Colab; needs Drive and a `GITHUB_TOKEN` secret or `aegis/v2.zip`). Plan and rulings: `docs/superpowers/plans/2026-12-15-learned-driver.md`.
- 2026-12-13 V2 cinematic lighting, rear markers, terrain, camera and HUD pass. Sensor envelopes are opt-in through O → Hazard map. Duplicate state IDs fail fast.
- 2026-12-12 V2 HUNCH review. Judge → Scenarios adds POD and SEAL. M6 results and limitations in v2/docs/HUNCH_REVIEW.md.
- 2026-12-12 V2 Nose view and directional perception. See v2/README.md for assumed coverage, night operation, proximity returns and limitations.
- 2026-12-12 V2 rear Chase, camera transitions, route guidance and motion updates verified with a HAUL CARGO drive, mode cycling, orbit return and pause in Chrome.
- 2026-12-12 V2 distant terrain revised and checked in matching wide views on High and Low. Large rocks use a size cutoff beyond the normal draw radius.
- 2026-12-12 V2 rendering updated on `feat/v2-rebuild`. Reviewed Chrome captures of the new camera, radiator covers, lunar relief and Low wheel shading.
- 2026-12-10 (`feat/v2-rebuild`): V2 HUD now opens in a compact essential layer; `U` / `☰ HUD` cycles to full engineering and clean view. Essential telemetry/map remain on narrow screens, and Judge/Overlays are exclusive. V2 build passes; `v2` quick tests have one pre-existing generated-docs freshness failure (`docs/MODES.md`, `docs/TEST_MAP.md`) from unrelated mission edits. Root `npm run test:quick` passes 32/32.
- 2026-12-07 newest (`feat/v2-rebuild`): HUD power in/out chart; scout and M9 removed; CY button is now HAUL CARGO (hauls modules until the pack is at 25 %, then docks and charges). Goldens re-recorded; test:quick and test:long (17/17) pass, run from a copy of v2 off iCloud (iCloud makes tsc/git slow and evicts files).
- 2026-12-07 latest (`feat/v2-rebuild`): carried cargo now drawn; charge limit 80 %; self-aligning wireless dock coupler (8 s engage); dust shed over the dock (walls are obstacles; rover backs out 20 m before turning); dock charges only from 25 % up to 80 %. See CHANGES.md.
- 2026-12-07 later (`feat/v2-rebuild`): NASA design features in V2 (`docs/NASA_DESIGN_FEATURES.md`): radiator dust covers, wheel dust, dust shield, wax heat sink, cover drive fault with spring release, timed LRU swaps with field kit and dock depot, HUD radiator and maintenance blocks, render service kit (radiators, covers, LRU drawers). Every HUD button and key tested live; small fixes. Vite now ignores iCloud metadata-only file events (random page reloads). Goldens re-recorded (times unchanged).
- 2026-12-07 (`feat/v2-rebuild`): V2 slip limiter, VO crab compensation, clearance-aware A* with drivable arcs, obstacle guard, stuck marks, port lead-in, FULL ROUND button (mission CY, F key), pickup spreader redesign, overlays. Goldens re-recorded; quick parts + `test:long` 18/18 pass; render not checked by eye.
- 2026-12-05 night: three-way "8K game" graphics pass pushed (`69699c1`): terrain/rocks/sky (linear radiance, earthshine+bounce fill, micro-craters, clasts, micro-shadows, maturity map, true-size phased Earth), CAD rover/site materials and detail, shadowed dust, tread tracks, sun-aware env, CAS sharpening. Not yet seen in the live app; fps on the real scene unmeasured (user will check).
- 2026-12-05 later (branch `feat/v2-rebuild`): the sim now draws the team's CAD rover (`v2/public/models/aegis_vex.*`, from `cad/fusion/vex` via `90_export.py` + `v2/scripts/cad-to-model.ts`) on medium+ tiers; black-rectangle bug fixed (NaN/Inf through bloom); lighting honesty pass; cargo/dock/site fixes from two Opus reviews (see CHANGES.md). Goldens re-recorded; `test:quick` passes; `test:long` not run. Fusion doc AEGIS_VEX_1_1 was lost in a reboot (scripts rebuild it; never launch Fusion yourself). Visual check left to the user.
- 2026-12-05 overnight (branch `feat/v2-rebuild`, pushed to `a4ff522`): Fusion CAD redone as VEX + Pi 4 rover (complex rocker-bogie, wires, no LiDAR); V2 render model matches; max graphics tier (GTAO, bloom, massifs, dust, tracks, scanned textures); M11 container haul (deadlift, drop-off by the solar dock, return) + battery vault; sensing = one 4K nose camera + 3 range sensors; `docs/NASA_REVIEW.md` (17 things NASA would not do). `test:quick` passes, `test:long` 16/16.
- 2026-12-04 AEGIS-V2 rebuild in `v2/` on branch `feat/v2-rebuild` (phases 1-7 pushed; V1 untouched). Start: `cd v2 && npm install && npm run dev` (port 5174). See `v2/README.md`, `v2/DECISIONS.md`, `v2/docs/MIGRATION.md` (go for demos, V1 kept as fallback), `v2/docs/TEST_MAP.md`.
  - V2 tests: `test:quick` passes (typecheck, layer lint, fast tests); `test:long` 15/15 pass in 33 s (M6-M10, real 354 h night, 12 golden replays). Link codecs (TS/C++/Python) from `v2/protocol/protocol.yaml` match V1 wire format.
  - Not verified: 60 fps on a real M1 Air 8 GB (measured only on an M4: high tier ~1 ms CPU/frame); golden hashes on non-Apple CPUs.
  - V2 gaps vs V1: orbital map, telemetry stream, prototype viewer, SLAM map not ported.
  - `v2/node_modules` sits in iCloud, so the first `tsc` can take minutes (disk wait); moving it to a `.nosync` folder would fix that.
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
- Learned driver: run `v2/ai/colab/train.ipynb` on Colab (DAgger, PPO, export), then `node scripts/ai-judge.ts` on seeds 1000..1020 and replace `docs/ai/LEARNED_DRIVER_RESULTS.md`; raise level 0 to 1/2 once level 0 is at 100 %. Mission decider is BC only (PPO deferred).
- Check the revised V2 camera transitions, distant ridges and Low terrain shading on target hardware. Headless screenshots do not measure sustained frame rate.
- Dust shed has no thermal / dust effect in the sim (no ambient dust or shed radiative view modelled).
- Night survival decided (night park on the dock); run the long `fdir` and `power_dock` tests to confirm. Write a V5-battery power budget for the VEX build (PROTOTYPE_POWER_BUDGET is the old 12 V build). Compile `v5_drive` on a Brain.
- Not done: lift S-curve retune (kept the min-jerk curve), slip-nav (`NAV.slip`) stays off, belly-carry axial capture.
- Prototype: compile on a Brain (`make_pros_project.sh`), measure V5 motor for `v5_clamp.scad`, confirm track 0.554 m with the spin test, pick LiDAR model, check COBS on USB serial.
- Belly carry: strength is hand calculation only; sim still carries by ring clamps (pin capture enforced laterally/yaw only, axial open); team 3D model has no carriage/pad; Fusion doc unsaved.
- Run tests and commit the uncommitted work above in logical chunks.
- V2: measure fps on a real M1 Air; decide port-or-drop for the four V1 features above; merge `feat/v2-rebuild` via PR when ready.
- NASA review follow-ups (`docs/NASA_REVIEW.md`): empty rover stability margin is thin (M11 return capped at 2 m/s; 25 m hazard range tipped M6), no forward range sensor, single power dock, copilot commands without readback.
- iCloud + low disk (7 GB free): git index writes and Vite time out; commit with a temp `GIT_INDEX_FILE` in the scratchpad if it happens again.
- V2 review leftovers: terrain shader light units/contrast curve, earthshine-only fill, denser craters (golden change), M11 line-up to the drop, cargo row outside the ejecta ring (moving it tipped M6), persistent tracks, CAD lift screws as their own part.
- V2 nav: validate assumed lens and low sensor mounts on the prototype. The forward blind zone and cliff detection remain open. The lead-in is for ports only (cargo and dock line-ups rely on their 30 m axis runs). Slip limiter needs a free idler wheel: if both middle wheels lift or stall it is off.
- V2 maintenance: swaps need a detected fault, and most hub faults are only detected while driving. No crew/EVA time model or tool list; the render drawers are not checked by eye.
- Independent seal, carrier retention and sensor coverage measurements remain open. See v2/docs/trials/bench.csv.
- (add items here)

## Housekeeping
- Project skills trimmed on 2026-11-22; unused ones are in `.claude/skills-disabled/` (move back to re-enable).
- Vercel, Playwright and frontend-design plugins are off for this project.

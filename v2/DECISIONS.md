# AEGIS-V2 decisions

Open decisions from the rebuild brief, each with the choice made and one line on why. The goal is unchanged from V1; these are changes of approach.

## Tooling
- **Location `v2/` in the same repository, V1 untouched.** Side-by-side comparison and the migration go/no-go need both builds in one checkout.
- **TypeScript strict, run directly by Node's type stripping (no build step for tests).** One language for sim, tests and scripts; `erasableSyntaxOnly` keeps the source runnable as-is (no enums, no parameter properties).
- **`node:test` instead of a test framework.** Zero dependencies, built-in coverage, fast start; fast and slow suites are separate globs.
- **Vite 6, three 0.170, Rapier 0.14 (compat build).** Same libraries V1 proved on this hardware; the compat build embeds the WASM so Node tests and the worker load it the same way.
- **Layer lint is a small import parser, not ESLint.** The rule set is tiny (layer order, banned globals in sim code) and needs no plugin stack.

## Parameters and scale
- **Every value is a typed record `{value, unit, confidence, source, note}`; SI inside.** Docs, tooltips, the assumptions panel and the params hash are generated from the same records, so they cannot drift.
- **Froude scaling includes the gravity ratio.** The prototype runs in Earth gravity, so matching v^2/(gL) gives a speed ratio of 0.861, not V1's 1/sqrt(K) = 0.350; V1's factor is kept as `V1_SPEED_FACTOR` and shown in docs/SCALE.md.
- **Two profiles: full (Moon, 1:1) and proto (Earth, 1:8.16).** The bench rover is checked against the Froude-scaled full-scale run, not a separate model.
- **Belly-carry mechanism dimensions come from the prototype CAD scaled by `bcScale` = 21.771.** The CAD module print is 560 mm long, so its mechanism scale differs from K = 8.16 used for the vehicle; both are recorded and the strength check uses full-scale values.
- **Dock power parameters stay in prototype units (V1 convention) and scale by pack ratio 150 kWh / 128 Wh.** Keeps one set of numbers for the bench dock and the full-scale ledger.
- **`cycleLimit` 14,999 is assumed.** No source for the lift duty-cycle life; flagged in ASSUMPTIONS.md.
- **20 LRUs (V1 had overlapping IDs; renamed to unique 2-4 letter codes).** One fault table drives FDIR, the fault console and docs/FAULT_PROCEDURES.md.

## Simulation core
- **Fixed 120 Hz step, seeded RNG streams, no wall clock or `Math.random` in sim code.** Replays and golden hashes are exact; the lint and a test enforce it.
- **Rapier for the chassis, cargo, rocks and terrain patch; the rocker-bogie linkage is a massless quasi-static mechanism solved each step (3x3 Newton on differential + two bogie angles).** Real wheel masses are 1.8 % of the vehicle; a stiff multibody chain at that mass ratio was V1's main source of jitter, while the quasi-static linkage gives exact load sharing.
- **Wheel-soil: Bekker sinkage (n = 1 closed form) in series with the hoop tyre, compaction rolling resistance, Janosi-Hanamoto shear with a transient shear-displacement state per wheel, friction ellipse.** The transient state makes low-speed creep and breakaway behave, which the dock and pickup line-up depend on.
- **Local Rapier heightfield patch (95 m) recentred as the rover moves; rock colliders spawned within 40 m.** The full site is 2.56 km; a full-site collider would cost memory and build time on 8 GB laptops for no gain.
- **Cargo on the ground is a fixed body; on capture its collider is merged into the chassis and the mass properties updated.** Avoids a 15 t body resting on a joint, the pin capture is a discrete event that replays exactly.
- **Wheel spin and the motor PI run in 4 substeps per tick with an implicit update.** Wheel spin is the stiffest state; substeps keep it stable without raising the world rate.
- **Wheel contact: one deepest contact per wheel against the analytic ground (15 rim samples, finite-difference normal) or a rock sphere, whichever is deeper.** Wheels see every rock; Rapier colliders exist only for rocks more than 0.6 m proud, which only the chassis and cargo can touch.
- **Wheel forces go into Rapier as forces at the contact points, cleared each tick with `resetForces` and `resetTorques`.** `addForceAtPoint` also adds a torque that `resetForces` leaves in place; missing that made the roll mode diverge.
- **Belly-carry load transfer is a spring (liftK 2e6 N/m) between the carriage and the pinned module; the module merges into the chassis when it carries its full weight.** The weight moves onto the wheels over about 12 mm of travel, so wheel loads, sinkage and the lift force stay continuous through pickup and set-down.
- **Brake hold latches.** It engages on a brake command or once the setpoints are zero and the rover is slow (an E-stop ramps to zero first) and releases only on a new speed command, so the chassis pitch rebound after a stop cannot release it.
- **The rover spawns on the plane through the ground under its four corner wheels.** No wheel starts buried on a slope.
- **Ground rays carry a 1e-6 tilt.** Exactly vertical rays miss about 1 in 9 heightfield hits in Rapier 0.14.

## Systems (power, thermal, comms, FDIR, dock, arm, scout)
- **Faults act at once; detection comes after the mode's detection time, counted only while its symptom can show.** A seized wheel drags before anyone knows; a dead hub controller is found only when torque is commanded. Faults reach the physics and the subsystems only through one Effects record, so the injected fault and its detection read the same everywhere.
- **Energy ledger: stored0 + in − out − loss − clamp = stored, closed in tests for the rover pack and the dock bank.** A negative clamp is demand the empty pack could not serve; shedding loads at depletion is the executive's job.
- **Survival below 6 % SOC holds until 30 %; the night plan chooses continue, return to dock, or stranded survival** from the energy left against the 354 h night.
- **Power dock in prototype units scaled by the pack ratio (1171.875).** One source of truth with the VEX dock power budget.
- **Heartbeat watchdog counts from the last heartbeat slot, not a next-due timer.** It stays exact when parked periods run as 60 s macro-steps with the physics frozen.
- **Arm links 2.2 m each `[ASSUMED]`.** V1's 200 mm × K = 1.63 m cannot reach an ACM at the grasp standoff from the deck.
- **A held ACM has no collider while on the arm or deck; it is a point mass with its box inertia on the chassis.** The rover still feels its mass and centre of gravity, and the contact solver never fights the arm.
- **Scout is kinematic (24 kg, no Rapier body).** Its job is mapping hazards ahead of the rover; rigid-body fidelity would cost CPU on low-end laptops for no requirement.
- **Hub cooling failure is a radiator stuck at low emittance.** The hub runs hotter and the thermal derate cuts its torque, rather than a scripted torque cut.

## Executive and modes
- **One explicit hierarchical state machine for missions; every state has preconditions, a timeout and an exit-to-safe.** V1's generator executive hid state; the transition log now makes every refusal and abort explainable.
- **One mode lattice for operator, autonomy, E-stop, comms loss, survival and night park.** A single priority order decides who owns the wheels; docs/MODES.md is generated from it.
- **Single command bus returning `{accepted, reason}`.** Every UI button and keyboard key goes through it, so refusal reasons are uniform and testable.
- **Hard E-stop bypasses the comms queue.** It is a dedicated link in the real design; a delayed queue would make it a request, not a stop.

## Rendering and performance
- **Sim in a Web Worker; pose shared through a double-buffered SharedArrayBuffer (postMessage fallback when the page is not cross-origin isolated).** The render thread never waits for physics; Vite serves COOP/COEP so the SAB path is the default.
- **Quality ladder cuts features, never pixel density.** Text and edges stay sharp on Retina laptops; the governor drops shadows resolution, terrain LOD distance, rock density, dust and post effects first, with hysteresis so it does not flap.
- **Default tier on Apple M1 / 8 GB is High.** Baseline set by the user; the governor steps down only if the frame time stays above budget.
- **CDLOD terrain from one heightmap texture, Lunar-Lambert shading, instanced rocks.** One draw call per LOD level and one per rock class keeps the draw count under 100.
- **No per-frame allocation in the render loop or sim step.** Garbage collection pauses are the main cause of hitches on low-memory machines; a test watches heap growth over 10 s of sim.

## AI copilot
- **Optional; the API key is entered by the user at run time and kept only in the browser's session storage.** The key is never in the repository or the build.
- **Proposals, not actions.** The copilot can only call `propose_command`; each proposal is a card the operator sends or dismisses, and a sent proposal goes through the normal command bus (delay, preconditions, refusal reasons). Fault injection and manual drive are not in its tool schema.
- **SDK loaded on first use** (dynamic import), so the copilot adds nothing to start-up for users who never open it.

## Executive and missions (phase 4)
- **Arcs, never pivots.** Pivoting a 5-20 t skid-steer in regolith stalls (lateral scrub beats the drive moment at wheelbase/track 1.02); the planner fillets corners at 6 m empty / 18 m loaded and the yaw loop never asks for a tighter arc.
- **Three habitat ports, collar at the end of the vestibule.** Each module has its own port; the collar stands 2.4 m proud of the face so a module corner cannot touch the wall before the bellows.
- **Fiducials for the last metres, map and dead reckoning elsewhere.** Cargo, port and dock carry fiducials; LiDAR scan-match corrects drift between targets but is paused while a fiducial track is fresh (two corrections fought each other).
- **Missions are data.** A mission is a task list; targets are named (next cargo, free port, dock) and resolved when the task starts, so a program snapshot is plain JSON and replays are exact.
- **Operator commands go through the link.** 2.6 s delay and a re-check of the preconditions on arrival; the E-stop has its own radio and latches within its latency.
- **Macro-steps only when nothing can happen.** 60 s steps with the physics frozen, only asleep on the dock (or stranded), standing, with no command in flight; the choice depends on sim state only, so replay and warp agree. A test compares macro and fine steps.
- **Real sun by default, demo sun for the judge.** The real 708 h day/night is the default; the 900 s demo cycle shows a night in minutes.
- **Stability first in the speed governor.** Slow before small rocks, low-passed tip margin, and never command more than 0.4 m/s below ground speed: each came from a capsize or airtime seen in 1/6 g with the high loaded CG.
- **Berth by the module tip.** The capture window is at the tip, 3-6 m ahead of the rover centre, so the berth controller steers the tip point onto the port axis; centre-point pursuit let the yaw swing the tip by a decimetre.

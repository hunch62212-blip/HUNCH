# AEGIS-V2 · HUNCH external cargo review

[2026–27 LLASO-P2-XPORT brief](https://nasahunch.com/projects/sft-2026-27-llaso-project-2-external-cargo-transport-robot-rocket-to-supply-building--o2mwe895htv0toqte8c09fas)

The brief accepts a high-fidelity CAD or simulation demonstration. Mission 6 is the operational benchmark. The remaining missions are extensions. The numbers below come from the simulator. No physical performance or NASA approval is implied.

## Live demonstration

Open **Judge → Scenarios**, set seed 1 and select the real Sun. Each selection starts a new world. Export the current mission under **Judge → Report** before restarting. The mission table in each export covers the latest command. The energy tab covers the entire session.

| HUNCH mission | What to show | Evidence and limits |
|---|---|---|
| 1 · Mobility | M1 and manual controls | Demonstrate stop, turn and reverse separately from autonomous staging. |
| 2 · Approach | M2 | The manifest supplies the target. Fiducials help final alignment. Object recognition from pixels remains open. |
| 3 · Secure one pod | POD | A 4 × 2 ft pod sits on a standardized carrier. The estimated 110 kg pod and 1,940 kg carrier share one rigid body. Simulated pins engage the carrier. Strap strength and sliding need bench tests. |
| 4–5 · Transport and placement | Continue POD through M4 and M5 | The test checks retention every transit tick, then handoff at port 1. |
| 6 · Logistics | M6 | Automatic pickup, travel, capture, return for the next load, then parking. See measurements below. |
| 7 · Autonomous 2 km route | M6 loaded legs | The site has a 2 km pad-to-habitat separation and a surveyed corridor excluding large craters. DR (internal M7) is a supplementary dead-reckoning loop. Cliff sensing and unrestricted routing remain open. |
| 8 · Three interfaces | M6 | The cylinder, rectangular container and pod rack share a spine interface. M8 alone tests the box. |
| 9 · Cooperation | Outside V2 | The older scout is absent in this build. No cooperation claim. |
| 10 · Unexpected fault | SEAL or Judge → Faults | SEAL is scripted. For a blind trial have the reviewer choose a fault during travel and inspect the timeline. |
| 11 · AI dispatch | Outside V2 | DROP (internal M11) is a container placement demo. M6 uses manifest order. Neither demonstrates dynamic fleet scheduling. |
| 12 · Original capability | NP, RTD and dock charging | Use the real-night automated test for endurance. The short demo sun only illustrates the sequence. |

## Three autonomous M6 trials

Run `node scripts/judge-run.ts 1` from v2, then repeat with 2 and 3. The runner checks completion within 14,999 s, three handoffs, final parking within 0.10 m and each capture against the model limits. Trials use a local start command, an unchanged vehicle configuration and independently seeded terrain and sensor noise. These are regression samples, too few to estimate reliability.

| Seed and raw report | Time (s) | Horizontal path (m) | Load energy (kWh) | Worst absolute lateral offset (mm) | Peak at successful contact (N) | Loads |
|---|---:|---:|---:|---:|---:|---:|
| [1](trials/m6-1.json) | 12,983.5 | 9,951.8 | 13.517 | 40.35 | 2,143 | 3/3 |
| [2](trials/m6-2.json) | 12,926.3 | 9,911.8 | 13.491 | 24.47 | 2,139 | 3/3 |
| [3](trials/m6-3.json) | 12,871.8 | 9,913.6 | 13.476 | 15.78 | 2,281 | 3/3 |

Path sums horizontal motion including returns. Energy sums electrical loads before regeneration, excluding pack losses. Peak force covers the successful contact. Capture limits are 50 mm lateral and vertical, 2° yaw and 3 kN. These are design targets. Final power-dock offset is a separate measurement. Per-load port numbers start at 1, while the legacy berthPort field counts from 0.

## Seal challenge

The model places a sacrificial outer wiper in front of an inner pressure seal. During the isolated 30 s hold, pressure loss is 1 − exp(−kt), with k = 0.00001 + 0.01 × incoming contamination × (1 − 0.9) per second. Nominal 10% contamination yields about 0.329% loss. A fully contaminated collar crosses the assumed 0.5% limit before the hold ends. The hatch stays locked, the rover retains the module and the executive enters safe mode. Restart with a nominal scenario to clear the failed collar. This is a simplified decay model with assumed constants. A dust-exclusion experiment is still needed.

## Independent validation still needed

Use [the blank trial log](trials/bench.csv). Save original measurements and video with the run IDs. Record failures as well as successes. Freeze predictions before testing.

1. **Seal** — compare a clean control and a contaminated mock coupling with a supervised, approved regolith substitute. Record dust transfer across the inner surface and the measured hold trace separately. Check whether the predicted pass and fail cases agree with observations.
2. **Cargo** — record a loaded pickup, stop, turn and placement with an independent scale in view. Measure carrier movement and placement errors. Report the actual wheel radius and track from [SCALE](SCALE.md). The prototype geometry differs from ideal scaling.
3. **Perception** — measure the nearest visible ground point and the distance at which a known target is detected for each lighting condition. Include misses. Compare with the modeled cone and the three proximity beams. Use separate trials to verify any calibration changes.

Keep the proposed camera layout separate from the older Pi LiDAR configuration. Host tests exercise software interfaces. They cannot establish loaded stopping behavior, actual camera coverage or physical seal performance.

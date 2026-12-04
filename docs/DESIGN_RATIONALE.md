# AEGIS-V1 design rationale (judge questions, answered)

One page per hard question a reviewer will ask. Every number points to its source. Values tagged `[ASSUMED]` in
`src/sim/config.js` have no outside source yet. Test names are `tests/run-all.mjs` entries; requirement mapping is
`docs/REQUIREMENTS.md`.

## 1. What is it, and what does the prototype prove?

* Full scale: 6-wheel rocker-bogie skid steer, 5000 kg, carries a 12.192 m x 3.0 m cargo module (14,940 kg) under its belly
  to a habitat dock (`src/sim/config.js` `ROVER`, `CARGO_TYPES`).
* Prototype: VEX V5 build at 1:8.16 (K = 8.16), 4 driven outer wheels, 2 idlers, track 0.554 m, 4 in wheels
  (`cad/fusion/vex/vex_lib.py`, `firmware/v5_drive/include/drive_core.h`).
* **The prototype proves:** the drive and safety logic (250 ms heartbeat watchdog, latched E-stop, CRC16 framing, obstacle
  governor), skid-steer kinematics, the rocker-bogie geometry and the belly-carry mechanism's fit and motion.
* **It does not prove:** full-scale mass, traction or strength. Earth gravity and a 1:8.16 model do not scale those, so
  they are carried by the simulator and hand calculations (sections 3 and 4). Speeds are matched by Froude number
  (v x sqrt(K)), so motion looks and times right at both scales (`src/sim/dynamics.js`).

## 2. Why is the rover lighter than its cargo?

* Sprung 4100 kg + 6 x 150 kg unsprung = 5000 kg (`config.js` ~L70-72). Cargo up to 14,940 kg.
* The module is lifted from below, centred between the wheel stations, so the loaded CG stays low and inside the
  wheelbase. Loaded tip margin must be at least 25 deg, and the pickup tests check it (`pickup_gt_*`, `m3`).
* Low mass means less energy per km and less landed mass, which is the dominant lunar cost driver.

## 3. Why only 4 of 6 wheels driven, and how is slip handled?

* Driven: FL, FR, RL, RR. The middle pair are idlers that carry load and keep the rocker-bogie's ground contact
  (`config.js` L76).
* Traction limit: mu = 0.79 (tan 35 deg plus a cohesion share), so a_max = 0.79 x 4/6 x 1.62 = 0.85 m/s^2. Braking
  is capped there (`config.js` L77-80).
* Torque: the old 6-motor budget is kept on 4 motors: 8400 N.m peak per hub, 13,500 N.m brake (`config.js` ~L134).
* Why: two fewer drive motors and harnesses means less mass, heat and failure points. On obstacles the front wheels pull
  and the rear wheels push the rocker-bogie over; the middle idler follows. A seized idler cannot stall the drive.
* Slip: torque-based slip estimate in odometry (`sensors.js` `slipFromTorque`, test `odo`: within 5 % at 0.5 to 2.9 m/s).
  Slip-adaptive navigation (`NAV.slip`) exists but is off by default until it is re-measured on the 4-driven layout.

## 4. Is the belly carry strong enough?

* Prototype hand calculation (`docs/changes/BELLY_CARRY.md`): 2 kg module, safety factor 2, 39.2 N design load. Pin
  shear 0.39 MPa against about 119 MPa allowable. T8x2 lead screws are self-locking (lead angle 5.2 deg, friction angle
  8.8 deg), so the load holds with the power off.
* Open: no FEA and no load test yet; fatigue, plate and belt loads not checked. Proposed next step: a bench pull test at 2x load.
* Sim: the sim still holds cargo with the ring clamps, and the belly-carry geometry is data only. Pin capture is enforced
  sideways and in yaw, not yet front to back.

## 5. Power and the lunar night

* Pack 150 kWh, 400 V, 4 strings of 37.5 kWh with their own contactors (`config.js` L167, `docs/POWER_BUDGET.md`).
* Charging: 20 kW at the habitat dock. A 12 m^2 keep-alive array on a 6.5 m mast gives about 4.8 kW in sun (tested in `fdir`).
* Survival mode below 6 % state of charge: drive, LiDAR and camera off, heaters at survival set points, beacon on.
* **Night (decided 2026-12-03):** every night is spent in night park on the dock. The dock charges its bank from its own arrays by
  day and carries the rover's survival load at night, so the rover starts each day full. An idle rover returns on its own before
  sunset. The dock bank carries a worst-case 232 W rover load for 382 h from its 50 % reserve (night is 354 h).
* Contingency, stranded away from the dock: about 155 W survival load, 36 % of the pack for a 354 h night (45 % with hub
  heaters), checked at <= 50 % by the long `fdir` test.

## 6. Communications

* Local link: rover mast 5 m to a habitat antenna 10 m above terrain. Earth link: 2.6 s one way modelled (1.3 s light
  time plus relay and ground latency `[ASSUMED]`) (`src/sim/lunarParams.js` `COMMS`).
* Line of sight is checked against the terrain every second. When it is lost, the rover keeps running its onboard
  mission and queues operator commands, but crew mission starts still go through (`commsLink.js`, test `los_mission`).
  The hard-wired E-stop is independent of the data link.
* Not modelled: link budget and a relay network.

## 7. Dust, thermal, radiation

* Electrodynamic dust shields on LiDAR, camera and window optics; wheel fenders; woven steel hoop tyres (no rubber or air).
* Radiator louvers, A/B thermostatic heater controllers and survival set points (`docs/THERMAL_BRAIN.md`).
* Excluded parts and why: brushed motors (wear and arcing in vacuum), fans (no air), PETG (softens above 80 C)
  (`docs/SPACE_SURVIVAL_PARTS.md`).
* Not modelled: radiation dose and shielding, micrometeoroids.

## 8. Maintenance and crew

* 20 line-replaceable units with bay, mass, tools and steps (`src/sim/health.js` `LRUS`; generated card set
  `docs/FAULT_PROCEDURES.md`). Field kit: spare motor controller, resolver, harness, load cell, E-stop harness.
  Heavy units (wheel end 290 kg, battery drawer 540 kg) are swapped at the dock.
* One EVA tool (7/16 in hex driver) for field swaps (`docs/SURVIVABILITY.md`).
* Open: glove-access clearances are not yet dimensioned in CAD.

## 9. Known gaps (said plainly)

* No cost estimate yet.
* Prototype firmware is host-tested but not yet run on a powered Brain.
* `docs/PROTOTYPE_POWER_BUDGET.md` was written for the earlier 12 V gearmotor build. The VEX V5 build runs on the V5
  battery and needs its own budget.
* Belly-carry strength test (section 4) is open.

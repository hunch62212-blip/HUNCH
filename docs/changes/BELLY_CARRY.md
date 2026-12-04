# Belly carry (Fusion AEGIS_PROTO_v1_9), 2026-11-23

User request: remove the arms; undercarriage belly carry with a male part on the rover and a female socket on the cargo module; passive click-together; works with the 40-ft module and a 20-ft module; whole prototype in a 24-in (610 mm) cube; module lies on the ground with no legs; pick what is durable.

## Design (all prototype mm, sim frame +X fwd, +Y up, +Z starboard)
- Chassis: open-belly tunnel (tub floor, arm towers, ear tabs, deck hatch, deck pins, ACM removed). Battery and electronics sit on the deck top (y 221.2). Charging receiver moved to the rear deck edge (`87_charge_contacts.py`).
- Lift: carriage plate 300 x 170 x 5 on 4 T8x2 single-start lead screws (x +-55, z +-78; self-locking, no power to hold), one N20 gearmotor + GT2 belt keeps the four corners in step. Stroke 40.4 mm (underside 151.8 lowered, 192.2 lifted).
- Connector (revised after the strength check): 2 plain 8 mm 316 stainless pins (lead-in tip, one 45 deg V-groove) at x +-100 on the plate; 2 female sockets (8.4 mm bore, lead-in cone) in a 240 x 64 x 10 spine pad, each with 3 radial M4 spring plungers (hardened ball, ~15-20 N). The balls click into the groove: hold ~60 N (3x the 2 kg Earth weight x2 safety), tunable by plunger choice. Release is passive: set the module on the ground, keep raising the carriage, the pins pull out above ~60 N. Parts are standard and replaceable.
  The first design (12 mm mushroom head + spring-steel jaw ring) was dropped: the finger/ring bending stress for a 1.4 mm radial interference came out around 13 GPa (above any spring steel).
- Modules at 1:21.77: 40-ft cylinder 560 x 137.8 dia (`85_cargo40.py`), 20-ft box 280 x 112 x 119 (`86_cargo20.py`), same pad so one carriage fits both. Two anti-roll runners hold 4 mm ground clearance.
- Verify: `99_verify.py` PASS (cube 610, tunnel clearance, pad seating). `cam_x` moved from 270.4 to 266 mm [ASSUMED] so lenses stay in the cube.

## Strength / force check (hand calculation, 2 kg module, Earth 9.81 m/s^2, safety factor 2; all [ASSUMED] inputs, not tested)
- Load 19.6 N, design 39.2 N. Pin shear (2 x d8, 316 SS ~119 MPa allowable): 0.39 MPa. Pin bending with 0.3 g lateral at a 22 mm lever: 2.6 MPa. Large margins.
- Lead screws T8x2 single start, mu 0.15: lead angle 5.2 deg < friction angle 8.8 deg, so self-locking. Raising 39 N needs ~43 mN*m total shaft torque; popping the pins out at 60 N needs ~90 mN*m (about 1 kg*cm) -> an N20 gearmotor rated >= 2 kg*cm at ~60 rpm; 40.4 mm stroke = 20 turns = about 20 s.
- Not calculated: plunger spring rate/fatigue, plate deflection, belt tension, thermal effects. Printed or machined parts still need a physical test.

## CAD interference (Fusion analyzeInterference, run in two small sets)
- Pins vs shell vs plate: 0 interferences. Screws, nuts, bearings, pulleys, belt, motor, battery tray, electronics trays, deck, tub walls, plate: 0 interferences (the belt was moved 1.6 mm outboard to clear the pulleys; the pin collar was removed because it overlapped the pad).

## Sim changes
- `BELLY_CARRY` in `config.js` holds the pin lead-in capture window (0.081 m, yaw 0.037 rad at full scale, from the CAD cone). `Rover.grappleCheck` now enforces the lateral and yaw values. The axial value is NOT enforced: with 0.081 m the autonomous pickups failed (they stop 0.10 m off axially), so the old 0.15 m limit stays [OPEN: autonomy needs better axial stopping, or the pin cone a wider lead-in]. Hold/release logic is unchanged (the ring-clamp state machine stands in for the pin latch, release still needs the module supported on the ground).
- Arm / ACM: code kept, HUD section hidden, `acm_soil`, `arm`, `arm_pickup` moved to the long test set.
- Rocker-bogie render: rockers anodized blue, bogies orange, pivots gold (`public/team/js/fusion_rover.js`).

## Not done / not proven
- Plunger force and fatigue, plate and belt loads: not tested on hardware.
- The sim still lifts with ring clamps and ride-height rise; the lead-screw carriage motion and pin/plunger forces are not simulated. The team 3D rover model (`public/team/js/fusion_rover.js`) still has the old tub and no carriage or pad; only the link colours changed.
- Old arm scripts are archived in `cad/fusion/legacy_arm/`.

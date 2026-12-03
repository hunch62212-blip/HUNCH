# VEX hardware plan (Pi 4 + V5 Brain + EXP Brain)

Rev A, 2026-12-02. Prototype rover only; the simulator is unchanged. Tags: `[ASSUMED]` has no source, `[VERIFY]` means check against the datasheet or a bench measurement before relying on it.

Assumption: "big brain" = VEX V5 Brain, "small brain" = VEX EXP Brain. If the small one is an IQ brain, its devices are not compatible with V5/EXP; use it only as a display or spare.

## 1. Architecture

```
Operator PC / sim (digital twin)
        | Wi-Fi
   Raspberry Pi 4  --USB--> V5 Brain  (drive + safety)
   (ROS2, vision, LiDAR)  \-USB--> EXP Brain (arm + cargo)
                          V5 Controller --radio--> V5 Brain (manual override / E-stop)
```

- The Pi never drives motors. It sends velocity and arm commands plus a heartbeat.
- Each Brain runs its own 250 ms heartbeat watchdog and stops its own actuators on timeout.
- Wire format: see `docs/VEX_PACKET_SPEC.md`; Pi-side codec in `firmware/pi_link/vexlink.py`.; V5 Brain firmware in `firmware/v5_drive/`, EXP Brain firmware in `firmware/exp_arm/`, shared link code in `firmware/vex_common/`.

## 2. Assignments

| Part | Job |
|---|---|
| Raspberry Pi 4 | ROS2, nav and planning, 2x YDLIDAR, OV5647 + USB camera, AprilTag cargo detection, logging, operator link, heartbeat source |
| V5 Brain | Replaces the ESP32-S3 and 2x MDD10A. Drives FL/FR/RL/RR, runs the watchdog, stall and thermal guards, tilt-margin check, shows fault codes on its screen |
| EXP Brain | Arm and cargo node: shoulders, elbows, wrists, joint angle sensors, hook/latch/deck switches, own watchdog |
| V5 11W smart motors | Drive (200 rpm cartridge) and arm shoulders/elbows. Slope load is about 0.6 N·m per drive motor (`PROTOTYPE_POWER_BUDGET.md`); stall torque and continuous rating [VERIFY] |
| 5.5W motors | Wrists and small mechanisms |
| Inertial sensor | Pitch/roll for tilt margin; cross-checked against the BNO085 on the Pi (disagreement raises a fault) |
| Rotation sensors | Absolute arm joint angles |
| Bumper/limit switches | Replace the 7 roller microswitches: hook seated x2, latch closed x2, deck latch, ACM seated x2 |
| Distance sensors | Dock approach, rear proximity, downward cliff detector |
| Optical sensor | Cargo present on deck |
| Vision sensor | Independent colour-marker dock cue, backup to the Pi AprilTag |
| GPS sensor | SLAM ground truth only, with the VEX field code strip on a wall; does not work outdoors |
| V5 Controller | Manual drive and a physical E-stop if the Pi dies |
| VEX structure and gears | Prototype rocker-bogie and arm links from C-channel and shafts. Pick the closest wheel size so K = 8.16 holds. Arm joints use about 7:1 or more reduction so they hold under load |
| Pneumatics (optional) | Hook and deck latches; skip unless you want to avoid servos |
| V5 batteries | VEX side only; hot-swap two |

## 3. Power

- Do not wire the 15 Ah LiFePO4 pack into a V5 Brain; VEX supports only its own battery connector. VEX side runs from V5 batteries.
- Pi, LiDARs and fan stay on the 5.1 V buck from the LiFePO4 pack.
- The only link between the two sides is USB data. Add a USB isolator if ground noise shows up.
- V5 battery runtime is much shorter than the 3.4 h in `PROTOTYPE_POWER_BUDGET.md`; measure it [VERIFY].

## 4. Bill of materials changes

Drop: ESP32-S3, 2x MDD10A, 4x Pololu 37D, 4x DS5160 servos, 3x INA226 (smart motors report current, voltage and temperature). Saves roughly $400. Cost: V5 motors are heavier than servos; re-check the 8.30 kg curb mass in `ARM_CARGO_BUILD_PLAN.md` §3.1 [VERIFY].

## 5. Order of work

1. Drive on the V5 Brain: 4 motors, inertial sensor, watchdog, Pi sending commands.
2. Hardware-in-the-loop: connect the AEGIS-V1 sim to the V5 Brain; the same command must give the same motion in sim and on the bench.
3. Arm on the EXP Brain: joint control, tip-ratio refusal (0.75 limit), switches, then a 1.0 kg pick-and-place.
4. Pi sensing: LiDAR, AprilTag, vision backup, inertial cross-check.
5. FDIR tests against `health.js`: drop the heartbeat, stall a wheel, trip a switch, E-stop from the controller.

## 6. Cradle lift (under-body carry), DRAFT

Draft, not reviewed. The sim carries the 40-ft module, 20-ft box and pods under the body: the rover drives under the cargo, a lift raises it (kneel -40 mm, carry +50 mm, max +60 mm at full scale, `src/sim/config.js:124-125`), and two ring clamps close. The arm path above only handles the small ACM. Nothing above covers the lift, so this section adds it. All values are `[ASSUMED]` or `[VERIFY]` until bench-tested.

| Part | Brain | Job |
|---|---|---|
| Lift motor(s), V5 11W with a lead-screw or rack stage | V5 Brain | Raise and lower the cradle. Sits with drive because lifting moves the CG and the tilt check lives there. Port count and torque [VERIFY] |
| Rotation sensor on the lift | V5 Brain | Absolute lift height; zero at kneel. Also detects motor and sensor disagreement like the arm joints |
| Clamp actuators (servo or pneumatic) | EXP Brain | Close and open the two ring clamps. Interlock: never open while lifted above kneel [ASSUMED] |
| Clamp-seated switches x2 | EXP Brain | One per ring clamp, so a single failed side can be identified (unlike the series arm switches) |
| Cargo-present optical sensor (under body) | EXP Brain | Cargo is inside the cradle |
| Distance sensors, front and rear under body | V5 Brain | Stop-under position; the sim stops about 3 cm under the cargo |
| Lift end-stop switches x2 (kneel, max) | V5 Brain | Hard limits independent of the rotation sensor |

Sequence, run by the Pi: align under cargo, stop at the cradle sensors, lift stroke 1, lift stroke 2, close clamps, confirm both seated, send cargo context (mass, clamped), drive. Release is the reverse: stop, lower to kneel, open clamps, drive out.

Rules for the Brains:
- Drive is refused while the lift is moving, and the lift is refused while the wheels move.
- Lift above kneel is refused unless both clamps are seated or no cargo is present.
- Clamps cannot open above kneel.
- The tilt and tip checks use the cargo mass and clamped flag from the Pi, not a fixed payload. Without a fresh cargo context, assume the heaviest rating.
- Same 250 ms watchdog: on timeout the lift holds position and clamps stay closed.

Open: lift motor count and torque for the prototype payload, scale of the prototype cargo (the 8.30 kg curb mass in section 4 vs 5,000 kg in `config.js`), and whether the lift needs a brake or a self-locking screw to hold with power off.

## 7. Drive pods with V5 motors (custom printed rocker-bogie), DRAFT

Draft, not reviewed. Replaces the Pololu 37D pods in `cad/fusion/20_drive_pods.py` and `25_wheels.py`. Layout is unchanged: 6 wheels, 4 driven (FL, FR, RL, RR), 2 passive idlers (ML, MR), rocker pivot `rb_P`, bogie pivot `rb_B`, differential at the body. Tags: `[VERIFY]` means confirm against the VEX drawing or a bench test before printing.

Motor facts (VEX knowledge base and store listing): V5 Smart Motor 11W, about 57.3 x 71.6 x 33.0 mm, about 155 g, stall torque 2.1 N·m with the 100 rpm cartridge, motor can hold full speed up to about 35% of stall torque, two #8-32 threaded inserts on a side, shaft socket with a crescent window. The shaft socket accepts 1/8" drive shafts and 1/4" high-strength shafts; internal ratios are 6:1, 18:1 and 36:1 (36:1 is the 100 rpm cartridge, 18:1 the 200 rpm, 6:1 the 600 rpm). Not stated on those pages: output position on the body, full hole pattern and which faces carry the inserts (the inserts can be flipped flush), stall torque for the 200 and 600 rpm cartridges. The VEX store page returned 403, so get the official CAD or drawing from VEX before printing the mount.

| Item | Spec |
|---|---|
| Motor | 4x V5 11W, one per driven wheel, direct drive. Left and right motors reversed in firmware so forward is positive |
| Cartridge | See the torque check below; start with 100 rpm (red) |
| Mount | Printed ASA clamp: rectangular pocket (motor body + 2 x `clr_slip`), pinch slit with an M3 insert and clearance bolt, flange arm with 2 x M4 heat-set inserts into the link bar (same interface as today). Does not depend on the motor's own screw holes |
| Wheel hub | Printed or VEX metal hub with a socket matching the motor output, locked with a shaft collar or set screw. Socket size and clearance [VERIFY]; do not print until the VEX drawing is checked |
| Idlers | Unchanged: fixed 8 mm axle in the boss, hub on two 608 bearings |
| Cables | V5 smart cable per motor, daisy-chained to the V5 Brain; service loop and strain relief at the rocker and bogie pivots |
| Material | ASA or PA-CF for the clamp (motor runs warm; PETG creeps above about 70 C) |

Torque check (derived, [VERIFY] on a bench): `PROTOTYPE_POWER_BUDGET.md` gives about 0.6 N·m per drive motor on the slope.
- 100 rpm cartridge: 35% of 2.1 N·m is about 0.74 N·m continuous, above 0.6. No-load speed is 100 rpm x wheel radius 63.9 mm, about 0.67 m/s, below the 0.8 m/s `VX_MAX`, so it limits top speed.
- 200 rpm cartridge: stall torque is about half (roughly 1.05 N·m, scaled from the 100 rpm figure), so 35% is about 0.37 N·m, below 0.6. It would run hot on slopes unless a reduction is added.
- So use 100 rpm, or 200 rpm with a 2:1 reduction, and lower the speed limit if needed.

Mass: four V5 motors are about 0.62 kg by VEX's figure. The earlier note that V5 motors are heavier than the Pololu 37D is not confirmed; recheck against the real 37D mass.

CAD changes needed (not done yet, see `cad/fusion/params.csv`): replace `BUY_MOTOR_37D` and the clamp ring with a V5 stand-in body and rectangular clamp, change the driven-wheel hub and disc bore, and import the official VEX motor model so the output position is exact.

## 8. Open items

- Exact V5/EXP motor torque and thermal limits (`[VERIFY]`).
- Whether V5 serial throughput and latency meet the control rate (target 50 Hz commands).
- Arm joint holding torque with motors back-driven at rest.
- Mass budget with V5 motors.

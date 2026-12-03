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

## 7. Open items

- Exact V5/EXP motor torque and thermal limits (`[VERIFY]`).
- Whether V5 serial throughput and latency meet the control rate (target 50 Hz commands).
- Arm joint holding torque with motors back-driven at rest.
- Mass budget with V5 motors.

# exp_arm: EXP Brain arm and cargo node

Firmware for the small (EXP) Brain. See `docs/VEX_HARDWARE_PLAN.md`, `docs/VEX_PACKET_SPEC.md` and `docs/ARM_CARGO_BUILD_PLAN.md` (geometry, tip rule).

- `include/arm_core.h`: 250 ms watchdog, E-stop latch, joint limits, 30 deg/s slew, interlocks, latch logic, status frame. No PROS includes. Host-tested.
- `../vex_common/link.h`: CRC16, frame parser and helpers shared with `v5_drive`.
- `src/main.cpp`: PROS 4 glue (6 motors, 3 rotation sensors, 2 latch outputs, 4 switch inputs, controller buttons, serial task). **Not compiled or run on a Brain yet.**
- `./run_tests.sh`: builds and runs the host tests with clang++.

## Behaviour
- Starts stopped. A valid heartbeat followed by an arm-angle frame starts motion.
- Both arms get the same joint angles; wire value = (degrees + 180) x 10.
- The arm holds position (brake hold) and both latches stay closed on watchdog timeout, E-stop, any interlock, or sensor disagreement. After a timeout it does not chase the old target.
- Motion is refused when: wheels are moving, tilt margin < 8 deg, the Pi's context frame (0x04) is older than 500 ms, a joint is out of limits, the joint sensor and motor encoder disagree by more than 5 deg for 200 ms (latched), or the next step raises the tip ratio above 0.75 (retracting is allowed).
- Hook gate cannot open while the hook is seated and the ACM is not on the deck (carrying in the air). Neither latch opens while wheels move.

## To run on hardware
1. `pros conduct new-project`, copy `include/arm_core.h`, `../vex_common/link.h` and `src/main.cpp`, then `pros make` and `pros upload`.
2. Calibrate `SENSOR_ZERO_DEG` and `SENSOR_DIR`, check ports, gear ratios, solenoid polarity and which direction the mirrored motors run.
3. Run `firmware/pi_link/vexlink.py` against the Brain (arm, context, latch, heartbeat frames) and the bench tests in the spec §5.

## Open items
- `[ASSUMED]` geometry (L1 = L2 = 200 mm, shoulder x 150 mm), joint limits, 1.0 kg payload, ratios 7:7:5, ports. Tip check uses a fixed payload (`setPayloadKg`); it does not yet know whether cargo is hooked.
- ADI budget: switches are wired in series per pair (hook seated x2, latch closed x2, ACM seated x2), so one bit cannot say which side failed.
- Holding torque at rest with motors in brake-hold: unmeasured (`[VERIFY]`).
- Per-joint current or stall detection is not implemented.

# v5_drive: V5 Brain drive node

Firmware for the big (V5) Brain. See `docs/VEX_HARDWARE_PLAN.md` and `docs/VEX_PACKET_SPEC.md`.

- `include/drive_core.h`: 250 ms watchdog, E-stop latch, skid-steer mix, status frame. Uses the shared `../vex_common/link.h` (CRC16, frame parser). No PROS includes. Host-tested.
- `src/main.cpp`: PROS 4 glue (4 drive motors, inertial sensor, controller E-stop, serial task). **Compiles (PROS kernel 4.2.3); not run on a Brain yet.**
- `./run_tests.sh`: builds and runs the host tests with clang++.

## Behaviour
- Starts stopped. A valid heartbeat followed by a velocity frame starts motion.
- More than 250 ms without any valid frame: brake, heartbeat-lost fault; resume needs a heartbeat then a fresh velocity frame.
- E-stop frame (0xFF) or controller B latches until the operator presses Y, then the Pi must re-arm.
- Bad CRC, bad terminator or bad length: frame dropped, never moves a motor.
- Any wheel at or above 55 C stops all four wheels.

## To run on hardware
Short way: plug the Brain in by USB and run `./upload.sh` (copies the sources, tests, builds, uploads; `--build` skips the upload). Manual steps:
1. `pros conduct new-project` in a new folder, copy `include/drive_core.h`, `../vex_common/link.h` and `src/main.cpp` in, `pros make`, `pros upload`.
2. Check the port map in `main.cpp` (1-4 drive, 5 inertial) and flip `reversed` flags until +velocity drives forward.
3. Run `firmware/pi_link/vexlink.py` against the Brain and the bench tests in the spec §5.

## Toolchain (macOS)
- `pros-cli` 3.5.6 in a venv needs `setuptools<81` and `sentry-sdk<2` installed beside it.
- PROS kernel 4.2.3 needs `arm-none-eabi-gcc` 14 or newer (ARM GNU Toolchain 14.2.rel1 works; 13.3 fails on `--std=gnu++26`). It must be on PATH before `make_pros_project.sh`, or the sources are not copied.

## Open items
- `[VERIFY]` blocking `getchar()` behaviour, serial throughput and the 50 Hz command rate on the Brain.
- `[ASSUMED]` limits `VX_MAX`, `WZ_MAX`, wheel radius 0.0508 m and track 0.554 m are taken from the VEX CAD (`cad/fusion/vex/vex_lib.py`); confirm on the built rover with the spin test.
- Per-wheel stall detection beyond temperature is not implemented (`firmware/motion_guard` is duty/encoder based for the old ESP32 design).

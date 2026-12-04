# Pi to VEX Brain packet spec

Rev A, 2026-12-02. Link between the Raspberry Pi 4 and the V5 Brain / EXP Brain over USB serial. Companion to `docs/VEX_HARDWARE_PLAN.md`. Tags: `[ASSUMED]` has no source, `[VERIFY]` means confirm on hardware.

## 1. Frame

```
[0xAA][0x55][MSG_ID][LEN][PAYLOAD (LEN bytes)][CRC16_H][CRC16_L][0x0A]
```

- Multi-byte fields are big-endian [ASSUMED]; floats are IEEE-754 binary32.
- LEN is the payload length in bytes, 0 to 32 [ASSUMED].
- CRC16 is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection) over MSG_ID, LEN and PAYLOAD [ASSUMED; the variant is not fixed elsewhere in the project, so pin it here and use it on both ends].
- A receiver must verify the CRC before acting on a frame. A frame with a bad CRC, wrong LEN or missing 0x0A terminator is dropped and counted; it never moves an actuator.
- Resync: on any error, discard bytes until the next `0xAA 0x55`.

## 2. Messages

| MSG_ID | Name | Direction | Payload |
|---|---|---|---|
| 0x01 | Velocity | Pi to V5 Brain | float vx (m/s), float wz (rad/s) |
| 0x02 | Arm angles | Pi to EXP Brain | uint16 j1, j2, j3 (0.1 degree units, 0 to 3600) [ASSUMED] |
| 0x03 | Heartbeat | Pi to both Brains | uint16 counter [ASSUMED ID] |
| 0x04 | Context | Pi to EXP Brain | uint8 wheels_moving, float tilt_margin_deg (interlock inputs; stale after 500 ms counts as unsafe) [ASSUMED] |
| 0x05 | Latch | Pi to EXP Brain | uint8 bits: bit0 hook gate closed, bit1 deck latch closed (both closed at start) [ASSUMED] |
| 0x10 | Drive status | V5 Brain to Pi | float pitch, float roll (deg), uint8 fault bits (1 heartbeat lost, 2 E-stop, 4 frame error, 8 obstacle governor active, 16 distance sensor missing, 32 cliff detected), uint8 wheel stall bits [ASSUMED] |
| 0x14 | Drive odometry | V5 Brain to Pi, 20 Hz | float left m/s, float right m/s (measured wheel speed, mean of each side), float yaw rate deg/s (IMU gyro z, CCW positive) [ASSUMED] |
| 0x11 | Arm status | EXP Brain to Pi | uint16 j1, j2, j3 (measured, 0.1 degree units), uint8 switch bits (bit0 hook seated, bit1 latch closed, bit2 deck latch closed, bit3 ACM seated), uint8 fault bits (1 heartbeat lost, 2 E-stop, 4 frame error, 8 interlock refusal, 16 joint sensor disagree, 32 joint limit reject) [ASSUMED] |
| 0x06 | Lift command (DRAFT) | Pi to V5 Brain | uint16 target height (0.1 mm above kneel; 0 = kneel) [ASSUMED] |
| 0x07 | Cargo context (DRAFT) | Pi to both Brains | uint8 bits (bit0 cargo clamped, bit1 cargo present), float mass_kg; stale after 500 ms counts as unsafe, assume the heaviest rated cargo [ASSUMED] |
| 0x08 | Clamp command (DRAFT) | Pi to EXP Brain | uint8 bits: bit0 clamp A closed, bit1 clamp B closed (both closed at start) [ASSUMED] |
| 0x12 | Lift status (DRAFT) | V5 Brain to Pi | uint16 measured height (0.1 mm above kneel), uint8 switch bits (bit0 kneel stop, bit1 max stop), uint8 fault bits (1 heartbeat lost, 2 E-stop, 4 frame error, 8 interlock refusal, 16 sensor disagree, 32 limit reject) [ASSUMED] |
| 0x13 | Clamp status (DRAFT) | EXP Brain to Pi | uint8 bits (bit0 clamp A seated, bit1 clamp B seated, bit2 cargo present), uint8 fault bits as 0x11 [ASSUMED] |
| 0xFF | Emergency stop | Any to any | none (LEN = 0) |

IDs 0x06 to 0x08, 0x12 and 0x13 are a draft for the cradle lift (`docs/VEX_HARDWARE_PLAN.md` section 6). They are not implemented in `firmware/` yet, and the interlocks they feed (no lift while driving, no clamp opening above kneel) need tests before use.

Arm joint angle wire value (0.1 degree units) = (angle in degrees + 180) x 10 for all three joints; 180 degrees is horizontal-forward or a straight link, so the wire range 0 to 3600 covers -180 to +180 degrees [ASSUMED].

Limits applied by the Brain before use, whatever the Pi sends: clamp vx and wz to the configured maximums (set in the Brain firmware, [VERIFY] against `config.js`), clamp joint angles to joint limits, and refuse arm moves while the wheels are driving.

## 3. Watchdog and E-stop

- The Pi sends a heartbeat (0x03) at 20 Hz or faster [ASSUMED]. Any valid frame also refreshes the timer.
- If no valid frame arrives for 250 ms, the Brain stops its motors (brake), holds latches closed, and sets a heartbeat-lost fault bit. It stays stopped until a valid heartbeat followed by a fresh command arrives (no automatic resume of the old command).
- 0xFF forces an immediate stop on whichever Brain receives it and latches until the operator clears it. The V5 Controller E-stop button does the same locally without the Pi.

## 4. Rates

| Stream | Rate |
|---|---|
| Velocity | 50 Hz target [VERIFY on V5 serial] |
| Arm angles | 20 Hz |
| Heartbeat | 20 Hz minimum |
| Status (0x10, 0x11) | 10 Hz |
| Drive odometry (0x14) | 20 Hz |

## 5. Who drives (V5 Brain)

The Brain picks the command source each 10 ms tick, then passes it through the obstacle governor (`avoid_core.h`), so nothing the Pi or operator asks can drive toward something the Distance sensors see:

E-stop > operator sticks > Pi velocity (only while the link is RUN) > auto-roam > brake.

The governor never raises speed. It also scales the four wheels by one common factor when the cartridge cannot reach the request, so the turn/forward ratio is kept (`limitWheels`).

## 6. Tests

Implemented: `firmware/pi_link/tests/test_vexlink.py` (pytest) and `firmware/v5_drive/run_tests.sh` (host C++), covering CRC known answer, byte-parity vectors shared by both ends, bad CRC / bad LEN / missing terminator, resync, watchdog 249 ms vs 251 ms, resume needing a fresh command, 0xFF latching, odometry, and governor/arbitration.

Still to write: the DRAFT lift/clamp messages and their interlocks, and an on-Brain check of serial throughput at 50 Hz.

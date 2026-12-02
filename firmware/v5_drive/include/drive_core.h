// drive_core.h - host-testable core of the V5 Brain drive node (no PROS includes, no heap).
// Spec: docs/VEX_PACKET_SPEC.md. Plan: docs/VEX_HARDWARE_PLAN.md.
// Frame: [AA][55][ID][LEN][PAYLOAD][CRC_H][CRC_L][0A], CRC-16/CCITT-FALSE over ID,LEN,PAYLOAD. [ASSUMED]
#pragma once

#include "link.h"

namespace drive_core {

using namespace vex_link;

// Limits and geometry. [ASSUMED] / [VERIFY] against src/sim/config.js and the built rover.
constexpr float TRACK_M = 0.42f;                 // track separation (project directive)
constexpr float WHEEL_R_M = 0.065f;              // 130 mm wheel
constexpr float VX_MAX = 0.8f;                   // m/s
constexpr float WZ_MAX = 1.5f;                   // rad/s


struct WheelCmd { float rad_s[4]; };            // FL, FR, RL, RR; positive = forward


// Skid-steer mix: left side = vx - wz*T/2, right side = vx + wz*T/2 (wz positive = counter-clockwise).
inline WheelCmd mix(float vx, float wz) {
  vx = clampf(vx, VX_MAX); wz = clampf(wz, WZ_MAX);
  float l = (vx - wz * TRACK_M / 2) / WHEEL_R_M, r = (vx + wz * TRACK_M / 2) / WHEEL_R_M;
  return WheelCmd{{l, r, l, r}};
}

class DriveController {
 public:
  // Feed one received byte. Any valid frame refreshes the watchdog.
  void onByte(uint8_t b, uint32_t now_ms) {
    uint8_t id, len, pl[MAX_LEN];
    uint32_t before = parser_.errors;
    bool ok = parser_.push(b, id, pl, len);
    if (parser_.errors != before) fault_ |= F_FRAME_ERR;
    if (!ok) return;
    last_ms_ = now_ms;
    switch (id) {
      case MSG_ESTOP: if (len == 0) { state_ = State::ESTOP; stop(); } break;
      case MSG_HEARTBEAT: if (len == 2 && state_ == State::TIMEOUT) resumeArmed_ = true; break;
      case MSG_VELOCITY:
        if (len == 8 && state_ == State::TIMEOUT && resumeArmed_) { state_ = State::RUN; resumeArmed_ = false; }
        if (len == 8 && state_ == State::RUN) {
          float vx = readF32(pl), wz = readF32(pl + 4);
          if (std::isfinite(vx) && std::isfinite(wz)) { vx_ = clampf(vx, VX_MAX); wz_ = clampf(wz, WZ_MAX); }
        }
        break;
      default: break;
    }
  }
  // Call every control tick. Stops when more than WATCHDOG_MS passed since the last valid frame.
  void step(uint32_t now_ms) {
    if (state_ == State::RUN && (uint32_t)(now_ms - last_ms_) > WATCHDOG_MS) { state_ = State::TIMEOUT; stop(); resumeArmed_ = false; }
    fault_ = (fault_ & F_FRAME_ERR) | (state_ == State::TIMEOUT ? F_HEARTBEAT : 0) | (state_ == State::ESTOP ? F_ESTOP : 0);
  }
  void localEstop() { state_ = State::ESTOP; stop(); }          // controller button
  void clearEstop(uint32_t now_ms) {                            // operator clear; then needs fresh heartbeat + command
    if (state_ == State::ESTOP) { state_ = State::TIMEOUT; resumeArmed_ = false; last_ms_ = now_ms; }
  }
  WheelCmd wheels() const { return state_ == State::RUN ? mix(vx_, wz_) : WheelCmd{{0, 0, 0, 0}}; }
  bool brake() const { return state_ != State::RUN; }
  State state() const { return state_; }
  uint8_t faults() const { return fault_; }
  void clearFrameErrFlag() { fault_ &= ~F_FRAME_ERR; }
  // Drive status frame (0x10): float pitch, float roll, u8 fault bits, u8 stall bits.
  size_t statusFrame(uint8_t* out, float pitch, float roll, uint8_t stallBits) {
    uint8_t pl[10]; writeF32(pl, pitch); writeF32(pl + 4, roll); pl[8] = fault_; pl[9] = stallBits;
    return encodeFrame(out, MSG_DRIVE_STATUS, pl, 10);
  }
 private:
  void stop() { vx_ = 0; wz_ = 0; }
  FrameParser parser_;
  State state_ = State::TIMEOUT;                // starts stopped until heartbeat then command
  bool resumeArmed_ = false;
  uint32_t last_ms_ = 0;
  float vx_ = 0, wz_ = 0;
  uint8_t fault_ = 0;
};

}  // namespace drive_core

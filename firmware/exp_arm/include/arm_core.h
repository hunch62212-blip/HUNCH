// arm_core.h - host-testable core of the EXP Brain arm and cargo node (no PROS includes, no heap).
// Spec: docs/VEX_PACKET_SPEC.md. Plan: docs/VEX_HARDWARE_PLAN.md, docs/ARM_CARGO_BUILD_PLAN.md (tip rule, geometry).
// Two mirrored arms are driven with the same joint angles; this core handles one set of angles.
#pragma once

#include "link.h"

namespace arm_core {

using namespace vex_link;

// Geometry and limits. [ASSUMED] / [VERIFY] against the built arm and ARM_CARGO_BUILD_PLAN.md.
constexpr float L1_M = 0.19663f, L2_M = 0.19663f;      // link lengths = CAD arm_L1/arm_L2 (200 mm * print_s, print_s = 8.16/8.30)
constexpr float SHOULDER_X_M = 0.14747f;              // shoulder x in body frame (front axle at FRONT_X_M)
constexpr float FRONT_X_M = 0.23595f;                 // front contact line
constexpr float M_TOTAL_KG = 8.30f;                  // curb mass
constexpr float CG_X_M = 0.0385f;                    // CG x used in the plan's tip example
constexpr float TIP_LIMIT = 0.75f;                   // lifts refused above this tip ratio
constexpr float TILT_MIN_DEG = 8.0f;                 // refuse arm motion below this front tilt margin
constexpr uint32_t CONTEXT_STALE_MS = 500;
constexpr float SLEW_DEG_S = 30.0f;
constexpr float DISAGREE_DEG = 5.0f;
constexpr uint32_t DISAGREE_MS = 200;
// Joint limits in degrees (shoulder, elbow, wrist).
constexpr float J_MIN[3] = {-90.0f, -150.0f, -180.0f};
constexpr float J_MAX[3] = {180.0f, 150.0f, 180.0f};

enum ArmFault : uint8_t { F_INTERLOCK = 8, F_DISAGREE = 16, F_LIMIT = 32 };
enum Switch : uint8_t { SW_HOOK_SEATED = 1, SW_LATCH_CLOSED = 2, SW_DECK_CLOSED = 4, SW_ACM_SEATED = 8 };

constexpr float DEG2RAD = 3.14159265358979f / 180.0f;

inline float wireToDeg(uint16_t w) { return (float)w / 10.0f - 180.0f; }
inline uint16_t degToWire(float d) {
  float v = (d + 180.0f) * 10.0f;
  return (uint16_t)(v < 0 ? 0 : (v > 3600 ? 3600 : v + 0.5f));
}

// Wrist x position in the body frame from shoulder angle a1 and elbow angle a2 (degrees, a2 relative to link 1).
inline float wristX(float a1, float a2) {
  return SHOULDER_X_M + L1_M * std::cos(a1 * DEG2RAD) + L2_M * std::cos((a1 + a2) * DEG2RAD);
}
// Tip ratio about the front contact line: overturning moment / restoring moment (ARM_CARGO_BUILD_PLAN.md s3.2).
inline float tipRatio(float x, float payloadKg) {
  if (x <= FRONT_X_M) return 0.0f;
  return payloadKg * (x - FRONT_X_M) / (M_TOTAL_KG * (FRONT_X_M - CG_X_M));
}

struct Inputs {
  float measured[3];   // joint angles from the rotation sensors (deg)
  float motorDeg[3];   // joint angles implied by motor encoders and gear ratio (deg)
  uint8_t switches;    // Switch bits
};

class ArmController {
 public:
  void setPayloadKg(float kg) { payload_ = kg; }

  void onByte(uint8_t b, uint32_t now_ms) {
    uint8_t id, len, pl[MAX_LEN];
    uint32_t before = parser_.errors;
    bool ok = parser_.push(b, id, pl, len);
    if (parser_.errors != before) frameErr_ = true;
    if (!ok) return;
    last_ms_ = now_ms;
    switch (id) {
      case MSG_ESTOP: if (len == 0) { state_ = State::ESTOP; freeze(); } break;
      case MSG_HEARTBEAT: if (len == 2 && state_ == State::TIMEOUT) resumeArmed_ = true; break;
      case MSG_CONTEXT:
        if (len == 5) {
          float t = readF32(pl + 1);
          if (std::isfinite(t)) { wheelsMoving_ = pl[0] != 0; tilt_ = t; ctxMs_ = now_ms; ctxValid_ = true; }
        }
        break;
      case MSG_LATCH: if (len == 1) { wantHook_ = pl[0] & 1; wantDeck_ = pl[0] & 2; } break;
      case MSG_ARM:
        if (len == 6) {
          if (state_ == State::TIMEOUT && resumeArmed_) { state_ = State::RUN; resumeArmed_ = false; }
          if (state_ == State::RUN) setTarget(pl);
        }
        break;
      default: break;
    }
  }

  // Call every control tick with dt in seconds.
  void step(uint32_t now_ms, float dt, const Inputs& in) {
    if (!init_) { for (int i = 0; i < 3; i++) cmd_[i] = tgt_[i] = in.measured[i]; init_ = true; }
    sw_ = in.switches;
    if (state_ == State::RUN && (uint32_t)(now_ms - last_ms_) > WATCHDOG_MS) { state_ = State::TIMEOUT; freeze(); resumeArmed_ = false; }

    // Joint sensor disagreement (debounced, latched).
    bool dis = false;
    for (int i = 0; i < 3; i++) if (std::fabs(in.measured[i] - in.motorDeg[i]) > DISAGREE_DEG) dis = true;
    if (!dis) disMs_ = 0; else { disMs_ += (uint32_t)(dt * 1000.0f + 0.5f); if (disMs_ >= DISAGREE_MS) disagree_ = true; }

    bool ctxFresh = ctxValid_ && (uint32_t)(now_ms - ctxMs_) <= CONTEXT_STALE_MS;
    bool motionOk = state_ == State::RUN && !disagree_ && ctxFresh && !wheelsMoving_ && tilt_ >= TILT_MIN_DEG;

    // Slew toward the target unless an interlock holds the arm; never step into a worse tip ratio above the limit.
    float next[3]; bool wants = false;
    for (int i = 0; i < 3; i++) {
      float d = tgt_[i] - cmd_[i], m = SLEW_DEG_S * dt;
      next[i] = cmd_[i] + (d > m ? m : (d < -m ? -m : d));
      if (d != 0) wants = true;
    }
    interlock_ = false;
    if (wants && state_ == State::RUN) {
      float rNow = tipRatio(wristX(cmd_[0], cmd_[1]), payload_), rNext = tipRatio(wristX(next[0], next[1]), payload_);
      bool tipBlocks = rNext > TIP_LIMIT && rNext > rNow;
      if (motionOk && !tipBlocks) { for (int i = 0; i < 3; i++) cmd_[i] = next[i]; } else interlock_ = true;
    }

    // Latches: always closed unless running, allowed, and commanded open.
    bool carryingInAir = (sw_ & SW_HOOK_SEATED) && !(sw_ & SW_ACM_SEATED);
    bool latchCtxOk = state_ == State::RUN && ctxFresh && !wheelsMoving_;
    hookClosed_ = true; deckClosed_ = true;
    if (!wantHook_) { if (latchCtxOk && !carryingInAir) hookClosed_ = false; else if (state_ == State::RUN) interlock_ = true; }
    if (!wantDeck_) { if (latchCtxOk) deckClosed_ = false; else if (state_ == State::RUN) interlock_ = true; }
  }

  void localEstop() { state_ = State::ESTOP; freeze(); }
  void clearEstop(uint32_t now_ms) { if (state_ == State::ESTOP) { state_ = State::TIMEOUT; resumeArmed_ = false; last_ms_ = now_ms; } }
  void clearLatchedFaults() { disagree_ = false; disMs_ = 0; limit_ = false; frameErr_ = false; }

  float setpoint(int i) const { return cmd_[i]; }
  bool hold() const { return state_ != State::RUN || interlock_ || disagree_; }
  bool hookClosed() const { return hookClosed_; }
  bool deckClosed() const { return deckClosed_; }
  State state() const { return state_; }
  uint8_t faults() const {
    return (state_ == State::TIMEOUT ? F_HEARTBEAT : 0) | (state_ == State::ESTOP ? F_ESTOP : 0) | (frameErr_ ? F_FRAME_ERR : 0) |
           (interlock_ ? F_INTERLOCK : 0) | (disagree_ ? F_DISAGREE : 0) | (limit_ ? F_LIMIT : 0);
  }
  // Arm status frame (0x11): u16 j1, j2, j3 measured (wire units), u8 switch bits, u8 fault bits.
  size_t statusFrame(uint8_t* out, const Inputs& in) {
    uint8_t pl[8];
    for (int i = 0; i < 3; i++) { uint16_t w = degToWire(in.measured[i]); pl[2 * i] = w >> 8; pl[2 * i + 1] = (uint8_t)w; }
    pl[6] = in.switches; pl[7] = faults();
    frameErr_ = false;
    return encodeFrame(out, MSG_ARM_STATUS, pl, 8);
  }

 private:
  void freeze() { for (int i = 0; i < 3; i++) tgt_[i] = cmd_[i]; }   // hold position; do not replay the old target
  void setTarget(const uint8_t* pl) {
    float t[3];
    for (int i = 0; i < 3; i++) {
      uint16_t w = ((uint16_t)pl[2 * i] << 8) | pl[2 * i + 1];
      if (w > 3600) { limit_ = true; return; }
      t[i] = wireToDeg(w);
      if (t[i] < J_MIN[i] || t[i] > J_MAX[i]) { limit_ = true; return; }
    }
    limit_ = false;
    for (int i = 0; i < 3; i++) tgt_[i] = t[i];
  }
  FrameParser parser_;
  State state_ = State::TIMEOUT;                // starts stopped until heartbeat then command
  bool resumeArmed_ = false, init_ = false, ctxValid_ = false, wheelsMoving_ = false;
  bool wantHook_ = true, wantDeck_ = true, hookClosed_ = true, deckClosed_ = true;
  bool interlock_ = false, disagree_ = false, limit_ = false, frameErr_ = false;
  uint32_t last_ms_ = 0, ctxMs_ = 0, disMs_ = 0;
  float cmd_[3] = {0, 0, 0}, tgt_[3] = {0, 0, 0}, tilt_ = 0, payload_ = 1.0f;
  uint8_t sw_ = 0;
};

}  // namespace arm_core

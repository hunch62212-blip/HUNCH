// drive_core.h - host-testable core of the V5 Brain drive node (no PROS includes, no heap).
// Spec: docs/VEX_PACKET_SPEC.md. Plan: docs/VEX_HARDWARE_PLAN.md.
// Frame: [AA][55][ID][LEN][PAYLOAD][CRC_H][CRC_L][0A], CRC-16/CCITT-FALSE over ID,LEN,PAYLOAD. [ASSUMED]
#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

namespace drive_core {

constexpr uint8_t MSG_VELOCITY = 0x01, MSG_HEARTBEAT = 0x03, MSG_DRIVE_STATUS = 0x10, MSG_ESTOP = 0xFF;
constexpr size_t MAX_LEN = 32;                   // [ASSUMED]
constexpr size_t MAX_FRAME = 4 + MAX_LEN + 3;
constexpr uint32_t WATCHDOG_MS = 250;

// Limits and geometry. [ASSUMED] / [VERIFY] against src/sim/config.js and the built rover.
constexpr float TRACK_M = 0.42f;                 // track separation (project directive)
constexpr float WHEEL_R_M = 0.065f;              // 130 mm wheel
constexpr float VX_MAX = 0.8f;                   // m/s
constexpr float WZ_MAX = 1.5f;                   // rad/s

enum Fault : uint8_t { F_HEARTBEAT = 1, F_ESTOP = 2, F_FRAME_ERR = 4 };
enum class State : uint8_t { RUN, TIMEOUT, ESTOP };

inline uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Writes a frame into out (>= MAX_FRAME bytes); returns its length, or 0 if len > MAX_LEN.
inline size_t encodeFrame(uint8_t* out, uint8_t id, const uint8_t* payload, size_t len) {
  if (len > MAX_LEN) return 0;
  out[0] = 0xAA; out[1] = 0x55; out[2] = id; out[3] = (uint8_t)len;
  if (len) memcpy(out + 4, payload, len);
  uint16_t c = crc16(out + 2, 2 + len);
  out[4 + len] = (uint8_t)(c >> 8); out[5 + len] = (uint8_t)c; out[6 + len] = 0x0A;
  return 7 + len;
}

inline float readF32(const uint8_t* p) {
  uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  float f; memcpy(&f, &u, 4); return f;
}
inline void writeF32(uint8_t* p, float f) {
  uint32_t u; memcpy(&u, &f, 4);
  p[0] = u >> 24; p[1] = u >> 16; p[2] = u >> 8; p[3] = (uint8_t)u;
}

// Stream parser. Same resync rule as firmware/pi_link/vexlink.py: on any error skip 2 bytes and rescan.
class FrameParser {
 public:
  uint32_t errors = 0;
  // Appends one byte; returns true and fills id/payload/len when a complete valid frame is ready.
  bool push(uint8_t b, uint8_t& id, uint8_t* payload, uint8_t& len) {
    if (n_ == sizeof(buf_)) { drop(1); errors++; }
    buf_[n_++] = b;
    return scan(id, payload, len);
  }
 private:
  uint8_t buf_[2 * MAX_FRAME];
  size_t n_ = 0;
  void drop(size_t k) { if (k > n_) k = n_; memmove(buf_, buf_ + k, n_ - k); n_ -= k; }
  bool scan(uint8_t& id, uint8_t* payload, uint8_t& len) {
    for (;;) {
      size_t i = 0;
      while (i + 1 < n_ && !(buf_[i] == 0xAA && buf_[i + 1] == 0x55)) i++;
      if (i + 1 >= n_) { drop(n_ && buf_[n_ - 1] == 0xAA ? n_ - 1 : n_); return false; }
      drop(i);
      if (n_ < 4) return false;
      size_t L = buf_[3];
      if (L > MAX_LEN) { errors++; drop(2); continue; }
      size_t total = 4 + L + 3;
      if (n_ < total) return false;
      uint16_t got = ((uint16_t)buf_[4 + L] << 8) | buf_[5 + L];
      if (got == crc16(buf_ + 2, 2 + L) && buf_[total - 1] == 0x0A) {
        id = buf_[2]; len = (uint8_t)L; memcpy(payload, buf_ + 4, L);
        drop(total); return true;
      }
      errors++; drop(2);
    }
  }
};

struct WheelCmd { float rad_s[4]; };            // FL, FR, RL, RR; positive = forward

inline float clampf(float v, float lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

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

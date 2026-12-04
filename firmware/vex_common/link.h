// link.h - shared VEX link code (CRC16, frame encode, stream parser, float helpers, common state/fault bits).
// Used by v5_drive and exp_arm. No PROS includes, no heap. Spec: docs/VEX_PACKET_SPEC.md.
// Frame: [AA][55][ID][LEN][PAYLOAD][CRC_H][CRC_L][0A], CRC-16/CCITT-FALSE over ID,LEN,PAYLOAD. [ASSUMED]
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace vex_link {

constexpr uint8_t MSG_VELOCITY = 0x01, MSG_ARM = 0x02, MSG_HEARTBEAT = 0x03, MSG_CONTEXT = 0x04, MSG_LATCH = 0x05,
                  MSG_DRIVE_STATUS = 0x10, MSG_ARM_STATUS = 0x11, MSG_DRIVE_ODOM = 0x14, MSG_ESTOP = 0xFF;
constexpr size_t MAX_LEN = 32;                   // [ASSUMED]
constexpr size_t MAX_FRAME = 4 + MAX_LEN + 3;
constexpr uint32_t WATCHDOG_MS = 250;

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

inline float clampf(float v, float lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

}  // namespace vex_link

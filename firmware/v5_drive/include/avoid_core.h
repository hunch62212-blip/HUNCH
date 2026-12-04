// avoid_core.h - reactive obstacle avoidance + command arbitration for the V5 Brain (no PROS, no heap).
// Sits between "who is driving" (Pi, operator sticks, auto-roam) and the wheel mixer, so nothing the Pi
// or the operator asks can drive into something the Distance sensors can see. Host-tested.
// Sensors (V5 Distance, range 20-2000 mm): front, left, right, down (cliff). Plan: docs/prototype/MANUAL.md.
// Tags: [ASSUMED] = no source yet, [VERIFY] = bench check needed.
#pragma once

#include <cmath>
#include <cstdint>
#include "link.h"

namespace avoid_core {

// Extra bits OR-ed into the drive status fault byte (0x10): bits 1,2,4 are heartbeat, E-stop, frame error.
enum AvoidFlag : uint8_t { A_OBSTACLE = 8, A_SENSOR = 16, A_CLIFF = 32 };

struct Range { float m = 2.0f; bool valid = false; };   // valid=false: sensor missing, errored or stale
struct Sensors { Range front, left, right, down; };

struct Config {
  float vx_max = 0.8f;          // m/s, matches drive_core VX_MAX
  float wz_max = 1.5f;          // rad/s, matches drive_core WZ_MAX
  float stop_front_m = 0.30f;   // forward speed reaches 0 here (rover nose to obstacle) [ASSUMED]
  float slow_front_m = 1.00f;   // forward speed starts to fall here [ASSUMED]
  float stop_side_m = 0.20f;    // closer than this: creep only, no turning toward that side [ASSUMED]
  float slow_side_m = 0.50f;    // closer than this while driving forward: steer away [ASSUMED]
  float creep_mps = 0.12f;      // max speed when blind: reversing (no rear sensor) or a sensor fault
  float floor_nominal_m = 0.10f;   // down sensor reading over flat floor [VERIFY after mounting]
  float cliff_extra_m = 0.06f;     // reading above nominal + this means a drop-off
  bool has_cliff = true;
  float steer_gain = 1.2f;      // rad/s of steer-away at zero side clearance
  float op_vx = 0.5f;           // operator stick limits (full stick)
  float op_wz = 1.2f;
  float stick_dead = 0.08f;     // stick deadband (0..1)
  float cruise_mps = 0.35f;     // auto-roam speed
  float turn_rps = 0.8f;        // auto-roam turn rate
  float clear_m = 0.70f;        // auto-roam: front distance needed to stop turning
  uint32_t turn_min_ms = 250;
  uint32_t stuck_ms = 6000;     // turning this long without finding clear space: give up and stop
};

struct Out { float vx = 0, wz = 0; uint8_t flags = 0; };

inline float ramp(float d, float stop, float slow) {   // 0 at/below stop, 1 at/above slow
  if (d <= stop) return 0.0f;
  if (d >= slow) return 1.0f;
  return (d - stop) / (slow - stop);
}

// Limit a requested (vx, wz) using the sensors. Never increases forward speed; may add a steer-away term.
inline Out govern(const Sensors& s, float vx, float wz, const Config& c = Config()) {
  Out o;
  if (!std::isfinite(vx) || !std::isfinite(wz)) { o.flags = A_SENSOR; return o; }   // garbage in: stop
  vx = vex_link::clampf(vx, c.vx_max);
  wz = vex_link::clampf(wz, c.wz_max);
  o.vx = vx; o.wz = wz;

  if (vx > 0) {
    if (!s.front.valid) { o.vx = std::fmin(vx, c.creep_mps); o.flags |= A_SENSOR; }
    else {
      float f = ramp(s.front.m, c.stop_front_m, c.slow_front_m);
      if (f < 1.0f) o.flags |= A_OBSTACLE;
      o.vx = vx * f;
    }
  } else if (vx < 0) {
    o.vx = std::fmax(vx, -c.creep_mps);                  // nothing sees behind the rover
  }

  if (c.has_cliff) {
    if (!s.down.valid) { o.flags |= A_SENSOR; if (o.vx > c.creep_mps) o.vx = c.creep_mps; }
    else if (s.down.m > c.floor_nominal_m + c.cliff_extra_m) { o.flags |= A_CLIFF; if (o.vx > 0) o.vx = 0; }
  }

  // Sides: block turning toward a close wall, creep when squeezed, steer away when driving forward.
  bool lOk = s.left.valid, rOk = s.right.valid;
  if (!lOk || !rOk) o.flags |= A_SENSOR;
  if (lOk && s.left.m < c.stop_side_m) { if (o.wz > 0) o.wz = 0; if (o.vx > c.creep_mps) o.vx = c.creep_mps; o.flags |= A_OBSTACLE; }
  if (rOk && s.right.m < c.stop_side_m) { if (o.wz < 0) o.wz = 0; if (o.vx > c.creep_mps) o.vx = c.creep_mps; o.flags |= A_OBSTACLE; }
  if (o.vx > 0) {
    if (lOk && s.left.m < c.slow_side_m) o.wz -= c.steer_gain * (1.0f - ramp(s.left.m, c.stop_side_m, c.slow_side_m));
    if (rOk && s.right.m < c.slow_side_m) o.wz += c.steer_gain * (1.0f - ramp(s.right.m, c.stop_side_m, c.slow_side_m));
    o.wz = vex_link::clampf(o.wz, c.wz_max);
  }
  return o;
}

// Auto-roam demo: drive forward, when blocked turn toward the more open side until clear. Requests only;
// the result still goes through govern().
class Roamer {
 public:
  void reset() { st_ = St::CRUISE; }
  bool stuck() const { return st_ == St::STUCK; }
  Out step(const Sensors& s, uint32_t now_ms, const Config& c) {
    Out o;
    bool blocked = (s.front.valid && s.front.m <= c.stop_front_m + 0.05f) || (c.has_cliff && s.down.valid && s.down.m > c.floor_nominal_m + c.cliff_extra_m);
    switch (st_) {
      case St::CRUISE:
        if (blocked) {
          float l = s.left.valid ? s.left.m : 0.0f, r = s.right.valid ? s.right.m : 0.0f;
          dir_ = (l >= r) ? 1.0f : -1.0f;               // wz>0 turns left (counter-clockwise)
          t0_ = now_ms; st_ = St::TURN;
        } else { o.vx = c.cruise_mps; }
        break;
      case St::TURN: {
        uint32_t el = now_ms - t0_;
        bool open = s.front.valid && s.front.m >= c.clear_m && !(c.has_cliff && s.down.valid && s.down.m > c.floor_nominal_m + c.cliff_extra_m);
        if (el >= c.turn_min_ms && open) { st_ = St::CRUISE; break; }
        if (el > c.stuck_ms) { st_ = St::STUCK; break; }
        o.wz = dir_ * c.turn_rps;
        break;
      }
      case St::STUCK: break;                              // stays stopped until reset() (button press)
    }
    return o;
  }
 private:
  enum class St : uint8_t { CRUISE, TURN, STUCK } st_ = St::CRUISE;
  float dir_ = 1.0f;
  uint32_t t0_ = 0;
};

enum class Source : uint8_t { NONE, PI, OPERATOR, ROAM };
struct Cmd { float vx = 0, wz = 0; Source src = Source::NONE; uint8_t flags = 0; };

// Chooses who drives, then governs it. Priority: E-stop > operator sticks > Pi (only while the Pi link is
// RUN) > auto-roam > nothing. NONE means the caller should brake.
class Supervisor {
 public:
  Config cfg;
  bool roam() const { return roam_; }
  bool stuck() const { return roamer_.stuck(); }
  void toggleRoam() { roam_ = !roam_; roamer_.reset(); }
  Cmd step(vex_link::State link, float pi_vx, float pi_wz, float stick_fwd, float stick_turn,
           const Sensors& s, uint32_t now_ms) {
    Cmd c;
    if (link == vex_link::State::ESTOP) { roam_ = false; return c; }
    float f = std::fabs(stick_fwd) > cfg.stick_dead ? stick_fwd : 0.0f;
    float t = std::fabs(stick_turn) > cfg.stick_dead ? stick_turn : 0.0f;
    Out req;
    if (f != 0.0f || t != 0.0f) { roam_ = false; req.vx = f * cfg.op_vx; req.wz = -t * cfg.op_wz; c.src = Source::OPERATOR; }
    else if (link == vex_link::State::RUN) { req.vx = pi_vx; req.wz = pi_wz; c.src = Source::PI; }
    else if (roam_) { req = roamer_.step(s, now_ms, cfg); c.src = Source::ROAM; }
    else return c;
    Out g = govern(s, req.vx, req.wz, cfg);
    c.vx = g.vx; c.wz = g.wz; c.flags = g.flags;
    return c;
  }
 private:
  bool roam_ = false;
  Roamer roamer_;
};

}  // namespace avoid_core

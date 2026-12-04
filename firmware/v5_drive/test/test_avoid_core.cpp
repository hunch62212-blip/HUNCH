#include <cassert>
#include <cstdio>
#include "avoid_core.h"
#include "drive_core.h"
using namespace avoid_core;

static bool near(float a, float b, float e = 1e-3f) { return std::fabs(a - b) < e; }
static Range R(float m) { Range r; r.m = m; r.valid = true; return r; }
static Sensors clear() { Sensors s; s.front = R(2.0f); s.left = R(2.0f); s.right = R(2.0f); s.down = R(0.10f); return s; }

int main() {
  Config c;

  // Clear space: request passes through (clamped to limits).
  { Out o = govern(clear(), 0.5f, 0.2f, c); assert(near(o.vx, 0.5f) && near(o.wz, 0.2f) && o.flags == 0); }
  { Out o = govern(clear(), 5.0f, -9.0f, c); assert(near(o.vx, c.vx_max) && near(o.wz, -c.wz_max)); }

  // Front obstacle: speed ramps to zero at stop_front, nothing closer.
  { Sensors s = clear(); s.front = R(0.65f);
    Out o = govern(s, 0.8f, 0, c); assert(near(o.vx, 0.8f * 0.5f) && (o.flags & A_OBSTACLE));
    s.front = R(c.stop_front_m); o = govern(s, 0.8f, 0, c); assert(o.vx == 0);
    s.front = R(0.10f); o = govern(s, 0.8f, 0, c); assert(o.vx == 0); }

  // Reverse is creep-limited (no rear sensor); forward blockage does not stop reversing.
  { Sensors s = clear(); s.front = R(0.1f);
    Out o = govern(s, -0.6f, 0, c); assert(near(o.vx, -c.creep_mps)); }

  // Missing front sensor: creep + sensor fault. Garbage input: stop.
  { Sensors s = clear(); s.front = Range();
    Out o = govern(s, 0.8f, 0, c); assert(near(o.vx, c.creep_mps) && (o.flags & A_SENSOR));
    o = govern(clear(), NAN, 0, c); assert(o.vx == 0 && o.wz == 0 && (o.flags & A_SENSOR));
    o = govern(clear(), 0.3f, INFINITY, c); assert(o.vx == 0 && o.wz == 0); }

  // Cliff: down reading too far stops forward motion; reverse still allowed at creep. Dead down sensor: creep.
  { Sensors s = clear(); s.down = R(0.40f);
    Out o = govern(s, 0.5f, 0, c); assert(o.vx == 0 && (o.flags & A_CLIFF));
    o = govern(s, -0.5f, 0, c); assert(near(o.vx, -c.creep_mps));
    s.down = Range(); o = govern(s, 0.5f, 0, c); assert(near(o.vx, c.creep_mps) && (o.flags & A_SENSOR)); }
  { Config nc = c; nc.has_cliff = false; Sensors s = clear(); s.down = R(0.9f);
    Out o = govern(s, 0.5f, 0, nc); assert(near(o.vx, 0.5f)); }

  // Sides: steer away from a close wall while driving forward (wz>0 = left turn).
  { Sensors s = clear(); s.left = R(0.35f);
    Out o = govern(s, 0.4f, 0, c); assert(o.wz < 0);                 // wall on left -> turn right
    s = clear(); s.right = R(0.35f); o = govern(s, 0.4f, 0, c); assert(o.wz > 0); }
  // Too close on a side: no turning toward it, creep only.
  { Sensors s = clear(); s.left = R(0.15f);
    Out o = govern(s, 0.0f, 1.0f, c); assert(o.wz == 0);
    o = govern(s, 0.6f, 0, c); assert(o.vx <= c.creep_mps + 1e-4f);
    s = clear(); s.right = R(0.15f); o = govern(s, 0, -1.0f, c); assert(o.wz == 0);
    o = govern(s, 0, 1.0f, c); assert(near(o.wz, 1.0f)); }                // turning away is allowed

  // Closed loop: a rover driving at a wall at full speed never gets closer than stop_front.
  { float dist = 3.0f, minDist = 3.0f;
    for (int i = 0; i < 2000; i++) { Sensors s = clear(); s.front = R(dist);
      Out o = govern(s, 0.8f, 0, c); dist -= o.vx * 0.01f; if (dist < minDist) minDist = dist; }
    assert(minDist >= c.stop_front_m - 0.02f); }

  // Roamer: cruises, turns toward the more open side when blocked, resumes when clear, gives up if boxed in.
  { Roamer r; Sensors s = clear(); uint32_t t = 0;
    Out o = r.step(s, t, c); assert(near(o.vx, c.cruise_mps) && o.wz == 0);
    s.front = R(0.30f); s.left = R(1.5f); s.right = R(0.4f);
    o = r.step(s, t += 10, c); assert(o.vx == 0 && o.wz == 0);        // switches to TURN this tick
    o = r.step(s, t += 10, c); assert(o.wz > 0 && o.vx == 0);         // left is more open
    s.front = R(1.0f); o = r.step(s, t += 100, c); assert(o.wz > 0);  // minimum turn time not reached
    o = r.step(s, t += 300, c); assert(o.wz == 0);                     // clear: back to cruise tick
    o = r.step(s, t += 10, c); assert(near(o.vx, c.cruise_mps)); }
  { Roamer r; Sensors s = clear(); s.front = R(0.2f); s.left = R(0.1f); s.right = R(0.3f); uint32_t t = 0;
    r.step(s, t, c); Out o = r.step(s, t += 10, c); assert(o.wz < 0);  // right more open
    for (int i = 0; i < 700; i++) o = r.step(s, t += 10, c);
    assert(r.stuck() && o.vx == 0 && o.wz == 0); r.reset(); assert(!r.stuck()); }

  // Supervisor arbitration.
  using vex_link::State;
  { Supervisor sv; Sensors s = clear();
    Cmd k = sv.step(State::TIMEOUT, 0, 0, 0, 0, s, 0); assert(k.src == Source::NONE);        // idle, no Pi: brake
    k = sv.step(State::RUN, 0.4f, 0, 0, 0, s, 0); assert(k.src == Source::PI && near(k.vx, 0.4f));
    s.front = R(0.2f); k = sv.step(State::RUN, 0.4f, 0, 0, 0, s, 0); assert(k.src == Source::PI && k.vx == 0); // Pi cannot override
    s = clear(); k = sv.step(State::RUN, 0.4f, 0, 0.5f, 0, s, 0);                              // operator wins
    assert(k.src == Source::OPERATOR && near(k.vx, 0.5f * sv.cfg.op_vx));
    k = sv.step(State::TIMEOUT, 0, 0, 0, 0.5f, s, 0); assert(k.src == Source::OPERATOR && k.wz < 0);  // right stick -> clockwise
    k = sv.step(State::RUN, 0.4f, 0, 0.05f, 0.05f, s, 0); assert(k.src == Source::PI);          // deadband
    k = sv.step(State::ESTOP, 0.4f, 0, 1.0f, 0, s, 0); assert(k.src == Source::NONE && k.vx == 0); }
  { Supervisor sv; Sensors s = clear(); sv.toggleRoam();
    Cmd k = sv.step(State::TIMEOUT, 0, 0, 0, 0, s, 0); assert(k.src == Source::ROAM && k.vx > 0);
    k = sv.step(State::RUN, 0.2f, 0, 0, 0, s, 10); assert(k.src == Source::PI);               // Pi outranks roam
    k = sv.step(State::TIMEOUT, 0, 0, 0.6f, 0, s, 20); assert(k.src == Source::OPERATOR && !sv.roam()); // stick cancels roam
    sv.toggleRoam(); k = sv.step(State::ESTOP, 0, 0, 0, 0, s, 30); assert(k.src == Source::NONE && !sv.roam()); }

  // The governor's speed limits must match the drive node's, or one of them silently clips the other.
  static_assert(Config{}.vx_max == drive_core::VX_MAX && Config{}.wz_max == drive_core::WZ_MAX, "limits out of sync");

  printf("avoid_core: all tests passed\n");
  return 0;
}

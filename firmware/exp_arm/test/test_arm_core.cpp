#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include "arm_core.h"
using namespace arm_core;

using Bytes = std::vector<uint8_t>;
static Bytes frame(uint8_t id, Bytes pl = {}) { uint8_t o[MAX_FRAME]; size_t n = encodeFrame(o, id, pl.data(), pl.size()); return Bytes(o, o + n); }
static Bytes hb(uint16_t c = 1) { return frame(MSG_HEARTBEAT, {(uint8_t)(c >> 8), (uint8_t)c}); }
static Bytes armWire(uint16_t a, uint16_t b, uint16_t c) { return frame(MSG_ARM, {(uint8_t)(a >> 8), (uint8_t)a, (uint8_t)(b >> 8), (uint8_t)b, (uint8_t)(c >> 8), (uint8_t)c}); }
static Bytes armDeg(float a, float b, float c) { return armWire(degToWire(a), degToWire(b), degToWire(c)); }
static Bytes ctx(bool moving, float tilt) { uint8_t p[5]; p[0] = moving; writeF32(p + 1, tilt); return frame(MSG_CONTEXT, Bytes(p, p + 5)); }
static Bytes latch(bool hook, bool deck) { return frame(MSG_LATCH, {(uint8_t)((hook ? 1 : 0) | (deck ? 2 : 0))}); }
static void feed(ArmController& a, const Bytes& f, uint32_t t) { for (uint8_t b : f) a.onByte(b, t); }
static bool near(float x, float y, float e = 0.05f) { return std::fabs(x - y) < e; }
static std::string hexs(const Bytes& f) { std::string r; char b[3]; for (uint8_t x : f) { snprintf(b, 3, "%02x", x); r += b; } return r; }

static Inputs in(float a = 0, float b = 0, float c = 0, uint8_t sw = 0) { Inputs i{{a, b, c}, {a, b, c}, sw}; return i; }

// Running controller at joints (0,0,0), fresh safe context, at t=0. Returns last tick time.
static void start(ArmController& a) {
  feed(a, hb(), 0); feed(a, ctx(false, 20.0f), 0); feed(a, armDeg(0, 0, 0), 0); a.step(0, 0.01f, in());
}
// Run n ticks of 10 ms starting after t0 with measured following the setpoint; returns final time.
static uint32_t run(ArmController& a, uint32_t t0, int n, uint8_t sw = 0) {
  uint32_t t = t0;
  for (int k = 0; k < n; k++) { t += 10; a.step(t, 0.01f, in(a.setpoint(0), a.setpoint(1), a.setpoint(2), sw)); }
  return t;
}
static void keepAlive(ArmController& a, uint32_t t) { feed(a, hb(), t); feed(a, ctx(false, 20.0f), t); }

int main() {
  // Byte parity with firmware/pi_link/vexlink.py.
  assert(hexs(armWire(1800, 1800, 1800)) == "aa55020607080708070835c20a");
  assert(hexs(ctx(true, 12.5f)) == "aa5504050141480000757c0a");
  assert(hexs(latch(true, false)) == "aa55050101047c0a");

  // Wire conversion and FK.
  assert(near(wireToDeg(1800), 0) && degToWire(0) == 1800 && degToWire(-180) == 0 && degToWire(180) == 3600);
  assert(near(wristX(0, 0), 0.54073f, 1e-3f) && near(wristX(90, 0), 0.14747f, 1e-3f));

  // Starts stopped: a command with no heartbeat does nothing.
  { ArmController a; feed(a, armDeg(40, 0, 0), 0); feed(a, ctx(false, 20), 0); a.step(0, 0.01f, in());
    assert(a.state() == State::TIMEOUT && a.hold()); run(a, 0, 50); assert(near(a.setpoint(0), 0)); }

  // Runs and slews at 30 deg/s: after 1 s the shoulder moved 30 deg of a 60 deg request.
  { ArmController a; feed(a, hb(), 0); feed(a, ctx(false, 20), 0); a.step(0, 0.01f, in()); feed(a, armDeg(60, 0, 0), 0);
    uint32_t t = 0; for (int k = 0; k < 100; k++) { t += 10; if (k % 10 == 0) keepAlive(a, t); a.step(t, 0.01f, in(a.setpoint(0), 0, 0)); }
    assert(a.state() == State::RUN && near(a.setpoint(0), 30.0f, 0.5f)); }

  // Wheels moving holds the arm and flags an interlock; clearing resumes.
  { ArmController a; start(a); feed(a, armDeg(40, 0, 0), 10); feed(a, ctx(true, 20), 10);
    uint32_t t = run(a, 10, 20); assert(near(a.setpoint(0), 0) && (a.faults() & F_INTERLOCK) && a.hold());
    feed(a, ctx(false, 20), t); t = run(a, t, 20); assert(a.setpoint(0) > 3.0f && !(a.faults() & F_INTERLOCK)); }

  // Tilt margin 7.9 refuses, 8.0 allows.
  { ArmController a; start(a); feed(a, armDeg(40, 0, 0), 10); feed(a, ctx(false, 7.9f), 10); run(a, 10, 20); assert(near(a.setpoint(0), 0));
    ArmController b; start(b); feed(b, armDeg(40, 0, 0), 10); feed(b, ctx(false, 8.0f), 10); run(b, 10, 20); assert(b.setpoint(0) > 3.0f); }

  // Context staleness: 500 ms ok, 501 ms refuses.
  { ArmController a; start(a); feed(a, armDeg(40, 0, 0), 10);
    for (int k = 1; k <= 50; k++) { feed(a, hb(), k * 10); a.step(k * 10, 0.01f, in(a.setpoint(0), 0, 0)); }   // t=500, ctx from t=0
    assert(a.setpoint(0) > 3.0f && !(a.faults() & F_INTERLOCK)); float s = a.setpoint(0);
    feed(a, hb(), 510); a.step(510, 0.01f, in(s, 0, 0)); assert(near(a.setpoint(0), s) && (a.faults() & F_INTERLOCK)); }

  // Tip rule: heavy payload extended forward is refused; retracting is allowed.
  { ArmController a; a.setPayloadKg(5.0f); start(a);
    feed(a, armDeg(0, 0, 0), 0);
    float x = wristX(0, 0); assert(tipRatio(x, 5.0f) > TIP_LIMIT);
    // From a stowed pose (shoulder 90, elbow 0: wrist x = 0.15, ratio 0) request full extension: must stop short.
    ArmController b; b.setPayloadKg(5.0f); feed(b, hb(), 0); feed(b, ctx(false, 20), 0); b.step(0, 0.01f, in(90, 0, 0)); feed(b, armDeg(90, 0, 0), 0);
    feed(b, armDeg(0, 0, 0), 0); uint32_t t = 0;
    for (int k = 0; k < 400; k++) { t += 10; if (k % 10 == 0) keepAlive(b, t); b.step(t, 0.01f, in(b.setpoint(0), b.setpoint(1), b.setpoint(2))); }
    assert(tipRatio(wristX(b.setpoint(0), b.setpoint(1)), 5.0f) <= TIP_LIMIT + 0.05f && b.setpoint(0) > 0.5f && (b.faults() & F_INTERLOCK));
    // Retract request from there is allowed.
    float before = b.setpoint(0); feed(b, armDeg(90, 0, 0), t);
    for (int k = 0; k < 50; k++) { t += 10; if (k % 10 == 0) keepAlive(b, t); b.step(t, 0.01f, in(b.setpoint(0), b.setpoint(1), b.setpoint(2))); }
    assert(b.setpoint(0) > before + 3.0f); }

  // Joint limits: out of range or > 3600 is rejected, target unchanged, fault 32; a good command clears it.
  { ArmController a; start(a); feed(a, armDeg(-100, 0, 0), 5); run(a, 5, 10); assert(near(a.setpoint(0), 0) && (a.faults() & F_LIMIT));
    feed(a, armWire(3601, 1800, 1800), 100); assert(a.faults() & F_LIMIT);
    feed(a, armDeg(20, 0, 0), 110); assert(!(a.faults() & F_LIMIT)); }

  // Watchdog 250/251, setpoint frozen, no replay of the old target, resume needs heartbeat then command.
  { ArmController a; start(a); feed(a, armDeg(60, 0, 0), 0); uint32_t t = 0;
    for (int k = 0; k < 25; k++) { t += 10; a.step(t, 0.01f, in(a.setpoint(0), 0, 0)); }   // t=250
    assert(a.state() == State::RUN); float s = a.setpoint(0); a.step(251, 0.01f, in(s, 0, 0));
    assert(a.state() == State::TIMEOUT && (a.faults() & F_HEARTBEAT) && a.hold());
    run(a, 251, 50); assert(near(a.setpoint(0), s, 0.01f));                                  // frozen, not chasing 60
    feed(a, ctx(false, 20), 800); feed(a, armDeg(10, 0, 0), 800); assert(a.state() == State::TIMEOUT);
    feed(a, hb(), 810); assert(a.state() == State::TIMEOUT);
    feed(a, armDeg(10, 0, 0), 820); assert(a.state() == State::RUN); }

  // E-stop latches until cleared, then needs heartbeat plus command.
  { ArmController a; start(a); feed(a, frame(MSG_ESTOP), 10); assert(a.state() == State::ESTOP && (a.faults() & F_ESTOP));
    feed(a, hb(), 20); feed(a, armDeg(10, 0, 0), 30); assert(a.state() == State::ESTOP);
    a.clearEstop(40); feed(a, armDeg(10, 0, 0), 50); assert(a.state() == State::TIMEOUT);
    feed(a, hb(), 60); feed(a, armDeg(10, 0, 0), 70); assert(a.state() == State::RUN);
    ArmController b; start(b); b.localEstop(); assert(b.state() == State::ESTOP && b.hold()); }

  // Latches: closed at start; open refused while carrying in the air; allowed with ACM seated; refused when wheels move;
  // forced closed on timeout.
  { ArmController a; start(a); assert(a.hookClosed() && a.deckClosed());
    feed(a, latch(false, true), 10); a.step(10, 0.01f, in(0, 0, 0, SW_HOOK_SEATED)); assert(a.hookClosed() && (a.faults() & F_INTERLOCK));
    a.step(20, 0.01f, in(0, 0, 0, SW_HOOK_SEATED | SW_ACM_SEATED)); assert(!a.hookClosed() && !(a.faults() & F_INTERLOCK));
    feed(a, latch(false, false), 30); feed(a, ctx(true, 20), 30); a.step(30, 0.01f, in(0, 0, 0, SW_ACM_SEATED));
    assert(a.hookClosed() && a.deckClosed());
    feed(a, ctx(false, 20), 40); a.step(40, 0.01f, in(0, 0, 0, SW_ACM_SEATED)); assert(!a.hookClosed() && !a.deckClosed());
    a.step(400, 0.01f, in(0, 0, 0, SW_ACM_SEATED)); assert(a.state() == State::TIMEOUT && a.hookClosed() && a.deckClosed()); }

  // Joint sensor disagreement: 190 ms is tolerated, 200 ms latches and holds until cleared.
  { ArmController a; start(a); feed(a, armDeg(40, 0, 0), 5); uint32_t t = 5; Inputs bad = in(0, 0, 0); bad.motorDeg[0] = 8.0f;
    for (int k = 0; k < 19; k++) { t += 10; if (k % 10 == 0) keepAlive(a, t); a.step(t, 0.01f, bad); }
    assert(!(a.faults() & F_DISAGREE));
    t += 10; a.step(t, 0.01f, bad); assert((a.faults() & F_DISAGREE) && a.hold());
    a.step(t + 10, 0.01f, in()); assert(a.faults() & F_DISAGREE);                            // sticky
    a.clearLatchedFaults(); keepAlive(a, t + 20); a.step(t + 20, 0.01f, in()); assert(!(a.faults() & F_DISAGREE)); }

  // Status frame layout parses back; frame error flag reports once.
  { ArmController a; start(a); for (uint8_t b : Bytes{0xAA, 0x55, 0x01, 0xFF, 0, 0}) a.onByte(b, 1);
    Inputs i = in(0, 90, -45, SW_LATCH_CLOSED | SW_ACM_SEATED); uint8_t out[MAX_FRAME]; size_t n = a.statusFrame(out, i);
    assert(n == 15 && out[2] == MSG_ARM_STATUS && out[3] == 8);
    assert(((out[4] << 8) | out[5]) == 1800 && ((out[6] << 8) | out[7]) == 2700 && ((out[8] << 8) | out[9]) == 1350);
    assert(out[10] == (SW_LATCH_CLOSED | SW_ACM_SEATED) && (out[11] & F_FRAME_ERR));
    FrameParser p; uint8_t id, len, pl[MAX_LEN]; bool ok = false; for (size_t k = 0; k < n; k++) ok = p.push(out[k], id, pl, len);
    assert(ok && id == MSG_ARM_STATUS && p.errors == 0);
    n = a.statusFrame(out, i); assert(!(out[11] & F_FRAME_ERR)); }

  puts("arm_core: all tests passed");
  return 0;
}

// V5 Brain drive node (PROS 4). Glue only: protocol + watchdog (drive_core.h) and avoidance + command
// arbitration (avoid_core.h) are host-tested. Compiles with PROS kernel 4.2.3; NOT yet run on a Brain: every [VERIFY] below needs a bench check.
//
// Plug in and it works with no Pi: left stick = forward/back, right stick = turn, both always pass through the
// obstacle governor (Distance sensors). X toggles auto-roam (drives and avoids by itself). B = E-stop, Y = clear.
// With the Pi connected and heartbeating, its velocity commands drive instead, through the same governor.
#include "main.h"
#include "pros/apix.h"   // serctl
#include "drive_core.h"
#include "avoid_core.h"
#include "v5_config.h"

using namespace drive_core;

// PROS 4 API: a negative port reverses the motor; the gearset is pros::v5::MotorGears (the PROS 3 (port, gearset, bool) form does not compile).
static constexpr pros::v5::MotorGears GEARS = v5cfg::CARTRIDGE_GREEN ? pros::v5::MotorGears::green : pros::v5::MotorGears::red;
static constexpr int8_t port(int p, bool rev) { return (int8_t)(rev ? -p : p); }
static pros::Motor mFL(port(v5cfg::PORT_FL, v5cfg::REV_FL), GEARS);
static pros::Motor mFR(port(v5cfg::PORT_FR, v5cfg::REV_FR), GEARS);
static pros::Motor mRL(port(v5cfg::PORT_RL, v5cfg::REV_RL), GEARS);
static pros::Motor mRR(port(v5cfg::PORT_RR, v5cfg::REV_RR), GEARS);
static pros::Imu imu(v5cfg::PORT_IMU);
static pros::Distance dFront(v5cfg::PORT_DIST_FRONT), dLeft(v5cfg::PORT_DIST_LEFT), dRight(v5cfg::PORT_DIST_RIGHT), dDown(v5cfg::PORT_DIST_DOWN);
static pros::Controller master(pros::E_CONTROLLER_MASTER);

static DriveController ctl;
static avoid_core::Supervisor sup;
static pros::Mutex mtx;

static constexpr double RAD_S_TO_RPM = 60.0 / (2.0 * 3.14159265358979);
static constexpr double TEMP_LIMIT_C = 55.0;  // [VERIFY] V5 motors also self-limit thermally

static void applyWheels(const WheelCmd& req, bool brake) {
  pros::Motor* m[4] = {&mFL, &mFR, &mRL, &mRR};
  WheelCmd w = limitWheels(req, (float)(v5cfg::MAX_RPM / RAD_S_TO_RPM));   // common scale, keeps the turn ratio
  for (int i = 0; i < 4; i++) {
    if (brake) { m[i]->brake(); continue; }
    m[i]->move_velocity((int32_t)std::lround(w.rad_s[i] * RAD_S_TO_RPM));
  }
}

// V5 Distance sensor: mm, 9999 = nothing in range (valid, far), PROS_ERR = missing/errored (invalid).
static avoid_core::Range readRange(pros::Distance& d, float offset_m) {
  avoid_core::Range r;
  int32_t mm = d.get();
  if (mm == PROS_ERR || mm < 0) return r;                      // invalid -> governor treats as blind
  r.valid = true;
  r.m = (mm >= 2000) ? v5cfg::DIST_MAX_M : (float)mm / 1000.0f - offset_m;
  if (r.m < 0) r.m = 0;
  return r;
}

// Reads raw bytes from the USB serial link. With COBS off, stdin carries our frames unmodified.
// [VERIFY] blocking getchar() behaviour and throughput on a real Brain.
static void reader_task(void*) {
  for (;;) {
    int c = getchar();
    if (c == EOF) { pros::delay(1); continue; }
    mtx.take();
    ctl.onByte((uint8_t)c, pros::millis());
    mtx.give();
  }
}

void initialize() {
  pros::c::serctl(SERCTL_DISABLE_COBS, nullptr);   // raw serial; do not printf anything else
  mFL.set_brake_mode(pros::v5::MotorBrake::brake);
  mFR.set_brake_mode(pros::v5::MotorBrake::brake);
  mRL.set_brake_mode(pros::v5::MotorBrake::brake);
  mRR.set_brake_mode(pros::v5::MotorBrake::brake);
  sup.cfg.has_cliff = v5cfg::HAS_CLIFF_SENSOR;
  sup.cfg.floor_nominal_m = v5cfg::FLOOR_NOMINAL_M;
  imu.reset();
  pros::Task reader(reader_task, nullptr, "vexlink_rx");
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
  uint32_t lastStatus = 0, lastOdom = 0;
  uint8_t out[MAX_FRAME];
  for (;;) {
    uint32_t now = pros::millis();

    // B = latch E-stop (works with no Pi), Y = clear it (then the Pi must re-arm), X = toggle auto-roam.
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { mtx.take(); ctl.localEstop(); mtx.give(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) { mtx.take(); ctl.clearEstop(now); mtx.give(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) sup.toggleRoam();

    avoid_core::Sensors s;
    s.front = readRange(dFront, v5cfg::FRONT_OFFSET_M);
    s.left = readRange(dLeft, v5cfg::SIDE_OFFSET_M);
    s.right = readRange(dRight, v5cfg::SIDE_OFFSET_M);
    s.down = readRange(dDown, 0.0f);

    float fwd = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) / 127.0f;
    float turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X) / 127.0f;

    mtx.take();
    ctl.step(now);
    float piVx = ctl.cmdVx(), piWz = ctl.cmdWz();
    State link = ctl.state();
    uint8_t faults = ctl.faults();
    mtx.give();

    avoid_core::Cmd cmd = sup.step(link, piVx, piWz, fwd, turn, s, now);
    bool brake = (cmd.src == avoid_core::Source::NONE);
    WheelCmd w = mix(cmd.vx, cmd.wz);
    faults |= cmd.flags;

    uint8_t stall = 0;
    pros::Motor* m[4] = {&mFL, &mFR, &mRL, &mRR};
    for (int i = 0; i < 4; i++) {
      double tc = m[i]->get_temperature();               // PROS_ERR_F (inf) if the motor is unplugged: treated as hot, fail-safe
      if (!(tc < TEMP_LIMIT_C)) { stall |= (1 << i); brake = true; }  // stop all on overtemp or a missing motor
    }
    applyWheels(w, brake);

    if (now - lastStatus >= 100) {                 // 10 Hz status
      lastStatus = now;
      mtx.take();
      size_t n = ctl.statusFrame(out, (float)imu.get_pitch(), (float)imu.get_roll(), stall, faults);
      ctl.clearFrameErrFlag();
      mtx.give();
      fwrite(out, 1, n, stdout);
      fflush(stdout);
    }
    if (now - lastOdom >= 50) {                    // 20 Hz wheel odometry for the Pi (Nav2 needs it)
      lastOdom = now;
      // measured rpm -> m/s at the wheel; left = mean of FL,RL, right = mean of FR,RR. Motor reversal handled by PROS.
      const double k = 2.0 * 3.14159265358979 / 60.0 * WHEEL_R_M;
      float vl = (float)((mFL.get_actual_velocity() + mRL.get_actual_velocity()) * 0.5 * k);
      float vr = (float)((mFR.get_actual_velocity() + mRR.get_actual_velocity()) * 0.5 * k);
      float yaw = (float)imu.get_gyro_rate().z;
      mtx.take(); size_t n = ctl.odomFrame(out, vl, vr, yaw); mtx.give();
      fwrite(out, 1, n, stdout);
      fflush(stdout);
    }
    pros::screen::print(pros::E_TEXT_MEDIUM, 1, "link %d src %d%s f%.2f L%.2f R%.2f", (int)link, (int)cmd.src, sup.roam() ? " ROAM" : "", s.front.m, s.left.m, s.right.m);
    pros::screen::print(pros::E_TEXT_MEDIUM, 2, "flags 0x%02X cmd %.2f %.2f", faults, cmd.vx, cmd.wz);
    pros::delay(10);                               // 100 Hz control loop
  }
}

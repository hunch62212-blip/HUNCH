// V5 Brain drive node (PROS 4). Glue only: protocol, watchdog and mixing live in include/drive_core.h
// and are host-tested. NOT yet compiled or run on a Brain: every [VERIFY] below needs a bench check.
#include "main.h"
#include "drive_core.h"

using namespace drive_core;

// Smart-port map [ASSUMED]: FL=1, FR=2, RL=3, RR=4, inertial=5. Right side reversed so +rad/s = forward.
static pros::Motor mFL(1, pros::E_MOTOR_GEAR_GREEN, false);
static pros::Motor mFR(2, pros::E_MOTOR_GEAR_GREEN, true);
static pros::Motor mRL(3, pros::E_MOTOR_GEAR_GREEN, false);
static pros::Motor mRR(4, pros::E_MOTOR_GEAR_GREEN, true);
static pros::Imu imu(5);
static pros::Controller master(pros::E_CONTROLLER_MASTER);

static DriveController ctl;
static pros::Mutex mtx;

static constexpr double RAD_S_TO_RPM = 60.0 / (2.0 * 3.14159265358979);
static constexpr double MAX_RPM = 200.0;      // green cartridge
static constexpr double TEMP_LIMIT_C = 55.0;  // [VERIFY] V5 motors also self-limit thermally

static void applyWheels(const WheelCmd& w, bool brake) {
  pros::Motor* m[4] = {&mFL, &mFR, &mRL, &mRR};
  for (int i = 0; i < 4; i++) {
    if (brake) { m[i]->brake(); continue; }
    double rpm = w.rad_s[i] * RAD_S_TO_RPM;
    if (rpm > MAX_RPM) rpm = MAX_RPM;
    if (rpm < -MAX_RPM) rpm = -MAX_RPM;
    m[i]->move_velocity((int32_t)rpm);
  }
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
  mFL.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  mFR.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  mRL.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  mRR.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  imu.reset();
  pros::Task reader(reader_task, nullptr, "vexlink_rx");
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
  uint32_t lastStatus = 0;
  uint8_t out[MAX_FRAME];
  for (;;) {
    uint32_t now = pros::millis();

    // Controller buttons: B = latch E-stop (works with no Pi), Y = clear it (then Pi must re-arm).
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { mtx.take(); ctl.localEstop(); mtx.give(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) { mtx.take(); ctl.clearEstop(now); mtx.give(); }

    mtx.take();
    ctl.step(now);
    WheelCmd w = ctl.wheels();
    bool brake = ctl.brake();
    uint8_t faults = ctl.faults();
    mtx.give();

    uint8_t stall = 0;
    pros::Motor* m[4] = {&mFL, &mFR, &mRL, &mRR};
    for (int i = 0; i < 4; i++) {
      if (m[i]->get_temperature() >= TEMP_LIMIT_C) { stall |= (1 << i); brake = true; }  // stop all on overtemp
    }
    applyWheels(w, brake);

    if (now - lastStatus >= 100) {                 // 10 Hz status
      lastStatus = now;
      mtx.take();
      size_t n = ctl.statusFrame(out, (float)imu.get_pitch(), (float)imu.get_roll(), stall);
      ctl.clearFrameErrFlag();
      mtx.give();
      fwrite(out, 1, n, stdout);
      fflush(stdout);
    }
    pros::screen::print(pros::E_TEXT_MEDIUM, 1, "state %d faults 0x%02X", (int)ctl.state(), faults);
    pros::delay(10);                               // 100 Hz control loop
  }
}

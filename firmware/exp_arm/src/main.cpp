// EXP Brain arm and cargo node (PROS 4). Glue only: protocol, watchdog, interlocks and slew live in
// include/arm_core.h and are host-tested. NOT yet compiled or run on a Brain: every [VERIFY]/[ASSUMED] needs a bench check.
#include "main.h"
#include "arm_core.h"

using namespace arm_core;

// Smart-port map [ASSUMED]: shoulders 1 (port) 2 (stbd), elbows 3 4, wrists 5 6, rotation sensors 7 8 9 (shoulder, elbow, wrist).
// PROS 4 API: negative port = reversed; units set to degrees explicitly (get_position / move_absolute below use degrees)
static pros::Motor shP(1, pros::v5::MotorGears::red, pros::v5::MotorUnits::degrees), shS(-2, pros::v5::MotorGears::red, pros::v5::MotorUnits::degrees);
static pros::Motor elP(3, pros::v5::MotorGears::red, pros::v5::MotorUnits::degrees), elS(-4, pros::v5::MotorGears::red, pros::v5::MotorUnits::degrees);
static pros::Motor wrP(5, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees), wrS(-6, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
static pros::Rotation rot[3] = {pros::Rotation(7), pros::Rotation(8), pros::Rotation(9)};
// 3-wire [ASSUMED]: A = hook gate solenoid, B = deck latch solenoid (both mirrored gates on one valve).
// C..F = switches wired in series per pair: C hook seated, D latch closed, E deck latch closed, F ACM seated.
static pros::adi::DigitalOut hookOut('A'), deckOut('B');
static pros::adi::DigitalIn swHook('C'), swLatch('D'), swDeck('E'), swAcm('F');
static pros::Controller master(pros::E_CONTROLLER_MASTER);

static constexpr double RATIO[3] = {7.0, 7.0, 5.0};            // motor turns per joint turn [ASSUMED]
static constexpr double SENSOR_DIR[3] = {1.0, 1.0, 1.0};       // flip if the rotation sensor runs backwards [VERIFY]
static constexpr double SENSOR_ZERO_DEG[3] = {0.0, 0.0, 0.0};  // sensor angle at joint angle 0 [VERIFY: calibrate]
static constexpr int HOLD_VEL_RPM = 60;

static ArmController ctl;
static pros::Mutex mtx;

static pros::Motor* const PORT[3] = {&shP, &elP, &wrP};
static pros::Motor* const STBD[3] = {&shS, &elS, &wrS};

static float wrap180(double d) { while (d >= 180) d -= 360; while (d < -180) d += 360; return (float)d; }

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
  for (int i = 0; i < 3; i++) {
    PORT[i]->set_brake_mode(pros::v5::MotorBrake::hold);
    STBD[i]->set_brake_mode(pros::v5::MotorBrake::hold);
  }
  pros::delay(100);
  // Make motor encoders agree with the absolute joint sensors at start-up.
  for (int i = 0; i < 3; i++) {
    float j = wrap180(rot[i].get_angle() / 100.0 * SENSOR_DIR[i] - SENSOR_ZERO_DEG[i]);
    PORT[i]->set_zero_position(j * RATIO[i]);
    STBD[i]->set_zero_position(j * RATIO[i]);
  }
  pros::Task reader(reader_task, nullptr, "vexlink_rx");
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
  uint32_t last = pros::millis(), lastStatus = 0;
  uint8_t out[MAX_FRAME];
  for (;;) {
    uint32_t now = pros::millis();
    float dt = (now - last) / 1000.0f; last = now;

    // Controller: B = latch E-stop (no Pi needed), Y = clear it, X = clear latched sensor/frame faults.
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { mtx.take(); ctl.localEstop(); mtx.give(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) { mtx.take(); ctl.clearEstop(now); mtx.give(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) { mtx.take(); ctl.clearLatchedFaults(); mtx.give(); }

    Inputs in;
    for (int i = 0; i < 3; i++) {
      in.measured[i] = wrap180(rot[i].get_angle() / 100.0 * SENSOR_DIR[i] - SENSOR_ZERO_DEG[i]);
      in.motorDeg[i] = (float)(PORT[i]->get_position() / RATIO[i]);
    }
    in.switches = (swHook.get_value() ? SW_HOOK_SEATED : 0) | (swLatch.get_value() ? SW_LATCH_CLOSED : 0) |
                  (swDeck.get_value() ? SW_DECK_CLOSED : 0) | (swAcm.get_value() ? SW_ACM_SEATED : 0);

    mtx.take();
    ctl.step(now, dt, in);
    bool hold = ctl.hold();
    float sp[3] = {ctl.setpoint(0), ctl.setpoint(1), ctl.setpoint(2)};
    bool hookClosed = ctl.hookClosed(), deckClosed = ctl.deckClosed();
    uint8_t faults = ctl.faults();
    mtx.give();

    for (int i = 0; i < 3; i++) {
      if (hold) { PORT[i]->brake(); STBD[i]->brake(); }                       // hold position, latches stay closed
      else {
        PORT[i]->move_absolute(sp[i] * RATIO[i], HOLD_VEL_RPM);
        STBD[i]->move_absolute(sp[i] * RATIO[i], HOLD_VEL_RPM);
      }
    }
    hookOut.set_value(hookClosed);                                            // polarity [VERIFY]
    deckOut.set_value(deckClosed);

    if (now - lastStatus >= 100) {                                            // 10 Hz status
      lastStatus = now;
      mtx.take();
      size_t n = ctl.statusFrame(out, in);
      mtx.give();
      fwrite(out, 1, n, stdout);
      fflush(stdout);
    }
    pros::screen::print(pros::E_TEXT_MEDIUM, 1, "state %d faults 0x%02X", (int)ctl.state(), faults);
    pros::delay(10);                                                          // 100 Hz control loop
  }
}

// v5_config.h - the one place to change smart-port numbers, motor direction and sensor limits.
// Every value is [ASSUMED] until you check it on the real rover (manual: "VEX setup" bench tests).
#pragma once

namespace v5cfg {
// Smart ports (1-21). Match these to your wiring, or change them here.
constexpr int PORT_FL = 1, PORT_FR = 2, PORT_RL = 3, PORT_RR = 4;
constexpr int PORT_IMU = 5;
constexpr int PORT_DIST_FRONT = 6, PORT_DIST_LEFT = 7, PORT_DIST_RIGHT = 8, PORT_DIST_DOWN = 9;

// Motor direction so that a positive command drives the rover forward. Flip if a side runs backwards.
constexpr bool REV_FL = false, REV_FR = true, REV_RL = false, REV_RR = true;

// Cartridge: red = 100 rpm (recommended in docs/VEX_HARDWARE_PLAN.md torque check), green = 200 rpm.
constexpr double MAX_RPM = 100.0;
constexpr bool CARTRIDGE_GREEN = false;

// Sensor mounting. Distance readings are in mm from the sensor face; add the offset to the nose/side.
constexpr float FRONT_OFFSET_M = 0.00f;   // sensor face to the front edge of the rover
constexpr float SIDE_OFFSET_M = 0.00f;    // sensor face to the side edge
constexpr bool HAS_CLIFF_SENSOR = true;
constexpr float FLOOR_NOMINAL_M = 0.10f;  // down sensor over flat floor: measure and set
constexpr float DIST_MAX_M = 2.0f;        // V5 Distance sensor range; 9999 mm means nothing detected
}  // namespace v5cfg

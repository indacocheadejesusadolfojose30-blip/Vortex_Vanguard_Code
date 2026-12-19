#include "main.h"

#include <algorithm>
#include <cstdint>

namespace {

// Begin with the pin secured and the goal to the left of the first waypoint.
constexpr double LEG_IN = 12.0;
constexpr int DRIVE_MS = 2200;
constexpr int TURN_MS = 2500;
constexpr int LIFT_MS = 900;
constexpr int WRIST_MS = 350;
constexpr int LOWER_MS = 250;
constexpr int RELEASE_MS = 250;
constexpr int BUDGET_MS = 14500;

int remaining(std::uint32_t start) {
  return std::max(0, BUDGET_MS - static_cast<int>(pros::millis() - start));
}

bool drive(double inches, std::uint32_t start) {
  const int timeout = std::min(DRIVE_MS, remaining(start));
  return timeout > 0 && xd::move_relative(0, inches, 55, timeout, true);
}

bool turn(double heading, std::uint32_t start) {
  const int timeout = std::min(TURN_MS, remaining(start));
  return timeout > 0 && xd::turn_to(heading, 75, timeout);
}

void lift(int direction, int ms) {
  xd::pillar_set(direction);
  pros::delay(ms);
  xd::pillar_set(0);
}

void raise_wrist() {
  // wrist_set changes power by one ramp step per call, including on stop.
  for (int t = 0; t < WRIST_MS; t += 10) {
    xd::wrist_set(1);
    pros::delay(10);
  }
  for (int p = xd::WRIST_POWER; p > 0; p -= xd::WRIST_RAMP_STEP) {
    xd::wrist_set(0);
    pros::delay(10);
  }
}

const char* score_preload(std::uint32_t start, bool drive_only) {
  if (!drive_only) {
    pros::lcd::set_text(2, "AUTO: secure preload");
    xd::hand_set(1);
    pros::delay(200);
    xd::hand_set(0);
  }

  pros::lcd::set_text(2, "AUTO: forward 12 in");
  if (!drive(LEG_IN, start)) return "STOP: first drive failed";

  // turn_to uses absolute clockwise degrees. Start is 0, left is 270.
  pros::lcd::set_text(2, "AUTO: left 90 deg");
  if (!turn(270.0, start)) return "STOP: left turn failed";

  pros::lcd::set_text(2, "AUTO: approach 12 in");
  if (!drive(LEG_IN, start)) return "STOP: approach failed";

  if (!drive_only) {
    constexpr int ramp_ms = 10 * ((xd::WRIST_POWER + xd::WRIST_RAMP_STEP - 1) /
                                  xd::WRIST_RAMP_STEP);
    if (remaining(start) < LIFT_MS + WRIST_MS + ramp_ms + LOWER_MS + RELEASE_MS + 500)
      return "STOP: no placement time";
    pros::lcd::set_text(2, "AUTO: raise");
    lift(1, LIFT_MS);
    raise_wrist();

    pros::lcd::set_text(2, "AUTO: place pin");
    pros::delay(150);
    lift(-1, LOWER_MS);
    xd::hand_set(-1);
    pros::delay(RELEASE_MS);
    xd::hand_set(0);
    pros::delay(200);
  }

  pros::lcd::set_text(2, "AUTO: back 12 in");
  if (!drive(-LEG_IN, start)) return "STOP: retreat failed";

  pros::lcd::set_text(2, "AUTO: right 90 deg");
  if (!turn(0.0, start)) return "STOP: right turn failed";

  return drive_only ? "AUTO: drive test done" : "AUTO: route done";
}

}  // namespace

void run_preload_path(bool drive_only) {
  xd::stop_drive(true);
  const char* result = score_preload(pros::millis(), drive_only);
  xd::stop_drive(true);
  xd::hand_set(0);
  xd::pillar_set(0);
  xd::wrist_set(0);
  pros::lcd::set_text(2, result);
}

#include "main.h"

#include <algorithm>
#include <cstdint>

namespace {

// Start with the preload seated in the claw and the robot facing the goal.
// Measure from the starting position to the scoring position, in inches.
constexpr double RIGHT_IN = 0.0;  // Optional alignment before lifting. Negative = left.
constexpr double FORWARD_IN = 18.0;
constexpr double RETREAT_IN = 8.0;
constexpr int LIFT_MS = 900;
constexpr int WRIST_MS = 350;
constexpr int LOWER_MS = 250;
constexpr int RELEASE_MS = 250;
constexpr int BUDGET_MS = 14500;

int remaining(std::uint32_t start) {
  return std::max(0, BUDGET_MS - static_cast<int>(pros::millis() - start));
}

bool drive(double x, double y, int power, int limit, std::uint32_t start) {
  const int timeout = std::min(limit, remaining(start));
  return timeout > 0 && xd::move_relative(x, y, power, timeout, true);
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

  if (RIGHT_IN != 0.0) {
    pros::lcd::set_text(2, "AUTO: align");
    if (!drive(RIGHT_IN, 0, 45, 2500, start)) return "STOP: alignment failed";
  }

  if (!drive_only) {
    pros::lcd::set_text(2, "AUTO: raise");
    constexpr int ramp_ms = 10 * ((xd::WRIST_POWER + xd::WRIST_RAMP_STEP - 1) /
                                  xd::WRIST_RAMP_STEP);
    if (remaining(start) < LIFT_MS + WRIST_MS + ramp_ms + 100)
      return "STOP: no lift time";
    lift(1, LIFT_MS);
    raise_wrist();
  }

  pros::lcd::set_text(2, "AUTO: approach");
  if (!drive(0, FORWARD_IN, 50, 3500, start)) return "STOP: approach failed";

  if (!drive_only) {
    // Leave time to settle, place the pin and clear it before backing away.
    if (remaining(start) < LOWER_MS + RELEASE_MS + 500) return "STOP: no drop time";
    pros::lcd::set_text(2, "AUTO: place pin");
    pros::delay(150);
    lift(-1, LOWER_MS);
    xd::hand_set(-1);
    pros::delay(RELEASE_MS);
    xd::hand_set(0);
    pros::delay(200);
  }

  pros::lcd::set_text(2, "AUTO: retreat");
  if (!drive(0, -RETREAT_IN, 40, 2200, start)) return "STOP: retreat failed";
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

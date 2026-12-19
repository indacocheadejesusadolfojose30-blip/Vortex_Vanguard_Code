#include "main.h"

#include <algorithm>
#include <cstdint>

namespace {

constexpr int AUTONOMOUS_MS = 15000;
constexpr int STOP_BUFFER_MS = 200;
constexpr bool MIRROR_ROUTE = false;  // Set true for the opposite corner.

constexpr double PICKUP_IN = 18.0;  // Forward distance to the game object.
constexpr double GOAL_IN = 12.0;    // Sideways distance from pickup to goal.

int time_left(std::uint32_t start) {
  const int elapsed = static_cast<int>(pros::millis() - start);
  return std::max(0, AUTONOMOUS_MS - STOP_BUFFER_MS - elapsed);
}

void drive(double x, double y, int speed, int max_time, std::uint32_t start) {
  const int timeout = std::min(max_time, time_left(start));
  if (timeout <= 0) return;

  if (MIRROR_ROUTE) x = -x;
  xd::move_relative(x, y, speed, timeout);
}

void wait(int duration, std::uint32_t start) {
  const int delay = std::min(duration, time_left(start));
  if (delay > 0) pros::delay(delay);
}

void score_pass(std::uint32_t start) {
  if (time_left(start) <= 0) return;

  xd::pillar_set(-1);
  wait(150, start);
  xd::pillar_set(0);

  xd::hand_set(1);
  drive(0, PICKUP_IN, 100, 1800, start);
  xd::hand_set(0);

  xd::pillar_set(1);
  drive(GOAL_IN, 0, 85, 1400, start);
  xd::pillar_set(0);

  xd::hand_set(-1);
  wait(250, start);
  xd::hand_set(0);

  drive(-GOAL_IN, -PICKUP_IN, 100, 2200, start);
}

}  // namespace

void run_autonomous_path() {
  const std::uint32_t start = pros::millis();
  xd::stop_drive(false);
  xd::wrist_set(0);  // Hold the wrist at its starting angle.
  xd::turn_to(0, 75, 500);

  score_pass(start);
  score_pass(start);

  xd::hand_set(0);
  xd::pillar_set(0);
  xd::wrist_set(0);
  xd::stop_drive(true);
}

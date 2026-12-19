#include "main.h"

#include <algorithm>
#include <cstdint>

namespace {

constexpr int AUTONOMOUS_MS = 15000;
constexpr int STOP_BUFFER_MS = 200;
constexpr bool MIRROR_ROUTE = false;  // Set true for the opposite corner.

constexpr double SCORE_HEADING = MIRROR_ROUTE ? 270.0 : 90.0;
constexpr double RETURN_HEADING = MIRROR_ROUTE ? 90.0 : 270.0;
constexpr double PICKUP_IN = 18.0;  // Forward distance to the game object.
constexpr double GOAL_IN = 12.0;    // Forward distance after turning toward the goal.
constexpr int LIFT_MS = 900;
constexpr int WRIST_MOVE_MS = 350;

int time_left(std::uint32_t start) {
  const int elapsed = static_cast<int>(pros::millis() - start);
  return std::max(0, AUTONOMOUS_MS - STOP_BUFFER_MS - elapsed);
}

bool drive_forward(double distance, int speed, int max_time, std::uint32_t start) {
  const int timeout = std::min(max_time, time_left(start));
  if (timeout <= 0) return false;

  return xd::move_relative(0, distance, speed, timeout);
}

bool turn(double heading, int speed, int max_time, std::uint32_t start) {
  const int timeout = std::min(max_time, time_left(start));
  return timeout > 0 && xd::turn_to(heading, speed, timeout);
}

void wait(int duration, std::uint32_t start) {
  const int delay = std::min(duration, time_left(start));
  if (delay > 0) pros::delay(delay);
}

void move_wrist(int dir, int duration, std::uint32_t start) {
  const int move_time = std::min(duration, time_left(start));
  const std::uint32_t move_start = pros::millis();
  while (static_cast<int>(pros::millis() - move_start) < move_time &&
         time_left(start) > 0) {
    xd::wrist_set(dir);
    pros::delay(10);
  }
  const int ramp_down_steps =
      (xd::WRIST_POWER + xd::WRIST_RAMP_STEP - 1) / xd::WRIST_RAMP_STEP;
  for (int step = 0; step < ramp_down_steps; ++step) {
    xd::wrist_set(0);
    pros::delay(10);
  }
}

void move_lift(int dir, int duration, std::uint32_t start) {
  if (time_left(start) <= 0) return;
  xd::pillar_set(dir);
  wait(duration, start);
  xd::pillar_set(0);
}

void abort_path(const char* reason) {
  xd::stop_drive(true);
  xd::pillar_set(0);
  xd::hand_set(0);
  xd::wrist_set(0);
  pros::lcd::set_text(2, reason);
}

}  // namespace

void run_autonomous_path() {
  const std::uint32_t start = pros::millis();
  xd::stop_drive(false);

  // Start with the four-bar lowered and the ratchet claw open for pickup.
  move_lift(-1, 300, start);
  move_wrist(-1, WRIST_MOVE_MS, start);
  xd::hand_set(-1);
  wait(200, start);
  xd::hand_set(0);

  // Drive into the object while the claw closes around it.
  if (time_left(start) <= 0) {
    abort_path("AUTO: no pickup time");
    return;
  }
  xd::hand_set(1);
  const bool reached_pickup = drive_forward(PICKUP_IN, 70, 2200, start);
  wait(300, start);
  xd::hand_set(0);
  if (!reached_pickup) {
    abort_path("AUTO: pickup drive failed");
    return;
  }

  // Face the goal, then drive forward to score.
  move_lift(1, LIFT_MS, start);
  move_wrist(1, WRIST_MOVE_MS, start);
  if (!turn(SCORE_HEADING, 75, 2000, start)) {
    abort_path("AUTO: score turn failed");
    return;
  }
  if (!drive_forward(GOAL_IN, 85, 1800, start)) {
    abort_path("AUTO: score drive failed");
    return;
  }

  // Release the load, face back toward the pickup lane, and return.
  move_lift(-1, 250, start);
  xd::hand_set(-1);
  wait(250, start);
  xd::hand_set(0);
  if (!turn(RETURN_HEADING, 75, 2500, start) ||
      !drive_forward(GOAL_IN, 100, 1800, start) ||
      !turn(180.0, 75, 2000, start) ||
      !drive_forward(PICKUP_IN, 100, 2200, start)) {
    abort_path("AUTO: return path failed");
    return;
  }

  xd::pillar_set(0);
  xd::hand_set(0);
  xd::wrist_set(0);
  xd::stop_drive(true);
  pros::lcd::set_text(2, "AUTO: complete");
}

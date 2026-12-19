#include "main.h"

#include <algorithm>
#include <cstdint>

namespace {

constexpr int AUTONOMOUS_MS = 15000;
constexpr int STOP_BUFFER_MS = 200;
constexpr double LEFT_HEADING = 270.0;
constexpr double FORWARD_IN = 11.44;
constexpr double SLOT_APPROACH_IN = 23.54;
constexpr int WALL_BUMP_COUNT = 3;
constexpr int WALL_BUMP_POWER = 45;
constexpr int WALL_BUMP_MS = 120;
constexpr int WALL_PAUSE_MS = 120;
constexpr int LIFT_EXTRA_MS = 250;
constexpr int WRIST_MOVE_MS = 350;

int time_left(std::uint32_t start) {
  const int elapsed = static_cast<int>(pros::millis() - start);
  return std::max(0, AUTONOMOUS_MS - STOP_BUFFER_MS - elapsed);
}

bool drive_forward(double distance, int speed, int max_time, std::uint32_t start) {
  const int timeout = std::min(max_time, time_left(start));
  if (timeout <= 0) return false;

  return xd::move_relative(0, distance, speed, timeout, true);
}

bool turn(double heading, int speed, int max_time, std::uint32_t start) {
  const int timeout = std::min(max_time, time_left(start));
  return timeout > 0 && xd::turn_to(heading, speed, timeout);
}

void wait(int duration, std::uint32_t start) {
  const int delay = std::min(duration, time_left(start));
  if (delay > 0) pros::delay(delay);
}

bool bump_wall(std::uint32_t start) {
  for (int bump = 0; bump < WALL_BUMP_COUNT; ++bump) {
    if (time_left(start) <= 0) return false;
    xd::drive_vector(-WALL_BUMP_POWER, 0, 0);
    wait(WALL_BUMP_MS, start);
    xd::stop_drive(false);
    wait(WALL_PAUSE_MS, start);
  }
  return true;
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

  // Use the back wall to square the robot before defining its heading.
  if (!bump_wall(start)) {
    abort_path("AUTO: wall align failed");
    return;
  }
  xd::reset_heading(0.0);

  // Keep the preloaded pin gripped and raise the four-bar while driving out.
  xd::hand_set(0);
  move_wrist(0, 0, start);
  xd::pillar_set(1);
  if (!drive_forward(FORWARD_IN, 70, 2500, start)) {
    abort_path("AUTO: forward drive failed");
    return;
  }
  wait(LIFT_EXTRA_MS, start);
  xd::pillar_set(0);

  // Turn left toward the nearest slot and approach it straight on.
  if (!turn(LEFT_HEADING, 75, 2000, start)) {
    abort_path("AUTO: left turn failed");
    return;
  }
  if (!drive_forward(SLOT_APPROACH_IN, 70, 3000, start)) {
    abort_path("AUTO: slot approach failed");
    return;
  }

  // Lower and tilt the claw into the slot, then release the pin.
  move_lift(-1, 200, start);
  move_wrist(-1, WRIST_MOVE_MS, start);
  xd::hand_set(-1);
  wait(250, start);
  xd::hand_set(0);

  xd::pillar_set(0);
  xd::wrist_set(0);
  xd::stop_drive(true);
  pros::lcd::set_text(2, "AUTO: complete");
}

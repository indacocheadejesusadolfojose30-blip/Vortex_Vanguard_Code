#include "subsystems.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace xd {
namespace {

constexpr double kSqrt2 = 1.41421356237;
constexpr double kPi = 3.14159265359;
constexpr double kInchPerMotorDeg = WHEEL_TURNS_PER_MOTOR_TURN * kPi * WHEEL_DIAMETER_IN / 360.0;
constexpr double kInchPerRadian = (ROBOT_WIDTH_IN + ROBOT_LENGTH_IN) / (2.0 * kSqrt2);

// ---- Hardware (a negative port number means "reversed" in PROS 4) ----
pros::Motor front_left(REV_FRONT_LEFT ? -PORT_FRONT_LEFT : PORT_FRONT_LEFT);
pros::Motor front_right(REV_FRONT_RIGHT ? -PORT_FRONT_RIGHT : PORT_FRONT_RIGHT);
pros::Motor back_left(REV_BACK_LEFT ? -PORT_BACK_LEFT : PORT_BACK_LEFT);
pros::Motor back_right(REV_BACK_RIGHT ? -PORT_BACK_RIGHT : PORT_BACK_RIGHT);
pros::Imu imu(PORT_IMU);

pros::Motor pillar_a(REV_PILLAR_A ? -PORT_PILLAR_A : PORT_PILLAR_A);
pros::Motor pillar_b(REV_PILLAR_B ? -PORT_PILLAR_B : PORT_PILLAR_B);
pros::Motor hand(REV_HAND ? -PORT_HAND : PORT_HAND);
pros::Motor wrist(REV_WRIST ? -PORT_WRIST : PORT_WRIST);

double software_heading = 0.0;  // used only if the IMU is unplugged

double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }

double wrap180(double a) {
  while (a > 180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

double wrap360(double a) {
  while (a >= 360.0) a -= 360.0;
  while (a < 0.0) a += 360.0;
  return a;
}

bool imu_ok() { return imu.is_installed() && std::isfinite(imu.get_heading()); }

double wheel_in(pros::Motor& m) { return m.get_position() * kInchPerMotorDeg; }

void tare_all() {
  front_left.tare_position();
  front_right.tare_position();
  back_left.tare_position();
  back_right.tare_position();
}

}  // namespace

// ------------------------------------------------------------------ STARTUP
void set_brake(pros::MotorBrake mode) {
  front_left.set_brake_mode(mode);
  front_right.set_brake_mode(mode);
  back_left.set_brake_mode(mode);
  back_right.set_brake_mode(mode);
}

void init() {
  pros::Motor* drive_motors[4] = {&front_left, &front_right, &back_left, &back_right};
  for (pros::Motor* m : drive_motors) {
    m->set_gearing(pros::MotorGears::green);
    m->set_encoder_units(pros::MotorUnits::degrees);
  }
  set_brake(pros::MotorBrake::coast);

  // Pillar and hand: HOLD so the pillar stays up and the pin stays gripped
  // when you let go of the buttons.
  pros::Motor* mech_motors[4] = {&pillar_a, &pillar_b, &hand, &wrist};
  for (pros::Motor* m : mech_motors) {
    m->set_encoder_units(pros::MotorUnits::degrees);
    m->set_brake_mode(pros::MotorBrake::hold);
  }

  if (imu.is_installed()) imu.reset(true);  // blocks until calibrated (~2 s, keep the robot still)
  reset_heading(0.0);
}

double heading() {
  if (!imu.is_installed()) return software_heading;
  const double h = imu.get_heading();
  return std::isfinite(h) ? h : software_heading;
}

void reset_heading(double degrees) {
  if (imu.is_installed()) imu.set_heading(degrees);
  software_heading = wrap360(degrees);
}

double heading_correction(double target_deg) {
  if (!imu.is_installed()) return 0.0;
  const double h = imu.get_heading();
  if (!std::isfinite(h)) return 0.0;
  const double error = wrap180(target_deg - h);  // + means turn clockwise
  return clampd(KP_DRIVER_HOLD * error, -MAX_DRIVER_HOLD_TURN, MAX_DRIVER_HOLD_TURN);
}

// ---------------------------------------------------------------- X-DRIVE MIX
//   front left  = forward + strafe + turn
//   front right = forward - strafe - turn
//   back left   = forward - strafe + turn
//   back right  = forward + strafe - turn
// If any wheel would exceed 127, all four are scaled down together so the
// direction stays correct. Turning with no forward/strafe input spins the
// robot in place.
void drive_vector(double forward, double strafe, double turn) {
  double w[4] = {forward + strafe + turn,   // front left
                 forward - strafe - turn,   // front right
                 forward - strafe + turn,   // back left
                 forward + strafe - turn};  // back right
  double peak = 0.0;
  for (double v : w) peak = std::max(peak, std::fabs(v));
  if (peak > 127.0) {
    const double k = 127.0 / peak;
    for (double& v : w) v *= k;
  }
  front_left.move(static_cast<int>(std::lround(w[0])));
  front_right.move(static_cast<int>(std::lround(w[1])));
  back_left.move(static_cast<int>(std::lround(w[2])));
  back_right.move(static_cast<int>(std::lround(w[3])));
}

void stop_drive(bool hold) {
  if (hold) set_brake(pros::MotorBrake::brake);
  drive_vector(0, 0, 0);
}

// ------------------------------------------------------------ PILLAR + HAND
namespace {
bool pillar_holding = false;
double pillar_hold_a = 0.0;
double pillar_hold_b = 0.0;

// power = 0 means: remember the current height and use the motors'
// built-in position control to stay there. move(0) alone lets the claw's
// weight pull the pillar down.
void pillar_power(int power) {
  if (power == 0) {
    if (!pillar_holding) {
      pillar_hold_a = pillar_a.get_position();
      pillar_hold_b = pillar_b.get_position();
      pillar_holding = true;
    }
    pillar_a.move_absolute(pillar_hold_a, PILLAR_HOLD_RPM);
    pillar_b.move_absolute(pillar_hold_b, PILLAR_HOLD_RPM);
    return;
  }
  pillar_holding = false;
  pillar_a.move(power);
  pillar_b.move(power);
}
}  // namespace

void pillar_set(int dir) {
  if (dir > 0) pillar_power(PILLAR_UP_POWER);
  else if (dir < 0) pillar_power(-PILLAR_DOWN_POWER);
  else pillar_power(0);
}

void pillar_stick(double stick) {
  if (std::fabs(stick) < PILLAR_STICK_DEADBAND) {
    pillar_power(0);
    return;
  }
  // Speed follows how far you push: a little = slow, all the way = full.
  const double limit = stick > 0 ? PILLAR_UP_POWER : PILLAR_DOWN_POWER;
  const double power = clampd(stick / 127.0, -1.0, 1.0) * limit;
  pillar_power(static_cast<int>(std::lround(power)));
}

void hand_set(int dir) {
  int power = 0;
  if (dir > 0) power = HAND_GRAB_POWER;       // fast in
  else if (dir < 0) power = -HAND_DROP_POWER;  // reverse: locks ratchet, opens claw
  hand.move(power);
}

// -------------------------------------------------------------------- WRIST
void wrist_set(int dir) {
  // The power ramps up and down gently, so the claw never jerks.
  // Once it has slowed to a stop, it remembers that angle and holds it,
  // so the claw's weight doesn't make it droop.
  static bool holding = false;
  static double hold_pos = 0.0;
  static int power = 0;

  const int target = dir > 0 ? WRIST_POWER : (dir < 0 ? -WRIST_POWER : 0);
  if (power < target) power = std::min(power + WRIST_RAMP_STEP, target);
  else if (power > target) power = std::max(power - WRIST_RAMP_STEP, target);

  if (power == 0 && dir == 0) {
    if (!holding) {
      hold_pos = wrist.get_position();
      holding = true;
    }
    wrist.move_absolute(hold_pos, WRIST_HOLD_RPM);
    return;
  }
  holding = false;
  wrist.move(power);
}

// --------------------------------------------------------------- WHEEL TEST
void test_wheels() {
  struct Wheel {
    pros::Motor* motor;
    const char* name;
  };
  const Wheel wheels[4] = {{&front_left, "FRENTE IZQ"},
                           {&front_right, "FRENTE DER"},
                           {&back_left, "ATRAS IZQ"},
                           {&back_right, "ATRAS DER"}};
  for (const Wheel& w : wheels) {
    pros::lcd::print(2, "Prueba: %s (puerto %d)", w.name, std::abs(w.motor->get_port()));
    w.motor->move(50);
    pros::delay(1000);
    w.motor->move(0);
    pros::delay(500);
  }
  pros::lcd::clear_line(2);
}

// ------------------------------------------------------------- AUTON DRIVING
bool move_relative(double x_in, double y_in, int max_speed, int timeout_ms, bool encoder_only) {
  const double dist = std::hypot(x_in, y_in);
  if (dist < 0.05) return true;
  const double ux = x_in / dist;
  const double uy = y_in / dist;
  max_speed = static_cast<int>(clampd(max_speed, 25, 127));
  if (timeout_ms <= 0) timeout_ms = 1500 + static_cast<int>(dist * 80.0);

  const double norm = std::max(std::fabs(ux + uy), std::fabs(uy - ux));

  tare_all();
  const bool use_imu = !encoder_only && imu_ok();
  const double hold_heading = use_imu ? imu.get_heading() : 0.0;
  set_brake(pros::MotorBrake::coast);

  double cmd = 0.0;
  int settled_ms = 0;
  bool reached = false;
  const std::uint32_t t0 = pros::millis();

  while (static_cast<int>(pros::millis() - t0) < timeout_ms) {
    const double fl = wheel_in(front_left), fr = wheel_in(front_right);
    const double bl = wheel_in(back_left), br = wheel_in(back_right);
    if (!std::isfinite(fl) || !std::isfinite(fr) ||
        !std::isfinite(bl) || !std::isfinite(br)) {
      stop_drive(true);
      pros::lcd::set_text(3, "Check drive encoders");
      return false;
    }
    const double a = (fl + br) / 2.0;
    const double b = (fr + bl) / 2.0;
    // Project the wheel-travel averages from their 45-degree drive axes.
    const double dy = (a + b) / kSqrt2;
    const double dx = (a - b) / kSqrt2;
    const double error = dist - (ux * dx + uy * dy);
    const double cross_track = ux * dy - uy * dx;

    double want = 0.0;
    if (std::fabs(error) > DISTANCE_TOLERANCE_IN) {
      want = clampd(KP_DISTANCE * error, -max_speed, max_speed);
      if (std::fabs(want) < MIN_MOVE_POWER) want = std::copysign(MIN_MOVE_POWER, error);
    }
    if (std::fabs(want) > std::fabs(cmd)) {
      cmd += clampd(want - cmd, -ACCEL_PER_10MS, ACCEL_PER_10MS);
    } else {
      cmd = want;
    }

    // Translation cancels in the left-minus-right wheel displacement.
    const double yaw_deg = (fl + bl - fr - br) * 180.0 / (4.0 * kInchPerRadian * kPi);
    double turn = encoder_only ? clampd(-KP_HEADING_HOLD * yaw_deg, -20, 20) : 0.0;
    if (use_imu) {
      const double h = imu.get_heading();
      if (std::isfinite(h)) turn = clampd(KP_HEADING_HOLD * wrap180(hold_heading - h), -40, 40);
    }

    const double cross_error =
        std::fabs(cross_track) <= DISTANCE_TOLERANCE_IN ? 0.0 : cross_track;
    const double cross_correction =
        clampd(-KP_CROSS_TRACK * cross_error, -max_speed, max_speed);
    const double k = cmd / norm;
    const double forward = uy * k + ux * cross_correction;
    const double strafe = ux * k - uy * cross_correction;
    drive_vector(forward, strafe, turn);

    if (std::fabs(error) <= DISTANCE_TOLERANCE_IN &&
        std::fabs(cross_error) <= DISTANCE_TOLERANCE_IN) {
      settled_ms += 10;
      if (settled_ms >= 100) {
        reached = true;
        break;
      }
    } else {
      settled_ms = 0;
    }
    pros::delay(10);
  }
  stop_drive(true);
  return reached;
}

// ------------------------------------------------------------ AUTON TURNING
namespace {

bool turn_by_encoders(double delta_deg, int max_speed, int timeout_ms) {
  const double target = delta_deg * kPi / 180.0 * kInchPerRadian;
  tare_all();
  set_brake(pros::MotorBrake::coast);
  int settled_ms = 0;
  bool reached = false;
  const std::uint32_t t0 = pros::millis();

  while (static_cast<int>(pros::millis() - t0) < timeout_ms) {
    const double progress =
        (wheel_in(front_left) + wheel_in(back_left) - wheel_in(front_right) - wheel_in(back_right)) / 4.0;
    if (!std::isfinite(progress)) {
      stop_drive(true);
      pros::lcd::set_text(3, "Check drive encoders");
      return false;
    }
    const double error = target - progress;
    double out = 0.0;
    if (std::fabs(error) > 0.4) {
      out = clampd(KP_TURN_ENCODER * error, -max_speed, max_speed);
      if (std::fabs(out) < MIN_TURN_POWER) out = std::copysign(MIN_TURN_POWER, error);
      settled_ms = 0;
    } else {
      settled_ms += 10;
      if (settled_ms >= 120) {
        reached = true;
        break;
      }
    }
    drive_vector(0, 0, out);
    pros::delay(10);
  }
  stop_drive(true);
  const double progress =
      (wheel_in(front_left) + wheel_in(back_left) - wheel_in(front_right) - wheel_in(back_right)) / 4.0;
  if (!std::isfinite(progress)) return false;
  software_heading =
      wrap360(software_heading + progress / kInchPerRadian * 180.0 / kPi);
  return reached;
}

}  // namespace

bool turn_to(double target_deg, int max_speed, int timeout_ms) {
  max_speed = static_cast<int>(clampd(max_speed, 25, 127));
  if (!imu_ok()) {
    return turn_by_encoders(wrap180(target_deg - software_heading), max_speed,
                            timeout_ms);
  }

  set_brake(pros::MotorBrake::coast);
  double prev_error = wrap180(target_deg - imu.get_heading());
  int settled_ms = 0;
  bool reached = false;
  const std::uint32_t t0 = pros::millis();

  while (static_cast<int>(pros::millis() - t0) < timeout_ms) {
    const double h = imu.get_heading();
    if (!std::isfinite(h)) break;
    const double error = wrap180(target_deg - h);
    const double d = wrap180(error - prev_error);
    prev_error = error;

    double out = 0.0;
    if (std::fabs(error) > TURN_TOLERANCE_DEG) {
      out = clampd(KP_TURN * error + KD_TURN * d, -max_speed, max_speed);
      if (std::fabs(out) < MIN_TURN_POWER) out = std::copysign(MIN_TURN_POWER, error);
    }
    drive_vector(0, 0, out);

    if (std::fabs(error) <= TURN_TOLERANCE_DEG && std::fabs(d) < 0.3) {
      settled_ms += 10;
      if (settled_ms >= 120) {
        reached = true;
        break;
      }
    } else {
      settled_ms = 0;
    }
    pros::delay(10);
  }
  stop_drive(true);
  software_heading = wrap360(heading());
  return reached;
}

}  // namespace xd

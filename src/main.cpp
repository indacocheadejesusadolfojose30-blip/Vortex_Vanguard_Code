#include "main.h"

#include <algorithm>
#include <atomic>
#include <cmath>

// ------------------------------------------------------------------ STARTUP
namespace {
enum class Route { Original, DriveTest, Preload };
std::atomic<Route> selected{Route::Original};

void select_route(Route route) {
  selected.store(route);
  const char* label = route == Route::Original ? "Original" :
                      route == Route::DriveTest ? "Drive test" : "Preload";
  pros::lcd::print(1, "Next auton: %s", label);
}
}  // namespace

void initialize() {
  pros::lcd::initialize();
  pros::lcd::set_text(1, "X-drive: initializing...");
  xd::init();
  select_route(Route::Original);
  pros::lcd::set_text(6, "Original      Test      Preload");
  pros::lcd::register_btn0_cb([] { select_route(Route::Original); });
  pros::lcd::register_btn1_cb([] { select_route(Route::DriveTest); });
  pros::lcd::register_btn2_cb([] { select_route(Route::Preload); });
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
  xd::reset_heading(0.0);
  // Snapshot once so a screen press cannot change a running route.
  const Route route = selected.load();
  pros::lcd::clear_line(3);
  if (route == Route::Original) run_autonomous_path();
  else run_preload_path(route == Route::DriveTest);
}

// ------------------------------------------------------------ DRIVER CONTROL
/*
 *  LEFT stick   : drive in any direction (forward, back, left, right, diagonals)
 *  RIGHT stick  : left/right spins the robot in place,
 *                 up/down moves the pillar (let go = it holds)
 *  R2           : hand GRAB (fast) L2 : hand DROP (opens the ratchet claw)
 *  R1 / L1      : claw (wrist) UP / DOWN, medium speed (let go = it holds)
 *  A (hold)     : hold heading - the robot keeps facing the direction it
 *                 faced when you pressed A, while the left stick still
 *                 drives it any direction (right stick turn is ignored)
 *  Y (hold)     : precision mode, 18% speed
 *  B            : reset normal speed to 100% and stop the drive
 *  D-pad UP/DOWN: raise / lower normal speed in 10% steps (30%..100%)
 *  X            : wheel test (each wheel spins alone for 1 s, name on screen)
 */
namespace {

// Smooth stick response: a cubic blend applied to the STICK'S LENGTH, not to
// each axis separately, so diagonals keep exactly the angle you push.
void shape_stick(double& x, double& y) {
  const double mag = std::hypot(x, y) / 127.0;
  if (mag < 1e-6) return;
  const double shaped = 0.6 * mag + 0.4 * mag * mag * mag;
  const double k = shaped / mag;
  x *= k;
  y *= k;
}

// Limits how fast a command can SPEED UP (stopping is still instant).
double ramp(double current, double target, double max_step) {
  if (std::fabs(target) > std::fabs(current) || (target * current) < 0) {
    return current + std::max(-max_step, std::min(max_step, target - current));
  }
  return target;
}

}  // namespace

void opcontrol() {
  constexpr pros::controller_digital_e_t PRECISION_BUTTON = pros::E_CONTROLLER_DIGITAL_Y;
  constexpr pros::controller_digital_e_t RESET_BUTTON = pros::E_CONTROLLER_DIGITAL_B;
  constexpr double TURN_COMPENSATION =
      ((xd::ROBOT_WIDTH_IN + xd::ROBOT_LENGTH_IN) / 2.0) / xd::OLD_SQUARE_IN;
  constexpr double RAMP_STEP = 25.0;  // power added per 10 ms at most (~50 ms to full)

  pros::Controller master(pros::E_CONTROLLER_MASTER);
  double normal_scale = xd::NORMAL_SPEED;
  bool was_precision = false;
  double hold_target = 0.0;
  double out_f = 0, out_s = 0, out_t = 0;
  xd::set_brake(pros::MotorBrake::coast);

  while (true) {
    // ---- wheel test ----
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      xd::stop_drive(false);
      xd::test_wheels();
      out_f = out_s = out_t = 0;
    }

    // ---- speed settings ----
    if (master.get_digital_new_press(RESET_BUTTON)) {
      normal_scale = xd::NORMAL_SPEED;
      xd::stop_drive(false);
      master.rumble(".");
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      normal_scale = std::min(1.0, normal_scale + 0.1);
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      normal_scale = std::max(0.3, normal_scale - 0.1);
    }

    const bool precision = master.get_digital(PRECISION_BUTTON);
    if (precision != was_precision) {
      xd::set_brake(precision ? pros::MotorBrake::brake : pros::MotorBrake::coast);
      was_precision = precision;
    }
    const double scale = precision ? xd::PRECISION_SPEED : normal_scale;

    // ---- drive ----
    double strafe = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
    double forward = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    double turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    if (std::hypot(strafe, forward) < xd::JOYSTICK_DEADBAND) {
      strafe = 0;
      forward = 0;
    }
    if (std::fabs(turn) < xd::JOYSTICK_DEADBAND) turn = 0;

    shape_stick(strafe, forward);
    turn = (0.6 * (turn / 127.0) + 0.4 * std::pow(turn / 127.0, 3)) * 127.0;

    out_f = ramp(out_f, forward * scale, RAMP_STEP);
    out_s = ramp(out_s, strafe * scale, RAMP_STEP);
    out_t = ramp(out_t, turn * scale * TURN_COMPENSATION, RAMP_STEP);

    // ---- hold heading: A ----
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      hold_target = xd::heading();  // lock the direction it faces right now
    }
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
      out_t = xd::heading_correction(hold_target);
    }

    // Turn with no stick movement spins the robot on the spot.
    xd::drive_vector(out_f, out_s, out_t);

    // ---- pillar: right stick up / down (centered = hold height) ----
    xd::pillar_stick(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y));

    // ---- hand: R2 grab (fast), L2 drop / open claw (both = nothing) ----
    const int hand_dir = (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2) ? 1 : 0) -
                         (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) ? 1 : 0);
    xd::hand_set(hand_dir);

    // ---- wrist: R1 up, L1 down (both = nothing, let go = hold) ----
    const int wrist_dir = (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) ? 1 : 0) -
                          (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) ? 1 : 0);
    xd::wrist_set(wrist_dir);

    pros::delay(10);
  }
}

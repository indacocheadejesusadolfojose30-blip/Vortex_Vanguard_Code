#pragma once

#include "api.h"

/*
 * VEX V5 X-DRIVE + 4-BAR PILLAR + TWO-WHEEL HAND
 *
 * Direction convention:
 *   forward +  = robot drives forward
 *   strafe  +  = robot slides right
 *   turn    +  = robot rotates clockwise (turns right)
 *   all motor values are power, -127 .. 127
 */

namespace xd {

// ---------------------------------------------------------------- DRIVE PORTS
inline constexpr int PORT_FRONT_LEFT = 1;
inline constexpr int PORT_FRONT_RIGHT = 10;
inline constexpr int PORT_BACK_LEFT = 11;
inline constexpr int PORT_BACK_RIGHT = 20;

// If a wheel pushes the robot the wrong way, flip its flag.
inline constexpr bool REV_FRONT_LEFT = true;
inline constexpr bool REV_FRONT_RIGHT = false;
inline constexpr bool REV_BACK_LEFT = true;
inline constexpr bool REV_BACK_RIGHT = false;

inline constexpr int PORT_IMU = 2;

// ------------------------------------------------------------- PILLAR (4-BAR)
inline constexpr int PORT_PILLAR_A = 13;
inline constexpr int PORT_PILLAR_B = 17;
// If pushing the right stick UP lowers the pillar, flip BOTH flags.
// If the pillar twists or the motors fight each other, flip only ONE.
inline constexpr bool REV_PILLAR_A = false;
inline constexpr bool REV_PILLAR_B = true;
inline constexpr int PILLAR_UP_POWER = 127;
inline constexpr int PILLAR_DOWN_POWER = 90;  // gravity helps on the way down
// Speed (rpm) the motors use to hold the pillar in place when you let go.
inline constexpr int PILLAR_HOLD_RPM = 100;
// Right stick must move this far up/down before the pillar moves, so
// turning with the same stick doesn't nudge the pillar.
inline constexpr int PILLAR_STICK_DEADBAND = 20;

// ------------------------------------------------------------ HAND (1 MOTOR)
// The hand is one motor driving both pickup wheels.
// PORT_HAND is 3 (you gave me 3 and 7 and said only one is used) - change it
// if the hand motor is actually on 7.
inline constexpr int PORT_HAND = 3;
// If the hand spits the pin out when you grab (or grabs when you drop), flip this.
inline constexpr bool REV_HAND = false;
inline constexpr int HAND_GRAB_POWER = 127;  // super fast pickup
inline constexpr int HAND_DROP_POWER = 70;   // reverse: strong enough to lock the ratchet and open the claw (raise if it does not open)

// ----------------------------------------------------------- WRIST (1 MOTOR)
// Tilts the claw up and down. R1 = up, L1 = down, let go = it holds the angle.
inline constexpr int PORT_WRIST = 19;
// If R1 moves the claw DOWN, flip this.
inline constexpr bool REV_WRIST = false;
// Top speed (out of 127): raise it if it feels slow, lower it if too fast.
inline constexpr int WRIST_POWER = 35;
// Smoothness: how much the power can change every 10 ms. It speeds up and
// slows down gently instead of jerking. Lower = softer, higher = snappier.
inline constexpr int WRIST_RAMP_STEP = 3;
// Speed (rpm) used to hold the claw's angle when you let go.
inline constexpr int WRIST_HOLD_RPM = 40;

// ---------------------------------------------------------------- ROBOT SIZE
inline constexpr double ROBOT_WIDTH_IN = 17.5;   // side to side
inline constexpr double ROBOT_LENGTH_IN = 16.0;  // front to back
inline constexpr double OLD_SQUARE_IN = 16.0;    // old robot, keeps turning feel

inline constexpr double WHEEL_DIAMETER_IN = 4.0;
inline constexpr double WHEEL_TURNS_PER_MOTOR_TURN = 1.0;

// ------------------------------------------------------------ DRIVER TUNING
inline constexpr double NORMAL_SPEED = 1.00;
inline constexpr double PRECISION_SPEED = 0.18;
inline constexpr int JOYSTICK_DEADBAND = 6;

// ------------------------------------------------------------ AUTON TUNING
inline constexpr double KP_DISTANCE = 7.0;
inline constexpr double KP_CROSS_TRACK = 5.0;
inline constexpr double KP_HEADING_HOLD = 3.0;
// Driver hold-heading (L1): how hard it turns back, and the most it can use.
inline constexpr double KP_DRIVER_HOLD = 3.0;
inline constexpr int MAX_DRIVER_HOLD_TURN = 50;
inline constexpr double KP_TURN = 2.2;
inline constexpr double KD_TURN = 8.0;
inline constexpr double KP_TURN_ENCODER = 8.0;
inline constexpr int MIN_MOVE_POWER = 18;
inline constexpr int MIN_TURN_POWER = 14;
inline constexpr int ACCEL_PER_10MS = 8;
inline constexpr double DISTANCE_TOLERANCE_IN = 0.6;
inline constexpr double TURN_TOLERANCE_DEG = 1.0;

// ---------------------------------------------------------------- FUNCTIONS
void init();
void set_brake(pros::MotorBrake mode);
void drive_vector(double forward, double strafe, double turn);
void stop_drive(bool hold = false);

double heading();
void reset_heading(double degrees = 0.0);
// Turn power that rotates the robot back to target_deg (IMU). Returns 0 if
// the IMU is not working, so the robot just drives without correcting.
double heading_correction(double target_deg);

// Motion functions return true only after reaching and settling at the target.
bool move_relative(double x_in, double y_in, int max_speed = 110, int timeout_ms = 0,
                   bool encoder_only = false);
bool turn_to(double target_deg, int max_speed = 100, int timeout_ms = 2000);

// Pillar: dir = +1 up, -1 down, 0 stop and actively hold that height.
void pillar_set(int dir);
// Pillar from a joystick (-127..127): up is +, down is -. Inside the
// deadband it stops and holds the height, like pillar_set(0).
void pillar_stick(double stick);
// Hand: dir = +1 grab (fast), -1 drop (slow), 0 stop and hold the pin.
void hand_set(int dir);

// Wrist: dir = +1 up, -1 down, 0 stop and hold that angle.
void wrist_set(int dir);

// Wheel test: spins each configured drive motor alone for 1 s and shows its
// expected wheel position and port on the brain screen.
void test_wheels();

}  // namespace xd

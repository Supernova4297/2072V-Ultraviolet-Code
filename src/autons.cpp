#include "autons.hpp"
#include <math.h>
#include <sys/_intsup.h>
#include <cmath>
#include <cstdlib>
#include <numbers> // IWYU pragma: keep
#include "EZ-Template/slew.hpp"
#include "EZ-Template/util.hpp"
#include "main.h"  // IWYU pragma: keep
#include "okapi/api/units/QAngle.hpp"
#include "okapi/api/units/QLength.hpp"
#include "pros/rtos.hpp"
#include "subsystems.hpp"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 100;
const int TURN_SPEED = 100;
const int SWING_SPEED = 90;
///
// Constants
///

bool isRed = true;
bool isBlue = false;

bool isRedFunc() {
  double hue = toggleColor.get_hue();
  return (hue >= 330 || hue <= 10) && hue <= 360;  // measured red: 346-353. The upper limit also rejects sensor errors (inf)
}

bool isYellowFunc() {
  double hue = toggleColor.get_hue();
  return hue >= 25 && hue <= 50;  // measured yellow: 33-37
}

bool isBlueFunc() {
  if (toggleColor.get_hue() > 200 && toggleColor.get_hue() < 285) {
    return true;
  }
  return false;
}

// helper func initialization
int currToggleColor(pros::c::optical_rgb_s_t rgb);
double heightToAngle(double height);

void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(15, 0.0, 110.0);
  chassis.pid_drive_constants_set(12.50, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(13.5, 0.0005, 27.5);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.5, 0.05, 20.50, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions
  // chassis.pid_drive_constants_set(57.25, 0.0, 70.25);         // Fwd/rev constants, used for odom and non odom motions
  // chassis.pid_heading_constants_set(20, 0.005, 30.25);        // Holds the robot straight while going forward without odom
  // chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  // chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  // chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  // chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!
// . . .

/* 
recf autos need rewrite after rebuild
void RECF_Right() {
  lift.set_zero_position_all(-20);
  // Preload
  lift.move_absolute(250, 96);
  chassis.pid_drive_set(27_in, 70);
  // claw.move(10);
  chassis.pid_wait();
  chassis.pid_drive_set(-3_in, 50);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  pros::delay(300);
  clawOpener.move(127);
  pros::delay(300);
  // Cup
  chassis.pid_drive_set(-7_in, 70);
  chassis.pid_wait();
  chassis.drive_imu_reset(25);
  chassis.pid_turn_set(180_deg, 90, ez::left_turn);
  chassis.pid_wait();
  chassis.pid_drive_set(23_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(-90_deg, 70);
  chassis.pid_wait();
  claw.move(-127);
  lift.move_absolute(0, 127);
  chassis.pid_drive_set(7.5_in, 70);
  chassis.pid_wait();
  pros::delay(50);
  lift.move_absolute(300, 64);
  claw.move(96);
  chassis.pid_drive_set(-14.25_in, 55);
  chassis.pid_wait();
  chassis.pid_turn_set(-0_deg, 70);
  chassis.pid_wait();
  claw.brake();
  lift.move_absolute(700, 127);
  chassis.pid_drive_set(30_in, 70);
  chassis.pid_wait();
  lift.move_absolute(0, 80);
  pros::delay(500);
  clawOpener.move(127);
  pros::delay(100);
  claw.brake();
  pros::delay(50);
  chassis.pid_drive_set(-2_in, 70);
  // Toggle
}

void RECF_Right_Quick() {
  lift.set_zero_position_all(-20);
  // Preload
  lift.move_absolute(250, 96);
  chassis.pid_drive_set(27_in, 90);
  // claw.move(10);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  pros::delay(300);
  clawOpener.move(127);
  pros::delay(100);
  // Cup
  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();
  chassis.drive_imu_reset(25);
  chassis.pid_turn_set(180_deg, 127, ez::left_turn);
  chassis.pid_wait();
  chassis.pid_drive_set(20_in, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-90_deg, 127);
  chassis.pid_wait();
  claw.move(-127);
  lift.move_absolute(0, 127);
  chassis.pid_drive_set(7.5_in, 70);
  chassis.pid_wait();
  pros::delay(50);
  lift.move_absolute(300, 64);
  claw.move(96);
  chassis.pid_drive_set(-7_in, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-0_deg, 127);
  chassis.pid_wait();
  claw.brake();
  lift.move_absolute(700, 127);
  chassis.pid_drive_set(30_in, 127);
  chassis.pid_wait_until(25_in);
  int max_speed = chassis.pid_speed_max_get();
  chassis.pid_speed_max_set(50);
  chassis.pid_wait();
  chassis.pid_speed_max_set(max_speed);
  lift.move_absolute(0, 80);
  pros::delay(400);
  clawOpener.move(127);
  pros::delay(50);
  claw.brake();
  chassis.pid_drive_set(-2_in, 127);
  // Toggle
}

void RECF_Left() {
  lift.set_zero_position_all(-20);
  // Preload
  lift.move_absolute(250, 96);
  chassis.pid_drive_set(27_in, 70);
  // claw.move(10);
  chassis.pid_wait();
  chassis.pid_drive_set(-3_in, 50);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  pros::delay(300);
  clawOpener.move(127);
  pros::delay(300);
  // Cup
  chassis.pid_drive_set(-7_in, 70);
  chassis.pid_wait();
  chassis.drive_imu_reset(-25);
  chassis.pid_turn_set(180_deg, 90, ez::left_turn);
  chassis.pid_wait();
  chassis.pid_drive_set(23_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(90_deg, 70);
  chassis.pid_wait();
  claw.move(-127);
  lift.move_absolute(0, 127);
  chassis.pid_drive_set(5_in, 70);
  chassis.pid_wait();
  pros::delay(50);
  // claw.move(96);
  chassis.pid_drive_set(-11.75_in, 55);
  chassis.pid_wait_until(0.5_in);
  lift.move_absolute(300, 64);
  chassis.pid_wait();
  chassis.pid_turn_set(-0_deg, 70);
  chassis.pid_wait();
  claw.brake();
  lift.move_absolute(700, 127);
  chassis.pid_drive_set(30_in, 70);
  chassis.pid_wait();
  lift.move_absolute(0, 80);
  pros::delay(500);
  clawOpener.move(127);
  pros::delay(100);
  claw.brake();
  pros::delay(50);
  chassis.pid_drive_set(-2_in, 70);
  // Toggle
}

void RECF_Skills() {
  double startTime = pros::micros();
  // Preload
  claw.move(10);
  lift.move_absolute(250, 127);
  pros::delay(200);
  chassis.pid_drive_set(26_in, 50);
  chassis.pid_wait();
  chassis.pid_drive_set(-1_in, 50);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  pros::delay(300);
  clawOpener.move(127);
  pros::delay(300);
  // move back to loader
  chassis.pid_drive_set(-8_in, 70);
  chassis.pid_wait();
  chassis.drive_imu_reset(19);
  chassis.pid_turn_set(-180_deg, 70);
  chassis.pid_wait();
  chassis.pid_drive_set(18_in, 70);
  chassis.pid_wait();
  chassis.pid_turn_set(-105_deg, 70);
  chassis.pid_wait();
}*/
void driveFor(double distance, int speed) {
  chassis.pid_drive_set(distance, speed);
  chassis.pid_wait_quick_chain();
}
void turnTo(double angle, int speed) {
  chassis.pid_turn_set(angle, speed);
  chassis.pid_wait_quick_chain();
}
void openClaw() {clawOpener.set_value(1);}
void closeClaw() {clawOpener.set_value(0); claw.move(-127);}

void VEX_Left() {
  /*
  * Autonomous Program for VEX that starts in the left quadrant (relative to wherever the driver is standing)
  * Starting Position: At the intersection of the 4 tiles in between the 2 goals 
                        should be colinear with the 2 goals, and said line should be perpendicular to the one with the middle goal
  * Should place starting preload and 2 prestacked cups, as well as the toggle
  * Maximum of 40 points if preload goes in yellow side up, and 35 if alliance color up
  */
  closeClaw();
  lift.move_absolute(340, 127);
  pros::delay(300);
  toggle.move(127);
  pros::delay(750);
  toggle.brake();
  lift.move_absolute(400, 127);
  pros::delay(300);
  driveFor(5, 127);
  chassis.pid_swing_set(ez::LEFT_SWING, 90, 90);
  chassis.pid_wait();
  pros::delay(10);
  driveFor(14, 70);
  turnTo(97, 70);
  //driveFor(-1, 70);
  lift.move_absolute(-200, -127);
  pros::delay(700);
  openClaw();
  pros::delay(100);
  driveFor(-10, 127);
  closeClaw();
  claw.move(-127);
  turnTo(125, 70);
  driveFor(20, 80);
  chassis.pid_swing_set(ez::LEFT_SWING, 180, 70);
  chassis.pid_wait_quick_chain();
  turnTo(23, -90);
  lift.move_absolute(600, 127);
  pros::delay(300);
  driveFor(10, 80);
  lift.move_absolute(-200, -127);
  pros::delay(500);
  openClaw();
  driveFor(-5, 127);
  turnTo(90, 70);
  openClaw();
  chassis.pid_swing_set(ez::RIGHT_SWING, 43, 70, 40);
  chassis.pid_wait();
  chassis.pid_drive_set(5_in, 100);
  chassis.pid_wait_until(3);
  closeClaw();
  claw.move(-127);
}
void VEX_Right() {
  /*
  * Autonomous Program for VEX that starts in the right quadrant (relative to wherever the driver is standing)
  * Starting Position: At the intersection of the 4 tiles in between the 2 goals 
                        should be colinear with the 2 goals, and said line should be perpendicular to the one with the middle goal
  * Should place starting preload and 2 prestacked cups, as well as the toggle
  * Maximum of 40 points if preload goes in yellow side up, and 35 if alliance color up
  */
  closeClaw();
  lift.move_absolute(340, 127);
  pros::delay(300);
  toggle.move(127);
  pros::delay(750);
  toggle.brake();
  lift.move_absolute(400, 127);
  pros::delay(300);
  driveFor(5, 127);
  chassis.pid_swing_set(ez::RIGHT_SWING, 270, 90);
  chassis.pid_wait();
  pros::delay(10);
  driveFor(15, 70);
  turnTo(266, 70);
  lift.move_absolute(-200, -127);
  pros::delay(700);
  openClaw();
  pros::delay(300);
  claw.move(-127);
  /*turnTo(240, 70);
  driveFor(18, 80);
  chassis.pid_swing_set(ez::RIGHT_SWING, 180, 70);
  chassis.pid_wait_quick_chain();
  turnTo(337, -90);
  lift.move_absolute(600, 127);
  pros::delay(300);
  driveFor(10, 80);
  lift.move_absolute(0, -127);
  pros::delay(500);
  openClaw();*/
  // preload
  /*clawOpener.move(-127);
  lift.move_absolute(250, 127);
  pros::delay(10);
  chassis.pid_drive_set(24_in, 100);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  clawOpener.move(127);
  pros::delay(150);
  claw.brake();

  // toggle
  chassis.pid_drive_set(-24_in, 100);
  chassis.pid_wait();
  chassis.pid_turn_set(90_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-24_in,100);
  toggle.move(127);
  chassis.pid_wait();
  while ( currToggleColor(toggleColor.get_rgb()) != (int) isRed) {pros::delay(1);}
  toggle.brake();

  // pin cup stack 1
  chassis.pid_drive_set(12_in, 100);
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(24_in, 100);
  chassis.pid_wait();
  chassis.pid_turn_set(-90_deg, 100);
  clawOpener.move(127);
  claw.move(-127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 100);
  chassis.pid_wait();
  lift.move_absolute(580, 100);
  chassis.pid_drive_set(-12_in, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(90_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 100);
  chassis.pid_wait();
  claw.brake();
  lift.move_absolute(0, -127);
  pros::delay(50);
  clawOpener.move(-127);
  pros::delay(100);
  clawOpener.brake();

  // pin cup stack 2
  chassis.pid_drive_set(-12_in, 100);
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(48_in, 100);
  chassis.pid_wait();
  chassis.pid_turn_set(-90_deg, 100);
  clawOpener.move(127);
  claw.move(-127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 100);
  chassis.pid_wait();
  lift.move_absolute(900, 100);
  chassis.pid_drive_set(-12_in, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(90_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 100);
  chassis.pid_wait();
  claw.brake();
  lift.move_absolute(0, -127);
  pros::delay(50);
  clawOpener.move(-127);
  pros::delay(100);
  clawOpener.brake();
*/
}

// helper functions
int currToggleColor(pros::c::optical_rgb_s_t input) {
  int red[3] = {213, 22, 57};
  int blue[3] = {52, 164, 210};
  int yellow[3] = {224, 215, 86};
  double rgb[3] = {input.red, input.green, input.blue};
  double redDist = sqrt(pow(red[0] - rgb[0], 2) + pow(red[1] - rgb[1], 2) + pow(red[2] - rgb[2], 2));
  double blueDist = sqrt(pow(blue[0] - rgb[0], 2) + pow(blue[1] - rgb[1], 2) + pow(blue[2] - rgb[2], 2));
  double yellowDist = sqrt(pow(yellow[0] - rgb[0], 2) + pow(yellow[1] - rgb[1], 2) + pow(yellow[2] - rgb[2], 2));
  double minVal = min({redDist, blueDist, yellowDist});
  if (minVal == blueDist) {return 0;}
  if (minVal == redDist) {return 1;}
  return 2;
}

void toggleFlipRed() {
  int start = pros::millis();
  toggle.move(127);
  while (!isRedFunc() && pros::millis() - start < 2000) {
    std::printf("toggle hue: %f\n", toggleColor.get_hue());
    pros::delay(25);
  }
  //pros::delay(50);   // finish the flip, tune this
  //toggle.brake();
}

void toggleFlipBlue() {
  int start = pros::millis();
  toggle.move(127);
  while (!isBlueFunc() && pros::millis() - start < 2000) {
    pros::delay(25);
  }
  //pros::delay(50);   // finish the flip, tune this
  //toggle.brake();
}


// void toggleFlip(bool red) {
//   bool temp = isRed;
//   if (red) {set_red();}
//   else {set_blue();}
//   toggleFlip();
//   isRed = temp;
// }

void set_red() {isRed = true;}
void set_blue() {isRed = false;}

void VEX_SAWP() {
  // starting position: right next to toggle closest to alliance station
  // ideal partner auto: toggle and preload on alliance goal
  //
  // toggle
  // NOTE: any code to free the toggle from its "cage" should be placed here
  claw.move(-127);
  chassis.pid_drive_set(5_in, 127);
  chassis.pid_wait();
  toggle.move(-127);
  pros::delay(700);
  toggle.brake();
  chassis.pid_drive_set(-6_in, 127);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  pros::delay(250);
  //toggleFlipRed();

  toggle.move(127);
  pros::delay(600);
  toggle.brake();
  // preload
  chassis.pid_drive_set(5_in, 70);
  chassis.pid_wait();
  chassis.pid_swing_set(ez::LEFT_SWING, 90_deg, 100, 8);
  lift.move_absolute(200, 127);
  chassis.pid_wait_quick_chain();
  toggle.brake();
  chassis.pid_drive_set(12_in, 90);
  chassis.pid_wait();
  pros::delay(500);
  lift.move_absolute(0, -127);
  pros::delay(100);
  openClaw();
  pros::delay(500);
  closeClaw();
  // mid cup 1
  chassis.pid_drive_set(-16_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(45_deg, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(26_in, 30);
  chassis.pid_wait();
  //closeClaw();
  pros::delay(500);
  lift.move_absolute(500, 90);
  pros::delay(500);
  // score neutral goal 1
  chassis.pid_turn_set(142_deg, 40);
  chassis.pid_wait();
  chassis.pid_drive_set(12_in, 40);
  //lift.move_absolute(400, 127);
  chassis.pid_wait();
  lift.move_absolute(0, -70);
  openClaw();
  pros::delay(500);
  // wall cup 2
  chassis.pid_drive_set(-13_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(115_deg, 127);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_drive_set(36_in, 25);
  chassis.pid_wait();
  // line cup
  chassis.pid_drive_set(-24_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(45_deg, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(12_in, 127);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, 127, 30);
  lift.move_absolute(200, 127);
  chassis.pid_wait();
  lift.move_absolute(0, -127);
  openClaw();
  chassis.pid_drive_set(-12_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(270_deg, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(24_in, 127);
  chassis.pid_wait_until(12_in);
  closeClaw();
  lift.move_absolute(300, 127);
  lift.move_absolute(0, -127);





  // ANDREWS CODE BELOW
  /* lift.move_absolute(200, 127);
  chassis.pid_drive_set(12_in, 70);
  chassis.pid_wait();
  chassis.pid_turn_set(-63.4349488229_deg, 70);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(26.83281573_in, 70);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 20) {pros::delay(1);}
  clawOpener.set_value(1);
  pros::delay(20);
  chassis.pid_drive_set(-26.83281573_in, 70);
  chassis.pid_wait();
  // neutral goal 1
  chassis.pid_turn_set(90_deg, 70);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(24_in, 70);
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, 70);
  clawOpener.set_value(0);
  claw.move(-127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 50);
  chassis.pid_wait();
  lift.move_absolute(700, 127);
  chassis.pid_drive_set(-12_in, 70);
  while (lift.get_position() < 75) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, 70);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 70);
  lift.move_absolute(100, 32);
  chassis.pid_wait_quick();
  lift.move_absolute(100, 127);
  while (lift.get_position() > 135) {pros::delay(1);}
  clawOpener.set_value(1);
  pros::delay(20);*/
}

void VEX_Skills() {
  // toggle
  toggleFlipRed();
  // preload
  chassis.pid_swing_set(ez::RIGHT_SWING, -90, SWING_SPEED);
  lift.move_absolute(200, 127);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 20) {pros::delay(1);}
  openClaw();
  pros::delay(10);
  // alliance goal
    // wall
  chassis.pid_drive_set(-12_in, 90);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_turn_set(-153.434948823_deg, TURN_SPEED); // -(90+atan(2))
  chassis.pid_wait_quick_chain();
  claw.move(-127);
  chassis.pid_drive_set(26.83281573_in, DRIVE_SPEED); // 12sqrt5
  chassis.pid_wait();
  lift.move_absolute(200, 127);
  chassis.pid_drive_set(-26.83281573_in, DRIVE_SPEED, true); // -12sqrt5
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 20) {pros::delay(1);}
  openClaw();
  pros::delay(10);
    // neutral line north
  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
  openClaw();
  chassis.pid_turn_set(-63.4349488229_deg, TURN_SPEED); // -atan(2)
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(26.83281573_in, DRIVE_SPEED); // 12sqrt5
  claw.move(-127);
  lift.move_absolute(400, 127);
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, TURN_SPEED, true);
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(24_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 200) {pros::delay(1);}
  openClaw();
  pros::delay(10);
    // neutral line south
  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_turn_set(-116.565051177_deg, TURN_SPEED); // -(90+atan(1/2))
  closeClaw();
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(26.83281573_in, DRIVE_SPEED); // 12sqrt5
  claw.move(-127);
  chassis.pid_wait();
  chassis.pid_turn_set(90_deg, TURN_SPEED, true);
  lift.move_absolute(600, 127);
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(24_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 400) {pros::delay(1);}
  openClaw();
  pros::delay(10);
    // loader
  chassis.pid_drive_set(-36_in, DRIVE_SPEED);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  claw.move(-127);
  chassis.pid_drive_set(24_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait_until(1_in);
  lift.move_absolute(800, 127);
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait();
  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(36_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 600) {pros::delay(1);}
  openClaw();
  
  // neutral goal
    // migration
  chassis.pid_drive_set(-24_in, DRIVE_SPEED);
  chassis.pid_wait_quick();
  closeClaw();
  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick();
  chassis.pid_drive_set(16.9705627485_in, DRIVE_SPEED);
  chassis.pid_wait_quick();
  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(96_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, DRIVE_SPEED);
  chassis.pid_wait_quick_chain();
    // loader loop
  for (int pins = 0; pins < 5; pins++) {
    chassis.pid_drive_set(24_in, DRIVE_SPEED);
    claw.move(-127);
    chassis.pid_wait();
    chassis.pid_drive_set(-24_in, DRIVE_SPEED);
    chassis.pid_wait_until(1_in);
    lift.move_absolute(200*max(pins,1), 127);
    while (lift.get_position() < 20) {pros::delay(1);}
    claw.brake();
    chassis.pid_wait();
    chassis.pid_turn_set(-90_deg, TURN_SPEED);
    chassis.pid_wait_quick_chain();
    chassis.pid_drive_set(24_in, DRIVE_SPEED);
    lift.move_absolute(0, 127);
    while (lift.get_position() > 200*max(pins-1,0) + 20) {pros::delay(1);}
    openClaw();
    pros::delay(10);
    chassis.pid_drive_set(-24_in, DRIVE_SPEED);
    chassis.pid_wait();
    chassis.pid_turn_set(180_deg, TURN_SPEED);
    closeClaw();
    chassis.pid_wait_quick_chain();
  }
  // center goal
    // loader
  chassis.pid_drive_set(24_in, DRIVE_SPEED);
  claw.move(-127);
  chassis.pid_wait();
  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait_until(1_in);
  lift.move_absolute(300, 127);
  chassis.pid_wait();
  claw.brake();
  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(84.8528137424_in, DRIVE_SPEED); // 60sqrt2
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 100) {pros::delay(1);}
  openClaw();
  pros::delay(10);
    // neutral line south
  chassis.pid_drive_set(-33.941125497_in, DRIVE_SPEED);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(48_in, DRIVE_SPEED);
  claw.move(-127);
  chassis.pid_wait();
  lift.move_absolute(300, 127);
  chassis.pid_turn_set(-135_deg, TURN_SPEED);
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(33.941125497_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 250) {pros::delay(1);}
  openClaw();
  pros::delay(10);
    // neutral line north
  chassis.pid_drive_set(-33.941125497_in, DRIVE_SPEED);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_turn_relative_set(180_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  claw.move(-127);
  chassis.pid_drive_set(33.941125497_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(500, 127);
  chassis.pid_turn_relative_set(180_deg, TURN_SPEED);
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(67.8822509939_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 300) {pros::delay(1);}
  openClaw();
  pros::delay(10);
    // wall
  chassis.pid_drive_set(-67.8822509939_in, DRIVE_SPEED);
  chassis.pid_wait();
  closeClaw();
  chassis.pid_turn_set(135_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  claw.move(-127);
  chassis.pid_drive_set(33.941125497_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(700, 127);
  chassis.pid_drive_set(-33.941125497_in, DRIVE_SPEED, true);
  while (lift.get_position() < 20) {pros::delay(1);}
  claw.brake();
  chassis.pid_wait();
  chassis.pid_turn_set(-135_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-67.8822509939_in, DRIVE_SPEED);
  chassis.pid_wait();
  lift.move_absolute(0, 127);
  while (lift.get_position() > 500) {pros::delay(1);}
  openClaw();
  pros::delay(10);


}

// macro with lift positions
int liftMacro(std::string goal, int cups = 0, bool isApproaching = false) {return 0;}
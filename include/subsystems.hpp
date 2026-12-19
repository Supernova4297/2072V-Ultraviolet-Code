// subsystems.hpp

#pragma once

#include "EZ-Template/api.hpp" // IWYU pragma: keep
#include "api.h" // IWYU pragma: keep
extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

inline pros::Motor clawOpener(6); // controls middle motor
inline pros::MotorGroup clawFlexWheels({10, -8}); // controls the flex wheels
inline pros::MotorGroup claw ({6,10,-8}); // controls entire lift system
inline pros::Motor liftLeft(-13);
inline pros::Motor liftRight(16);
inline pros::MotorGroup lift({-13, 16});
inline pros::Motor toggle(-9);
// sensors
inline pros::Distance clawDistance(2);
inline pros::Rotation liftTracker(10);
inline pros::Optical  toggleColor(21);
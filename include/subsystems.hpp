// subsystems.hpp

#pragma once

#include "EZ-Template/api.hpp" // IWYU pragma: keep
#include "api.h" // IWYU pragma: keep
extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

inline pros::Motor clawOpener(6); // controls middle motor
inline pros::MotorGroup clawFlexWheels({-8, 10}); // controls the flex wheels
inline pros::MotorGroup claw ({6,-8,10}); // controls entire lift system
inline pros::Motor liftLeft(16);
inline pros::Motor liftRight(-13);
inline pros::MotorGroup lift({16, -13});
inline pros::Motor toggle(1);
// sensors
inline pros::Optical  toggleColor(21);
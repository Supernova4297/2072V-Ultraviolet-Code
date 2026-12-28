// subsystems.hpp

#pragma once

#include "EZ-Template/api.hpp" // IWYU pragma: keep
#include "api.h" // IWYU pragma: keep
#include "pros/adi.hpp"
#include "subsystems.hpp"
extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

inline pros::Motor claw(6);
inline pros::Motor liftLeft(16);
inline pros::Motor liftRight(-13);
inline pros::MotorGroup lift({16, -13});
inline pros::Motor toggle(1);
// sensors
inline pros::Optical  toggleColor(21);
// pistons
inline pros::adi::DigitalOut clawOpener('A');
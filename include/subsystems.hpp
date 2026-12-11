// subsystems.hpp

#pragma once

#include "EZ-Template/api.hpp" // IWYU pragma: keep
#include "api.h" // IWYU pragma: keep
extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

inline pros::Motor claw(-1);
inline pros::Motor liftLeft(-14);
inline pros::Motor liftRight(17);
inline pros::MotorGroup lift({-14, 17});
inline pros::Motor toggle(9);
// sensors
inline pros::Distance clawDistance(2);
inline pros::Rotation liftTracker(10);
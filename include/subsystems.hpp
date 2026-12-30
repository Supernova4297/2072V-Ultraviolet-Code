// subsystems.hpp

#pragma once

#include "EZ-Template/api.hpp" // IWYU pragma: keep
#include "EZ-Template/piston.hpp"
#include "api.h" // IWYU pragma: keep
#include "pros/adi.hpp"
#include "pros/rotation.hpp"
#include "subsystems.hpp"
extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

inline pros::Motor claw(15);
inline pros::Motor liftLeft(19);
inline pros::Motor liftRight(-12);
inline pros::MotorGroup lift({19, -12});
inline pros::Motor toggle(18);
// sensors
inline pros::Rotation liftSensor(17);
inline pros::Optical  toggleColor(7);
// pistons
inline pros::adi::DigitalOut clawOpener({14, 'A'}, false);
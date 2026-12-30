#pragma once

#include "autons.hpp" // IWYU pragma: keep
#include "main.h" // IWYU pragma: keep
void default_constants();

void drive_example();
void turn_example();
void drive_and_turn();
void wait_until_change_speed();
void swing_example();
void motion_chaining();
void combining_movements();
void interfered_example();
void odom_drive_example();
void odom_pure_pursuit_example();
void odom_pure_pursuit_wait_until_example();
void odom_boomerang_example();
void odom_boomerang_injected_pure_pursuit_example();
void measure_offsets();

// void RECF_Right();
// void RECF_Right_Quick();
// void RECF_Left();
// void RECF_Skills();
void VEX_Right();
void VEX_Left();
void VEX_SAWP();
// color selecting functions
void set_red();
void set_blue();
// testing funcs
bool isRedFunc();
bool isYellowFunc();
bool isBlueFunc();
int currToggleColor(pros::c::optical_rgb_s_t input);
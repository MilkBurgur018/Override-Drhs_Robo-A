#pragma once
#include "main.h"
#include "lemlib/api.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"

extern int AutonIndex;                 // selected auton slot, -1 = none selected
extern bool spin_state;
extern bool intk_state;
extern bool mode;
extern bool autonDebugRunning;         // true while the UI debug screen is running an auton (opcontrol pauses)
extern int banshee_pos_bool;          // defined in main.cpp, toggled by B

extern pros::Controller master;

extern pros::MotorGroup left_mg;
extern pros::MotorGroup right_mg;
extern pros::MotorGroup lift;
extern pros::Motor claw_angle;
extern pros::Motor banshee;
extern pros::MotorGroup intake;

extern lemlib::Drivetrain drivetrain;

extern pros::Imu imu;

extern pros::Rotation para_rot;
extern pros::Rotation the_hozzy_one;

extern lemlib::TrackingWheel VTW;
extern lemlib::TrackingWheel HTW;

extern lemlib::OdomSensors sensors;

extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;

extern lemlib::Chassis chassis;

void bump(int power, int ms);
void qturn(int left, int right, int ms);
void move_in(double inches, double speed_coefficient = 1.0); //non-odom
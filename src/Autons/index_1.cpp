#include "main.h"
#include "globals.hpp"
#include "auton.hpp"

void index_1() {
    // set position to x:0, y:0, heading:0 ADJUST BASED ON ROBOT STARTING POSITION
    chassis.setPose(0, 0, 0);
    chassis.tank(127, 127);
    pros::delay(40);
    chassis.tank(-127,-127);
    pros::delay(40);
    chassis.tank(127, 127);
    pros::delay(40);
    chassis.tank(-127,-127);
}
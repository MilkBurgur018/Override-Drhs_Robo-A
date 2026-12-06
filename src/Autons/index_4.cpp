#include "main.h"
#include "globals.hpp"
#include "auton.hpp"
#include "UI.hpp"

void index_4() {
    UI_Log("skills (index_4)");
    chassis.setPose(270,0,0);
    claw_angle.move_absolute(-1100, 100);
    banshee.move_voltage(-12000);
    lift.move_absolute(1205, 100);
    move_in(-54.5);
    chassis.turnToHeading(45,6000);
    chassis.waitUntilDone();
    bump(127,800);
    pros::delay(30);
    bump(-50, 40);
    banshee.move_voltage(12000);
    pros::delay(3000);
    banshee.move_voltage(0);
    //score
    }

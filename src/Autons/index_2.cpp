#include "main.h"
#include "globals.hpp"
#include "auton.hpp"
#include "UI.hpp"

ASSET(N_get_pin_txt);
ASSET(N_get_goal_txt);
ASSET(N_get_goal2_txt);

void index_2() {
    UI_Log("only toggle btw (index_1)");
    // set position to x:0, y:0, heading:0 ADJUST BASED ON ROBOT STARTING POSITION
    chassis.setPose(-62.5, 0, 270);
    bump(-12000, 700);//move foawrd quickly
    chassis.turnToHeading(90,6000);
    chassis.waitUntilDone();
    bump(-12000, 800);
    pros::delay(200);
    bump(12000, 500);
    pros::delay(200);
    bump(-12000, 800);
    pros::delay(200);
    bump(12000, 300);
    
    /*
    chassis.follow(N_get_goal_txt,15 ,6000, true, true);
    //goal preload
    chassis.waitUntilDone();
    chassis.moveToPoint(-47, -9, 6000, {.forwards = false});
    chassis.waitUntilDone();
    chassis.turnToHeading(90, 6000);
    chassis.waitUntilDone();
    chassis.follow(N_get_pin_txt, 15, 6000, true, true);
    //pick up pin
    chassis.waitUntilDone();
    chassis.moveToPoint(-23.5, -9, 6000, {.forwards = false});
    chassis.waitUntilDone();
    chassis.turnToHeading(270, 6000);
    chassis.waitUntilDone();
    chassis.follow(N_get_goal2_txt, 15, 6000, true, true);
    chassis.waitUntilDone();
    // goal again.
    */
}
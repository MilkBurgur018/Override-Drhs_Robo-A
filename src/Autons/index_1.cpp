#include "main.h"
#include "globals.hpp"
#include "auton.hpp"

ASSET(get_pin_txt); //load jerry path. PURE PURSUIT GOEESS HARDD AF.
ASSET(get_goal_txt);

void index_1() {
    // set position to x:0, y:0, heading:0 ADJUST BASED ON ROBOT STARTING POSITION
    //set position: orgin at feild center. 0° is north or +Y and 90° is east or +X. setPose(x, y, heading). Check Jerryio path in static to find start pos. robot is 12x12in bev.
    chassis.setPose(-64, 0, 90);
    //foward and back ~6in x2.
    bump(127, 40); //前
    bump(-127, 40); //後
    bump(127, 40); //前
    bump(-127, 40); //後
    chassis.setPose(-64, 0, 90); //chassis pose restatement. change -64 to average of distance from start when in contace with bumps and/or after bumps.
    //chassis.follow is like super complex. check readmd...
    chassis.follow(get_pin_txt, 15, 6000, true, true); //get pin, 15in lookahead, max 6s, foward, and asynchronous.
    //get motor pos to banshee claw up pin. and spin banshee.
    //lift.move_absolute();
    //claw_angle.move_absolute();
    //banshee.move();
    //whilst move, set lift pos for pickup.
    chassis.waitUntilDone(); //wait for the previous movement to complete before starting picing up.
    //then pick up
    //end pos should be (-23.5, -17.75, 180) after path 1.
    chassis.moveToPoint(-23.5, -10, 180, {.forwards = false}); //move back 7.75in
    //start lifing motor here?
    chassis.waitUntilDone();
    chassis.turnToHeading(-90,180); //face west.
    chassis.waitUntilDone();
    chassis.follow(get_goal_txt, 15, 6000, true, true); //follow goal path, 15in lookahead, max 6s, foward, and asynchronous.
    chassis.waitUntilDone(); //wait for the goal path to complete before any further actions.
    //then drop the pin at the goal location.
}
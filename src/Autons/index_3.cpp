#include "main.h"
#include "globals.hpp"
#include "auton.hpp"
#include "UI.hpp"

void index_3() {
    UI_Log("non-lemlib auton is running. ODOM IS NOT USED (index_3)");
    chassis.setPose(0, 0, 270);
    move_in(-7.5);
    chassis.turnToHeading(90,6000);
    chassis.waitUntilDone();
    move_in(-7.5);
    move_in(7.5);
    move_in(-7.5);
    move_in(15.5);
    chassis.turnToHeading(180,6000);
    chassis.waitUntilDone();
    move_in(16);
    //drop pin here.
    move_in(-16);
    chassis.turnToHeading(135,6000);
    chassis.waitUntilDone();
    move_in(26.16);
    //pick pin
    move_in(-26.16);
    chassis.turnToHeading(180,6000);
    chassis.waitUntilDone();
    move_in(16);
    //drop pin here.
}

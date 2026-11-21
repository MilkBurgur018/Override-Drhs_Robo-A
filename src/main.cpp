#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "globals.hpp"
#include "auton.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "UI.hpp"
#include "pros/motors.hpp"

bool banshee_pos_bool = false;

void on_center_button() {

}

void initialize() {
	lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    UI_Init();

}

//disabled robot state
void disabled() {}

//post init pre auton state
void competition_initialize() {}

//auton
void autonomous() {
	switch (AutonIndex) {
		case 0:
			kP_kD_Calibration();
		case 1:
			index_1();
		case 2:
			index_2();
	}
}

//driver
void opcontrol() {
	while (true) {
		// Arcade control scheme
		int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);		
		chassis.arcade(leftY, rightX, false, 0.75);    //75% priority on steering
		//start if statement controls
		//banshee angle toggle
		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)){
			if(banshee_pos_bool){
			claw_angle.move_relative(0,200);//vel 200 pos ?
			banshee_pos_bool = false;
			} else {
			claw_angle.move_relative(0,200);//vel 200 pos ?
			banshee_pos_bool = true;
			}
		}
		//lift control
		if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
			lift.move_voltage(12000);
		} else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
			lift.move_voltage(-12000);
		} else {
			lift.move_velocity(0);
		}
		//claw spin
		if(master.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
			banshee.move_voltage(12000);
		} else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
			banshee.move_voltage(-12000);
		} else {
			banshee.move_velocity(0);
		}

		
		pros::delay(20);                               // Run for 20 ms then update
	}
}

//TODO: kP kD tune
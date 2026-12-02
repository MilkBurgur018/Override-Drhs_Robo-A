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

    UI_Init();            // brain touchscreen first, so it's visible while the IMU calibrates
    chassis.calibrate();  // IMU + odometry (blocks ~3s). Without this getPose() stays at 0
}

//disabled robot state
void disabled() {}

//post init pre auton state
void competition_initialize() {}

//auton
void autonomous() {
	// the touchscreen sets AutonIndex; -1 = nothing selected, so do nothing
	if (AutonIndex < 0 || AutonIndex >= AUTON_SLOTS || autons[AutonIndex].run == nullptr) {
		UI_Log("Auton: nothing selected, skipping");
		return;
	}
	UI_Log("Auton start: %s", autons[AutonIndex].name);
	autons[AutonIndex].run();
	UI_Log("Auton finished");
}

//driver
void opcontrol() {
	while (true) {
		// the UI's Auton Debug screen is running an auton - don't fight it for the motors
		if (autonDebugRunning) { pros::delay(20); continue; }

		// Arcade control scheme
		int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);		
		chassis.arcade(leftY, rightX, false, 0.75);    //75% priority on steering
		//start if statement controls
		//banshee angle toggle
		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)){
			if(banshee_pos_bool){
			claw_angle.move_absolute(-600,100);//vel 200 pos ?
			banshee_pos_bool = false;
			} else {
			claw_angle.move_absolute(0,100);//vel 200 pos ?
			banshee_pos_bool = true;
			}
		}
		//lift control
		if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
			lift.move_voltage(-12000);
		} else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
			lift.move_voltage(12000);
		} else {
			lift.move_velocity(0);
		}
		//claw spin
		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)){
			if(spin_state=0){
				spin_state=1;
				banshee.move_voltage(12000);
			} else if(spin_state=1){
				spin_state=2;
				banshee.move_voltage(-12000);
			} else if(spin_state=2){
				spin_state=0;
				banshee.move_velocity(0);
			}
		}
		//intake
		if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)){
			if(intk_state=0){
				intk_state=1;
				intake.move_voltage(12000);
			} else if(intk_state=1){
				intk_state=2;
				intake.move_voltage(-12000);
			} else if(intk_state=2){
				intk_state=0;
				intake.move_velocity(0);
			}
		}
	//-3480 pos for lift, motor 1, -300 for motor 5. deg	
		pros::delay(20);                               // Run for 20 ms then update
	}
}

//TODO: kP kD tune
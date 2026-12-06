#include "globals.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include <numbers>

int AutonIndex; //defualt = 4 
int banshee_pos_bool = 0;         // -1 = nothing selected on the touchscreen yet =
bool spin_state = false;
bool intk_state = false;
bool mode = false;
bool autonDebugRunning = false;
//TO:DO determine IMU reversal, VTW is reversed, HTw is also reversed.
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_mg({-3, -4}, pros::MotorGearset::green);// left chassis mg
pros::MotorGroup right_mg({7, 13}, pros::MotorGearset::green);// right chassis mg
pros::MotorGroup lift({-1, 11}, pros::MotorGearset::green); //lift motor group, normal greens
pros::Motor claw_angle(5, pros::MotorGearset::green); //claw angler half motor (green = motor)
pros::Motor banshee(-19, pros::MotorGearset::green); //banshee claw op motor (二分の一)
pros::MotorGroup intake({18,-20}, pros::MotorGearset::green);

//pros::adi::Pneumatics claw('A', false); OLD
// drivetrain settings
lemlib::Drivetrain drivetrain(&left_mg,                      // left motor group
                               &right_mg,                    // right motor group
                               13.375,                           // track width (inches)
                               lemlib::Omniwheel::OLD_325,     // wheel diameter
                               80,                          // drivetrain rpm — green with 24:60 reduction : 200->80
                               2                             // horizontal drift — PLACEHOLDER
);


pros::Imu imu(10); //imu port
//rotation sensors
pros::Rotation para_rot(9);  //parallel rotation sensor
pros::Rotation the_hozzy_one(-8); //the horizontal rotation sensor (horizontal drift)
//Tracking Wheels init
//VTW is Center -1in to the back side of bot, HTW is 4.5" behind tracking center relative to the front of the robot (banshee is front)
lemlib::TrackingWheel VTW(&para_rot, lemlib::Omniwheel::OLD_325, -1);
lemlib::TrackingWheel HTW(&the_hozzy_one, lemlib::Omniwheel::OLD_325, -4.5);
//config
lemlib::OdomSensors sensors(&VTW, // vertical tracking wheel 1
                            nullptr, // vertical tracking wheel 2
                            &HTW, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2
                            &imu // inertial sensor
);
//PID config
// lateral PID controller
lemlib::ControllerSettings lateral_controller(15, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              11, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(4, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              15, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);
// reverted sigmoid stick expo curve for throttle
lemlib::ExpoDriveCurve throttle_curve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);
//steering RSSEC
lemlib::ExpoDriveCurve steer_curve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);
// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors, // odometry sensors
                        &throttle_curve, 
                        &steer_curve
);

//Short auton funcs. 
void bump(int power, int ms) {
    chassis.arcade(power, 0, true);
    pros::delay(ms);
    chassis.arcade(0, 0, true);
}
void qturn(int left, int right, int ms) {
    chassis.tank(left, right, false);
    pros::delay(ms);
    chassis.tank(0, 0, false);
}
void move_in(double inches, double speed_coefficient){ //non-odom
    const double in_deg = 3.25 * (std::numbers::pi) / 360 * (24.0/60.0); // wheel diameter * pi / 360 deg * (wheel rpm / motor rpm) converts in to motor deg. 
    int dir = inches > 0 ? 1 : -1;
    double dist = fabs(inches);

    double target = imu.get_rotation();
    left_mg.tare_position();
    right_mg.tare_position();
    
    double fast = 127*std::clamp(speed_coefficient, 0.0, 1.0);
    double slow = std::min(50.0, fast);

    for (int t = 0; t < 4000; t += 10){
        double pos = (left_mg.get_position_all()[0] + right_mg.get_position_all()[0]) / 2 * in_deg;
        double travelled = pos * dir;
        if (travelled >= dist * 6) break;

        double s = (dist - travelled > 6) ? fast : slow;
        double turn = 2 * (target - imu.get_rotation());

        left_mg.move(dir * s + turn);
        right_mg.move(dir * s - turn);
        pros::delay(10);
    }
    left_mg.brake();
    right_mg.brake();
}

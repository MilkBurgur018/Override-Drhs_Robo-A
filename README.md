# Override-Drhs_Robo-A
DRHS Robotics A team's Robotics repository in PROS C++

To install this code into the VEX V5 brain, get the latest commit by pressing the green or blue code button at the top right and then click on download zip.

Make sure you have Visual Studios Code with the PROS (Perdue Robotics Operating System) extention which should also include the Vex and C++ extention.

Go-to file on top left and press open folder. Select the downloaded folder AFTER UNZIPPING.

Click on the PROS Icon on the left and then press Build and upload whilst the computer is plugged into the brain (THAT IS **ON** VIA A BATTERY) that you want programed. Cleaning is optional but is good to clear cache.

# For Acsess...
For editing perms, ask me @milkburgur_018 on Discord to get collaborator perms. YOU WILL NEED A GITHUB ACCT TO DO THIS.

# Current Controls

- Y for spin banshee and intake toggle (binary)
- A for banshee spin toggle (Reversal)
- X for Intake spin toggle (Reversal)
- B for Banshee angle toggle (binary or more pos if needed)
- L1 for Lift up
- L2 for lift down

- Left Dt: port 3&4
- Right Dt: port 7&13
- lift: port 1&11
- claw angle: port 5
- banshee spin: port 19
- intake motor group: 18&20
- Interial Sensor: 10
- Vertical Rot Sensor: -19
- Horizontal Rot Sensor: -20

```cpp
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_mg({-3, -4}, pros::MotorGearset::green);// left chassis mg
pros::MotorGroup right_mg({7, 13}, pros::MotorGearset::green);// right chassis mg
pros::MotorGroup lift({-1, 11}, pros::MotorGearset::green); //lift motor group, normal greens
pros::Motor claw_angle(5, pros::MotorGearset::green); //claw angler half motor (green = motor)
pros::Motor banshee(-19, pros::MotorGearset::green); //banshee claw op motor (二分の一)
pros::MotorGroup intake({18,-20}, pros::MotorGearset::green);
pros::Imu imu(10); //imu port
pros::Rotation para_rot(-19);  //parallel rotation sensor
pros::Rotation the_hozzy_one(-20); // its the hozzy one
```

Split arcade with 75% throttle priority (i think)

```cpp
chassis.follow(path, lookahead, timeout, forwards, async);
//             str,  float,     int,     bool,     bool
//what it do???????? it complex as shii
```
- path is jerryio path asset name (eg. get_pin_txt)
- lookahead is like path huggin loosenes. higher the looser and the lower the tighter. 15-20 may be less accurate but will compensate bad start pos better. 6-10 can wobble is odom is noisy but is more accurate.
- timeout is max time path is allowed to run
- fowards (default is true) and its firguring weather robot is driving foawrds or backwards
- async (defult is true) and it determines if the robot should do something while following path or nah. true is asynchronous.
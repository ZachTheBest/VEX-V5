/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       C:\Users\prana                                            */
/*    Created:      Tue Feb 06 2024                                           */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/


// ---- START VEXCODE CONFIGURED DEVICES ----
// Robot Configuration:
// [Name]               [Type]        [Port(s)]
// Controller1          controller                   
// ---- END VEXCODE CONFIGURED DEVICES ----


#include "vex.h"
#include "vex.h"


using namespace vex;
using signature = vision::signature;
using code = vision::code;


// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;


// VEXcode device constructors
motor leftMotorA = motor(PORT11, ratio6_1, true);
motor leftMotorB = motor(PORT12, ratio6_1, true);
motor leftMotorC = motor(PORT15, ratio6_1, true);
motor_group LeftDriveSmart = motor_group(leftMotorA, leftMotorB, leftMotorC);
motor rightMotorA = motor(PORT18, ratio6_1, false);
motor rightMotorB = motor(PORT19, ratio6_1, false);
motor rightMotorC = motor(PORT20, ratio6_1, false);
motor_group RightDriveSmart = motor_group(rightMotorA, rightMotorB, rightMotorC);
drivetrain Drivetrain = drivetrain(LeftDriveSmart, RightDriveSmart, 299.24, 295, 40, mm, 0.75);
controller Controller1 = controller(primary);
motor Intake = motor(PORT16, ratio18_1, false);
motor Flywheel = motor(PORT17, ratio6_1, false);
digital_out RightWingSolenoid = digital_out(Brain.ThreeWirePort.A);
digital_out LeftWingSolenoid = digital_out(Brain.ThreeWirePort.B);


// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;
// define variables used for controlling motors based on controller inputs
bool DrivetrainLNeedsToBeStopped_Controller1 = true;
bool DrivetrainRNeedsToBeStopped_Controller1 = true;


// define a task that will handle monitoring inputs from Controller1
int rc_auto_loop_function_Controller1() {
 // process the controller input every 20 milliseconds
 // update the motors based on the input values
 while(true) {
   if(RemoteControlCodeEnabled) {
     // calculate the drivetrain motor velocities from the controller joystick axies
     // left = Axis3 + Axis1
     // right = Axis3 - Axis1
     int drivetrainLeftSideSpeed = Controller1.Axis3.position() + Controller1.Axis1.position();
     int drivetrainRightSideSpeed = Controller1.Axis3.position() - Controller1.Axis1.position();
    
     // check if the value is inside of the deadband range
     if (drivetrainLeftSideSpeed < 5 && drivetrainLeftSideSpeed > -5) {
       // check if the left motor has already been stopped
       if (DrivetrainLNeedsToBeStopped_Controller1) {
         // stop the left drive motor
         LeftDriveSmart.stop();
         // tell the code that the left motor has been stopped
         DrivetrainLNeedsToBeStopped_Controller1 = false;
       }
     } else {
       // reset the toggle so that the deadband code knows to stop the left motor nexttime the input is in the deadband range
       DrivetrainLNeedsToBeStopped_Controller1 = true;
     }
     // check if the value is inside of the deadband range
     if (drivetrainRightSideSpeed < 5 && drivetrainRightSideSpeed > -5) {
       // check if the right motor has already been stopped
       if (DrivetrainRNeedsToBeStopped_Controller1) {
         // stop the right drive motor
         RightDriveSmart.stop();
         // tell the code that the right motor has been stopped
         DrivetrainRNeedsToBeStopped_Controller1 = false;
       }
     } else {
       // reset the toggle so that the deadband code knows to stop the right motor next time the input is in the deadband range
       DrivetrainRNeedsToBeStopped_Controller1 = true;
     }
    
     // only tell the left drive motor to spin if the values are not in the deadband range
     if (DrivetrainLNeedsToBeStopped_Controller1) {
       LeftDriveSmart.setVelocity(drivetrainLeftSideSpeed, percent);
       LeftDriveSmart.spin(forward);
     }
     // only tell the right drive motor to spin if the values are not in the deadband range
     if (DrivetrainRNeedsToBeStopped_Controller1) {
       RightDriveSmart.setVelocity(drivetrainRightSideSpeed, percent);
       RightDriveSmart.spin(forward);
     }
   }
   // wait before repeating the process
   wait(20, msec);
 }
 return 0;
}


/**
* Used to initialize code/tasks/devices added using tools in VEXcode Pro.
*
* This should be called at the start of your int main function.
*/
void vexcodeInit( void ) {
 task rc_auto_loop_task_Controller1(rc_auto_loop_function_Controller1);
}
// Allows for easier use of the VEX Library
using namespace vex;
extern int rc_auto_loop_function_Controller1();
competition Competition;


float myVariable, FlywheelDirection, Drivedirection, LeftWing, RightWingCheck, LeftWingCheck;


// "when driver control" hat block
int ondriver_drivercontrol_0() {
 Drivetrain.setDriveVelocity(100.0, percent);
 while (true) {
   if (Controller1.ButtonL1.pressing()) {
     Intake.spin(forward);
   }
   if (Controller1.ButtonL2.pressing()) {
     Intake.spin(reverse);
   }
   if (Controller1.ButtonR1.pressing()) {
     FlywheelDirection = FlywheelDirection + 1.0;
     Flywheel.setVelocity(100.0, percent);
     Flywheel.spin(forward);
   }
   if (Controller1.ButtonR2.pressing()) {
     Intake.stop();
     Flywheel.stop();
     Drivetrain.stop();
   }
   if (Controller1.ButtonLeft.pressing()) {
     LeftWingSolenoid.set(false);
     RightWingSolenoid.set(false);
   }
   if (Controller1.ButtonRight.pressing()) {
     LeftWingSolenoid.set(true);
     RightWingSolenoid.set(true);
   }
 wait(5, msec);
 }
 return 0;
}


// "when started" hat block
int whenStarted1() {
 FlywheelDirection = 0.0;
 LeftWingCheck = 0.0;
 RightWingCheck = 0.0;
 Drivetrain.setStopping(coast);
 Intake.setVelocity(100.0, percent);
 Flywheel.setVelocity(100.0, percent);
 return 0;
}


// "when autonomous" hat block
int onauton_autonomous_0() {
 Drivetrain.setDriveVelocity(50.0, percent);
 Drivetrain.setTurnVelocity(50.0, percent);
 Drivetrain.setStopping(brake);
 Drivetrain.driveFor(reverse, 50.0, inches, true);
 Drivetrain.driveFor(forward, 10.0, inches, true);
 Drivetrain.driveFor(reverse, 12.0, inches, true);
 Drivetrain.setStopping(coast);
 return 0;
}




void VEXcode_driver_task() {
 // Start the driver control tasks....
 vex::task drive0(ondriver_drivercontrol_0);
 vex::task drive1(rc_auto_loop_function_Controller1);
  while(Competition.isDriverControl() && Competition.isEnabled()) {this_thread::sleep_for(10);}
 drive1.stop();
 //rc_auto_loop_task_Controller1.stop();
 return;
}


void VEXcode_auton_task() {
 // Start the auton control tasks....
 vex::task auto0(onauton_autonomous_0);
 while(Competition.isAutonomous() && Competition.isEnabled()) {this_thread::sleep_for(10);}
 auto0.stop();
 return;




 }






int main() {
 vex::competition::bStopTasksBetweenModes = false;
 Competition.autonomous(VEXcode_auton_task);
 Competition.drivercontrol(VEXcode_driver_task);


 // register event handlers
 wait(15, msec);
 // post event registration


 // set default print color to black
 printf("\033[30m");
 printf("In main\n");




 // wait for rotation sensor to fully initialize
 wait(30, msec);


 whenStarted1();
}
#include "main.h" 
#include "lemlib/chassis/chassis.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "lemlib/api.hpp" 
#include "pros/misc.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include <cmath>

//----------Permanent Variable Declarations----------//
const int movementTime = 1500;
const int targetinches = 14; //Target height for the cascade lift in inches
const int firstPinHeight = 10;
//--------------------------------------------------//

// ----------- INIT PORTS FOR ROBOT MODULES ----------- //
// drivetrain port constants (negative = reversed)
constexpr int LDT_MOTOR_F = -2; // left front drive motor
constexpr int LDT_MOTOR_B = 4;  // left back/middle drive motor
constexpr int LDT_MOTOR_U = -6; // left upper drive motor
constexpr int RDT_MOTOR_F = 3;  // right front drive motor
constexpr int RDT_MOTOR_B = 5;  // right back/middle drive motor
constexpr int RDT_MOTOR_U = -7; // right upper drive motor

// collector & cascade lift port constants
constexpr int FIRST_COLLECTOR_PORT = 16;  // front bottom collector
constexpr int SECOND_COLLECTOR_PORT = 12; // back collector
constexpr int THIRD_COLLECTOR_PORT = -11; // front top collector (reversed)

// CASCADE LIFT MOTORS CHECK LIFT PORTS, MOTOR COLOR, AND IF THEY ARE REVERSED OR NOT. (CHECK)
constexpr int LIFT_MOTOR_L_PORT = -8;     // left cascade lift motor (reversed)
constexpr int LIFT_MOTOR_R_PORT = 17;      // right cascade lift motor

// claw port constants (CHECK PORTS)
// constexpr int CLAW_MOTOR_PORT = 15;             // claw motor (check port)
// constexpr int CLAW_ORIENTATION_MOTOR_PORT = 14; // claw orientation motor (check port)

// sensor port constants
constexpr int IMU_PORT = 10;            // inertial sensor
constexpr int HORIZONTAL_ENC_PORT = 20; // horizontal tracking wheel
constexpr int VERTICAL_ENC_PORT = -9;   // vertical tracking wheel (reversed)

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({LDT_MOTOR_F, LDT_MOTOR_B, LDT_MOTOR_U}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({RDT_MOTOR_F, RDT_MOTOR_B, RDT_MOTOR_U}, pros::MotorGearset::blue);
// collectors
pros::Motor FirstCollector(FIRST_COLLECTOR_PORT, pros::MotorGearset::blue); // front bottom collector
pros::Motor SecondCollector(SECOND_COLLECTOR_PORT, pros::MotorGearset::blue);  // back collector
pros::Motor ThirdCollector(THIRD_COLLECTOR_PORT, pros::MotorGearset::blue);  // front top collector

// cascade lift 
pros::MotorGroup cascadeLiftMotors({LIFT_MOTOR_L_PORT, LIFT_MOTOR_R_PORT}, pros::MotorGearset::green);

// claw
// pros::Motor claw(CLAW_MOTOR_PORT, pros::MotorGearset::blue); // Assuming port 15 for the claw motor
// pros::Motor clawOrientationMotor(CLAW_ORIENTATION_MOTOR_PORT, pros::MotorGearset::blue); // Assuming port 14 for the claw orientation motor

// sensors
pros::Imu imu(IMU_PORT);

// pneumatics (N/A)
//pros::adi::Pneumatics wing('E', false);
//pros::adi::Pneumatics feeder('G', false);
//pros::adi::Pneumatics stopper('H', false);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, 12.5, lemlib::Omniwheel::NEW_275, 450, 2);

// controllers
lemlib::ControllerSettings linearController(11, // proportional gain (kP)
//TUNE THIS kP (1-mat / 24" tape test)
                                              0, // integral gain (kI)
                                              44, // derivative gain (kD)
//2. TUNE THIS kD (1-mat / 24" tape test)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);
lemlib::ControllerSettings angularController(3, // proportional gain (kP) 3
//3. TUNE THIS kP (90-deg turn test)
                                              0, // integral gain (kI)
                                           10, // derivative gain (kD) 10
//4. TUNE THIS kP (90-deg turn test)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// tracking wheels
pros::Rotation horizontalEnc(HORIZONTAL_ENC_PORT);
pros::Rotation verticalEnc(VERTICAL_ENC_PORT);
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, 0.75);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -2.75);

// odom sensors
lemlib::OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);

// drive curves
lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);
lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);

// chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);


// -------------------- QUICK CONFIGURATION -------------------- //
constexpr int side = 1; // 1 = right, -1 = left
//CHECK LIFT DEGREES PER INCH VALUE FOR YOUR ROBOT. THIS IS THE NUMBER OF MOTOR DEGREES PER 1 INCH OF LIFT TRAVEL. IT IS USED TO CONVERT INCHES TO MOTOR DEGREES FOR THE CASCADE LIFT. (CHECK)
constexpr double LIFT_DEG_PER_INCH = 45.0; // distance scale factor: motor degrees per 1 inch of lift travel

// -------------------- HELPER FUNCTIONS -------------------- //
/* Moves the cascade lift to a target height in inches during autonomous */
void cascadeLift(double targetInches, int velocityRPM = 200) {
    double targetDegrees = targetInches * LIFT_DEG_PER_INCH;
    cascadeLiftMotors.move_absolute(targetDegrees, velocityRPM);
}

/* Opens or closes the claw to a target encoder position */
void clawMovement(bool open) {
    // const int CLAW_OPEN_POSITION = 100; // Adjust this value based on your claw's open position
    // const int CLAW_CLOSED_POSITION = 70; // Adjust this value based on your claw's closed position
    // if (open) {
    //     claw.move_absolute(CLAW_OPEN_POSITION, 100); // Move to open position at 100 RPM
    // } else {
    //     claw.move_absolute(CLAW_CLOSED_POSITION, 100); // Move to closed position at 100 RPM
    // }
}

// -------------------- PROS Callbacks -------------------- //
/* Init code upon program being run */
bool logDebug = false;
void initialize() {
    pros::lcd::initialize();
    chassis.calibrate();

    // hold cascade lift in place against gravity and zero its encoders
    cascadeLiftMotors.set_brake_mode_all(pros::MotorBrake::hold);
    cascadeLiftMotors.tare_position_all();

    // IMPORTANT: make tasks static so they don't get destroyed when initialize() returns
    static pros::Task screenTask([] {
        while (true) {
            lemlib::Pose chass = chassis.getPose();
            pros::lcd::print(0, "X: %f", chass.x);
            pros::lcd::print(1, "Y: %f", chass.y); 
            pros::lcd::print(2, "Theta: %f", chass.theta); 

            if (logDebug) {
                std::printf(
                    "Chassis:\nX: %f\nY: %f\nTheta: %f\n",
                    chass.x,
                    chass.y,
                    chass.theta
                );
            }

            lemlib::telemetrySink()->info("Chassis pose: {}", chass);

            pros::delay(50);
        }
    });
}

/* Match end robot state */
void disabled() {

}

/* Init code that only runs in competition mode */
void competition_initialize() {}

/* Code that runs during autonomous period */
void autonomous() {
    chassis.setPose(0, 0, 0); // reset the robot's position to (0, 0) with a heading of 0 degrees

    //----------------Autonomous Stage 1-----------------//
    chassis.moveToPose(9, 5.7, -90, movementTime, {.maxSpeed = 127}, true); //Turn and move to point (9, 5.7) within halfRotationTime ms
    chassis.waitUntilDone(); //Wait until the robot has finished turning
    clawMovement(true); //Open the claw
    chassis.waitUntilDone(); //Wait until the claw has finished opening
    clawMovement(false); //Close the claw
    chassis.waitUntilDone(); //Wait until the claw has finished closing
    cascadeLift(targetinches, 200); //Lift the cascade lift to the target height at 200 RPM
    chassis.moveToPose(97, 29, -90, movementTime, {.maxSpeed = 127}, true); //Turn and move to point (97, 29) within halfRotationTime ms
    chassis.waitUntilDone(); //Wait until the robot has finished turning and moving lift
    cascadeLift(firstPinHeight, 200); //Lower the cascade lift back to the first pin height at 200 RPM
    clawMovement(true); //Open the claw to release the object
    chassis.waitUntilDone(); //Wait until the claw has finished opening
    cascadeLift(0, 200); //Lower the cascade lift back to the starting position at 200 RPM

    //----------------Autonomous Stage 2-----------------//
    chassis.moveToPose(-12, 0.75, 90, movementTime, {.maxSpeed = 127}, true); //Turn and move to point (-12, 0.75) within movementTime ms
    chassis.waitUntilDone(); //Wait until the robot has finished turning
    clawMovement(false); //Close the claw to prepare for picking up another object
    chassis.waitUntilDone(); //Wait until the claw has finished closing
    cascadeLift(targetinches + 3.3, 200); //Lift the cascade lift to the target height at 200 RPM
    chassis.moveToPose(-12, 11.7, 180, movementTime, {.maxSpeed = 127}, true); //Turn and move to point (-12, 11.7) within movementTime ms
    chassis.waitUntilDone(); //Wait until the robot has finished lifting and moving
    clawMovement(true); //Open the claw to release the object
    chassis.waitUntilDone(); //Wait until the claw has finished opening

}

// -------------------- Driver Control -------------------- //
bool driveDirection = true; // default direction, brain side
int modifier = driveDirection ? 1 : -1;

/* Code that runs during driver control; The manual controls for the robot */
void opcontrol() {
    while (true) {
        int leftY = modifier*controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(leftY, rightX);

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            driveDirection = !driveDirection;
            modifier = driveDirection ? 1 : -1;
        }
    // collector controls
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            FirstCollector.move(127);
            SecondCollector.move(127);
            ThirdCollector.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            FirstCollector.move(-127);
            SecondCollector.move(-127);
            ThirdCollector.move(-127);
        } else {
            FirstCollector.move(0);
            SecondCollector.move(0);
            ThirdCollector.move(0); 
        }
        // claw controls
        // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
        //     clawMovement(true);
        // } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
        //     clawMovement(false);
        // }
        // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
        //     clawOrientationMotor.move(127);
        // } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
        //     clawOrientationMotor.move(-127);
        // } else {
        //     clawOrientationMotor.brake();
        // }
        // cascade lift controls
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            cascadeLiftMotors.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            cascadeLiftMotors.move(-127);
        } else {
            cascadeLiftMotors.brake();
        }
// manual PID test triggers (press B for 90-deg turn test, press A for 1-mat 24" straight test)              
if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            chassis.setPose(0, 0, 0);
            chassis.turnToHeading(90, 4000);
            chassis.waitUntilDone();
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            chassis.setPose(0, 0, 0);
            chassis.moveToPoint(0, 24, 4000);
            chassis.waitUntilDone();
        }
        pros::delay(25);
    }
}
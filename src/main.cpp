#include "main.h" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/abstract_motor.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include <cmath>

// PORTS
const std::initializer_list<std::int8_t> lMotorPorts = {-2, 4, -6};
const std::initializer_list<std::int8_t> rMotorPorts = {3, 5, -7};
const std::initializer_list<std::int8_t> liftPorts =  {-8, 9};

constexpr int clawPort = 15;
constexpr int clawOrtPort = 14;
constexpr char lShiftPort = 'E';
constexpr char rShiftPort = 'G';
constexpr int firstCollectorPort = 16;
constexpr int secondCollectorPort = 12;
constexpr int thirdCollectorPort = -11;

// Config
constexpr int targetinches = 14;
constexpr int firstPinHeight = 10;

// --------- INIT PORTS FOR ROBOT MODULES --------- //
// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motors
pros::MotorGroup leftMotors(lMotorPorts, pros::MotorGearset::blue);
pros::MotorGroup rightMotors(rMotorPorts, pros::MotorGearset::blue);
pros::MotorGroup cascadeLiftMotors(liftPorts, pros::MotorGearset::green);
pros::Motor claw(clawPort, pros::MotorGearset::blue); // assuming port 15 for the claw motor
pros::Motor clawOrientationMotor(clawOrtPort, pros::MotorGearset::blue); // assuming port 14 for the claw orientation motor
// collectors
pros::Motor FirstCollector(firstCollectorPort, pros::MotorGearset::blue);
pros::Motor SecondCollector(secondCollectorPort, pros::MotorGearset::blue);
pros::Motor ThirdCollector(thirdCollectorPort, pros::MotorGearset::blue);

// pneumatics
pros::adi::Pneumatics lShift(lShiftPort, false);
pros::adi::Pneumatics rShift(rShiftPort, false);

// drivetrain settings
lemlib::Drivetrain drivetrain(
    &leftMotors, &rightMotors, 12.5, 
    lemlib::Omniwheel::NEW_275, 450, 2
);

// controllers
lemlib::ControllerSettings linearController(
    11, // proportional gain (kP)
    0, // integral gain (kI)
    44, // derivative gain (kD)
    3, // anti windup
    1, // small error range, in inches
    100, // small error range timeout, in milliseconds
    3, // large error range, in inches
    500, // large error range timeout, in milliseconds
    20 // maximum acceleration (slew)
);
lemlib::ControllerSettings angularController(
    3, // proportional gain (kP) 3
    0, // integral gain (kI)
    10, // derivative gain (kD) 10
    3, // anti windup
    1, // small error range, in degrees
    100, // small error range timeout, in milliseconds
    3, // large error range, in degrees
    500, // large error range timeout, in milliseconds
    0 // maximum acceleration (slew)
);

// sensors
pros::Imu imu(10); // IMU sensor on port 10

// tracking wheels
pros::Rotation horizontalEnc(20);
pros::Rotation verticalEnc(-9);
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, 0.75);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -2.75);

// odom sensors
lemlib::OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);

// drive curves
lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);
lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);

// chassis
lemlib::Chassis chassis(
    drivetrain, linearController, angularController,
    sensors, &throttleCurve, &steerCurve
);


// -------------------- QUICK CONFIGURATION -------------------- //
constexpr int side = 1; // 1 = right, -1 = left

// -------------------- Lift -------------------- //
constexpr double LIFT_DEG_PER_INCH = 45.0; // distance scale factor: motor degrees per 1 inch of lift travel

void cascadeLift(double targetInches, int velocityRPM = 200) {
    const double targetDegrees = targetInches * LIFT_DEG_PER_INCH;
    cascadeLiftMotors.move_absolute(targetDegrees, velocityRPM);
}

//  -------------------- Claw -------------------- //
constexpr int CLAW_OPEN_POSITION = 100; // adjust this value based on your claw's open position
constexpr int CLAW_CLOSED_POSITION = 70; // adjust this value based on your claw's closed position
constexpr int claw_rpm = 200;

void clawMovement(bool open) {
    if (open) {
        claw.move_absolute(CLAW_OPEN_POSITION, claw_rpm);
    } else {
        claw.move_absolute(CLAW_CLOSED_POSITION, claw_rpm);
    }
}

// -------------------- PROS Callbacks -------------------- //
bool logDebug = false;

/* Init code upon program being run */
void initialize() {
    pros::lcd::initialize();
    chassis.calibrate();

    // hold cascade lift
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
void disabled() {}

/* Init code that only runs in competition mode */
void competition_initialize() {}

/* Code that runs during autonomous period */
void autonomous() {
    chassis.setPose(0, 0, 0); // reset the robot's position to (0, 0) with a heading of 0 degrees

    //----------------Autonomous Stage 1-----------------//
    chassis.moveToPose(9, 5.7, -90, 1500); 
    chassis.waitUntilDone(); 
    clawMovement(true);
    chassis.waitUntilDone(); 
    clawMovement(false); 
    chassis.waitUntilDone();
    cascadeLift(targetinches, 200); 
    chassis.moveToPose(97, 29, -90, 1500); 
    chassis.waitUntilDone(); 
    cascadeLift(firstPinHeight, 200); 
    clawMovement(true); 
    chassis.waitUntilDone(); 
    cascadeLift(0, 200); 

    //----------------Autonomous Stage 2-----------------//
    chassis.moveToPose(-12, 0.75, 90, 1500); 
    chassis.waitUntilDone(); 
    clawMovement(false); 
    chassis.waitUntilDone(); 
    cascadeLift(targetinches + 3.3, 200); 
    chassis.moveToPose(-12, 11.7, 180, 1500); 
    chassis.waitUntilDone(); 
    clawMovement(true); 
    chassis.waitUntilDone(); 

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
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            clawMovement(true);
        } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
            clawMovement(false);
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
            clawOrientationMotor.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            clawOrientationMotor.move(-127);
        } else {
            clawOrientationMotor.brake();
        }

        // cascade lift controls
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            cascadeLiftMotors.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            cascadeLiftMotors.move(-127);
        } else {
            cascadeLiftMotors.brake();
        }

        // manual PID tests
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

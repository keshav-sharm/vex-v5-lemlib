#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-20, -15},
                            pros::MotorGearset::blue); 
pros::MotorGroup rightMotors({11, 16}, pros::MotorGearset::blue); 

pros:: MotorGroup dr4b ({-13, -14}, pros::MotorGearset::red); 

pros::Motor claw(12, pros::MotorGearset::green);

// Inertial Sensor on port 12
pros :: Imu imu (2); 

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 4, not reversed
pros::Rotation horizontalEnc(17);
// vertical tracking wheel encoder. Rotation sensor, port 18, reversed
pros::Rotation verticalEnc(-3);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, +1.5);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -0.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              10.625, // 10.625 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              360, // drivetrain rpm is 360
                              8 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(12, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            12, // derivative gain (kD)
                                            0, // anti windup
                                            0, // small error range, in inches
                                            0, // small error range timeout, in milliseconds
                                            0, // large error range, in inches
                                            0, // large error range timeout, in milliseconds
                                            5 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(1.5, // proportional gain (kP)
                                             0.001, // integral gain (kI)
                                             13, // derivative gain (kD)
                                             0, // anti windup
                                             0, // small error range, in degrees
                                             0, // small error range timeout, in milliseconds
                                             0, // large error range, in degrees
                                             0, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            nullptr, // horizontal tracking wheel
                            &horizontal, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

lemlib::Pose current = chassis.getPose();

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    pros::delay(300); // wait for imu to calibrate
    chassis.setPose(0, 0, 0); // set the starting pose of the robot to x: 0, y: 0, theta: 0
    pros:: delay(300);

    dr4b.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // set dr4b to hold position when no power is applied
    claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // set claw to hold position when no power is applied
    
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    //pin clamp/dr4b set
    chassis.setPose(0, 0, 0); // set the starting pose of the robot to x: 0, y: 0, theta: 0
    claw.move(54);
    dr4b.move_voltage(30 * 100); // move dr4b up to score pin 1
    
    //toggler activation and setup to toggle/flip
    chassis.moveToPoint(0, 2, 500, {.forwards = true, .maxSpeed = 127});
    chassis.waitUntilDone(); // wait until the movement is done
    chassis.moveToPoint(0, -4, 500, {.forwards=false,.maxSpeed = 127}); 
    chassis.waitUntilDone(); // wait until the movement is done
    chassis.moveToPoint(0, 16.5, 1000, {.forwards = true, .maxSpeed = 127}); // move to x: 0, y: 0 in 5 seconds, backwards
    chassis.waitUntilDone(); // wait until the movement is done

    //align to goal
    chassis.turnToHeading(90, 500); // turn to heading 0 in 2.5 
    chassis.waitUntilDone(); // wait until the movement is done
    chassis.moveToPoint(21, 16.5, 1000, {.forwards = true, .maxSpeed = 127}); // move to x: 0, y: 0 in 5 seconds, backwards
    chassis.waitUntilDone(); // wait until the movement is done

    //score pin 1
    dr4b.move_voltage(-35 * 100); // move dr4b down to score pin 1
    claw.move(-54);
    pros::delay(300);

    //align to pin 2
    chassis.moveToPoint(7, 16.5, 1000, {.forwards = false, .maxSpeed = 127}); // move to x: 0, y: 0 in 5 seconds, backwards
    chassis.waitUntilDone(); // wait until the movement is done
    chassis.moveToPose(19, 37, 52.5, 4000, {.forwards = true, .maxSpeed = 40}); // move to x: 0, y: 0 in 5 seconds, backwards
    //use to be 55 above for angle, used to be 19, 37 for x,y, used to be 50 for speed, 2500 timeout 
    chassis.waitUntilDone(); // wait until the movement is done
   
    //pickup pin 2 and align to goal
    claw.move(127);
    dr4b.move_voltage(50 * 100); // move dr4b up to score pin 2
    pros::delay(300);
    chassis.moveToPoint(24, 17, 2000, {.forwards = true, .maxSpeed = 100}); // move to x: 0, y: 0 in 5 seconds, backwards,
    //used to be 127 for speed, 1000 timeout
    chassis.waitUntilDone(); // wait until the movement is done
    pros::delay(300);
   
    //score pin 2
    dr4b.move_voltage(-50 * 100); // move dr4b down to score pin 2
    claw.move(-54);
    pros::delay(300);

    //align to pin 3 and pickup/lift
    chassis.moveToPoint(24, 40, 1000, {.forwards = false, .maxSpeed = 127}); // move to x: 0, y:
    chassis.waitUntilDone(); // wait until the movement is done
    //chassis.turnToHeading(115, 1500); // turn to heading 0 in 2.5
    //chassis.waitUntilDone(); // wait until the movement is done
    chassis.moveToPose(46.5, 22.25, 137, 2500, {.forwards = true, .lead=0.05 , .maxSpeed = 40}); // move to x: 0, y: 0 in 5 seconds, backwards
    chassis.waitUntilDone(); // wait until the movement is done
    //chassis.setPose(0, 0, 0); // set the starting pose of the robot to x: 0, y: 0, theta: 0
    //chassis.moveToPoint(-1, 25.75, 2500, {.forwards = true, .maxSpeed = 75}); // move to
    //chassis.waitUntilDone(); // wait until the movement is done
    claw.move(127);
    dr4b.move_voltage(60 * 100); // move dr4b up to score pin 2
    pros::delay(1000);

    //align to goal and score pin 3
    chassis.moveToPose(26, 15, 270, 2500, {.forwards = true, .maxSpeed = 127}); // move to x: 0, y: 0 in 5 seconds, backwards
    //chassis.moveToPose(18.5, 15.5, 135, 2500, {.forwards = true, .maxSpeed = 127}); // move to x: 0, y: 0 in 5 seconds, backwards
    //if make 18.5 above negative, can score on other qudrant alliance goal
    chassis.waitUntilDone(); // wait until the movement is done
    dr4b.move_voltage(-60 * 100); // move dr4b down to score pin 2
    claw.move(-54);
    pros::delay(300);


    
 }

/**
 * Runs in driver control
 */
void opcontrol() {
    // controller
    // loop to continuously update motors
    pros::lcd::print(0, "Heading: %f", imu.get_heading());
    while (true) {
        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the chassis with curvature drive
        chassis.arcade(leftY, rightX);
    
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
        claw.move(127);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        claw.move(-127);
        }
        else {
        claw.move(0);
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        dr4b.move(127);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        dr4b.move(-127);
        }
        else {
        dr4b.move(0);
        }
        pros::delay(10);
 }
}


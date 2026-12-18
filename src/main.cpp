#include "main.h"
#include "lemlib/api.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include <cmath>

// ===========================
// DEVICES
// ===========================

pros::Controller master(pros::E_CONTROLLER_MASTER);

// Drive
pros::MotorGroup leftDrive({1, 2});
pros::MotorGroup rightDrive({-4, -5});

// Cascade
pros::Motor liftLeft(7);
pros::Motor liftRight(-8);
pros::Motor liftextra(-19);

// Cascade rotation sensor
pros::Rotation cascadeSensor(18);

// Cascade settings
const double MAX_CASCADE_ROTATION = 780;
const double CLAW_LIFT_AMOUNT = 80;
const int CLAW_LIFT_SPEED = 35;

// Cascade smoothing
int currentLiftPower = 0;

const int LIFT_ACCELERATION = 127;
const int LIFT_DECELERATION = 30;
const int LIFT_DOWN_SPEED = 80;


// Pneumatic claw
pros::adi::DigitalOut claw('A');
bool clawClosed = false;

// Automatic claw lift state
bool clawLiftActive = false;
double clawLiftTarget = 0;

// IMU
pros::Imu imu(17);


// ===========================
// LEMLIB SETUP
// ===========================

pros::Rotation verticalEncoder(11);
pros::Rotation horizontalEncoder(12);

lemlib::TrackingWheel verticalTrackingWheel(
    &verticalEncoder,
    lemlib::Omniwheel::NEW_275,
    0
);

lemlib::TrackingWheel horizontalTrackingWheel(
    &horizontalEncoder,
    lemlib::Omniwheel::NEW_275,
    0
);

lemlib::Drivetrain drivetrain(
    &leftDrive,
    &rightDrive,
    12,
    lemlib::Omniwheel::NEW_325,
    333,
    2
);

lemlib::OdomSensors sensors(
    &verticalTrackingWheel,
    nullptr,
    &horizontalTrackingWheel,
    nullptr,
    &imu
);

lemlib::ControllerSettings lateralController(
    10, 0, 3, 3, 1, 100, 3, 8, 9
);

lemlib::ControllerSettings angularController(
    2, 0, 10, 3, 1, 100, 3, 8, 9
);

lemlib::Chassis chassis(
    drivetrain,
    lateralController,
    angularController,
    sensors
);


// ===========================
// CASCADE FUNCTIONS
// ===========================


void liftStop() {
    currentLiftPower = 0;

    liftLeft.brake();
    liftRight.brake();
    liftextra.brake();
}

void liftManual(int targetPower) {

    double rotation =
        cascadeSensor.get_position() / 100.0;

    // Upper safety limit
    if (targetPower > 0 &&
        rotation >= MAX_CASCADE_ROTATION) {
        targetPower = 0;
    }

    // Lower safety limit
    if (targetPower < 0 && rotation <= 0) {
        targetPower = 0;
    }

    // Gradual acceleration and deceleration
    int difference = targetPower - currentLiftPower;

    if (difference > 0) {

        currentLiftPower +=
            std::min(difference, LIFT_ACCELERATION);

    }
    else if (difference < 0) {

        currentLiftPower -=
            std::min(-difference, LIFT_DECELERATION);

    }

    // Apply power
    liftLeft.move(currentLiftPower);
    liftRight.move(currentLiftPower);
    liftextra.move(currentLiftPower);
}

void liftTo(int position) {
    liftLeft.move_absolute(position, 100);
    liftRight.move_absolute(position, 100);
    liftextra.move_absolute(position, 100);
}

void waitLift() {
    while (
        std::abs(liftLeft.get_actual_velocity()) > 0.5 ||
        std::abs(liftRight.get_actual_velocity()) > 0.5 ||
        std::abs(liftextra.get_actual_velocity()) > 0.5
    ) {
        pros::delay(10);
    }
}


// ===========================
// AUTOMATIC CLAW LIFT
// ===========================

void startClawLift() {

    double currentPosition =
        cascadeSensor.get_position() / 100.0;

    clawLiftTarget =
        currentPosition + CLAW_LIFT_AMOUNT;

    if (clawLiftTarget <= MAX_CASCADE_ROTATION) {
        clawLiftActive = true;
    }
    else {
        clawLiftActive = false;
        liftStop();
    }
}

void updateClawLift() {

    if (!clawLiftActive) {
        return;
    }

    double currentPosition =
        cascadeSensor.get_position() / 100.0;

    if (
        currentPosition >= clawLiftTarget ||
        currentPosition >= MAX_CASCADE_ROTATION
    ) {
        clawLiftActive = false;
        liftStop();
        return;
    }

    liftManual(CLAW_LIFT_SPEED);
}


// ===========================
// CLAW FUNCTIONS
// ===========================

void toggleClaw() {

    clawClosed = !clawClosed;
    claw.set_value(clawClosed);

    if (clawClosed) {
        startClawLift();
    }
    else {
        clawLiftActive = false;
        liftStop();
    }
}

void openClaw() {
    clawClosed = false;
    claw.set_value(false);
    clawLiftActive = false;
}

void closeClaw() {
    clawClosed = true;
    claw.set_value(true);
}


// ===========================
// DRIVE FUNCTIONS
// ===========================

void driveTo(double x, double y) {
    chassis.moveToPoint(x, y, 2000);
}

void drivePose(double x, double y, double heading) {
    chassis.moveToPose(x, y, heading, 3000);
}

void turnTo(double heading) {
    chassis.turnToHeading(heading, 1000);
}

void waitDrive() {
    while (chassis.isInMotion()) {
        pros::delay(10);
    }
}


// ===========================
// GAME FUNCTIONS
// ===========================

void pickupPin() {
    openClaw();
    pros::delay(150);

    closeClaw();
    pros::delay(200);
}

void scorePin() {

    liftTo(500);
    waitLift();

    openClaw();

    pros::delay(200);

    liftTo(0);
}

void resetRobot() {
    liftTo(0);
    closeClaw();
}


// ===========================
// COMPETITION FUNCTIONS
// ===========================

void on_center_button() {

    static bool pressed = false;
    pressed = !pressed;

    if (pressed) {
        pros::lcd::set_text(2, "I was pressed!");
    }
    else {
        pros::lcd::clear_line(2);
    }
}

void initialize() {

    pros::lcd::initialize();
    pros::lcd::register_btn1_cb(on_center_button);

liftLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
liftRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
liftextra.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

// Drivetrain braking
leftDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
rightDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

    cascadeSensor.reset_position();

    imu.reset();

    while (imu.is_calibrating()) {
        pros::delay(20);
    }

    chassis.calibrate();

    closeClaw();

    pros::lcd::set_text(1, "Robot Ready");
}

void disabled() {

    std::string DisText = "imma sleep ok wait for it";

    pros::lcd::initialize();
    pros::lcd::set_text(1, DisText);
}

void competition_initialize() {

    std::string CompInitText = "LOCK IN BRO";

    pros::lcd::initialize();
    pros::lcd::set_text(1, CompInitText);
}


int shapeJoystick(int input) {

    const double LINEAR = 0.35;
    const double EXPO = 0.65;
    const int DEADBAND = 5;

    if (std::abs(input) < DEADBAND) {
        return 0;
    }

    double x = input / 127.0;

    double shaped =
        LINEAR * x +
        EXPO * x * x * x;

    return static_cast<int>(std::round(shaped * 127));
}


// ===========================
// AUTONOMOUS
// ===========================

void autonomous() {

    // First forward movement
    //leftDrive.move(100);
    //rightDrive.move(90);
    //pros::delay(500);

    //liftManual(35);
    //pros::delay(500);

    // First backward movement
    //leftDrive.move(-100);
    //rightDrive.move(-90);
    //pros::delay(300);

    // Second forward movement
    //leftDrive.move(100);
    //rightDrive.move(90);
    //pros::delay(600);

    // Second backward movement
    // leftDrive.move(-100);
    //rightDrive.move(-90);
    //pros::delay(750);

    // Stop
    // leftDrive.move(0);
    // rightDrive.move(0);
}



// ===========================
// DRIVER CONTROL
// ===========================



void opcontrol() {

    while (true) {


// ===========================
// ARCADE DRIVE - REDUCED TURNING
// ===========================

int forward = -master.get_analog(
    pros::E_CONTROLLER_ANALOG_LEFT_Y
);

int rawTurn = -master.get_analog(
    pros::E_CONTROLLER_ANALOG_LEFT_X
);

// Turning sensitivity
const double TURN_SENSITIVITY = 0.55;

int turn = rawTurn * TURN_SENSITIVITY;

// Arcade mixing
int leftPower = forward + turn;
int rightPower = forward - turn;

// Clamp motor power
leftPower = std::max(-127, std::min(127, leftPower));
rightPower = std::max(-127, std::min(127, rightPower));

// Apply power
leftDrive.move(leftPower);
rightDrive.move(rightPower);



        // ===========================
        // CASCADE MANUAL CONTROL
        // ===========================

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {

            clawLiftActive = false;
            liftManual(127);

        }
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {

            clawLiftActive = false;
            liftManual(-LIFT_DOWN_SPEED);

        }
        else if (clawLiftActive) {

            updateClawLift();

        }
        else {

            liftManual(0);

        }


        // ===========================
        // CLAW TOGGLE
        // ===========================

        if (master.get_digital_new_press(
            pros::E_CONTROLLER_DIGITAL_L1
        )) {

            toggleClaw();

        }

        pros::delay(20);
    }
}






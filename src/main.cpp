
#include "main.h"
#include "lemlib/api.hpp"
#include "pros/apix.h"
#include <cmath>
#include <algorithm>

// ============================================================
// PORT MAP - TEMPORARY PLACEHOLDERS
// Replace these with your actual ports before powering robot.
// ============================================================

// Drivetrain
pros::Motor leftFront(1, pros::E_MOTOR_GEARSET_18, false);
pros::Motor leftMiddle(2, pros::E_MOTOR_GEARSET_18, false);
pros::Motor leftBack(3, pros::E_MOTOR_GEARSET_18, false);

pros::Motor rightFront(4, pros::E_MOTOR_GEARSET_18, true);
pros::Motor rightMiddle(5, pros::E_MOTOR_GEARSET_18, true);
pros::Motor rightBack(6, pros::E_MOTOR_GEARSET_18, true);

// Cascade - original three-motor mechanism
pros::Motor liftLeft(7, pros::E_MOTOR_GEARSET_18, false);
pros::Motor liftRight(8, pros::E_MOTOR_GEARSET_18, true);
pros::Motor liftExtra(9, pros::E_MOTOR_GEARSET_18, true);

// Ratchet claw + flex wheels (one motor drives both)
pros::Motor ratchetMotor(10, pros::E_MOTOR_GEARSET_18, false);

// Vertical tracking wheel and IMU
pros::Rotation verticalRotation(11);
pros::Imu imu(12);

// Toggler
pros::Motor toggler(13, pros::E_MOTOR_GEARSET_18, false);

// Cascade rotation sensor
pros::Rotation cascadeRotation(14);

// Pneumatic winch output
pros::adi::DigitalOut pneumaticWinch('A');

// Controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

// ============================================================
// ROBOT CONFIGURATION
// ============================================================

constexpr float DRIVE_WHEEL_DIAMETER = 3.75;
constexpr float DRIVE_WHEEL_RPM = 120.0; // 200 * 3/5
constexpr float TRACK_WIDTH = 12.0;

// Tracking wheel diameter and offset are placeholders.
// Measure these on the actual robot.
constexpr float TRACKING_WHEEL_DIAMETER = 2.75;
constexpr float TRACKING_WHEEL_OFFSET = 0.0;

// Change to -1 if the toggler rotates in the wrong direction.
constexpr int TOGGLER_DIRECTION = 1;

// Cascade limits
constexpr float MAX_CASCADE_ROTATION = 780.0;
constexpr float CLAW_LIFT_AMOUNT = 80.0;
constexpr int CLAW_LIFT_SPEED = 35;

constexpr int LIFT_ACCELERATION = 127;
constexpr int LIFT_DECELERATION = 30;
constexpr int LIFT_DOWN_SPEED = 80;

// ============================================================
// LEMLIB CONFIGURATION
// ============================================================

pros::MotorGroup leftDrive({
    leftFront, leftMiddle, leftBack
});

pros::MotorGroup rightDrive({
    rightFront, rightMiddle, rightBack
});

lemlib::TrackingWheel verticalTrackingWheel(
    &verticalRotation,
    TRACKING_WHEEL_DIAMETER,
    TRACKING_WHEEL_OFFSET
);

lemlib::Drivetrain drivetrain(
    &leftDrive,
    &rightDrive,
    TRACK_WIDTH,
    DRIVE_WHEEL_DIAMETER,
    DRIVE_WHEEL_RPM,
    2
);

lemlib::OdomSensors odomSensors(
    &verticalTrackingWheel,
    nullptr,
    nullptr,
    nullptr,
    &imu
);

// Original PID starting values
lemlib::ControllerSettings lateralController(
    10, 0, 3,
    3,
    1, 100,
    3, 500,
    9
);

lemlib::ControllerSettings angularController(
    2, 0, 10,
    3,
    1, 100,
    3, 500,
    9
);

lemlib::Chassis chassis(
    drivetrain,
    lateralController,
    angularController,
    odomSensors
);

// ============================================================
// GLOBAL STATE
// ============================================================

int currentLiftPower = 0;

bool autoLiftActive = false;
float autoLiftTarget = 0;

bool pneumaticWinchState = false;

bool togglerBusy = false;
float togglerTarget = 0;
uint32_t togglerStartTime = 0;

// Autonomous selection
enum AutonMode {
    MATCH_AUTON,
    SKILLS_AUTON
};

AutonMode selectedAuton = MATCH_AUTON;

// PID tuning selection
enum PIDType {
    LATERAL_PID,
    ANGULAR_PID
};

enum PIDTerm {
    P_TERM,
    I_TERM,
    D_TERM
};

PIDType selectedPID = LATERAL_PID;
PIDTerm selectedTerm = P_TERM;

// ============================================================
// GENERAL HELPERS
// ============================================================

int clampPower(int value) {
    return std::clamp(value, -127, 127);
}

int shapeJoystick(int input) {
    if (std::abs(input) < 5) {
        return 0;
    }

    float normalized = input / 127.0f;

    float shaped =
        (0.35f * input) +
        (0.65f * normalized * normalized * normalized * 127.0f);

    return clampPower(static_cast<int>(shaped));
}

float getCascadeDegrees() {
    return cascadeRotation.get_position() / 100.0f;
}

// ============================================================
// CASCADE MOTOR CONTROL
// ============================================================

void setCascadePower(int power) {
    power = clampPower(power);

    liftLeft.move(power);
    liftRight.move(power);
    liftExtra.move(power);
}

void stopCascade() {
    currentLiftPower = 0;
    setCascadePower(0);
}

void liftTo(float position, int speed) {
    position = std::clamp(
        position,
        0.0f,
        MAX_CASCADE_ROTATION
    );

    liftLeft.move_absolute(position, speed);
    liftRight.move_absolute(position, speed);
    liftExtra.move_absolute(position, speed);
}

void waitLift() {
    while (
        std::abs(liftLeft.get_actual_velocity()) > 2 ||
        std::abs(liftRight.get_actual_velocity()) > 2 ||
        std::abs(liftExtra.get_actual_velocity()) > 2
    ) {
        pros::delay(10);
    }
}

void startClawLift() {
    float currentPosition = getCascadeDegrees();

    if (currentPosition + CLAW_LIFT_AMOUNT <=
        MAX_CASCADE_ROTATION) {

        autoLiftTarget =
            currentPosition + CLAW_LIFT_AMOUNT;

        autoLiftActive = true;
    }
}

void updateClawLift() {
    if (!autoLiftActive) {
        return;
    }

    float currentPosition = getCascadeDegrees();

    if (
        currentPosition >= autoLiftTarget ||
        currentPosition >= MAX_CASCADE_ROTATION
    ) {
        autoLiftActive = false;
        stopCascade();
        return;
    }

    setCascadePower(CLAW_LIFT_SPEED);
}

void liftManual(int direction) {
    if (direction == 0) {
        currentLiftPower = 0;
        setCascadePower(0);
        return;
    }

    float position = getCascadeDegrees();

    int desiredPower = 0;

    if (direction > 0) {
        if (position >= MAX_CASCADE_ROTATION) {
            stopCascade();
            return;
        }

        desiredPower = 127;

        if (position > MAX_CASCADE_ROTATION - 100) {
            desiredPower = LIFT_DECELERATION;
        }
    } else {
        if (position <= 0) {
            stopCascade();
            return;
        }

        desiredPower = -LIFT_DOWN_SPEED;
    }

    int maxChange = std::max(
        1,
        LIFT_ACCELERATION / 10
    );

    currentLiftPower += std::clamp(
        desiredPower - currentLiftPower,
        -maxChange,
        maxChange
    );

    setCascadePower(currentLiftPower);
}

// ============================================================
// RATCHET CLAW + FLEX WHEELS
// ============================================================

// L1 = close / forward
// L2 = open / reverse
// Both claw and flex wheels run from the same motor.

void updateRatchet() {
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        ratchetMotor.move(127);
    } else if (
        master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)
    ) {
        ratchetMotor.move(-127);
    } else {
        ratchetMotor.move(0);
    }
}

// ============================================================
// PNEUMATIC WINCH
// ============================================================

// B toggles the pneumatic output.

void togglePneumaticWinch() {
    pneumaticWinchState = !pneumaticWinchState;
    pneumaticWinch.set_value(pneumaticWinchState);
}

// ============================================================
// TOGGLER
// ============================================================

// Each X press commands exactly 180 degrees of relative
// rotation. The motor holds its target after moving.

void startToggler() {
    if (togglerBusy) {
        return;
    }

    togglerBusy = true;

    togglerTarget =
        toggler.get_position() +
        (180.0f * TOGGLER_DIRECTION);

    togglerStartTime = pros::millis();

    toggler.move_relative(
        180.0f * TOGGLER_DIRECTION,
        100
    );
}

void updateToggler() {
    if (!togglerBusy) {
        return;
    }

    float positionError =
        std::abs(togglerTarget - toggler.get_position());

    bool reachedTarget = positionError <= 3.0f;

    bool timedOut =
        pros::millis() - togglerStartTime > 1500;

    if (reachedTarget || timedOut) {
        toggler.brake();
        togglerBusy = false;
    }
}

// ============================================================
// BRAIN AUTONOMOUS SELECTOR
// ============================================================

void selectMatchAuton() {
    selectedAuton = MATCH_AUTON;

    pros::lcd::print(
        0,
        "Auton: MATCH"
    );
}

void selectSkillsAuton() {
    selectedAuton = SKILLS_AUTON;

    pros::lcd::print(
        0,
        "Auton: SKILLS"
    );
}

void updateAutonDisplay() {
    pros::lcd::print(
        0,
        "Auton: %s",
        selectedAuton == MATCH_AUTON
            ? "MATCH"
            : "SKILLS"
    );

    pros::lcd::print(1, "Left: Match");
    pros::lcd::print(2, "Right: Skills");
}

// ============================================================
// PID TUNING - DISABLED ONLY
// ============================================================

// Up / Down: choose P, I, or D
// Left / Right: choose lateral or angular PID
// L1 / R1: decrease / increase selected gain
//
// This function is only called from disabled().
// It does not run during driver control.

void updatePIDDisplay() {
    lemlib::Gains lateralGains =
        chassis.lateralPID.getGains();

    lemlib::Gains angularGains =
        chassis.angularPID.getGains();

    lemlib::Gains gains =
        selectedPID == LATERAL_PID
            ? lateralGains
            : angularGains;

    float selectedGain = 0;

    if (selectedTerm == P_TERM) {
        selectedGain = gains.kP;
    } else if (selectedTerm == I_TERM) {
        selectedGain = gains.kI;
    } else {
        selectedGain = gains.kD;
    }

    pros::lcd::print(
        0,
        "PID: %s",
        selectedPID == LATERAL_PID
            ? "LATERAL"
            : "ANGULAR"
    );

    pros::lcd::print(
        1,
        "Term: %s",
        selectedTerm == P_TERM
            ? "P"
            : selectedTerm == I_TERM
                ? "I"
                : "D"
    );

    pros::lcd::print(
        2,
        "Gain: %.3f",
        selectedGain
    );

    master.print(
        0,
        0,
        "PID %s %s %.3f",
        selectedPID == LATERAL_PID
            ? "LAT"
            : "ANG",
        selectedTerm == P_TERM
            ? "P"
            : selectedTerm == I_TERM
                ? "I"
                : "D",
        selectedGain
    );
}

void adjustSelectedGain(float amount) {
    lemlib::Gains gains =
        selectedPID == LATERAL_PID
            ? chassis.lateralPID.getGains()
            : chassis.angularPID.getGains();

    if (selectedTerm == P_TERM) {
        gains.kP = std::max(0.0f, gains.kP + amount);
    } else if (selectedTerm == I_TERM) {
        gains.kI = std::max(0.0f, gains.kI + amount);
    } else {
        gains.kD = std::max(0.0f, gains.kD + amount);
    }

    if (selectedPID == LATERAL_PID) {
        chassis.lateralPID.setGains(gains);
    } else {
        chassis.angularPID.setGains(gains);
    }
}

void disabled() {
    pros::lcd::print(0, "ROBOT DISABLED");
    pros::lcd::print(1, "PID TUNING MODE");

    updatePIDDisplay();

    while (pros::competition::is_disabled()) {

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_UP
            )
        ) {
            selectedTerm = static_cast<PIDTerm>(
                (selectedTerm + 2) % 3
            );
        }

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_DOWN
            )
        ) {
            selectedTerm = static_cast<PIDTerm>(
                (selectedTerm + 1) % 3
            );
        }

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_LEFT
            )
        ) {
            selectedPID = LATERAL_PID;
        }

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_RIGHT
            )
        ) {
            selectedPID = ANGULAR_PID;
        }

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_L1
            )
        ) {
            adjustSelectedGain(-0.1f);
        }

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_R1
            )
        ) {
            adjustSelectedGain(0.1f);
        }

        updatePIDDisplay();

        pros::delay(50);
    }
}

// ============================================================
// INITIALIZATION
// ============================================================

void initialize() {
    pros::lcd::initialize();

    pros::lcd::register_btn0_cb(selectMatchAuton);
    pros::lcd::register_btn2_cb(selectSkillsAuton);

    // Motor brake modes
    leftDrive.set_brake_modes(
        pros::E_MOTOR_BRAKE_COAST
    );

    rightDrive.set_brake_modes(
        pros::E_MOTOR_BRAKE_COAST
    );

    liftLeft.set_brake_mode(
        pros::E_MOTOR_BRAKE_HOLD
    );

    liftRight.set_brake_mode(
        pros::E_MOTOR_BRAKE_HOLD
    );

    liftExtra.set_brake_mode(
        pros::E_MOTOR_BRAKE_HOLD
    );

    toggler.set_brake_mode(
        pros::E_MOTOR_BRAKE_HOLD
    );

    ratchetMotor.set_brake_mode(
        pros::E_MOTOR_BRAKE_BRAKE
    );

    // Reset sensors
    cascadeRotation.reset_position();
    verticalRotation.reset_position();

    // Calibrate IMU and LemLib odometry
    chassis.calibrate();

    // Start with pneumatic winch output off
    pneumaticWinchState = false;
    pneumaticWinch.set_value(false);

    // Close the pneumatic winch output state at startup
    updateAutonDisplay();
}

// ============================================================
// COMPETITION INITIALIZATION
// ============================================================

void competition_initialize() {
    updateAutonDisplay();
}

// ============================================================
// AUTONOMOUS ROUTINES
// ============================================================

void matchAutonomous() {
    // Add your Match autonomous route here.
    //
    // Example:
    // chassis.moveToPoint(0, 24, 2000);
    // chassis.turnToHeading(90, 1500);
    //
    // Your original autonomous was blank, so no route
    // has been invented here.
}

void skillsAutonomous() {
    // Add your Skills autonomous route here.
    //
    // Your original autonomous was blank, so no route
    // has been invented here.
}

void autonomous() {
    chassis.setPose(0, 0, 0);

    if (selectedAuton == MATCH_AUTON) {
        matchAutonomous();
    } else {
        skillsAutonomous();
    }

    // Brain position display runs only during autonomous.
    while (true) {
        lemlib::Pose pose = chassis.getPose();

        pros::lcd::print(
            0,
            "X: %.2f",
            pose.x
        );

        pros::lcd::print(
            1,
            "Y: %.2f",
            pose.y
        );

        pros::lcd::print(
            2,
            "Heading: %.2f",
            pose.theta
        );

        pros::delay(50);
    }
}

// ============================================================
// DRIVER CONTROL
// ============================================================

void opcontrol() {
    while (true) {

        // ----------------------------
        // DRIVETRAIN
        // ----------------------------

        int throttle = shapeJoystick(
            master.get_analog(
                pros::E_CONTROLLER_ANALOG_LEFT_Y
            )
        );

        int turn = shapeJoystick(
            master.get_analog(
                pros::E_CONTROLLER_ANALOG_LEFT_X
            )
        );

        turn = static_cast<int>(turn * 0.55f);

        int leftPower = clampPower(throttle + turn);
        int rightPower = clampPower(throttle - turn);

        leftDrive.move(leftPower);
        rightDrive.move(rightPower);

        // ----------------------------
        // CASCADE
        // ----------------------------

        int liftDirection = 0;

        if (
            master.get_digital(
                pros::E_CONTROLLER_DIGITAL_R1
            )
        ) {
            liftDirection = 1;
            autoLiftActive = false;
        } else if (
            master.get_digital(
                pros::E_CONTROLLER_DIGITAL_R2
            )
        ) {
            liftDirection = -1;
            autoLiftActive = false;
        }

        if (liftDirection != 0) {
            liftManual(liftDirection);
        } else if (autoLiftActive) {
            updateClawLift();
        } else {
            liftManual(0);
        }

        // L1 starts the automatic cascade lift once per press.
        // L1 also runs the ratchet motor forward.
        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_L1
            )
        ) {
            startClawLift();
        }

        // ----------------------------
        // RATCHET + FLEX WHEELS
        // ----------------------------

        updateRatchet();

        // ----------------------------
        // PNEUMATIC WINCH
        // ----------------------------

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_B
            )
        ) {
            togglePneumaticWinch();
        }

        // ----------------------------
        // TOGGLER
        // ----------------------------

        if (
            master.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_X
            )
        ) {
            startToggler();
        }

        updateToggler();

        pros::delay(10);
    }
}

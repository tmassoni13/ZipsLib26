/*
    includes.h

    Declares shared robot objects, auton functions, and GUI selection helpers.
*/

#pragma once
#include "pros/adi.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

extern pros::MotorGroup leftDrive;
extern pros::MotorGroup rightDrive;
extern pros::MotorGroup intake;
extern pros::MotorGroup lift;
extern pros::Motor claw;
extern pros::Motor toggle;
extern pros::adi::Pneumatics clamp;
extern pros::Rotation clawRotation;
extern pros::Controller master;

/**
 * @brief Runs the match autonomous routine.
 */
void match();

/**
 * @brief Runs the skills autonomous routine.
 */
void skills();

/**
 * @brief Initializes the on-brain autonomous selection GUI.
 */
void guiInit();
enum AutonChoice { AutonNone = 0, AutonSkills = 1, AutonMatch = 2 };

/**
 * @brief Gets the autonomous routine selected in the GUI.
 *
 * @return The currently selected autonomous choice.
 */
AutonChoice getSelectedAuton();

/**
 * @brief Sets the intake motors to the specified speed.
 *
 * @param speed Motor command from -127 (full reverse) to 127 (full forward) or 0 (off).
 */
void setIntake(int speed);

/**
 * @brief Updates the intake motors based on the controller inputs.
 */
void intakeControl();

/**
 * @brief Configures the lift and homes it from the persistent absolute angle.
 *
 * Once angle zero is reached, the multi-turn position is reset to zero.
 */
void liftInit();

/**
 * @brief Gets the port-18 lift rotation sensor position in rotations.
 *
 * @return Lift position reported by the rotation sensor.
 */
double getLiftPosition();

/**
 * @brief Provides manual lift control and the lift macros.
 *
 * Holding L1 drives the lift upward manually, and releasing it stops the lift.
 * Tapping Down runs a PID return to zero. Tapping L2 retracts the clamp. From
 * below 1.5 rotations, it raises to 1.5, moves the claw to its nonzero position,
 * then lowers to 0.95. From 1.5 or above, it moves the claw immediately and
 * lowers directly to 0.95. Tapping Right restores the clamp default. From below
 * 1.9, it raises to 1.9, commands the claw to zero, waits 500 milliseconds, and
 * lowers to 1.05. From above 1.9, it lowers to 1.9 before commanding the claw
 * to zero, then continues to 1.05. Any downward macro starting above 1.9 first
 * commands the claw to its nonzero position. The horse mechanism starts armed;
 * Right re-arms it, while L1, L2, or Down disarms it. When armed, tapping Up
 * extends the clamp, waits 400
 * milliseconds, then simultaneously runs the intake forward, moves the claw
 * to 105 degrees, and moves the lift to 2.2 rotations. At 4.2 rotations and
 * above, the claw moves to 170 degrees and returns to 105 degrees below 4.15.
 * Lift macros abort after three seconds. Tapping Left
 * normally lowers the lift by 0.25 rotation, returns the clamp to its default
 * open state, then continues to 0.95 rotation. At maximum height, Left opens
 * the clamp immediately and lowers directly to 0.95. Manual movement is
 * limited to 4.4 rotations. Call this function repeatedly from opcontrol().
 */
void liftControl();

/**
 * @brief Reports whether a lift macro is running.
 *
 * @return true while the macro is active; otherwise false.
 */
bool liftMacroActive();

/**
 * @brief Waits after the clamp opens, then raises the lift by 0.15 rotation.
 */
void startClampOpenLiftMacro();

/**
 * @brief Zeros the claw encoder and selects its zero starting position.
 *
 * The claw must be physically at its zero position when this function is called.
 */
void clawInit();

/**
 * @brief Selects one of the three configured claw positions.
 *
 * @param state Claw state index: 0 for -15, 1 for 105, or 2 for 170 degrees.
 */
void setClawState(int state);

/**
 * @brief Toggles the claw with B, toggles the clamp with Y, and holds the claw with PID.
 *
 * Call repeatedly from opcontrol().
 */
void clawControl();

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
 * @brief Configures the lift motors and zeros their integrated encoders.
 *
 * The lift must be physically at height 0 when this function is called.
 */
void liftInit();

/**
 * @brief Provides manual lift control and runs the L2 macros.
 *
 * Holding L1 drives the lift upward manually, and releasing it stops the lift.
 * Tapping Down runs a PID return to zero. Manual upward movement is limited to
 * 4.4 motor rotations. Tapping or double-tapping L2 runs the corresponding
 * mechanism macro. PID control is otherwise used only by macros.
 * Call this function repeatedly from opcontrol().
 */
void liftControl();

/**
 * @brief Reports whether the L2 lift/claw/clamp macro is running.
 *
 * @return true while the macro is active; otherwise false.
 */
bool liftMacroActive();

/**
 * @brief Reports whether the active lift macro owns the intake motors.
 *
 * @return true while the single-tap macro controls the intake; otherwise false.
 */
bool liftMacroControlsIntake();

/**
 * @brief Zeros the claw encoder and selects its zero starting position.
 *
 * The claw must be physically at its zero position when this function is called.
 */
void clawInit();

/**
 * @brief Selects one of the two configured claw positions.
 *
 * @param state Claw state index: 0 for zero degrees or 1 for 120 degrees.
 */
void setClawState(int state);

/**
 * @brief Toggles the claw with B, toggles the clamp with Y, and holds the claw with PID.
 *
 * Call repeatedly from opcontrol().
 */
void clawControl();

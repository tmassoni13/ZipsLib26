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
 * Tapping Up runs a PID return to zero. Tapping L2 retracts the clamp. From
 * below 0.75 rotation, it raises to 0.75, moves the claw to its nonzero position,
 * then lowers to 0.12. From 0.75 or above, it moves the claw immediately and
 * lowers directly to 0.12. Tapping Down while disarmed restores the clamp
 * default. From below 1.20, it raises to 1.20, commands the claw to zero,
 * waits 500 milliseconds, and lowers to 0.50. From above 1.20, it commands
 * the claw out, lowers to 1.20, then commands the claw to zero and continues
 * to 0.50. The horse mechanism starts armed;
 * L1, L2, Left, or Up disarms it. Tapping Down while disarmed runs the
 * loading macro and re-arms it. When armed, tapping Down
 * extends the clamp, waits 400
 * milliseconds, then simultaneously runs the intake forward, moves the claw
 * to 105 degrees, and moves the lift to 1.2 rotations. At 4.00 rotations and
 * above, the claw moves to 190 degrees and returns to 105 degrees below 3.95.
 * Lift macros abort after three seconds. Tapping Left
 * normally lowers the lift by 0.25 rotation, returns the clamp to its default
 * open state, then continues to 0.50 rotation. At maximum height, Left opens
 * the clamp immediately and lowers directly to 0.50. Manual movement is
 * limited to 4.30 rotations. Call this function repeatedly from opcontrol().
 *
 * @param suppressHorseButton True while Down is held for the autonomous shortcut.
 */
void liftControl(bool suppressHorseButton = false);

/**
 * @brief Reports whether a lift macro is running.
 *
 * @return true while the macro is active; otherwise false.
 */
bool liftMacroActive();

/**
 * @brief Toggles the clamp and starts the delayed lift bump if it opens.
 */
void toggleClampAndStartLift();

/** @brief Reports whether the autonomous lift task owns the lift. */
bool autonLiftBusy();

/** @brief Stops an autonomous lift move and clears any request waiting for homing. */
void cancelAutonLift();

// Autonomous lift calls return immediately. A new call replaces the current
// move, or the request waiting for startup homing. Each move keeps its timeout.

/** @brief Runs the L2 macro to flip the claw out and finish at 0.12 rotation. */
void liftScoreAndReset();

/** @brief Loads at 0.50 rotations after clearing 1.20 rotations and arms the horse mech. */
void horseReset();

/** @brief Arms the horse mechanism. */
void armHorseMech();

/** @brief Runs the horse sequence if armed, using the clamp, intake, and 1.2-rotation target. */
void horse();

/**
 * @brief Moves the lift to an absolute height using its rotation sensor and PID.
 * @param rotations Target lift rotations from zero, clamped to 0–4.30.
 */
void liftSetHeight(double rotations);

/**
 * @brief Zeros the claw encoder and selects its zero starting position.
 *
 * The claw must be physically at its zero position when this function is called.
 */
void clawInit();

/**
 * @brief Selects one of the three configured claw positions.
 *
 * @param state Claw state index: 0 for -15, 1 for 105, or 2 for 190 degrees.
 */
void setClawState(int state);

/**
 * @brief Handles the B claw toggle and Right clamp toggle during driver control.
 *
 * Call repeatedly from opcontrol().
 */
void clawControl();

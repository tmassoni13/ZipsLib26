/*
    lift.cpp

    Lift code for match and autonomous
*/

#include "includes.h"
#include "Chassis/PID.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

// Lift motors
pros::MotorGroup lift({13, 14, -15}, pros::MotorGearset::green, pros::MotorUnits::rotations);

// Create liftPID from PID class
zips::PID liftPID(60,
                  0,
                  0,
                  .25,
                  .05,
                  250,
                  2000,
                  20);

bool liftReturningToZero = false;
bool liftHomingFromAngle = false;
bool liftMovingToL2Height = false;
bool liftL2RaisingToFlip = false;
bool liftMovingToRightHeight = false;
bool liftRightRaisingToClearance = false;
bool liftRightLoweringToClearance = false;
bool liftRightWaitingAfterClaw = false;
bool liftMovingToHorseHeight = false;
bool horseWaitingForClamp = false;
bool horseMechArmed = true;
bool downWasPressed = false;
bool l2WasPressed = false;
bool rightWasPressed = false;
bool upWasPressed = false;
std::uint32_t macroInToleranceSince = 0;
std::uint32_t macroStartedAt = 0;
std::uint32_t clawZeroedAt = 0;
std::uint32_t horseClampChangedAt = 0;
double horseHoldPosition = 0.0;

// Returns the lift rotation sensor position in rotations
double getLiftPosition() {
  return pros::c::rotation_get_position(18) / 36000.0;
}

// Returns the shortest rotation error from the absolute angle to zero
double getLiftZeroError() {
  if (!liftHomingFromAngle) return -getLiftPosition();

  const double angle = pros::c::rotation_get_angle(18) / 36000.0;
  return angle > 0.5 ? 1.0 - angle : -angle;
}

// Find absolute angle zero once, then zero the multi-turn rotation position
void liftInit() {
  lift.set_brake_mode_all(pros::MotorBrake::hold);
  lift.move_voltage(0);

  liftReturningToZero = true;
  liftHomingFromAngle = true;
  liftMovingToL2Height = false;
  liftL2RaisingToFlip = false;
  liftMovingToRightHeight = false;
  liftRightRaisingToClearance = false;
  liftRightLoweringToClearance = false;
  liftRightWaitingAfterClaw = false;
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  horseMechArmed = true;
  downWasPressed = false;
  l2WasPressed = false;
  rightWasPressed = false;
  upWasPressed = false;
  macroInToleranceSince = 0;
  macroStartedAt = 0;
  clawZeroedAt = 0;
  horseClampChangedAt = 0;
  horseHoldPosition = 0.0;
  liftPID.reset();
}

bool liftMacroActive() {
  return liftReturningToZero || liftMovingToL2Height ||
         liftMovingToRightHeight || liftMovingToHorseHeight;
}

void stopLiftMacro() {
  const bool stopHorseIntake = liftMovingToHorseHeight;

  liftHomingFromAngle = false;
  liftReturningToZero = false;
  liftMovingToL2Height = false;
  liftL2RaisingToFlip = false;
  liftMovingToRightHeight = false;
  liftRightRaisingToClearance = false;
  liftRightLoweringToClearance = false;
  liftRightWaitingAfterClaw = false;
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  macroInToleranceSince = 0;
  liftPID.reset();

  if (stopHorseIntake) setIntake(0);
}

void startReturnToZeroMacro() {
  setClawState(1);
  liftPID.reset();
  macroInToleranceSince = 0;
  liftHomingFromAngle = false;
  liftMovingToL2Height = false;
  liftL2RaisingToFlip = false;
  liftMovingToRightHeight = false;
  liftRightRaisingToClearance = false;
  liftRightLoweringToClearance = false;
  liftRightWaitingAfterClaw = false;
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  liftReturningToZero = true;
  macroStartedAt = pros::millis();
}

void startL2Macro() {
  clamp.retract();
  liftL2RaisingToFlip = getLiftPosition() < 1.5;
  if (!liftL2RaisingToFlip) setClawState(1);

  liftPID.reset();
  macroInToleranceSince = 0;
  liftHomingFromAngle = false;
  liftReturningToZero = false;
  liftMovingToRightHeight = false;
  liftRightRaisingToClearance = false;
  liftRightLoweringToClearance = false;
  liftRightWaitingAfterClaw = false;
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  liftMovingToL2Height = true;
  macroStartedAt = pros::millis();
}

void startRightMacro() {
  clamp.retract();
  const double position = getLiftPosition();
  if (position > 2.3) setClawState(1);

  liftRightRaisingToClearance = position < 2.3;
  liftRightLoweringToClearance = position > 2.3;
  liftRightWaitingAfterClaw = false;

  if (!liftRightRaisingToClearance && !liftRightLoweringToClearance) {
    setClawState(0);
  }

  liftPID.reset();
  macroInToleranceSince = 0;
  liftHomingFromAngle = false;
  liftReturningToZero = false;
  liftMovingToL2Height = false;
  liftL2RaisingToFlip = false;
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  liftMovingToRightHeight = true;
  macroStartedAt = pros::millis();
}

void startHorseMacro() {
  clamp.extend();
  horseHoldPosition = getLiftPosition();
  if (horseHoldPosition > 2.3) setClawState(1);

  horseClampChangedAt = pros::millis();
  horseWaitingForClamp = true;

  liftPID.reset();
  macroInToleranceSince = 0;
  liftHomingFromAngle = false;
  liftReturningToZero = false;
  liftMovingToL2Height = false;
  liftL2RaisingToFlip = false;
  liftMovingToRightHeight = false;
  liftRightRaisingToClearance = false;
  liftRightLoweringToClearance = false;
  liftRightWaitingAfterClaw = false;
  liftMovingToHorseHeight = true;
  macroStartedAt = horseClampChangedAt;
}

double getLiftMacroError() {
  if (liftMovingToHorseHeight) {
    const double target = horseWaitingForClamp ? horseHoldPosition : 2.2;
    return target - getLiftPosition();
  }

  if (liftMovingToRightHeight) {
    if (liftRightRaisingToClearance || liftRightLoweringToClearance) {
      return 2.3 - getLiftPosition();
    }
    if (liftRightWaitingAfterClaw) return 2.3 - getLiftPosition();
    return 1.1 - getLiftPosition();
  }

  if (!liftMovingToL2Height) return getLiftZeroError();

  const double target = liftL2RaisingToFlip ? 1.5 : 0.98;
  return target - getLiftPosition();
}

void updateLiftMacro(std::uint32_t now) {
  const double tolerance = liftHomingFromAngle ? 0.01 : 0.05;
  const double error = getLiftMacroError();

  if (liftMovingToHorseHeight && horseWaitingForClamp) {
    if (now - horseClampChangedAt < 250) return;

    horseWaitingForClamp = false;
    setClawState(1);
    setIntake(127);
    macroInToleranceSince = 0;
    liftPID.reset();
    return;
  }

  if (liftMovingToRightHeight && liftRightWaitingAfterClaw) {
    if (now - clawZeroedAt < 500) return;

    liftRightWaitingAfterClaw = false;
    macroInToleranceSince = 0;
    liftPID.reset();
    return;
  }

  if (std::fabs(error) > tolerance) {
    macroInToleranceSince = 0;
    return;
  }

  if (macroInToleranceSince == 0) {
    macroInToleranceSince = now;
    return;
  }

  if (now - macroInToleranceSince < 100) return;

  if (liftHomingFromAngle &&
      pros::c::rotation_reset_position(18) == PROS_ERR) {
    macroInToleranceSince = 0;
    return;
  }

  if (liftMovingToL2Height && liftL2RaisingToFlip) {
    setClawState(1);
    liftL2RaisingToFlip = false;
    macroInToleranceSince = 0;
    liftPID.reset();
    return;
  }

  if (liftMovingToRightHeight &&
      (liftRightRaisingToClearance || liftRightLoweringToClearance)) {
    const bool waitAfterClaw = liftRightRaisingToClearance;
    setClawState(0);
    liftRightRaisingToClearance = false;
    liftRightLoweringToClearance = false;
    liftRightWaitingAfterClaw = waitAfterClaw;
    if (waitAfterClaw) clawZeroedAt = now;
    macroInToleranceSince = 0;
    liftPID.reset();
    return;
  }

  if (liftMovingToL2Height) setClawState(1);

  stopLiftMacro();
}

// L1 manually raises; Down, L2, Right, and armed Up run the lift macros
void liftControl() {
  const std::uint32_t now = pros::millis();

  if (liftMacroActive()) {
    const bool downPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
    const bool l2Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    const bool rightPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
    const bool upPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
    const bool l1Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);

    if (rightPressed) horseMechArmed = true;
    if (downPressed || l2Pressed || l1Pressed) horseMechArmed = false;

    downWasPressed = downPressed;
    l2WasPressed = l2Pressed;
    rightWasPressed = rightPressed;
    upWasPressed = upPressed;

    if (macroStartedAt == 0) macroStartedAt = now;

    if (now - macroStartedAt >= 3000) {
      stopLiftMacro();
      lift.move_voltage(0);
      return;
    }

    if (liftMovingToHorseHeight && !horseWaitingForClamp) setIntake(127);

    updateLiftMacro(now);

    if (liftMacroActive()) {
      const double error = getLiftMacroError();
      const double voltage = std::clamp(liftPID.compute(error), -12.0, 12.0);
      lift.move_voltage(static_cast<int>(voltage * 1000.0));
    } else {
      lift.move_voltage(0);
    }
    return;
  }

  const bool downPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  const bool autonShortcut = master.get_digital(pros::E_CONTROLLER_DIGITAL_B);

  if (downPressed) horseMechArmed = false;

  if (downPressed && !downWasPressed && !autonShortcut) {
    startReturnToZeroMacro();
    downWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  downWasPressed = downPressed;

  const bool l2Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
  if (l2Pressed) horseMechArmed = false;
  if (l2Pressed && !l2WasPressed) {
    startL2Macro();
    l2WasPressed = true;
    lift.move_voltage(0);
    return;
  }
  l2WasPressed = l2Pressed;

  const bool rightPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
  if (rightPressed) horseMechArmed = true;
  if (rightPressed && !rightWasPressed) {
    startRightMacro();
    rightWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  rightWasPressed = rightPressed;

  const bool upPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
  if (upPressed && !upWasPressed && horseMechArmed) {
    startHorseMacro();
    upWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  upWasPressed = upPressed;

  const bool l1Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
  if (l1Pressed) horseMechArmed = false;
  lift.move_voltage(l1Pressed && getLiftPosition() < 4.4 ? 12000 : 0);
}

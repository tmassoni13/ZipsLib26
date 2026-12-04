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

// Initializes button values and sets the macro target to 0
double liftTargetPosition = 0.0;
bool downWasPressed = false;

enum class LiftMacroStage {
  inactive,
  returningToZero,
  doubleWaitingForClaw,
  doubleMovingLift,
  doubleMovingClaw,
  singleDelay,
  singleMovingLift
};

LiftMacroStage liftMacroStage = LiftMacroStage::inactive;
bool l2WasPressed = false;
bool l2TapPending = false;
std::uint32_t l2FirstTapTime = 0;
std::uint32_t macroInToleranceSince = 0;
std::uint32_t macroStageStartTime = 0;

// Returns the average position of all three lift motors
double getLiftPosition() {
  return (lift.get_position(0) +
          lift.get_position(1) +
          lift.get_position(2)) / 3.0;
}

// Configure lift motors, zero the encoders, and resets all control states
// Very important that the lift is in the correct down starting position when the code runs
void liftInit() {
  lift.set_brake_mode_all(pros::MotorBrake::hold);
  lift.move_voltage(0);
  lift.tare_position_all();

  liftTargetPosition = 0.0;
  downWasPressed = false;
  liftMacroStage = LiftMacroStage::inactive;
  l2WasPressed = false;
  l2TapPending = false;
  l2FirstTapTime = 0;
  macroInToleranceSince = 0;
  macroStageStartTime = 0;
  liftPID.reset();
}

bool liftMacroActive() {
  return liftMacroStage != LiftMacroStage::inactive;
}

bool liftMacroControlsIntake() {
  return liftMacroStage == LiftMacroStage::singleDelay ||
         liftMacroStage == LiftMacroStage::singleMovingLift;
}

void startReturnToZeroMacro() {
  setClawState(1);
  liftTargetPosition = 0.0;
  liftPID.reset();
  macroInToleranceSince = 0;
  liftMacroStage = LiftMacroStage::returningToZero;
}

void startDoubleTapMacro() {
  clamp.extend();
  liftTargetPosition = 0.9;
  liftPID.reset();
  macroInToleranceSince = 0;

  if (getLiftPosition() <= 2.0) {
    setClawState(0);
    liftMacroStage = LiftMacroStage::doubleWaitingForClaw;
  } else {
    setClawState(1);
    liftMacroStage = LiftMacroStage::doubleMovingLift;
  }
}

void startSingleTapMacro(std::uint32_t now) {
  clamp.extend();
  setIntake(0);
  macroInToleranceSince = 0;
  macroStageStartTime = now;
  liftMacroStage = LiftMacroStage::singleDelay;
}

void updateLiftMacro(std::uint32_t now) {
  if (liftMacroStage == LiftMacroStage::singleDelay) {
    setIntake(0);
    if (now - macroStageStartTime >= 100) {
      setIntake(127);
      liftTargetPosition = 1.5;
      liftPID.reset();
      setClawState(1);
      macroInToleranceSince = 0;
      liftMacroStage = LiftMacroStage::singleMovingLift;
    }
    return;
  }

  bool inTolerance = false;

  if (liftMacroStage == LiftMacroStage::returningToZero) {
    inTolerance = std::fabs(getLiftPosition()) <= 0.05;
  } else if (liftMacroStage == LiftMacroStage::doubleWaitingForClaw) {
    inTolerance = std::fabs(claw.get_position()) <= 2.0;
  } else if (liftMacroStage == LiftMacroStage::doubleMovingLift) {
    if (getLiftPosition() <= 2.0) {
      setClawState(0);
      if (std::fabs(claw.get_position()) <= 2.0) clamp.retract();
    }
    inTolerance = std::fabs(getLiftPosition() - 0.9) <= 0.05;
  } else if (liftMacroStage == LiftMacroStage::doubleMovingClaw) {
    inTolerance = std::fabs(claw.get_position()) <= 2.0;
  } else if (liftMacroStage == LiftMacroStage::singleMovingLift) {
    setIntake(127);
    inTolerance = std::fabs(getLiftPosition() - 1.5) <= 0.05;
  }

  if (!inTolerance) {
    macroInToleranceSince = 0;
    return;
  }

  if (macroInToleranceSince == 0) {
    macroInToleranceSince = now;
    return;
  }

  if (now - macroInToleranceSince < 100) return;

  macroInToleranceSince = 0;
  if (liftMacroStage == LiftMacroStage::returningToZero) {
    liftMacroStage = LiftMacroStage::inactive;
  } else if (liftMacroStage == LiftMacroStage::doubleWaitingForClaw) {
    clamp.retract();
    liftPID.reset();
    liftMacroStage = LiftMacroStage::doubleMovingLift;
  } else if (liftMacroStage == LiftMacroStage::doubleMovingLift) {
    setClawState(0);
    liftMacroStage = LiftMacroStage::doubleMovingClaw;
  } else if (liftMacroStage == LiftMacroStage::doubleMovingClaw) {
    clamp.retract();
    liftMacroStage = LiftMacroStage::inactive;
  } else if (liftMacroStage == LiftMacroStage::singleMovingLift) {
    setIntake(0);
    liftMacroStage = LiftMacroStage::inactive;
  }
}

void updateL2DoubleTap(std::uint32_t now) {
  const bool l2Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);

  if (l2Pressed && !l2WasPressed) {
    if (l2TapPending && now - l2FirstTapTime <= 350) {
      l2TapPending = false;
      startDoubleTapMacro();
    } else {
      l2TapPending = true;
      l2FirstTapTime = now;
    }
  }

  if (l2TapPending && now - l2FirstTapTime > 350) {
    l2TapPending = false;
    startSingleTapMacro(now);
  }

  l2WasPressed = l2Pressed;
}

// L1 manually raises the lift, while Down returns it to zero
void liftControl() {
  const std::uint32_t now = pros::millis();

  if (liftMacroActive()) {
    l2TapPending = false;
    l2WasPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    downWasPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  } else {
    updateL2DoubleTap(now);
  }

  if (liftMacroActive()) {
    updateLiftMacro(now);

    if (liftMacroStage == LiftMacroStage::returningToZero ||
        liftMacroStage == LiftMacroStage::doubleMovingLift ||
        liftMacroStage == LiftMacroStage::doubleMovingClaw ||
        liftMacroStage == LiftMacroStage::singleMovingLift) {
      const double error = liftTargetPosition - getLiftPosition();
      const double voltage = std::clamp(liftPID.compute(error), -12.0, 12.0);
      lift.move_voltage(static_cast<int>(voltage * 1000.0));
    } else {
      lift.move_voltage(0);
    }
    return;
  }

  const bool downPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  const bool autonShortcut = master.get_digital(pros::E_CONTROLLER_DIGITAL_B);

  if (downPressed && !downWasPressed && !autonShortcut) {
    startReturnToZeroMacro();
    downWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  downWasPressed = downPressed;

  const bool l1Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
  lift.move_voltage(l1Pressed && getLiftPosition() < 4.4 ? 12000 : 0);
}

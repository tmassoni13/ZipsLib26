/*
    lift.cpp

    Lift code for match and autonomous
*/

#include "includes.h"
#include "Chassis/PID.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <utility>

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

constexpr double flipOutHeight = 0.12;
constexpr double flipOutClearanceHeight = 0.75;
constexpr double releaseHeight = 0.50;
constexpr double loadHeight = 0.50;
constexpr double loadClearanceHeight = 1.20;
constexpr double liftMaxHeight = 4.30;
constexpr double clawHighLiftHeight = 4.00;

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
bool liftMovingToLeftHeight = false;
bool liftLeftMovingToRelease = false;
bool clawAtMaxLiftHeight = false;
bool liftMovingAfterClampOpen = false;
bool liftWaitingAfterClampOpen = false;
static bool autonLiftMacroRunning = false;
static pros::Mutex liftMutex;
static std::function<void()> startAfterHoming;
static std::optional<double> requestedLiftHeight;
bool resetButtonWasPressed = false;
bool l2WasPressed = false;
bool horseButtonWasPressed = false;
bool leftWasPressed = false;
std::uint32_t macroInToleranceSince = 0;
std::uint32_t macroStartedAt = 0;
std::uint32_t clawZeroedAt = 0;
std::uint32_t horseClampChangedAt = 0;
std::uint32_t clampOpenedAt = 0;
double horseHoldPosition = 0.0;
double liftLeftReleaseHeight = releaseHeight;
double clampLiftStartHeight = 0.0;
double clampLiftTargetHeight = 0.0;

static void runAutonLiftTask(void*);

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
  liftMovingToLeftHeight = false;
  liftLeftMovingToRelease = false;
  clawAtMaxLiftHeight = false;
  liftMovingAfterClampOpen = false;
  liftWaitingAfterClampOpen = false;
  requestedLiftHeight.reset();
  resetButtonWasPressed = false;
  l2WasPressed = false;
  horseButtonWasPressed = false;
  leftWasPressed = false;
  macroInToleranceSince = 0;
  macroStartedAt = 0;
  clawZeroedAt = 0;
  horseClampChangedAt = 0;
  clampOpenedAt = 0;
  horseHoldPosition = 0.0;
  liftLeftReleaseHeight = releaseHeight;
  clampLiftStartHeight = 0.0;
  clampLiftTargetHeight = 0.0;
  liftPID.reset();
  pros::Task(runAutonLiftTask, nullptr, "AutonLift");
}

static bool isLiftMoving() {
  return liftReturningToZero || liftMovingToL2Height ||
         liftMovingToRightHeight || liftMovingToHorseHeight ||
         liftMovingToLeftHeight || liftMovingAfterClampOpen ||
         requestedLiftHeight.has_value();
}

bool liftMacroActive() {
  std::lock_guard lock(liftMutex);
  return isLiftMoving();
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
  liftMovingToLeftHeight = false;
  liftLeftMovingToRelease = false;
  liftMovingAfterClampOpen = false;
  liftWaitingAfterClampOpen = false;
  requestedLiftHeight.reset();
  macroInToleranceSince = 0;
  liftPID.reset();

  if (stopHorseIntake) setIntake(0);
}

void startReturnToZeroMacro() {
  horseMechArmed = false;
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
  horseMechArmed = false;
  clamp.retract();
  liftL2RaisingToFlip = getLiftPosition() < flipOutClearanceHeight;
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

void armHorseMech() {
  std::lock_guard lock(liftMutex);
  horseMechArmed = true;
}

void startLoadMacro() {
  horseMechArmed = true;
  clamp.retract();
  const double position = getLiftPosition();

  liftRightRaisingToClearance = position < loadClearanceHeight;
  liftRightLoweringToClearance = position > loadClearanceHeight;
  liftRightWaitingAfterClaw = false;

  if (liftRightLoweringToClearance) {
    setClawState(1);
  } else if (!liftRightRaisingToClearance) {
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
  if (!horseMechArmed) return;

  clamp.extend();
  horseHoldPosition = getLiftPosition();
  if (horseHoldPosition > 1.9) setClawState(1);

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

void startLeftMacro() {
  horseMechArmed = false;
  const double position = getLiftPosition();
  if (position > 1.9) setClawState(1);

  if (position >= liftMaxHeight - 0.05) {
    clamp.retract();
    liftLeftMovingToRelease = false;
  } else {
    liftLeftReleaseHeight = std::max(position - 0.25, releaseHeight);
    liftLeftMovingToRelease = position > releaseHeight;
    if (!liftLeftMovingToRelease) clamp.retract();
  }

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
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  liftMovingToLeftHeight = true;
  macroStartedAt = pros::millis();
}

static void startClampOpenLiftMacro() {
  clampLiftStartHeight = getLiftPosition();
  clampLiftTargetHeight = std::min(clampLiftStartHeight + 0.12, liftMaxHeight);
  clampOpenedAt = pros::millis();
  liftWaitingAfterClampOpen = true;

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
  liftMovingToHorseHeight = false;
  horseWaitingForClamp = false;
  liftMovingToLeftHeight = false;
  liftLeftMovingToRelease = false;
  liftMovingAfterClampOpen = true;
  macroStartedAt = clampOpenedAt;
}

void toggleClampAndStartLift() {
  std::lock_guard lock(liftMutex);
  if (isLiftMoving()) return;

  clamp.toggle();
  if (!clamp.is_extended()) startClampOpenLiftMacro();
}

double getLiftMacroError() {
  if (requestedLiftHeight) return *requestedLiftHeight - getLiftPosition();

  if (liftMovingAfterClampOpen) {
    const double target = liftWaitingAfterClampOpen
                              ? clampLiftStartHeight
                              : clampLiftTargetHeight;
    return target - getLiftPosition();
  }

  if (liftMovingToLeftHeight) {
    const double target = liftLeftMovingToRelease ? liftLeftReleaseHeight : releaseHeight;
    return target - getLiftPosition();
  }

  if (liftMovingToHorseHeight) {
    const double target = horseWaitingForClamp ? horseHoldPosition : 1.2;
    return target - getLiftPosition();
  }

  if (liftMovingToRightHeight) {
    if (liftRightRaisingToClearance || liftRightLoweringToClearance ||
        liftRightWaitingAfterClaw) {
      return loadClearanceHeight - getLiftPosition();
    }
    return loadHeight - getLiftPosition();
  }

  if (!liftMovingToL2Height) return getLiftZeroError();

  const double target = liftL2RaisingToFlip ? flipOutClearanceHeight : flipOutHeight;
  return target - getLiftPosition();
}

void updateLiftMacro(std::uint32_t now) {
  const double tolerance = liftHomingFromAngle ? 0.01 : 0.05;
  const double error = getLiftMacroError();

  if (liftMovingAfterClampOpen && liftWaitingAfterClampOpen) {
    if (now - clampOpenedAt < 250) return;

    liftWaitingAfterClampOpen = false;
    macroInToleranceSince = 0;
    liftPID.reset();
    return;
  }

  if (liftMovingToHorseHeight && horseWaitingForClamp) {
    if (now - horseClampChangedAt < 400) return;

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

  if (liftMovingToLeftHeight && liftLeftMovingToRelease) {
    clamp.retract();
    liftLeftMovingToRelease = false;
    macroInToleranceSince = 0;
    liftPID.reset();
    return;
  }

  if (liftMovingToL2Height) setClawState(1);

  stopLiftMacro();
}

static void runLiftMacroTick(std::uint32_t now) {
  if (clawAtMaxLiftHeight) {
    setClawState(1);
    clawAtMaxLiftHeight = false;
  }

  if (macroStartedAt == 0) macroStartedAt = now;
  if (now - macroStartedAt >= 3000) {
    stopLiftMacro();
    lift.move_voltage(0);
    return;
  }

  if (liftMovingToHorseHeight && !horseWaitingForClamp) setIntake(127);
  updateLiftMacro(now);

  if (isLiftMoving()) {
    const double error = getLiftMacroError();
    const double voltage = std::clamp(liftPID.compute(error), -12.0, 12.0);
    lift.move_voltage(static_cast<int>(voltage * 1000.0));
  } else {
    lift.move_voltage(0);
  }
}

static void stopAutonLiftMacro() {
  if (!autonLiftMacroRunning) return;
  startAfterHoming = nullptr;
  const bool wasHoming = liftHomingFromAngle;
  stopLiftMacro();
  lift.move_voltage(0);
  autonLiftMacroRunning = false;
  if (wasHoming) {
    liftReturningToZero = true;
    liftHomingFromAngle = true;
    macroStartedAt = 0;
  }
}

void cancelAutonLift() {
  std::lock_guard lock(liftMutex);
  stopAutonLiftMacro();
}

bool autonLiftBusy() {
  std::lock_guard lock(liftMutex);
  return autonLiftMacroRunning;
}

static void runAutonLiftTask(void*) {
  while (true) {
    {
      std::lock_guard lock(liftMutex);
      if (pros::competition::is_disabled()) {
        stopAutonLiftMacro();
      } else if (autonLiftMacroRunning) {
        runLiftMacroTick(pros::millis());
        if (!isLiftMoving() && startAfterHoming) {
          auto start = std::move(startAfterHoming);
          startAfterHoming = nullptr;
          start();
        }
        autonLiftMacroRunning = isLiftMoving();
      }
    }
    pros::delay(20);
  }
}

static void startAutonLiftMacro(std::function<void()> startMacro, bool requiresHorseArm = false) {
  std::lock_guard lock(liftMutex);
  if (pros::competition::is_disabled() || (requiresHorseArm && !horseMechArmed)) return;

  if (liftHomingFromAngle) {
    startAfterHoming = std::move(startMacro);
    autonLiftMacroRunning = true;
    return;
  }

  if (isLiftMoving()) {
    stopLiftMacro();
    lift.move_voltage(0);
  }
  startMacro();
  autonLiftMacroRunning = isLiftMoving();
}

void liftScoreAndReset() { startAutonLiftMacro(startL2Macro); }
void horseReset() { startAutonLiftMacro(startLoadMacro); }
void horse() { startAutonLiftMacro(startHorseMacro, true); }

void liftSetHeight(double rotations) {
  if (!std::isfinite(rotations)) return;

  startAutonLiftMacro([rotations] {
    const double target = std::clamp(rotations, 0.0, liftMaxHeight);
    const double position = getLiftPosition();
    if (target == 0.0 || (position > 1.9 && target < position)) {
      setClawState(1);
    }
    requestedLiftHeight = target;
    liftPID.reset(target - position);
    macroInToleranceSince = 0;
    macroStartedAt = pros::millis();
  });
}

// L1 manually raises; the D-pad and L2 run the lift macros.
void liftControl(bool suppressHorseButton) {
  std::lock_guard lock(liftMutex);
  const std::uint32_t now = pros::millis();
  const double liftPosition = getLiftPosition();
  const bool resetButtonPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
  const bool horseButtonPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);

  if (!isLiftMoving()) {
    if (liftPosition >= clawHighLiftHeight) {
      setClawState(2);
      clawAtMaxLiftHeight = true;
    } else if (clawAtMaxLiftHeight && liftPosition < clawHighLiftHeight - 0.05) {
      setClawState(1);
      clawAtMaxLiftHeight = false;
    }
  }

  if (isLiftMoving()) {
    const bool l2Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    const bool leftPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
    const bool l1Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);

    if (!autonLiftMacroRunning && (resetButtonPressed || l2Pressed || leftPressed || l1Pressed)) {
      horseMechArmed = false;
    }

    resetButtonWasPressed = resetButtonPressed;
    l2WasPressed = l2Pressed;
    horseButtonWasPressed = horseButtonPressed;
    leftWasPressed = leftPressed;

    if (!autonLiftMacroRunning) runLiftMacroTick(now);
    return;
  }

  if (resetButtonPressed) horseMechArmed = false;

  if (resetButtonPressed && !resetButtonWasPressed) {
    startReturnToZeroMacro();
    resetButtonWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  resetButtonWasPressed = resetButtonPressed;

  const bool l2Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
  if (l2Pressed) horseMechArmed = false;
  if (l2Pressed && !l2WasPressed) {
    startL2Macro();
    l2WasPressed = true;
    lift.move_voltage(0);
    return;
  }
  l2WasPressed = l2Pressed;

  const bool leftPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
  if (leftPressed) horseMechArmed = false;
  if (leftPressed && !leftWasPressed) {
    startLeftMacro();
    leftWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  leftWasPressed = leftPressed;

  if (horseButtonPressed && !horseButtonWasPressed &&
      !suppressHorseButton && !master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
    if (horseMechArmed) {
      startHorseMacro();
    } else {
      startLoadMacro();
    }
    horseButtonWasPressed = true;
    lift.move_voltage(0);
    return;
  }
  horseButtonWasPressed = horseButtonPressed;

  const bool l1Pressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
  if (l1Pressed) {
    horseMechArmed = false;
    if (liftPosition < clawHighLiftHeight) setClawState(1);
  }
  lift.move_voltage(l1Pressed && liftPosition < liftMaxHeight ? 12000 : 0);
}

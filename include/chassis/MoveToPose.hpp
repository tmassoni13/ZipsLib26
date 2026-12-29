/*
    MoveToPose.hpp

    Declares the internal OTOS move-to-pose controller.
*/

#pragma once

#include "Chassis/ChassisTypes.hpp"
#include "pros/motor_group.hpp"
#include <atomic>
#include <functional>

namespace zips {

struct MoveToPoseSettings {
  double lateralKp = 0.0;
  double lateralKi = 0.0;
  double lateralKd = 0.0;
  double lateralStartI = 0.0;
  double angularKp = 0.0;
  double angularKi = 0.0;
  double angularKd = 0.0;
  double angularStartI = 0.0;
  double maxLateralVoltage = 0.0;
  double maxAngularVoltage = 0.0;
  double closeMaxAngularVoltage = 2.0;
  double minLateralVoltage = 0.0;
  double lateralSlew = 0.0;
  bool angularPriority = false;
  double lead = 0.6;
  double driftCompensation = 0.0;
  double closeDistance = 7.5;
  double closeMinimumVoltage = 0.47;
  double lateralSettleError = 1.0;
  double angularSettleError = 3.0;
  int settleTime = 200;
  double timeout = 3000.0;
  double earlyExitRange = 0.0;
  double otosTimeout = 250.0;
};

struct MoveToPoseRuntime {
  pros::MotorGroup* leftMotors = nullptr;
  pros::MotorGroup* rightMotors = nullptr;
  double maxVoltage = 12.0;
  std::function<Pose2D()> poseGetter;
  std::function<int()> otosTimestampGetter;
  std::atomic<bool>* running = nullptr;
  std::atomic<bool>* cancelled = nullptr;
};

void moveToPose(MoveToPoseRuntime runtime,
                MoveToPoseSettings settings,
                Pose2D target,
                MotionOptions options);

} // namespace zips

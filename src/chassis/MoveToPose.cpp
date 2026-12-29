/*
    MoveToPose.cpp

    Adapts LemLib's move-to-pose carrot controller to the Zips OTOS coordinate
    system and voltage-based drivetrain interface.
*/

#include "Chassis/MoveToPose.hpp"
#include "Chassis/PID.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace zips {
namespace {

constexpr std::uint32_t kLoopTimeMs = 10;
constexpr double kEpsilon = 1e-6;

struct Point {
  double x = 0.0;
  double y = 0.0;
};

struct TaskData {
  MoveToPoseRuntime runtime;
  MoveToPoseSettings settings;
  Pose2D target;
  MotionOptions options;
};

struct DriveOutputs {
  double left = 0.0;
  double right = 0.0;
};

double wrapDegrees(double angle) {
  return std::remainder(angle, 360.0);
}

double distanceTo(const Pose2D& pose, const Point& point) {
  return std::hypot(point.x - pose.x, point.y - pose.y);
}

double headingTo(const Pose2D& pose, const Point& point) {
  const double dx = point.x - pose.x;
  const double dy = point.y - pose.y;
  if (std::hypot(dx, dy) <= kEpsilon) return pose.theta;
  return -std::atan2(dx, dy) * 180.0 / M_PI;
}

Point headingVector(double headingDegrees) {
  const double heading = headingDegrees * M_PI / 180.0;
  return {-std::sin(heading), std::cos(heading)};
}

double slew(double target, double current, double rate, double dt) {
  if (rate <= 0.0 || dt <= 0.0) return target;
  const double maxChange = rate * dt;
  return std::clamp(target, current - maxChange, current + maxChange);
}

double tangentArcCurvature(const Pose2D& pose, const Point& point) {
  const double dx = point.x - pose.x;
  const double dy = point.y - pose.y;
  const double distanceSquared = dx * dx + dy * dy;
  if (distanceSquared <= kEpsilon) return 0.0;

  const double heading = pose.theta * M_PI / 180.0;
  const double localRight = dx * std::cos(heading) + dy * std::sin(heading);
  return -2.0 * localRight / distanceSquared;
}

DriveOutputs desaturate(double lateral,
                        double angular,
                        double maxVoltage) {
  DriveOutputs output{lateral - angular, lateral + angular};
  const double largest = std::max(std::abs(output.left),
                                  std::abs(output.right));
  if (largest > maxVoltage && largest > kEpsilon) {
    const double scale = maxVoltage / largest;
    output.left *= scale;
    output.right *= scale;
  }
  return output;
}

bool validRuntime(const MoveToPoseRuntime& runtime) {
  return runtime.leftMotors != nullptr &&
         runtime.rightMotors != nullptr &&
         static_cast<bool>(runtime.poseGetter) &&
         static_cast<bool>(runtime.otosTimestampGetter) &&
         runtime.running != nullptr &&
         runtime.cancelled != nullptr;
}

void stopMotion(const MoveToPoseRuntime& runtime) {
  if (runtime.leftMotors != nullptr) {
    runtime.leftMotors->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    runtime.leftMotors->move_voltage(0);
  }
  if (runtime.rightMotors != nullptr) {
    runtime.rightMotors->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    runtime.rightMotors->move_voltage(0);
  }
}

void runMovement(TaskData data) {
  if (!validRuntime(data.runtime)) {
    stopMotion(data.runtime);
    if (data.runtime.running != nullptr) data.runtime.running->store(false);
    return;
  }

  const double timeout = data.options.timeout > 0.0
    ? data.options.timeout
    : std::max(0.0, data.settings.timeout);
  const double staleTimeout = std::max(1.0, data.settings.otosTimeout);
  const double maxMotorVoltage = std::clamp(
    std::abs(data.runtime.maxVoltage), 0.0, 12.0);
  const double maxLateralVoltage = std::clamp(
    std::abs(data.settings.maxLateralVoltage), 0.0, maxMotorVoltage);
  const double maxAngularVoltage = std::clamp(
    std::abs(data.settings.maxAngularVoltage), 0.0, maxMotorVoltage);
  const double closeMaxAngularVoltage = std::clamp(
    std::abs(data.settings.closeMaxAngularVoltage),
    0.0,
    maxAngularVoltage);
  const double minLateralVoltage = std::clamp(
    std::abs(data.settings.minLateralVoltage), 0.0, maxLateralVoltage);
  const double lead = std::clamp(data.settings.lead, 0.0, 1.0);

  PID lateralPID(data.settings.lateralKp,
                 data.settings.lateralKi,
                 data.settings.lateralKd,
                 data.settings.lateralStartI,
                 std::abs(data.settings.lateralSettleError),
                 std::max(0, data.settings.settleTime),
                 0,
                 static_cast<int>(kLoopTimeMs));
  PID angularPID(data.settings.angularKp,
                 data.settings.angularKi,
                 data.settings.angularKd,
                 data.settings.angularStartI,
                 std::abs(data.settings.angularSettleError),
                 std::max(0, data.settings.settleTime),
                 0,
                 static_cast<int>(kLoopTimeMs));

  bool close = false;
  bool pidInitialized = false;
  bool previousSameSide = false;
  double previousLateralOutput = 0.0;
  double closeMaxLateralVoltage = maxLateralVoltage;
  std::vector<DistanceTrigger> triggers = data.options.onApproach;
  const std::uint32_t startTime = pros::millis();
  std::uint32_t previousTime = startTime;

  data.runtime.leftMotors->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  data.runtime.rightMotors->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  if (data.options.onStart) data.options.onStart();

  while (!data.runtime.cancelled->load()) {
    const std::uint32_t now = pros::millis();
    if (timeout > 0.0 && static_cast<double>(now - startTime) >= timeout) break;

    const int lastOtosUpdate = data.runtime.otosTimestampGetter();
    if (lastOtosUpdate < 0 ||
        static_cast<double>(now - static_cast<std::uint32_t>(lastOtosUpdate)) >
          staleTimeout) {
      break;
    }

    const Pose2D pose = data.runtime.poseGetter();
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.theta)) {
      break;
    }

    const Point targetPoint{data.target.x, data.target.y};
    const double targetDistance = distanceTo(pose, targetPoint);
    const bool enteredClose = !close &&
      targetDistance < std::max(0.0, data.settings.closeDistance);
    if (enteredClose) {
      close = true;
      closeMaxLateralVoltage = std::min(
        maxLateralVoltage,
        std::max(std::abs(previousLateralOutput),
                 std::abs(data.settings.closeMinimumVoltage)));
    }

    const double travelHeading = data.options.reversed
      ? wrapDegrees(data.target.theta + 180.0)
      : data.target.theta;
    const Point targetForward = headingVector(travelHeading);
    const Point carrot = close ? targetPoint : Point{
      data.target.x - targetForward.x * lead * targetDistance,
      data.target.y - targetForward.y * lead * targetDistance
    };

    const double carrotHeading = headingTo(pose, carrot);
    const double scalar = std::cos(
      wrapDegrees(carrotHeading - pose.theta) * M_PI / 180.0);
    const double lateralError = close
      ? targetDistance * scalar
      : targetDistance * ((scalar > 0.0) - (scalar < 0.0));
    const double adjustedHeading = data.options.reversed
      ? pose.theta + 180.0
      : pose.theta;
    const double angularError = close
      ? wrapDegrees(data.target.theta - pose.theta)
      : wrapDegrees(carrotHeading - adjustedHeading);

    if (!pidInitialized || enteredClose) {
      lateralPID.reset(lateralError);
      angularPID.reset(angularError);
      pidInitialized = true;
    }

    for (DistanceTrigger& trigger : triggers) {
      if (!trigger.triggered &&
          targetDistance <= trigger.distanceBeforeTarget) {
        if (trigger.action) trigger.action();
        trigger.triggered = true;
      }
    }

    double angularOutput = angularPID.compute(angularError);
    const double angularLimit = close
      ? closeMaxAngularVoltage
      : maxAngularVoltage;
    angularOutput = std::clamp(
      angularOutput, -angularLimit, angularLimit);
    if (close &&
        std::abs(angularError) <=
          std::abs(data.settings.angularSettleError)) {
      angularOutput = 0.0;
    }

    double lateralOutput = lateralPID.compute(lateralError);
    const double lateralLimit = close
      ? closeMaxLateralVoltage
      : maxLateralVoltage;
    lateralOutput = std::clamp(lateralOutput, -lateralLimit, lateralLimit);

    double dt = static_cast<double>(now - previousTime) / 1000.0;
    if (dt <= 0.0) dt = kLoopTimeMs / 1000.0;
    previousTime = now;

    if (!close) {
      lateralOutput = slew(lateralOutput,
                           previousLateralOutput,
                           data.settings.lateralSlew,
                           dt);
    }

    const double curvature = std::abs(tangentArcCurvature(pose, carrot));
    const double maxSlipVoltage =
      curvature > kEpsilon && data.settings.driftCompensation > 0.0
        ? std::sqrt(data.settings.driftCompensation / curvature)
        : std::numeric_limits<double>::infinity();
    lateralOutput = std::clamp(
      lateralOutput, -maxSlipVoltage, maxSlipVoltage);

    if (data.settings.angularPriority) {
      const double availableLateral = std::max(
        0.0, maxLateralVoltage - std::abs(angularOutput));
      lateralOutput = std::clamp(
        lateralOutput, -availableLateral, availableLateral);
    }

    if (!close) {
      if (data.options.reversed) {
        lateralOutput = std::min(lateralOutput, 0.0);
      } else {
        lateralOutput = std::max(lateralOutput, 0.0);
      }
    }

    if (data.options.reversed && lateralOutput < 0.0 &&
        -lateralOutput < minLateralVoltage) {
      lateralOutput = -minLateralVoltage;
    } else if (!data.options.reversed && lateralOutput > 0.0 &&
               lateralOutput < minLateralVoltage) {
      lateralOutput = minLateralVoltage;
    }
    previousLateralOutput = lateralOutput;

    if (close && lateralPID.is_settled() && angularPID.is_settled()) break;

    const double targetHeading = travelHeading * M_PI / 180.0;
    const auto sideOfExitPlane = [&](double x, double y) {
      const double alongTargetHeading =
        (x - data.target.x) * -std::sin(targetHeading) +
        (y - data.target.y) * std::cos(targetHeading);
      return alongTargetHeading >= -data.settings.earlyExitRange;
    };
    const bool sameSide = sideOfExitPlane(pose.x, pose.y) ==
                          sideOfExitPlane(carrot.x, carrot.y);
    if (!sameSide && previousSameSide && close &&
        minLateralVoltage > 0.0) {
      break;
    }
    previousSameSide = sameSide;

    const DriveOutputs output = desaturate(
      lateralOutput, angularOutput, maxMotorVoltage);
    data.runtime.leftMotors->move_voltage(static_cast<std::int32_t>(
      std::clamp(output.left * 1000.0, -12000.0, 12000.0)));
    data.runtime.rightMotors->move_voltage(static_cast<std::int32_t>(
      std::clamp(output.right * 1000.0, -12000.0, 12000.0)));

    pros::delay(kLoopTimeMs);
  }

  stopMotion(data.runtime);
  if (data.options.onExit) data.options.onExit();
  data.runtime.running->store(false);
}

} // namespace

void moveToPose(MoveToPoseRuntime runtime,
                MoveToPoseSettings settings,
                Pose2D target,
                MotionOptions options) {
  runMovement(TaskData{
    std::move(runtime), settings, target, std::move(options)
  });
}

} // namespace zips

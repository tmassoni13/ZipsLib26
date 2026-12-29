/*
    Tuning.hpp

    Stores chassis tuning values and turn profiles used by motion commands.
*/

#pragma once

#include <array>
#include "Chassis/ChassisTypes.hpp"

namespace zips {

struct TurnProfileSetting {
  int angleDeg = 0;
  TurnProfile profile;
};

struct Tuning {
  double turnLargeThreshold = 3.0;    // degrees
  double turnSmallThreshold = 1.0;    // degrees
  double turnDtMin = 1e-3;            // seconds
  
  // driveDistance defaults
  double driveMaxVoltage = 12.0;      // volts
  double headingMaxVoltage = 12.0;     // volts
  double driveSettleError = 1.0;        // inches
  double driveSettleTime = 200.0;       // ms
  double driveTimeout = 3000.0;         // ms
  double driveKp = 1.2;
  double driveKi = 0.0;
  double driveKd = 8;
  double driveStartI = 3.0;

  // OTOS move-to-pose defaults
  double toLateralKp = .5;
  double toLateralKi = 0.0;
  double toLateralKd = 4;
  double toLateralStartI = 3.0;
  double toAngularKp = 0.6;
  double toAngularKi = 0.0;
  double toAngularKd = 2;
  double toAngularStartI = 15.0;
  double toMaxLateralVoltage = 12.0;        // volts
  double toMaxAngularVoltage = 12.0;        // volts
  double toCloseMaxAngularVoltage = 12.0;   // volts
  double toMinLateralVoltage = 0.0;       // volts
  double toLateralSlew = 12.0;            // volts per second
  bool toAngularPriority = true;          // reserves lateral voltage for turning
  double toLead = 0.6;                    // carrot lead, 0 to 1
  double toDriftCompensation = 0.0;       // volts squared per inch
  double toCloseDistance = 7.5;           // inches
  double toCloseMinimumVoltage = 0.47;    // volts
  double toLateralSettleError = 1.0;      // inches
  double toAngularSettleError = 3.0;      // degrees
  double toSettleTime = 200.0;            // ms
  double toTimeout = 5000.0;              // ms
  double toEarlyExitRange = 0.0;          // inches
  double toOtosTimeout = 250.0;           // ms

  double headingKp = .55;
  double headingKi = 0.0;
  double headingKd = 4.4;
  double headingStartI = 15.0;

  std::array<TurnProfileSetting, 12> turnProfiles;
};

inline Tuning tuning = [] {
  Tuning t;
  t.turnProfiles = {{
    {15,  {3.3, 0.0, 17.9}},
    {30,  {3.3, 0.0, 17.9}},
    {45,  {3.3, 0.0, 17.9}},
    {60,  {3.4, 0.0, 17.9}},
    {75,  {3.4, 0.0, 17.9}},
    {90,  {3.5, 0.0, 17.9}},
    {105, {3.5, 0.0, 17.9}},
    {120, {3.5, 0.0, 17.9}},
    {135, {3.5, 0.0, 17.9}},
    {150, {3.5, 0.0, 17.9}},
    {165, {3.5, 0.0, 17.9}},
    {180, {3.5, 0.0, 17.9}},
  }};
  return t;
}();

}  // namespace zips

/*
    claw.cpp

    Claw code for match and autonomous
*/

#include "includes.h"
#include "Chassis/PID.hpp"

#include <algorithm>
#include <array>

// Claw motor
pros::Motor claw(21, pros::MotorGearset::green, pros::MotorUnits::degrees);

// Clamp piston
pros::adi::Pneumatics clamp('A', false);

// Claw states using IME angle values
const std::array<double, 3> clawPositions = {-15.0, 105.0, 170.0};

// Active claw PID with output measured in volts
zips::PID clawPID(0.16,
                  0.002,
                  0.04,
                  10,
                  20);

int clawState = 0;
bool clawButtonWasPressed = false;
bool clampButtonWasPressed = false;

// Zeros the claw IME at the closed position and selects the zero starting state
void clawInit() {
  claw.set_brake_mode(pros::MotorBrake::hold);
  claw.move_voltage(0);
  claw.tare_position();

  clawState = 0;
  clawButtonWasPressed = false;
  clampButtonWasPressed = false;
  clamp.retract();
  clawPID.reset();
}

// Selects one of the two configured claw states
void setClawState(int state) {
  state = std::clamp(state, 0, 2);
  if (state == clawState) return;

  clawState = state;
  clawPID.reset();
}

// Toggles the claw with B, toggles the clamp with Y, and actively holds the claw
void clawControl() {
  const bool buttonPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_B);
  const bool autonShortcut = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  const bool clampButtonPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
  const bool macroActive = liftMacroActive();

  if (!macroActive && buttonPressed && !clawButtonWasPressed && !autonShortcut) {
    setClawState(clawState == 0 ? 1 : 0);
  }
  clawButtonWasPressed = buttonPressed;

  if (!macroActive && clampButtonPressed && !clampButtonWasPressed) {
    clamp.toggle();
    if (!clamp.is_extended()) startClampOpenLiftMacro();
  }
  clampButtonWasPressed = clampButtonPressed;

  const double error = clawPositions[clawState] - claw.get_position();
  const double voltage = std::clamp(clawPID.compute(error), -12.0, 12.0);
  claw.move_voltage(static_cast<int>(voltage * 1000.0));
}

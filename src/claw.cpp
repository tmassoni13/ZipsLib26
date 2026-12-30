/*
    claw.cpp

    Claw code for match and autonomous
*/

#include "includes.h"
#include "Chassis/PID.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <array>
#include <atomic>

// Claw motor
pros::Motor claw(21, pros::MotorGearset::green, pros::MotorUnits::degrees);

// Clamp piston
pros::adi::Pneumatics clamp('A', false);

// Claw states using IME angle values
const std::array<double, 3> clawPositions = {-15.0, 105.0, 190.0};

// Active claw PID with output measured in volts
zips::PID clawPID(0.16,
                  0.002,
                  0.04,
                  10,
                  20);

static std::atomic<int> clawState{0};
bool clawButtonWasPressed = false;
bool clampButtonWasPressed = false;

// Keep the claw on target through blocking autonomous movements.
static void holdClaw(void*) {
  int previousState = -1;

  while (true) {
    if (pros::competition::is_disabled()) {
      if (previousState != -1) claw.move_voltage(0);
      previousState = -1;
    } else {
      const int state = clawState.load();
      if (state != previousState) {
        clawPID.reset();
        previousState = state;
      }
      const double error = clawPositions[state] - claw.get_position();
      const double voltage = std::clamp(clawPID.compute(error), -12.0, 12.0);
      claw.move_voltage(static_cast<int>(voltage * 1000.0));
    }
    pros::delay(20);
  }
}

// Zeros the claw IME at the closed position and selects the zero starting state
void clawInit() {
  claw.set_brake_mode(pros::MotorBrake::hold);
  claw.move_voltage(0);
  claw.tare_position();

  clawState = 0;
  clawButtonWasPressed = false;
  clampButtonWasPressed = false;
  clamp.retract();
  pros::Task(holdClaw, nullptr, "ClawHold");
}

// Selects one of the configured claw states.
void setClawState(int state) {
  clawState.store(std::clamp(state, 0, 2));
}

// Toggles the claw with B and the clamp with Right.
void clawControl() {
  const bool buttonPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_B);
  const bool autonShortcut = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  const bool clampButtonPressed = master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
  const bool macroActive = liftMacroActive();

  if (!macroActive && buttonPressed && !clawButtonWasPressed && !autonShortcut) {
    setClawState(clawState.load() == 0 ? 1 : 0);
  }
  clawButtonWasPressed = buttonPressed;

  if (!macroActive && clampButtonPressed && !clampButtonWasPressed) {
    toggleClampAndStartLift();
  }
  clampButtonWasPressed = clampButtonPressed;
}

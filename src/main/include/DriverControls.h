// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <frc/XboxController.h>
#include <ctre/phoenix6/swerve/SwerveRequest.hpp>

#include "logging/Logger.h"
#include "subsystems/Superstructure.h"
#include "utils/EdgeDetector.h"

namespace subsystems {
class Drivetrain;
}

/**
 * The driver's Xbox controller (port 0), sampled once per loop so every part of the loop sees the
 * same presses, and the field-centric drive it commands.
 *
 *   left stick / right stick X   drive (field-centric) / turn
 *   left trigger (hold)          coral station intake          left bumper (hold)  ground coral
 *   A / B / X / Y                L1 / L2 / L3 / L4              right trigger (hold) score
 *   D-pad up / down / left       high / low reef algae, ground algae
 *   D-pad right                  processor                      left stick click    barge
 *   right bumper (hold)          auto-align to the goal's target
 *   right stick click (hold)     eject everything               back                stow
 *   start                        reset field-centric heading
 */
class DriverControls {
 public:
  static constexpr int kPort = 0;

  struct Buttons {
    EdgeDetector a, b, x, y;
    EdgeDetector leftTrigger, rightTrigger, leftBumper, rightBumper;
    EdgeDetector povUp, povDown, povLeft, povRight;
    EdgeDetector leftStick, rightStick, back, start;
  };

  /** Takes a first sample, so a button already held at boot is not a press. */
  DriverControls();

  /** Reads every button. Call once per loop. */
  void Sample();
  const Buttons& Get() const { return m_buttons; }
  bool Connected() const;

  /** The superstructure's inputs this loop; {@code score} is the (latched) right trigger. */
  Superstructure::OperatorInputs ArmInputs(bool score) const;

  /**
   * The sticks as a field-centric request: squared response, deadband, then a slew limit (the
   * driver's acceleration, which falls with {@code maxSpeed}, the arm-height speed limit) and the
   * drivetrain's anti-tip limit.
   */
  ctre::phoenix6::swerve::requests::FieldCentric& DriveRequest(subsystems::Drivetrain& drive,
                                                               double maxSpeed, bool red);
  /** Where the slew starts from next time (operator frame, m/s): another control's last speed. */
  void ResetSlew(double vx, double vy) {
    m_lastVx = vx;
    m_lastVy = vy;
  }

 private:
  frc::XboxController m_hid{kPort};
  Buttons m_buttons;
  /** Last translation command (operator frame, m/s), for the slew limit. */
  double m_lastVx = 0, m_lastVy = 0;
  ctre::phoenix6::swerve::requests::FieldCentric m_request;
  logging::Output<double> m_maxSpeedLog{"Drive/ArmLimitedMaxSpeed"};
};

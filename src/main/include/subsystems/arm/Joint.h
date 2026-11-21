// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <memory>
#include <string>

#include "logging/Logger.h"
#include "subsystems/arm/JointIO.h"
#include "utils/DisableSubsystem.h"

/**
 * One position-controlled joint of the arm (pivot, elevator or wrist). The superstructure gives
 * it a position and a gravity feedforward every loop; it runs Motion Magic on the leader motor.
 */
class Joint : public DisableSubsystem {
 public:
  Joint(bool enabled, std::string name, std::unique_ptr<JointIO> io, double tolerance,
        double minPosition, double maxPosition);

  void Periodic() override;

  // Requests: call every loop the request should hold.
  /** To {@code position}; with {@code acceleration} > 0, that profile (Dynamic Motion Magic). */
  void SetPosition(double position, double feedforwardVolts, double cruise = 0,
                   double acceleration = 0);
  void SetVoltage(double volts);
  void Off();
  /** Tells the motors where the joint is (it boots stowed against its hardstop). */
  void ResetPosition(double position);

  double Position() const { return m_inputs.position; }
  double Velocity() const { return m_inputs.velocity; }
  double RequestedPosition() const { return m_requested; }
  /** Within tolerance of the requested position and nearly stopped. */
  bool AtPosition() const;
  bool AtPosition(double position) const;
  const JointIOInputs& Inputs() const { return m_inputs; }
  double Tolerance() const { return m_tolerance; }

 private:
  std::unique_ptr<JointIO> m_io;
  JointIOInputs m_inputs;
  double m_tolerance, m_min, m_max;
  double m_requested = 0.0;
  double m_feedforward = 0.0;
  logging::InputsLogger m_inputsLog;
  logging::Output<double> m_requestedLog;
  logging::Output<double> m_feedforwardLog;
  logging::Output<bool> m_atPositionLog;
};

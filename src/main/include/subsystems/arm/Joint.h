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

/**
 * One position-controlled joint of the arm (pivot, elevator or wrist). The superstructure calls
 * one request (SetPosition or Off) every loop; the leader runs Motion Magic on the Talon.
 */
class Joint {
 public:
  Joint(const JointSpec& spec, std::unique_ptr<JointIO> io);
  Joint(const Joint&) = delete;
  Joint& operator=(const Joint&) = delete;

  /** Reads and logs the inputs. Call once per loop, before any request. */
  void Periodic();

  /** To {@code position}; with {@code acceleration} > 0, that profile (Dynamic Motion Magic). */
  void SetPosition(double position, double feedforwardVolts, double cruise = 0,
                   double acceleration = 0);
  /** Motors to neutral (brake). Sent once: the Talon keeps applying it. */
  void Off();
  /** Tells the motors where the joint is (it boots stowed against its hardstop). */
  void ResetPosition(double position) { m_io->ResetPosition(position); }

  double Position() const { return m_inputs.position; }
  double Velocity() const { return m_inputs.velocity; }
  double RequestedPosition() const { return m_requested; }
  /** Within tolerance of the requested position and nearly stopped. */
  bool AtPosition() const { return AtPosition(m_requested); }
  bool AtPosition(double position) const;
  /**
   * Where to hold the joint still: its setpoint if it is resting there (moving the setpoint to
   * the measured position would nudge it by the difference), else where it is.
   */
  double HoldPosition() const { return AtPosition() ? m_requested : Position(); }
  const JointInputs& Inputs() const { return m_inputs; }
  double Tolerance() const { return m_tolerance; }

 private:
  const std::string m_name;
  std::unique_ptr<JointIO> m_io;
  JointInputs m_inputs;
  const double m_tolerance, m_min, m_max;
  double m_requested = 0.0;
  double m_feedforward = 0.0;
  bool m_neutral = false;
  logging::InputsLogger m_inputsLog;
  logging::Output<double> m_requestedLog;
  logging::Output<double> m_feedforwardLog;
  logging::Output<bool> m_atPositionLog;
};

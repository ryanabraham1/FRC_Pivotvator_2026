// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/arm/Joint.h"

#include <algorithm>
#include <cmath>

#include "logging/LoggedTracer.h"

Joint::Joint(bool enabled, std::string name, std::unique_ptr<JointIO> io, double tolerance,
             double minPosition, double maxPosition)
    : DisableSubsystem(enabled, name),
      m_io{std::move(io)},
      m_tolerance{tolerance},
      m_min{minPosition},
      m_max{maxPosition},
      m_inputsLog{name},
      m_requestedLog{name + "/reqPosition"},
      m_feedforwardLog{name + "/feedforwardVolts"},
      m_atPositionLog{name + "/atPosition"} {
  m_inputsLog.Add("position", &m_inputs.position);
  m_inputsLog.Add("velocity", &m_inputs.velocity);
  m_inputsLog.Add("profilePosition", &m_inputs.profilePosition);
  m_inputsLog.Add("leaderVoltage", &m_inputs.leaderVoltage);
  m_inputsLog.Add("statorCurrent", &m_inputs.statorCurrent);
  m_inputsLog.Add("supplyCurrent", &m_inputs.supplyCurrent);
}

void Joint::Periodic() {
  m_io->UpdateInputs(m_inputs);
  m_inputsLog.Publish();
  m_requestedLog.Set(m_requested);
  m_feedforwardLog.Set(m_feedforward);
  m_atPositionLog.Set(AtPosition());
  logging::LoggedTracer::Record(GetName().c_str());
}

void Joint::SetPosition(double position, double feedforwardVolts, double cruise,
                        double acceleration) {
  if (Request()) {
    m_requested = std::clamp(position, m_min, m_max);
    m_feedforward = feedforwardVolts;
    m_io->SetPosition(m_requested, feedforwardVolts, cruise, acceleration);
  }
}

void Joint::SetVoltage(double volts) {
  if (Request()) {
    m_io->SetVoltage(volts);
  }
}

void Joint::Off() {
  if (Request() && GoalChanged()) {
    m_feedforward = 0;
    m_io->Off();
  }
}

void Joint::ResetPosition(double position) { m_io->ResetPosition(position); }

bool Joint::AtPosition() const { return AtPosition(m_requested); }

bool Joint::AtPosition(double position) const {
  return std::abs(m_inputs.position - position) <= m_tolerance &&
         std::abs(m_inputs.velocity) <= m_tolerance * 8;
}

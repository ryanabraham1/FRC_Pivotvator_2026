// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/endeffector/EndEffector.h"

#include <cmath>

#include <frc/DriverStation.h>

#include "logging/LoggedTracer.h"
#include "subsystems/endeffector/EndEffectorConstants.h"

namespace ee = end_effector;

EndEffector::EndEffector(bool enabled, std::unique_ptr<EndEffectorIO> io)
    : DisableSubsystem(enabled, "EndEffector"), m_io{std::move(io)} {
  m_inputsLog.Add("coralVelocity", &m_inputs.coralVelocity);
  m_inputsLog.Add("coralVoltage", &m_inputs.coralVoltage);
  m_inputsLog.Add("coralStatorCurrent", &m_inputs.coralStatorCurrent);
  m_inputsLog.Add("coralPosition", &m_inputs.coralPosition);
  m_inputsLog.Add("coralOpenRangeM", &m_inputs.coralOpenRangeM);
  m_inputsLog.Add("coralFarRangeM", &m_inputs.coralFarRangeM);
  m_inputsLog.Add("coralRangesValid", &m_inputs.coralRangesValid);
  m_inputsLog.Add("algaeVelocity", &m_inputs.algaeVelocity);
  m_inputsLog.Add("algaeVoltage", &m_inputs.algaeVoltage);
  m_inputsLog.Add("algaeStatorCurrent", &m_inputs.algaeStatorCurrent);
}

void EndEffector::Update(Detector& d, bool& held, double volts, double velocity, double freeRps) {
  const bool driven = std::abs(volts) >= ee::kMinDetectVolts && frc::DriverStation::IsEnabled();
  const double expected = std::abs(volts) / 12.0 * freeRps;
  // Pulling in against a seated piece stalls the rollers; pushing out, a piece leaving lets them
  // spin up. Only a driven roller says anything.
  const bool stalled = driven && volts > 0 && std::abs(velocity) < ee::kStallFraction * expected;
  const bool spinning = driven && std::abs(velocity) > ee::kReleaseFraction * expected;
  if (d.stall.Calculate(stalled)) {
    held = true;
  }
  if (d.free.Calculate(spinning)) {
    held = false;
  }
}

void EndEffector::Periodic() {
  m_io->UpdateInputs(m_inputs);
  m_inputsLog.Publish();
  UpdateCoral();
  Update(m_algaeDetector, m_hasAlgae, m_algaeVolts, m_inputs.algaeVelocity, ee::kAlgaeFreeRps);
  m_hasCoralLog.Set(m_hasCoral);
  m_coralSeenLog.Set(m_coralSeen);

  m_hasAlgaeLog.Set(m_hasAlgae);
  m_coralVoltsLog.Set(m_coralVolts);
  m_algaeVoltsLog.Set(m_algaeVolts);
  logging::LoggedTracer::Record("EndEffector");
}

void EndEffector::UpdateCoral() {
  const bool valid = m_inputs.coralRangesValid;
  const bool open = valid && m_inputs.coralOpenRangeM < ee::kCoralDetectM;
  const bool far = valid && m_inputs.coralFarRangeM < ee::kCoralDetectM;
  // Seen at once; given up only after kCoralGoneSeconds of nothing (the CANranges flicker on a
  // coral's edge).
  const bool gone = m_coralGoneDebouncer.Calculate(!open && !far);
  m_coralSeen = open || far || (m_coralSeen && !gone);
  m_coralSide = open && !far ? 1 : far && !open ? -1 : 0;
  if (open && far) {
    m_hasCoral = true;
  } else if (gone) {
    m_hasCoral = false;
  }
}

void EndEffector::SetVoltages(double coralVolts, double algaeVolts, bool coralIgnoreLimits) {
  if (Request()) {
    m_coralVolts = coralVolts;
    m_algaeVolts = algaeVolts;
    m_io->SetCoralVoltage(coralVolts, coralIgnoreLimits);
    m_io->SetAlgaeVoltage(algaeVolts);
  }
}

void EndEffector::Off() {
  m_coralVolts = m_algaeVolts = 0;
  if (Request() && GoalChanged()) {
    m_io->Off();
  }
}


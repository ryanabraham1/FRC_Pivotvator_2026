// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/endeffector/EndEffectorIOTalonFX.h"

#include <utility>

#include <ctre/phoenix6/controls/Follower.hpp>

#include "utils/PhoenixUtil.h"

using namespace ctre::phoenix6;
namespace ee = end_effector;

EndEffectorIOTalonFX::EndEffectorIOTalonFX() {
  // The CANranges stop the coral wheels (remote hardware limits) the moment a coral reaches the
  // middle from either end (CoralLeaderConfigs).
  phoenix_util::Apply(m_coralOpenRange, ee::CoralRangeConfigs(), "Coral CANrange (open end)");
  phoenix_util::Apply(m_coralFarRange, ee::CoralRangeConfigs(), "Coral CANrange (far end)");
  phoenix_util::Apply(m_coralLeader, ee::CoralLeaderConfigs(), "Coral roller leader motor");
  phoenix_util::Apply(m_coralFollower, ee::CoralMotorConfigs(), "Coral roller follower motor");
  phoenix_util::Apply(m_algae, ee::AlgaeMotorConfigs(), "Algae roller motor");
  m_coralRequest.WithEnableFOC(ee::kUseFOC);
  m_algaeRequest.WithEnableFOC(ee::kUseFOC);
  BaseStatusSignal::SetUpdateFrequencyForAll(
      ee::kUpdateFrequency, m_coralVelocity, m_coralVoltage, m_coralStator, m_algaeVelocity,
      m_algaeVoltage, m_algaeStator, m_coralPosition, m_coralOpenDistance, m_coralFarDistance);
  phoenix_util::RegisterSignals({&m_coralVelocity, &m_coralVoltage, &m_coralStator,
                                 &m_algaeVelocity, &m_algaeVoltage, &m_algaeStator,
                                 &m_coralPosition, &m_coralOpenDistance, &m_coralFarDistance});
  const std::pair<ctre::phoenix6::hardware::TalonFX*, const char*> motors[] = {
      {&m_coralLeader, "Coral roller leader motor"},
      {&m_coralFollower, "Coral roller follower motor"},
      {&m_algae, "Algae roller motor"}};
  for (const auto& [motor, name] : motors) {
    phoenix_util::WatchDevice(*motor, name);
    phoenix_util::WatchTemperature(motor->GetDeviceTemp(false), name);
    motor->OptimizeBusUtilization();
  }
  phoenix_util::WatchDevice(m_coralOpenRange, "Coral CANrange (open end)");
  phoenix_util::WatchDevice(m_coralFarRange, "Coral CANrange (far end)");
  m_coralOpenRange.OptimizeBusUtilization();
  m_coralFarRange.OptimizeBusUtilization();
  m_coralFollower.SetControl(controls::Follower{
      ee::kCoralLeaderId, ee::kCoralFollowerOpposed ? signals::MotorAlignmentValue::Opposed
                                                    : signals::MotorAlignmentValue::Aligned});
}

void EndEffectorIOTalonFX::UpdateInputs(EndEffectorInputs& inputs) {
  inputs.coralVelocity = m_coralVelocity.GetValue().value();
  inputs.coralVoltage = m_coralVoltage.GetValue().value();
  inputs.coralStatorCurrent = m_coralStator.GetValue().value();
  inputs.coralPosition = m_coralPosition.GetValue().value();
  inputs.coralOpenRangeM = m_coralOpenDistance.GetValue().value();
  inputs.coralFarRangeM = m_coralFarDistance.GetValue().value();
  inputs.coralRangesValid =
      m_coralOpenDistance.GetStatus().IsOK() && m_coralFarDistance.GetStatus().IsOK();
  inputs.algaeVelocity = m_algaeVelocity.GetValue().value();
  inputs.algaeVoltage = m_algaeVoltage.GetValue().value();
  inputs.algaeStatorCurrent = m_algaeStator.GetValue().value();
}

void EndEffectorIOTalonFX::SetCoralVoltage(double volts, bool ignoreLimits) {
  m_coralLeader.SetControl(
      m_coralRequest.WithOutput(units::volt_t{volts}).WithIgnoreHardwareLimits(ignoreLimits));
}

void EndEffectorIOTalonFX::SetAlgaeVoltage(double volts) {
  m_algae.SetControl(m_algaeRequest.WithOutput(units::volt_t{volts}));
}

void EndEffectorIOTalonFX::Off() {
  m_coralLeader.SetControl(m_neutral);
  m_algae.SetControl(m_neutral);
}

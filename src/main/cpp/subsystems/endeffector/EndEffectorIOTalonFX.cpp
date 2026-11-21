// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/endeffector/EndEffectorIOTalonFX.h"

#include <ctre/phoenix6/controls/Follower.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>

#include "utils/PhoenixUtil.h"

using namespace ctre::phoenix6;
namespace ee = end_effector;

EndEffectorIOTalonFX::EndEffectorIOTalonFX() {
  phoenix_util::ApplyMotorConfigs(m_coralLeader, ee::CoralMotorConfigs(), ee::kFlashConfigRetries);
  phoenix_util::ApplyMotorConfigs(m_coralFollower, ee::CoralMotorConfigs(),
                                  ee::kFlashConfigRetries);
  phoenix_util::ApplyMotorConfigs(m_algae, ee::AlgaeMotorConfigs(), ee::kFlashConfigRetries);
  m_coralRequest = m_coralRequest.WithEnableFOC(ee::kUseFOC);
  m_algaeRequest = m_algaeRequest.WithEnableFOC(ee::kUseFOC);
  BaseStatusSignal::SetUpdateFrequencyForAll(ee::kUpdateFrequency, m_coralVelocity, m_coralVoltage,
                                             m_coralStator, m_algaeVelocity, m_algaeVoltage,
                                             m_algaeStator);
  phoenix_util::RegisterSignals(false, {&m_coralVelocity, &m_coralVoltage, &m_coralStator,
                                        &m_algaeVelocity, &m_algaeVoltage, &m_algaeStator});
  m_coralLeader.OptimizeBusUtilization();
  m_coralFollower.OptimizeBusUtilization();
  m_algae.OptimizeBusUtilization();
  m_coralFollower.SetControl(controls::Follower{
      ee::kCoralLeaderId, ee::kCoralFollowerOpposed ? signals::MotorAlignmentValue::Opposed
                                                    : signals::MotorAlignmentValue::Aligned});
  phoenix_util::WatchDevice(m_coralLeader, "Coral roller leader motor");
  phoenix_util::WatchDevice(m_coralFollower, "Coral roller follower motor");
  phoenix_util::WatchDevice(m_algae, "Algae roller motor");
}

void EndEffectorIOTalonFX::UpdateInputs(EndEffectorIOInputs& inputs) {
  inputs.coralVelocity = m_coralVelocity.GetValue().value();
  inputs.coralVoltage = m_coralVoltage.GetValue().value();
  inputs.coralStatorCurrent = m_coralStator.GetValue().value();
  inputs.algaeVelocity = m_algaeVelocity.GetValue().value();
  inputs.algaeVoltage = m_algaeVoltage.GetValue().value();
  inputs.algaeStatorCurrent = m_algaeStator.GetValue().value();
}

void EndEffectorIOTalonFX::SetCoralVoltage(double volts) {
  m_coralLeader.SetControl(m_coralRequest.WithOutput(units::volt_t{volts}));
}

void EndEffectorIOTalonFX::SetAlgaeVoltage(double volts) {
  m_algae.SetControl(m_algaeRequest.WithOutput(units::volt_t{volts}));
}

void EndEffectorIOTalonFX::Off() {
  m_coralLeader.SetControl(controls::NeutralOut{});
  m_algae.SetControl(controls::NeutralOut{});
}

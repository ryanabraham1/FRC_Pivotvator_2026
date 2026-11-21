// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/arm/JointIOTalonFX.h"

#include <string>

#include "utils/PhoenixUtil.h"

using namespace ctre::phoenix6;

JointIOTalonFX::JointIOTalonFX(JointHardware hardware) : m_hardware{std::move(hardware)} {
  m_motors.push_back(std::make_unique<hardware::TalonFX>(m_hardware.leaderId));
  for (const auto& [id, opposed] : m_hardware.followers) {
    m_motors.push_back(std::make_unique<hardware::TalonFX>(id));
  }
  m_motionMagic = m_motionMagic.WithSlot(0).WithEnableFOC(m_hardware.useFoc);
  m_voltageOut = m_voltageOut.WithEnableFOC(m_hardware.useFoc);
  auto& leader = Leader();
  m_position = &leader.GetPosition(false);
  m_velocity = &leader.GetVelocity(false);
  m_reference = &leader.GetClosedLoopReference(false);
  m_voltage = &leader.GetMotorVoltage(false);
  int index = 0;
  for (auto& motor : m_motors) {
    phoenix_util::ApplyMotorConfigs(*motor,
                                    index == 0 ? m_hardware.config : m_hardware.FollowerConfig(),
                                    m_hardware.configRetries);
    m_stator.push_back(&motor->GetStatorCurrent(false));
    m_supply.push_back(&motor->GetSupplyCurrent(false));
    BaseStatusSignal::SetUpdateFrequencyForAll(m_hardware.updateFrequency, *m_stator.back(),
                                               *m_supply.back());
    phoenix_util::RegisterSignals(false, {m_stator.back(), m_supply.back()});
    phoenix_util::WatchDevice(
        *motor, m_hardware.name +
                    (index == 0 ? " leader motor" : " follower motor " + std::to_string(index)));
    index++;
  }
  BaseStatusSignal::SetUpdateFrequencyForAll(m_hardware.updateFrequency, *m_position, *m_velocity,
                                             *m_reference, *m_voltage);
  phoenix_util::RegisterSignals(false, {m_position, m_velocity, m_reference, m_voltage});
  for (auto& motor : m_motors) {
    motor->OptimizeBusUtilization();
  }
  FollowLeader();
}

void JointIOTalonFX::FollowLeader() {
  for (std::size_t i = 0; i < m_hardware.followers.size(); i++) {
    const bool opposed = m_hardware.followers[i].second;
    m_motors[i + 1]->SetControl(
        controls::Follower{m_hardware.leaderId, opposed ? signals::MotorAlignmentValue::Opposed
                                                        : signals::MotorAlignmentValue::Aligned});
  }
}

void JointIOTalonFX::UpdateInputs(JointIOInputs& inputs) {
  inputs.position = m_position->GetValue().value();
  inputs.velocity = m_velocity->GetValue().value();
  inputs.profilePosition = m_reference->GetValue();
  inputs.leaderVoltage = m_voltage->GetValue().value();
  inputs.statorCurrent = 0;
  inputs.supplyCurrent = 0;
  for (std::size_t i = 0; i < m_stator.size(); i++) {
    inputs.statorCurrent += m_stator[i]->GetValue().value();
    inputs.supplyCurrent += m_supply[i]->GetValue().value();
  }
}

void JointIOTalonFX::SetPosition(double position, double feedforwardVolts, double cruise,
                                 double acceleration) {
  if (acceleration > 0 && cruise > 0) {
    Leader().SetControl(m_dynamicMotionMagic.WithPosition(units::turn_t{position})
                            .WithVelocity(units::turns_per_second_t{cruise})
                            .WithAcceleration(units::turns_per_second_squared_t{acceleration})
                            .WithFeedForward(units::volt_t{feedforwardVolts}));
    return;
  }
  Leader().SetControl(m_motionMagic.WithPosition(units::turn_t{position})
                          .WithFeedForward(units::volt_t{feedforwardVolts}));
}

void JointIOTalonFX::SetVoltage(double volts) {
  Leader().SetControl(m_voltageOut.WithOutput(units::volt_t{volts}));
}

void JointIOTalonFX::Off() { Leader().SetControl(controls::NeutralOut{}); }

void JointIOTalonFX::ResetPosition(double position) {
  for (auto& motor : m_motors) {
    motor->SetPosition(units::turn_t{position});
  }
}

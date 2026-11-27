// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/arm/JointIOTalonFX.h"

#include <string>

#include <ctre/phoenix6/controls/Follower.hpp>

#include "utils/PhoenixUtil.h"

using namespace ctre::phoenix6;

JointIOTalonFX::JointIOTalonFX(JointSpec spec) : m_spec{std::move(spec)} {
  m_motors.push_back(std::make_unique<hardware::TalonFX>(m_spec.leaderId));
  for (const auto& follower : m_spec.followers) {
    m_motors.push_back(std::make_unique<hardware::TalonFX>(follower.id));
  }
  m_motionMagic.WithSlot(0).WithEnableFOC(m_spec.useFoc);
  // The dynamic profile (the pivot's anti-tip acceleration, the rear barge wrist) keeps Phoenix's
  // default, FOC on: the arm was tuned that way. FOC needs Phoenix Pro on the real motors.
  auto& leader = Leader();
  m_position = &leader.GetPosition(false);
  m_velocity = &leader.GetVelocity(false);
  m_reference = &leader.GetClosedLoopReference(false);
  m_voltage = &leader.GetMotorVoltage(false);
  BaseStatusSignal::SetUpdateFrequencyForAll(m_spec.updateFrequency, *m_position, *m_velocity,
                                             *m_reference, *m_voltage);
  phoenix_util::RegisterSignals({m_position, m_velocity, m_reference, m_voltage});
  for (std::size_t i = 0; i < m_motors.size(); i++) {
    auto& motor = *m_motors[i];
    const std::string name =
        m_spec.name + (i == 0 ? " leader motor" : " follower motor " + std::to_string(i));
    phoenix_util::Apply(motor, i == 0 ? m_spec.config : m_spec.FollowerConfig(), name);
    m_stator.push_back(&motor.GetStatorCurrent(false));
    m_supply.push_back(&motor.GetSupplyCurrent(false));
    BaseStatusSignal::SetUpdateFrequencyForAll(m_spec.updateFrequency, *m_stator.back(),
                                               *m_supply.back());
    phoenix_util::RegisterSignals({m_stator.back(), m_supply.back()});
    phoenix_util::WatchDevice(motor, name);
    phoenix_util::WatchTemperature(motor.GetDeviceTemp(false), name);
    motor.OptimizeBusUtilization();
  }
  for (std::size_t i = 0; i < m_spec.followers.size(); i++) {
    m_motors[i + 1]->SetControl(controls::Follower{
        m_spec.leaderId, m_spec.followers[i].opposed ? signals::MotorAlignmentValue::Opposed
                                                     : signals::MotorAlignmentValue::Aligned});
  }
}

void JointIOTalonFX::UpdateInputs(JointInputs& inputs) {
  inputs.position = m_position->GetValue().value();
  inputs.velocity = m_velocity->GetValue().value();
  inputs.profilePosition = m_reference->GetValue();
  inputs.leaderVoltage = m_voltage->GetValue().value();
  inputs.statorCurrent = 0;
  inputs.supplyCurrent = 0;
  for (std::size_t i = 0; i < m_stator.size(); i++) {
    inputs.statorCurrent += std::abs(m_stator[i]->GetValue().value());
    inputs.supplyCurrent += m_supply[i]->GetValue().value();
  }
}

void JointIOTalonFX::SetPosition(double position, double feedforwardVolts, double cruise,
                                 double acceleration) {
  if (cruise > 0 && acceleration > 0) {
    Leader().SetControl(m_dynamicMotionMagic.WithPosition(units::turn_t{position})
                            .WithVelocity(units::turns_per_second_t{cruise})
                            .WithAcceleration(units::turns_per_second_squared_t{acceleration})
                            .WithFeedForward(units::volt_t{feedforwardVolts}));
  } else {
    Leader().SetControl(m_motionMagic.WithPosition(units::turn_t{position})
                            .WithFeedForward(units::volt_t{feedforwardVolts}));
  }
}

void JointIOTalonFX::Off() { Leader().SetControl(m_neutral); }

void JointIOTalonFX::ResetPosition(double position) {
  for (auto& motor : m_motors) {
    motor->SetPosition(units::turn_t{position});
  }
}

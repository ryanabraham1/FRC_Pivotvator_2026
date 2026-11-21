// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>

#include "subsystems/endeffector/EndEffectorConstants.h"
#include "subsystems/endeffector/EndEffectorIO.h"

class EndEffectorIOTalonFX : public EndEffectorIO {
 public:
  EndEffectorIOTalonFX();
  void UpdateInputs(EndEffectorIOInputs& inputs) override;
  void SetCoralVoltage(double volts) override;
  void SetAlgaeVoltage(double volts) override;
  void Off() override;

  ctre::phoenix6::hardware::TalonFX& CoralLeader() { return m_coralLeader; }
  ctre::phoenix6::hardware::TalonFX& CoralFollower() { return m_coralFollower; }
  ctre::phoenix6::hardware::TalonFX& Algae() { return m_algae; }

 private:
  ctre::phoenix6::hardware::TalonFX m_coralLeader{end_effector::kCoralLeaderId};
  ctre::phoenix6::hardware::TalonFX m_coralFollower{end_effector::kCoralFollowerId};
  ctre::phoenix6::hardware::TalonFX m_algae{end_effector::kAlgaeMotorId};
  ctre::phoenix6::controls::VoltageOut m_coralRequest{0_V};
  ctre::phoenix6::controls::VoltageOut m_algaeRequest{0_V};
  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_coralVelocity =
      m_coralLeader.GetVelocity(false);
  ctre::phoenix6::StatusSignal<units::volt_t>& m_coralVoltage =
      m_coralLeader.GetMotorVoltage(false);
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_coralStator =
      m_coralLeader.GetStatorCurrent(false);
  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_algaeVelocity =
      m_algae.GetVelocity(false);
  ctre::phoenix6::StatusSignal<units::volt_t>& m_algaeVoltage = m_algae.GetMotorVoltage(false);
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_algaeStator = m_algae.GetStatorCurrent(false);
};

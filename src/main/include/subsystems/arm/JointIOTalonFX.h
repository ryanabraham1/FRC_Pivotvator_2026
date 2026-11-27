// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <memory>
#include <vector>

#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/DynamicMotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>

#include "subsystems/arm/JointIO.h"

/** A joint on real TalonFXs: the leader runs the closed loop, the followers follow it. */
class JointIOTalonFX : public JointIO {
 public:
  explicit JointIOTalonFX(JointSpec spec);
  void UpdateInputs(JointInputs& inputs) override;
  void SetPosition(double position, double feedforwardVolts, double cruise,
                   double acceleration) override;
  void Off() override;
  void ResetPosition(double position) override;

 protected:
  const JointSpec& Spec() const { return m_spec; }
  /** Leader first, then the followers in JointSpec order. */
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::TalonFX>>& Motors() { return m_motors; }
  ctre::phoenix6::hardware::TalonFX& Leader() { return *m_motors.front(); }

 private:
  JointSpec m_spec;
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::TalonFX>> m_motors;
  ctre::phoenix6::controls::MotionMagicVoltage m_motionMagic{0_tr};
  ctre::phoenix6::controls::DynamicMotionMagicVoltage m_dynamicMotionMagic{0_tr, 0_tps,
                                                                           0_tr_per_s_sq};
  ctre::phoenix6::controls::NeutralOut m_neutral;
  ctre::phoenix6::StatusSignal<units::turn_t>* m_position;
  ctre::phoenix6::StatusSignal<units::turns_per_second_t>* m_velocity;
  ctre::phoenix6::StatusSignal<double>* m_reference;
  ctre::phoenix6::StatusSignal<units::volt_t>* m_voltage;
  std::vector<ctre::phoenix6::StatusSignal<units::ampere_t>*> m_stator, m_supply;
};

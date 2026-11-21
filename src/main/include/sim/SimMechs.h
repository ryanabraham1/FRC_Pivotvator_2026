// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <frc/smartdashboard/Mechanism2d.h>
#include <frc/smartdashboard/MechanismLigament2d.h>
#include <frc/smartdashboard/MechanismRoot2d.h>

#include "subsystems/arm/ArmKinematics.h"

/**
 * Mechanism2d side view of the pivotvator ("Pivotvator" on the dashboard): the measured arm and,
 * faint, the goal pose. Robot frame, the frame centre at x = 0.6 m.
 */
class SimMechs {
 public:
  static SimMechs& GetInstance();

  void Update(const arm::ArmState& measured, const arm::ArmState& goal, bool hasCoral,
              bool hasAlgae);
  void PublishToNT();

  frc::Mechanism2d mech{1.6, 2.6};

 private:
  SimMechs();
  struct Arm {
    frc::MechanismLigament2d* elevator;
    frc::MechanismLigament2d* offset;
    frc::MechanismLigament2d* endEffector;
  };
  Arm Make(const char* name, const frc::Color8Bit& color, double width);
  void Set(Arm& arm, const arm::ArmState& state);
  Arm m_measured, m_goal;
};

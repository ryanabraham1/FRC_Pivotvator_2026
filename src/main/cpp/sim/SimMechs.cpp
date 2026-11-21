// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "sim/SimMechs.h"

#include <cmath>

#include <frc/smartdashboard/SmartDashboard.h>

namespace {
constexpr double kOriginX = 0.6;  // frame centre in the drawing
}

SimMechs& SimMechs::GetInstance() {
  static SimMechs instance;
  return instance;
}

SimMechs::SimMechs() {
  mech.GetRoot("Frame", kOriginX - 0.343, 0.10)
      ->Append<frc::MechanismLigament2d>("Chassis", 0.686, 0_deg, 8, frc::Color8Bit{90, 90, 90});
  m_goal = Make("Goal", frc::Color8Bit{80, 80, 140}, 3);
  m_measured = Make("Arm", frc::Color8Bit{230, 160, 30}, 7);
}

SimMechs::Arm SimMechs::Make(const char* name, const frc::Color8Bit& color, double width) {
  auto* root = mech.GetRoot(name, kOriginX + arm::kPivotX, arm::kPivotZ);
  Arm a;
  a.elevator = root->Append<frc::MechanismLigament2d>(std::string{name} + " elevator",
                                                      arm::kWristAlongM, 0_deg, width, color);
  a.offset = a.elevator->Append<frc::MechanismLigament2d>(
      std::string{name} + " carriage", arm::kWristBelowM, -90_deg, width * 0.6, color);
  a.endEffector = a.offset->Append<frc::MechanismLigament2d>(
      std::string{name} + " end effector", arm::kCoralTipAlongM, 90_deg, width, color);
  return a;
}

void SimMechs::Set(Arm& a, const arm::ArmState& s) {
  a.elevator->SetAngle(units::degree_t{s.pivot / arm::kDeg});
  a.elevator->SetLength(arm::kWristAlongM + s.extension);
  a.endEffector->SetAngle(units::degree_t{90.0 + s.wrist / arm::kDeg});
}

void SimMechs::Update(const arm::ArmState& measured, const arm::ArmState& goal, bool hasCoral,
                      bool hasAlgae) {
  Set(m_measured, measured);
  Set(m_goal, goal);
  m_measured.endEffector->SetColor(hasAlgae   ? frc::Color8Bit{40, 200, 170}
                                   : hasCoral ? frc::Color8Bit{240, 240, 240}
                                              : frc::Color8Bit{230, 160, 30});
}

void SimMechs::PublishToNT() { frc::SmartDashboard::PutData("Pivotvator", &mech); }

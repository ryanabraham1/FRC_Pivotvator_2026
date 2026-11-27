// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/arm/JointIOSim.h"

#include <cmath>

using mayhem::sim::DcMotor;

JointIOSim::JointIOSim(JointSpec spec, sim::Mechanism mechanism) : JointIOTalonFX{std::move(spec)} {
  const bool x44 = Spec().krakenX44;
  for (std::size_t i = 0; i < Motors().size(); i++) {
    sim::PhysicsWorld::Get().AttachMotor(mechanism, *Motors()[i],
                                         i == 0 ? Spec().config : Spec().FollowerConfig(),
                                         x44 ? DcMotor::KrakenX44() : DcMotor::KrakenX60(),
                                         x44 ? DcMotor::KrakenX44Foc() : DcMotor::KrakenX60Foc());
  }
}

void JointIOSim::UpdateInputs(JointInputs& inputs) {
  const auto& world = sim::PhysicsWorld::Get();
  const auto& leader = world.Motor(Leader());
  inputs.position = leader.Position();
  inputs.velocity = leader.Velocity();
  inputs.profilePosition = leader.ClosedLoopReference();
  inputs.leaderVoltage = leader.MotorVoltage();
  inputs.statorCurrent = 0;
  inputs.supplyCurrent = 0;
  for (const auto& motor : Motors()) {
    const auto& m = world.Motor(*motor);
    inputs.statorCurrent += std::abs(m.StatorCurrent());
    inputs.supplyCurrent += m.SupplyCurrent();
  }
}

void JointIOSim::ResetPosition(double position) {
  JointIOTalonFX::ResetPosition(position);
  for (const auto& motor : Motors()) {
    sim::PhysicsWorld::Get().SetMechanismPosition(*motor, position);
  }
}

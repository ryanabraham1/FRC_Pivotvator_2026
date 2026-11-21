// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/arm/JointIOSim.h"

#include "sim/PhysicsWorld.h"

JointIOSim::JointIOSim(JointHardware hardware) : JointIOTalonFX{std::move(hardware)} {
  const bool x44 = Hardware().krakenX44;
  bool leader = true;
  for (auto& motor : Motors()) {
    sim::PhysicsWorld::Get().AttachMotor(
        Hardware().mechanism, *motor, leader ? Hardware().config : Hardware().FollowerConfig(),
        x44 ? mayhem::sim::DcMotor::KrakenX44() : mayhem::sim::DcMotor::KrakenX60(),
        x44 ? mayhem::sim::DcMotor::KrakenX44Foc() : mayhem::sim::DcMotor::KrakenX60Foc());
    leader = false;
  }
}

void JointIOSim::UpdateInputs(JointIOInputs& inputs) {
  auto& world = sim::PhysicsWorld::Get();
  const auto& leader = world.Motor(Leader());
  inputs.position = leader.Position();
  inputs.velocity = leader.Velocity();
  inputs.profilePosition = leader.ClosedLoopReference();
  inputs.leaderVoltage = leader.MotorVoltage();
  inputs.statorCurrent = 0;
  inputs.supplyCurrent = 0;
  for (auto& motor : Motors()) {
    const auto& m = world.Motor(*motor);
    inputs.statorCurrent += std::abs(m.StatorCurrent());
    inputs.supplyCurrent += m.SupplyCurrent();
  }
}

void JointIOSim::ResetPosition(double position) {
  JointIOTalonFX::ResetPosition(position);
  for (auto& motor : Motors()) {
    sim::PhysicsWorld::Get().SetMechanismPosition(*motor, position);
  }
}

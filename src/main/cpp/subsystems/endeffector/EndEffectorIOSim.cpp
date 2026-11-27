// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/endeffector/EndEffectorIOSim.h"

#include "sim/PhysicsWorld.h"

EndEffectorIOSim::EndEffectorIOSim() {
  auto& world = sim::PhysicsWorld::Get();
  using mayhem::sim::DcMotor;
  world.AttachMotor(sim::Mechanism::kCoralRollers, CoralLeader(),
                    end_effector::CoralLeaderConfigs(), DcMotor::KrakenX44(),
                    DcMotor::KrakenX44Foc());
  world.AttachMotor(sim::Mechanism::kCoralRollers, CoralFollower(),
                    end_effector::CoralMotorConfigs(), DcMotor::KrakenX44(),
                    DcMotor::KrakenX44Foc());
  world.AttachMotor(sim::Mechanism::kAlgaeRoller, Algae(), end_effector::AlgaeMotorConfigs(),
                    DcMotor::KrakenX60(), DcMotor::KrakenX60Foc());
}

void EndEffectorIOSim::UpdateInputs(EndEffectorIOInputs& inputs) {
  const auto& world = sim::PhysicsWorld::Get();
  const auto& coral = world.Motor(CoralLeader());
  const auto& algae = world.Motor(Algae());
  inputs.coralVelocity = coral.Velocity();
  inputs.coralVoltage = coral.MotorVoltage();
  inputs.coralStatorCurrent = coral.StatorCurrent();
  inputs.coralPosition = world.CoralRollerRotations();
  inputs.coralOpenRangeM = world.CoralRangeM(true);
  inputs.coralFarRangeM = world.CoralRangeM(false);
  inputs.coralRangesValid = true;
  inputs.algaeVelocity = algae.Velocity();
  inputs.algaeVoltage = algae.MotorVoltage();
  inputs.algaeStatorCurrent = algae.StatorCurrent();
}

// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include "sim/PhysicsWorld.h"
#include "subsystems/arm/JointIOTalonFX.h"

/**
 * Simulated joint: the real TalonFX IO (so the robot code sends exactly the same control requests)
 * with every motor running on Mayhem's TalonFX emulator and the joint's plant in sim::PhysicsWorld.
 */
class JointIOSim : public JointIOTalonFX {
 public:
  JointIOSim(JointSpec spec, sim::Mechanism mechanism);
  void UpdateInputs(JointInputs& inputs) override;
  void ResetPosition(double position) override;
};

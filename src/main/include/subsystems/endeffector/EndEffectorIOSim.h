// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include "subsystems/endeffector/EndEffectorIOTalonFX.h"

/** Simulated rollers: the real IO, its three motors on sim::PhysicsWorld's roller plants. */
class EndEffectorIOSim : public EndEffectorIOTalonFX {
 public:
  EndEffectorIOSim();
  void UpdateInputs(EndEffectorIOInputs& inputs) override;
};

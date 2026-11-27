// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The generated state machines on their own (no robot): inputs the model check flags, replayed.

#include <functional>

#include <gtest/gtest.h>

#include "commands/MayhemProject.h"

namespace ee = mayhem_generated::EndEffector;

// Superstructure clears the driver's buttons while disabled, but the machine must not depend on
// that: disabled wins, and one loop settles in Idle instead of flickering Idle -> X -> Idle.
void ExpectDisabledSettlesIdle(const std::function<void(ee::Machine&)>& request) {
  ee::Machine m;
  m.In().enabled = false;
  m.In().armAtGoal = true;
  m.In().coralScorePose = true;
  m.In().algaeScorePose = true;
  request(m);
  EXPECT_LT(m.Settle(0.02), mayhem::kDefaultSettleSteps);
  EXPECT_EQ(m.Current(), ee::State::IDLE);
}

TEST(EndEffectorMachineTest, EjectHeldWhileDisabledSettlesIdle) {
  ExpectDisabledSettlesIdle([](ee::Machine& m) { m.In().ejectHeld = true; });
}

TEST(EndEffectorMachineTest, IntakeGoalsWhileDisabledSettleIdle) {
  ExpectDisabledSettlesIdle([](ee::Machine& m) { m.In().wantCoral = true; });
  ExpectDisabledSettlesIdle([](ee::Machine& m) { m.In().wantAlgae = true; });
}

TEST(EndEffectorMachineTest, ScoringWhileDisabledSettlesIdle) {
  ExpectDisabledSettlesIdle([](ee::Machine& m) {
    m.In().scoreHeld = true;
    m.In().hasCoral = true;
  });
  ExpectDisabledSettlesIdle([](ee::Machine& m) {
    m.In().autoScore = true;
    m.In().hasAlgae = true;
  });
}

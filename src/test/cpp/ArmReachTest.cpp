// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The extension limit's planner (ArmReach.h) on its own: what it lets the elevator and wrist do
// next from a given arm state.

#include <algorithm>

#include <gtest/gtest.h>

#include "subsystems/arm/ArmReach.h"
#include "subsystems/arm/ArmSetpoints.h"

namespace sp = arm_setpoints;

namespace {
arm_reach::Request Asking(const arm::ArmState& now, const arm::ArmState& to) {
  return {.now = now,
          .pivotVelocity = 0,
          .pivotTarget = to.pivot,
          .extension = to.extension,
          .wristTarget = to.wrist,
          .goalWrist = to.wrist,
          .rearBarge = false,
          .holdingAlgae = false};
}
}  // namespace

TEST(ArmReachTest, TheElevatorIsNeverSentPastTheLimitWhereTheArmIs) {
  for (double pivotDeg = 0; pivotDeg <= 140; pivotDeg += 10) {
    for (double wristDeg = -190; wristDeg <= 60; wristDeg += 25) {
      const arm::ArmState now{pivotDeg * arm::kDeg, 0.3, wristDeg * arm::kDeg};
      const auto plan = arm_reach::Next(Asking(now, {now.pivot, arm::kMaxExtensionM, now.wrist}));
      // (A pose over the limit even with the elevator in gets the elevator all the way in.)
      const double legal =
          std::max(0.0, arm::MaxLegalExtension(now.pivot, now.wrist, sp::kReachMarginM));
      EXPECT_LE(plan.extension, legal + 1e-9) << "pivot " << pivotDeg << " wrist " << wristDeg;
      EXPECT_GE(plan.extension, 0.0);
    }
  }
}

TEST(ArmReachTest, EveryPoseHeldStillKeepsItsWristAndAsMuchElevatorAsIsLegal) {
  for (const auto* s : {&sp::kStow, &sp::kL2, &sp::kL3, &sp::kL4, &sp::kL4Back, &sp::kStation,
                        &sp::kAlgaeLow, &sp::kAlgaeHigh, &sp::kBarge}) {
    const auto pose = s->State();
    const auto plan = arm_reach::Next(Asking(pose, pose));
    EXPECT_NEAR(plan.wrist, pose.wrist, 1e-9) << s->name;
    const double legal =
        std::max(0.0, arm::MaxLegalExtension(pose.pivot, pose.wrist, sp::kReachMarginM));
    EXPECT_NEAR(plan.extension, std::min(pose.extension, legal), 1e-9) << s->name;
  }
}

TEST(ArmReachTest, AWristTurnThatWouldReachTooFarWaitsWhileTheElevatorIsOut) {
  // The arm low with the elevator out, asked for a wrist angle the end effector could not reach
  // with the elevator where it is: the wrist stops short of it, and what it does turn to fits.
  int cases = 0;
  for (double pivotDeg = 10; pivotDeg <= 60; pivotDeg += 10) {
    const arm::ArmState now{pivotDeg * arm::kDeg, 0.25, 0.0};
    const double room = arm::MaxLegalExtension(now.pivot, now.wrist, sp::kReachMarginM);
    if (room < now.extension) {
      continue;  // already over with the wrist where it is
    }
    for (double deg = -200; deg <= 60; deg += 5) {
      const double target = deg * arm::kDeg;
      if (arm::MaxLegalExtension(now.pivot, target, sp::kReachMarginM) >= now.extension - 0.05) {
        continue;
      }
      const auto plan = arm_reach::Next(Asking(now, {now.pivot, now.extension, target}));
      EXPECT_NE(plan.wrist, target) << "pivot " << pivotDeg << " wrist target " << deg;
      cases++;
    }
  }
  EXPECT_GT(cases, 0) << "no blocked turn found to try";
}

TEST(ArmReachTest, TheRearBargeShotKeepsTheCarriageLowUntilTheWristIsUp) {
  const auto barge = sp::kBargeBack.State();
  auto request =
      Asking({barge.pivot, sp::kAlgaeHigh.extensionM, barge.wrist - 60 * arm::kDeg}, barge);
  request.rearBarge = true;
  EXPECT_LE(arm_reach::Next(request).extension, sp::kAlgaeHigh.extensionM + 1e-9);
  request.now.wrist = barge.wrist;  // turned up
  EXPECT_GT(arm_reach::Next(request).extension, sp::kAlgaeHigh.extensionM);
}

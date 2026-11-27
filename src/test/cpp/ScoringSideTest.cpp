// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The rules RobotContainer applies each loop around the superstructure, tested on their own: which
// end the arm scores from (ScoringSide.h) and where the robot is against the reef
// (ReefTracker.h).

#include <gtest/gtest.h>

#include "subsystems/ReefTracker.h"
#include "subsystems/ScoringSide.h"
#include "subsystems/ScoringTargets.h"

using Goal = Superstructure::Goal;

namespace {
/** 0.6 m back from branch A of face 0, facing the reef (or, {@code turned}, with it behind). */
frc::Pose2d NearTheReef(bool red, bool turned = false) {
  const auto p = scoring_targets::BranchPose(0, true, 0.6, red);
  return turned ? frc::Pose2d{p.Translation(), p.Rotation() + frc::Rotation2d{180_deg}} : p;
}

scoring_side::Inputs Level(Goal goal, Goal chosenFor, const frc::Pose2d& robot, bool red) {
  return {.goal = goal,
          .chosenFor = chosenFor,
          .backSideNow = false,
          .autoRunning = false,
          .autoBackSide = false,
          .aimingOrScoring = false,
          .robot = robot,
          .red = red};
}
}  // namespace

TEST(ScoringSideTest, ALevelScoresOutOfTheEndThatFacesTheReefWhenPicked) {
  for (bool red : {false, true}) {
    EXPECT_EQ(scoring_side::BackSide(Level(Goal::PREP_L4, Goal::STOW, NearTheReef(red), red)),
              false);
    EXPECT_EQ(scoring_side::BackSide(Level(Goal::PREP_L4, Goal::STOW, NearTheReef(red, true), red)),
              true);
    // Picked already: kept however the robot turns while lining up.
    EXPECT_EQ(
        scoring_side::BackSide(Level(Goal::PREP_L4, Goal::PREP_L4, NearTheReef(red, true), red)),
        std::nullopt);
  }
}

TEST(ScoringSideTest, AutosChooseTheirOwnSide) {
  auto in = Level(Goal::PREP_L3, Goal::STOW, NearTheReef(false), false);
  in.autoRunning = true;
  in.autoBackSide = true;
  EXPECT_EQ(scoring_side::BackSide(in), true);
  in.goal = Goal::PREP_BARGE;
  in.chosenFor = Goal::PREP_BARGE;
  in.aimingOrScoring = true;
  EXPECT_EQ(scoring_side::BackSide(in), true);
}

TEST(ScoringSideTest, OtherGoalsUseTheFront) {
  for (Goal g : {Goal::STOW, Goal::PREP_L1, Goal::INTAKE_STATION, Goal::PREP_PROCESSOR}) {
    EXPECT_EQ(scoring_side::BackSide(Level(g, Goal::STOW, NearTheReef(false, true), false)), false);
  }
}

TEST(ScoringSideTest, TheBargeSideFollowsTheNetWithADeadbandAndHoldsWhileAiming) {
  const frc::Pose2d somewhere{8.0_m, 6.0_m, 0_deg};
  const auto facingNet = scoring_targets::BargePose(somewhere, false).Rotation();
  const auto at = [&](units::degree_t offNet) {
    return frc::Pose2d{somewhere.Translation(), facingNet + frc::Rotation2d{offNet}};
  };
  auto in = Level(Goal::PREP_BARGE, Goal::STOW, at(0_deg), false);
  EXPECT_EQ(scoring_side::BackSide(in), false);
  in.robot = at(180_deg);
  EXPECT_EQ(scoring_side::BackSide(in), true);
  // Already the barge: 5 degrees past sideways keeps the side it has.
  in.chosenFor = Goal::PREP_BARGE;
  in.robot = at(95_deg);
  in.backSideNow = false;
  EXPECT_EQ(scoring_side::BackSide(in), false);
  in.robot = at(85_deg);
  in.backSideNow = true;
  EXPECT_EQ(scoring_side::BackSide(in), true);
  // Well past it, the side changes.
  in.robot = at(120_deg);
  in.backSideNow = false;
  EXPECT_EQ(scoring_side::BackSide(in), true);
  // ...but not while the driver is aiming or scoring.
  in.aimingOrScoring = true;
  EXPECT_EQ(scoring_side::BackSide(in), std::nullopt);
}

TEST(ScoringSideTest, StagedAlgaeIsSetByAligningAndKeptForThatIntake) {
  EXPECT_EQ(scoring_side::StagedAlgae(Goal::INTAKE_ALGAE_GROUND, false, true), true);
  EXPECT_EQ(scoring_side::StagedAlgae(Goal::INTAKE_ALGAE_GROUND, false, false), std::nullopt);
  EXPECT_EQ(scoring_side::StagedAlgae(Goal::INTAKE_ALGAE_GROUND, true, true), std::nullopt);
  EXPECT_EQ(scoring_side::StagedAlgae(Goal::STOW, false, true), false);
}

TEST(ReefTrackerTest, MeasuresTheGapToTheNearestFace) {
  for (bool red : {false, true}) {
    ReefTracker reef;
    const auto v = reef.Update(scoring_targets::BranchPose(0, true, 0.3, red), red, false);
    EXPECT_EQ(v.face, 0);
    EXPECT_NEAR(v.gap, 0.3 + scoring_targets::kContactGapM, 0.01);
    EXPECT_TRUE(v.Near());
    EXPECT_NEAR(v.facing.towardReef, 1.0, 1e-6);  // facing straight in
    EXPECT_GT(v.facing.algaeHeight, 0);
  }
}

TEST(ReefTrackerTest, KnockedOffAlgaeIsForgottenOnlyWhenDisabled) {
  ReefTracker reef;
  const auto pose = scoring_targets::BranchPose(0, true, 0.3, false);
  reef.AlgaeKnockedOff(reef.Update(pose, false, false));
  EXPECT_LT(reef.Update(pose, false, false).facing.algaeHeight, 0);
  EXPECT_GT(reef.Update(scoring_targets::BranchPose(1, true, 0.3, false), false, false)
                .facing.algaeHeight,
            0);                                                     // only that face
  EXPECT_GT(reef.Update(pose, false, true).facing.algaeHeight, 0);  // a new match
}

TEST(ReefTrackerTest, AtTheReefTheDriveKeepsTheBumpersOff) {
  ReefTracker reef;
  const auto near = reef.Update(scoring_targets::BranchPose(0, true, 0.3, false), false, false);
  const auto keepOut = ReefTracker::KeepOut(near, {-1e9, 1e9});
  EXPECT_TRUE(keepOut.active);
  EXPECT_DOUBLE_EQ(keepOut.lo, ReefTracker::kMinBumperGapM);
  const auto far = reef.Update(scoring_targets::BranchPose(0, true, 2.0, false), false, false);
  EXPECT_FALSE(ReefTracker::KeepOut(far, {-1e9, 1e9}).active);
}

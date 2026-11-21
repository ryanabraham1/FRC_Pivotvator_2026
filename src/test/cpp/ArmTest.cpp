// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The pivotvator's kinematics, mass model and setpoints against the field geometry: every scoring
// pose puts the piece where the field needs it, from where ScoringTargets stands the robot.

#include <cmath>

#include <gtest/gtest.h>

#include "FieldConstants.h"
#include "sim/Reefscape2025.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/Superstructure.h"
#include "subsystems/arm/ArmKinematics.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/arm/WristConstants.h"

namespace sp = arm_setpoints;

namespace {
/** Robot-frame point to field frame at {@code robot}. */
reefscape::Point3 ToField(const frc::Pose2d& robot, arm::Point p) {
  const double c = robot.Rotation().Cos(), s = robot.Rotation().Sin();
  return {robot.X().value() + c * p.x, robot.Y().value() + s * p.x, p.z};
}
double Distance(reefscape::Point3 a, reefscape::Point3 b) {
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
                   (a.z - b.z) * (a.z - b.z));
}
}  // namespace

TEST(ArmKinematicsTest, SolveInvertsForwardKinematics) {
  for (const auto& s :
       {sp::kL2, sp::kL3, sp::kL4, sp::kStation, sp::kGroundCoral, sp::kAlgaeHigh}) {
    const arm::ArmState a = s.State();
    const arm::Point tip = arm::CoralTip(a);
    const auto solved =
        arm::Solve(tip, arm::EndEffectorAngle(a), arm::kCoralTipAlongM, arm::kCoralTipUpM);
    ASSERT_TRUE(solved) << s.name;
    EXPECT_NEAR(solved->pivot, a.pivot, 1e-9) << s.name;
    EXPECT_NEAR(solved->extension, a.extension, 1e-9) << s.name;
    EXPECT_NEAR(solved->wrist, a.wrist, 1e-9) << s.name;
  }
  // Beyond the elevator's travel: no solution.
  EXPECT_FALSE(arm::Solve({0.2, 2.6}, 0.0, arm::kCoralTipAlongM, arm::kCoralCenterUpM));
}

TEST(ArmKinematicsTest, StowedArmMatchesTheCad) {
  const arm::ArmState stowed{};
  // Wrist axis (the cycloidals' spline shaft) at CAD robot x 0.500, z 0.197.
  EXPECT_NEAR(arm::Wrist(stowed).x, 0.500, 0.002);
  EXPECT_NEAR(arm::Wrist(stowed).z, 0.197, 0.002);
  // 18 in per stage (the CAD configurations).
  EXPECT_NEAR(arm::kMaxExtensionM, 36 * 0.0254, 1e-9);
  // CAD gear trains.
  EXPECT_NEAR(pivot::kGearRatio, 110.22, 0.01);
  EXPECT_NEAR(elevator::kRotationsPerMeter, 23.148, 0.001);
  EXPECT_NEAR(wrist::kBeltRatio, 3.0, 1e-12);
}

TEST(ArmKinematicsTest, GravityPullsTheArmDownAndTheFeedforwardsHoldIt) {
  // Flat: gravity lowers the pivot; extended it is about twice as hard to hold.
  const double in = arm::PivotGravityTorque({0, 0, 0});
  const double out = arm::PivotGravityTorque({0, arm::kMaxExtensionM, 0});
  EXPECT_LT(in, 0);
  EXPECT_GT(std::abs(out), 1.8 * std::abs(in));
  // Vertical: no pivot torque from the elevator line, full elevator load.
  EXPECT_NEAR(arm::ElevatorGravityForce({arm::kPi / 2, 0.5, 0}),
              -arm::ElevatorMovingMass(0.5) * arm::kGravity, 1e-9);
  // Feedforwards push up, and stay small (well under a volt) for these motors and ratios.
  EXPECT_GT(Superstructure::PivotFeedforward({0, 0.4, 0}), 0);
  EXPECT_LT(Superstructure::PivotFeedforward({0, arm::kMaxExtensionM, 0}), 1.0);
  EXPECT_GT(Superstructure::ElevatorFeedforward(sp::kL4.State()), 0);
  EXPECT_LT(Superstructure::ElevatorFeedforward(sp::kL4.State()), 1.0);
}

TEST(ArmSetpointTest, EverySetpointIsInsideTheJointLimits) {
  for (const auto& s : {sp::kStow, sp::kStowAlgae, sp::kL1, sp::kL2, sp::kL3, sp::kL4,
                        sp::kL2Back, sp::kL3Back, sp::kStation, sp::kGroundCoral, sp::kAlgaeLow,
                        sp::kAlgaeHigh, sp::kAlgaeGround, sp::kProcessor, sp::kBarge}) {
    EXPECT_GE(s.pivotDeg / 360.0, pivot::kMinRotations) << s.name;
    EXPECT_LE(s.pivotDeg / 360.0, pivot::kMaxRotations) << s.name;
    EXPECT_GE(s.extensionM, elevator::kMinMeters) << s.name;
    EXPECT_LE(s.extensionM, elevator::kMaxMeters) << s.name;
    EXPECT_GE(s.wristDeg / 360.0, wrist::kMinRotations) << s.name;
    EXPECT_LE(s.wristDeg / 360.0, wrist::kMaxRotations) << s.name;
  }
}

TEST(ArmSetpointTest, BranchPosesPutTheCoralOnEveryBranch) {
  for (bool red : {false, true}) {
    for (int face = 0; face < 6; face++) {
      for (bool left : {true, false}) {
        for (int level = 2; level <= 4; level++) {
          {
            const auto& s = level == 2 ? sp::kL2 : level == 3 ? sp::kL3 : sp::kL4;
            const auto robot = scoring_targets::BranchPose(face, left, s.standoffM, red);
            const auto tip = ToField(robot, arm::CoralTip(s.State()));
            const auto branch = reefscape::BranchTip(red, face, left, level);
            EXPECT_LT(Distance(tip, branch), 0.06) << "face " << face << " left " << left << " L"
                                                   << level << " red " << red;
          }
        }
      }
    }
  }
}

TEST(ArmSetpointTest, BackPosesPutTheCoralsFarEndAtEveryBranch) {
  // Over the back the coral leaves through the end effector's far end, at (or just onto) the tip.
  for (bool red : {false, true}) {
    for (int face = 0; face < 6; face++) {
      for (bool left : {true, false}) {
        for (int level = 2; level <= 4; level++) {
          const auto& s = level == 2 ? sp::kL2Back : level == 3 ? sp::kL3Back : sp::kL4Back;
          const auto robot = scoring_targets::BranchPose(face, left, s.standoffM, red, true);
          const auto end = ToField(robot, arm::CoralFarEnd(s.State()));
          const auto branch = reefscape::BranchTip(red, face, left, level);
          EXPECT_LT(Distance(end, branch), 0.10) << "face " << face << " left " << left << " L"
                                                 << level << " red " << red;
        }
      }
    }
  }
}

TEST(ArmSetpointTest, AlgaePosesReachTheReefAlgae) {
  namespace fc = field_constants;
  for (int face = 0; face < 6; face++) {
    const auto& s = fc::reef::kHighAlgae[face] ? sp::kAlgaeHigh : sp::kAlgaeLow;
    const auto robot = scoring_targets::FacePose(face, s.standoffM, false);
    const auto seat = ToField(robot, arm::AlgaeCenter(s.State()));
    const auto n = reefscape::FaceNormal(false, face);
    const reefscape::Point3 algae{
        fc::reef::kCenterX + n.x * fc::reef::kAlgaeRadialPosition,
        fc::reef::kCenterY + n.y * fc::reef::kAlgaeRadialPosition,
        fc::reef::kHighAlgae[face] ? fc::reef::kHighAlgaeHeight : fc::reef::kLowAlgaeHeight};
    EXPECT_LT(Distance(seat, algae), 0.12) << fc::reef::kFaceNames[face];
  }
}

TEST(ArmSetpointTest, StationPoseLinesUpWithTheChute) {
  for (bool left : {true, false}) {
    const auto robot = scoring_targets::StationPose(left, sp::kStation.standoffM, false);
    const auto tip = ToField(robot, arm::CoralTip(sp::kStation.State()));
    const auto chute = reefscape::ChuteExits(false)[left ? 0 : 1];
    EXPECT_LT(Distance(tip, chute), 0.15) << (left ? "left" : "right");
  }
}

TEST(ArmSetpointTest, StowedArmFitsInsideTheFramePerimeter) {
  const auto a = sp::kStow.State();
  EXPECT_LT(arm::ArmTopHeight(a), 0.6);
}

TEST(ArmSetpointTest, AlgaeSeatsAgainstBothWheelRows) {
  // The seat is where the ball touches both rows of flex wheels, squished by kAlgaeSquishM, on
  // the mouth side.
  for (const auto& [along, up] : {std::pair{arm::kAlgaeBottomRollerAlongM, arm::kAlgaeBottomRollerUpM},
                                  std::pair{arm::kAlgaeTopRollerAlongM, arm::kAlgaeTopRollerUpM}}) {
    const double d = std::hypot(arm::kAlgaeCenterAlongM - along, arm::kAlgaeCenterUpM - up);
    EXPECT_NEAR(d, arm::kAlgaeRadiusM + arm::kAlgaeWheelRadiusM - arm::kAlgaeSquishM, 0.001);
  }
  const double mx = (arm::kAlgaeBottomRollerAlongM + arm::kAlgaeTopRollerAlongM) / 2;
  const double mu = (arm::kAlgaeBottomRollerUpM + arm::kAlgaeTopRollerUpM) / 2;
  EXPECT_NEAR(std::atan2(arm::kAlgaeCenterUpM - mu, arm::kAlgaeCenterAlongM - mx),
              arm::kAlgaeMouthAngle, 0.002);
}

TEST(ArmSetpointTest, EveryPoseKeepsTheEndEffectorOffTheCarpetAndBumpers) {
  for (const auto& s : {sp::kStow, sp::kL1, sp::kL2, sp::kL3, sp::kL4,
                        sp::kL2Back, sp::kL3Back, sp::kStation, sp::kGroundCoral, sp::kAlgaeLow,
                        sp::kAlgaeHigh}) {
    EXPECT_GE(arm::EndEffectorClearance(s.State(), false), 0.0) << s.name;
  }
  // Poses that hold an algae: the ball too.
  for (const auto& s : {sp::kStowAlgae, sp::kAlgaeGround, sp::kProcessor, sp::kBarge}) {
    EXPECT_GE(arm::EndEffectorClearance(s.State(), true), 0.0) << s.name;
  }
}

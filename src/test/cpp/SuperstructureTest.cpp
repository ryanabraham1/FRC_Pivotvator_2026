// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The whole robot program on the physics sim, driven by the driver's controller: every button,
// the arm's sequencing, possession, scoring and the drive features.

#include <cmath>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/swerve/SwerveConstants.h"

namespace sp = arm_setpoints;
using Goal = Superstructure::Goal;
using Rollers = Superstructure::Rollers;
using XSim = frc::sim::XboxControllerSim;

namespace {
void PressA(XSim& c, bool v) { c.SetAButton(v); }
void PressB(XSim& c, bool v) { c.SetBButton(v); }
void PressX(XSim& c, bool v) { c.SetXButton(v); }
void PressY(XSim& c, bool v) { c.SetYButton(v); }
void PressBack(XSim& c, bool v) { c.SetBackButton(v); }
void PressLeftStick(XSim& c, bool v) { c.SetLeftStickButton(v); }
void PovUp(XSim& c, bool v) { c.SetPOV(v ? 0 : -1); }
void PovDown(XSim& c, bool v) { c.SetPOV(v ? 180 : -1); }
void PovLeft(XSim& c, bool v) { c.SetPOV(v ? 270 : -1); }
void PovRight(XSim& c, bool v) { c.SetPOV(v ? 90 : -1); }

/** A field robot, teleop-enabled at {@code pose}, after the preload check. */
struct FieldRobot {
  explicit FieldRobot(const frc::Pose2d& pose, bool red = false) : h{red, true} {
    h.C().GetDrivetrain().ResetPose(pose);
    h.Teleop();
    h.Step(10);
  }
  Superstructure& ss() { return h.C().GetSuperstructure(); }
  const sim::Metrics& metrics() { return sim::PhysicsWorld::Get().GetMetrics(); }
  void Teleport(const frc::Pose2d& pose) {
    h.C().GetDrivetrain().ResetPose(pose);
    h.Step(3);
  }
  bool StepUntilAtGoal(double seconds) {
    return h.StepUntil([&] { return ss().AtGoal(); }, static_cast<int>(seconds / 0.02));
  }
  void Score() {
    h.Driver().SetRightTriggerAxis(1.0);
    h.Step(25);
    h.Driver().SetRightTriggerAxis(0.0);
    h.Step(10);
  }
  RobotHarness h;
};
}  // namespace

TEST(SuperstructureTest, BootsStowedAndIgnoresButtonsWhileDisabled) {
  RobotHarness h;
  h.Step(5);
  for (auto* button : {&PressA, &PressY, &PovUp, &PressLeftStick}) {
    h.Tap(button);
  }
  h.Step(5);
  auto& ss = h.C().GetSuperstructure();
  EXPECT_EQ(ss.GetGoal(), Goal::STOW);
  EXPECT_EQ(ss.GetArmPhase(), Superstructure::ArmPhase::IDLE);
  EXPECT_FALSE(ss.HasCoral());
}

TEST(SuperstructureTest, PreloadIsConfirmedByTheRollersOnTheField) {
  FieldRobot r{frc::Pose2d{3_m, 2_m, frc::Rotation2d{}}};
  EXPECT_TRUE(r.ss().HasCoral());
}

TEST(SuperstructureTest, PreloadIsClearedWhenTheEndEffectorIsEmpty) {
  RobotHarness h;  // empty carpet: no preload in the robot
  h.Teleop();
  h.Step(40);
  EXPECT_FALSE(h.C().GetSuperstructure().HasCoral());
}

TEST(SuperstructureTest, EachLevelButtonScoresOnItsBranch) {
  struct Case {
    void (*button)(XSim&, bool);
    const sp::Setpoint* setpoint;
    Goal goal;
    int level;
  };
  for (const Case& c :
       {Case{&PressA, &sp::kL1, Goal::PREP_L1, 1}, Case{&PressB, &sp::kL2, Goal::PREP_L2, 2},
        Case{&PressX, &sp::kL3, Goal::PREP_L3, 3}, Case{&PressY, &sp::kL4, Goal::PREP_L4, 4}}) {
    FieldRobot r{scoring_targets::BranchPose(3, true, c.setpoint->standoffM, false)};
    r.h.Tap(c.button);
    EXPECT_EQ(r.ss().GetGoal(), c.goal) << "L" << c.level;
    ASSERT_TRUE(r.StepUntilAtGoal(2.5)) << "L" << c.level;
    EXPECT_TRUE(r.ss().ReadyToScore());
    r.Score();
    EXPECT_EQ(r.metrics().coralScored[c.level - 1], 1) << "L" << c.level;
    EXPECT_FALSE(r.ss().HasCoral());
    // Scored: the arm goes home by itself.
    EXPECT_EQ(r.ss().GetGoal(), Goal::STOW) << "L" << c.level;
  }
}

TEST(SuperstructureTest, ScoreDoesNothingUntilTheArmIsThere) {
  FieldRobot r{scoring_targets::BranchPose(3, true, 0, false)};
  r.h.Tap(&PressY);
  r.h.Driver().SetRightTriggerAxis(1.0);
  r.h.Step(10);  // arm still swinging
  EXPECT_NE(r.ss().GetRollers(), Rollers::SCORING_CORAL);
  EXPECT_TRUE(r.ss().HasCoral());
  // Once it gets there, the held trigger scores.
  r.h.StepUntil([&] { return r.metrics().coralScored[3] == 1; }, 150);
  EXPECT_EQ(r.metrics().coralScored[3], 1);
}

TEST(SuperstructureTest, ElevatorComesInBeforeThePivotSwings) {
  FieldRobot r{scoring_targets::BranchPose(3, true, 0, false)};
  r.h.Tap(&PressY);
  ASSERT_TRUE(r.StepUntilAtGoal(3));
  r.h.Tap(&PressBack);  // L4 to stow
  // Still at the reef: the elevator comes in but the pivot waits, so the arm can't swing down
  // through the reef algae.
  r.h.Step(40);
  EXPECT_LT(r.ss().Measured().extension, sp::kSafeExtensionM);
  EXPECT_NEAR(r.ss().Measured().pivot / arm::kDeg, sp::kL4.pivotDeg, 3.0);
  // Backed 0.5 m off the reef: now it swings home.
  r.Teleport(scoring_targets::BranchPose(3, true, 0.5, false));
  double worst = 0;
  for (int i = 0; i < 100; i++) {
    r.h.Step();
    const auto m = r.ss().Measured();
    // While the pivot is far from stowed and moving, the elevator must be in.
    if (std::abs(r.h.C().GetPivot().Velocity()) * 360 > 20 && m.pivot / arm::kDeg > 20) {
      worst = std::max(worst, m.extension);
    }
  }
  EXPECT_LT(worst, sp::kSafeExtensionM + 0.03);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW);
  EXPECT_TRUE(r.ss().AtGoal());
}

TEST(SuperstructureTest, StationIntakeLoadsACoralAndStows) {
  FieldRobot r{scoring_targets::BranchPose(3, true, 0, false)};
  r.h.Tap(&PressY);
  r.StepUntilAtGoal(3);
  r.Score();
  r.Teleport(scoring_targets::StationPose(true, sp::kStation.standoffM, false));
  r.h.Driver().SetLeftTriggerAxis(1.0);
  r.h.Step(2);
  EXPECT_EQ(r.ss().GetGoal(), Goal::INTAKE_STATION);
  EXPECT_TRUE(r.h.StepUntil([&] { return r.ss().HasCoral(); }, 100));
  r.h.Step(2);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW);  // home with it, trigger still held
  r.h.Driver().SetLeftTriggerAxis(0.0);
  r.h.Step(5);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW);
}

TEST(SuperstructureTest, ReleasingTheTriggerCancelsTheStationIntake) {
  FieldRobot r{scoring_targets::BranchPose(3, true, 0, false)};
  r.h.Tap(&PressY);
  r.StepUntilAtGoal(3);
  r.Score();
  r.h.Driver().SetLeftTriggerAxis(1.0);
  r.h.Step(10);
  r.h.Driver().SetLeftTriggerAxis(0.0);
  r.h.Step(2);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW);
  EXPECT_FALSE(r.ss().HasCoral());
}

TEST(SuperstructureTest, GroundIntakePicksUpACoral) {
  FieldRobot r{scoring_targets::BranchPose(3, true, 0, false)};
  r.h.Tap(&PressY);
  r.StepUntilAtGoal(3);
  r.Score();
  sim::PhysicsWorld::Get().PlaceCoral(3.0, 6.6);
  r.Teleport(frc::Pose2d{2.20_m, 6.6_m, frc::Rotation2d{}});
  r.h.Driver().SetLeftBumperButton(true);
  EXPECT_TRUE(r.h.StepUntil([&] { return r.ss().HasCoral(); }, 100));
  r.h.Driver().SetLeftBumperButton(false);
  r.h.Step(2);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW);
}

TEST(SuperstructureTest, ReefAlgaeToProcessorAndBarge) {
  // GH low algae from 0.8 m out: the right bumper waits for the arm, then drives the wheels onto
  // the ball.
  FieldRobot r{scoring_targets::FacePose(3, sp::kAlgaeLow.standoffM + 0.8, false)};
  r.h.Tap(&PovDown);
  r.h.Driver().SetRightBumperButton(true);
  EXPECT_TRUE(r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 200));
  r.h.Driver().SetRightBumperButton(false);
  r.h.Step(25);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW_ALGAE);
  r.Teleport(scoring_targets::ProcessorPose(sp::kProcessor.standoffM, false));
  r.h.Tap(&PovRight);
  ASSERT_TRUE(r.StepUntilAtGoal(2));
  r.Score();
  r.h.Step(30);
  EXPECT_EQ(r.metrics().algaeProcessor, 1);

  // IJ high algae, then the barge.
  r.Teleport(scoring_targets::FacePose(4, sp::kAlgaeHigh.standoffM + 0.8, false));
  r.h.Tap(&PovUp);
  r.h.Driver().SetRightBumperButton(true);
  EXPECT_TRUE(r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 200));
  r.h.Driver().SetRightBumperButton(false);
  r.Teleport(scoring_targets::BargePose(frc::Pose2d{8_m, 6_m, frc::Rotation2d{}}, false));
  r.h.Tap(&PressLeftStick);
  ASSERT_TRUE(r.StepUntilAtGoal(2.5));
  r.Score();
  r.h.Step(60);
  EXPECT_EQ(r.metrics().algaeNet, 1);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW);
  EXPECT_EQ(r.metrics().armHits, 0);
}

TEST(SuperstructureTest, ReefAlgaeIsOnlyTakenWhenTheWheelsTouchIt) {
  // Arm at the low-algae pose with the wheels spinning, 8 cm short of the ball: nothing happens.
  FieldRobot r{scoring_targets::FacePose(3, sp::kAlgaeLow.standoffM + 0.08, false)};
  r.h.Tap(&PovDown);
  ASSERT_TRUE(r.StepUntilAtGoal(3));
  r.h.Step(50);
  EXPECT_FALSE(sim::PhysicsWorld::Get().HoldsAlgae());
  EXPECT_FALSE(r.ss().HasAlgae());
  // Drive the last 8 cm: the wheels touch it and pull it in.
  r.h.Driver().SetRightBumperButton(true);
  EXPECT_TRUE(r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 100));
  EXPECT_EQ(r.metrics().armHits, 0);
}

TEST(SuperstructureTest, GroundAlgaeAndEject) {
  FieldRobot r{frc::Pose2d{2_m, 6_m, frc::Rotation2d{}}};
  sim::PhysicsWorld::Get().PlaceAlgae(2.0 + 0.4065 + 0.30 + 0.21, 6.0);
  r.h.Step(20);
  r.h.Tap(&PovLeft);
  EXPECT_TRUE(r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 120));
  // Right stick held: everything out.
  r.h.Driver().SetRightStickButton(true);
  r.h.Step(2);
  EXPECT_EQ(r.ss().GetRollers(), Rollers::EJECTING);
  r.h.Step(40);
  r.h.Driver().SetRightStickButton(false);
  r.h.Step(5);
  EXPECT_FALSE(r.ss().HasAlgae());
  EXPECT_FALSE(r.ss().HasCoral());
  EXPECT_EQ(r.ss().GetRollers(), Rollers::IDLE);
}

TEST(SuperstructureTest, DrivingSlowsDownWithTheArmUp) {
  FieldRobot r{frc::Pose2d{3_m, 2_m, frc::Rotation2d{}}};
  r.h.Step(40);  // back to stowed after sagging a little while disabled
  const double down = r.h.C().ArmLimitedMaxSpeed();
  r.h.Tap(&PressY);
  r.StepUntilAtGoal(3);
  const double up = r.h.C().ArmLimitedMaxSpeed();
  EXPECT_NEAR(down, swerve_constants::MaxSpeed, 1e-9);
  EXPECT_LT(up, 0.45 * down);
  // Full stick forward with the arm at L4: the robot stays under the limit and stays upright.
  r.h.Driver().SetLeftY(-1.0);
  r.h.Step(100);
  r.h.Driver().SetLeftY(0.0);
  r.h.Step(50);
  const auto& m = r.metrics();
  EXPECT_FALSE(m.tippedOver);
  EXPECT_LT(m.maxTiltDeg, 3.0);
}

TEST(SuperstructureTest, RightBumperAlignsToTheNearestBranch) {
  // Holding a coral at L4, 1 m off the GH face and 0.3 m to the side.
  const auto target = scoring_targets::BranchPose(3, true, 0, false);
  FieldRobot r{frc::Pose2d{target.X() + 1.0_m, target.Y() - 0.3_m, frc::Rotation2d{170_deg}}};
  r.h.Tap(&PressY);
  r.h.Driver().SetRightBumperButton(true);
  r.h.Step(150);
  EXPECT_EQ(r.h.C().GetDriveMode(), RobotContainer::DriveMode::kAlign);
  const auto pose = sim::PhysicsWorld::Get().TruePose();
  EXPECT_LT(pose.Translation().Distance(target.Translation()).value(), 0.05);
  EXPECT_LT(std::abs((pose.Rotation() - target.Rotation()).Degrees().value()), 3.0);
  r.h.Driver().SetRightBumperButton(false);
  r.Score();
  EXPECT_EQ(r.metrics().coralScored[3], 1);
  EXPECT_EQ(r.metrics().reefHits, 0);
}

TEST(SuperstructureTest, LoopTimeIsWellUnderBudget) {
  FieldRobot r{frc::Pose2d{3_m, 2_m, frc::Rotation2d{}}};
  r.h.ClearLoopStats();
  r.h.Tap(&PressY);
  r.h.Step(100);
  EXPECT_LT(r.h.PercentileLoopMicros(0.95), 15000);
}

TEST(SuperstructureTest, HoldingTheAlignButtonAfterAPickupDoesNotDriveOff) {
  // Grab the CD low algae with the right bumper held, and keep holding it: once the algae is in
  // (goal STOW_ALGAE) there is nowhere to align to, so the robot stays put instead of heading off.
  FieldRobot r{frc::Pose2d{3_m, 2_m, frc::Rotation2d{}}};
  r.h.Tap(&PovDown);
  r.h.Driver().SetRightBumperButton(true);
  r.h.Step(200);
  r.h.Driver().SetRightBumperButton(false);
  EXPECT_TRUE(r.ss().HasAlgae());
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW_ALGAE);
  EXPECT_EQ(r.metrics().reefHits, 0);
  const auto expected = scoring_targets::FacePose(1, sp::kAlgaeLow.standoffM, false);
  EXPECT_LT(
      sim::PhysicsWorld::Get().TruePose().Translation().Distance(expected.Translation()).value(),
      0.1);
}

TEST(SuperstructureTest, ScoresL2ToL4OverTheBack) {
  struct Case {
    void (*button)(XSim&, bool);
    const sp::Setpoint* setpoint;
    int level;
  };
  for (const Case& c : {Case{&PressB, &sp::kL2Back, 2}, Case{&PressX, &sp::kL3Back, 3},
                        Case{&PressY, &sp::kL4Back, 4}}) {
    // The robot's back to the GH face: the level button picks the back-side pose.
    FieldRobot r{scoring_targets::BranchPose(3, true, c.setpoint->standoffM, false, true)};
    r.h.Tap(c.button);
    EXPECT_TRUE(r.ss().BackSide()) << "L" << c.level;
    ASSERT_TRUE(r.StepUntilAtGoal(3.5)) << "L" << c.level;
    r.Score();
    r.h.Step(20);
    EXPECT_EQ(r.metrics().coralScored[c.level - 1], 1) << "L" << c.level;
    EXPECT_FALSE(r.metrics().tippedOver);
  }
}

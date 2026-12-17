// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Leaving a reef algae pose while the robot is still moving: the driver drives the wheels onto a
// reef algae (the right bumper) from out in the field, so the algae comes in while the robot is
// still rolling (and turning) toward the reef. The stow that follows must not put the end effector
// into the reef's base while the robot coasts the rest of the way in. (ReefGoalChangeTest covers
// the goal changes with the robot sitting still at its reef pose.)

#include <string>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"

namespace sp = arm_setpoints;
using Goal = Superstructure::Goal;
using XSim = frc::sim::XboxControllerSim;

namespace {

struct FieldRobot {
  explicit FieldRobot(const frc::Pose2d& pose) : h{false, true} {
    h.C().GetDrivetrain().ResetPose(pose);
    h.Teleop();
    h.Step(10);
  }
  Superstructure& ss() { return h.C().GetSuperstructure(); }
  const sim::Metrics& metrics() { return sim::PhysicsWorld::Get().GetMetrics(); }
  RobotHarness h;
};

/** Every arm-against-the-reef contact the sim recorded. */
std::string ReefHits() {
  std::string all;
  for (const auto& hit : sim::PhysicsWorld::Get().GetMetrics().hits) {
    if (hit.find("arm blocked by reef") != std::string::npos) {
      all += "\n  " + hit;
    }
  }
  return all;
}

}  // namespace

TEST(ReefDepartureTest, AlgaeTakenOnTheWayInIsStowedClearOfTheReefBase) {
  // The driver holds the right bumper to drive the wheels onto a reef algae and keeps holding it
  // (the "Barge: low reef algae" scenario): the algae comes in while the robot is still rolling
  // (and turning) toward the reef, and the stow that follows must not lower the end effector onto
  // the base while the robot coasts the rest of the way in.
  struct Case {
    std::string name;
    frc::Pose2d from;
    int pov;
  };
  const auto facingAway = [](int face, const sp::Setpoint& s, double out) {
    return scoring_targets::FacePose(face, s.standoffM + out, false)
        .TransformBy(frc::Transform2d{0_m, 0_m, frc::Rotation2d{180_deg}});
  };
  for (const Case& c : {
           // Where the scenario presses it: off GH, facing away.
           Case{"GH low, the scenario", frc::Pose2d{6.45_m, 4.15_m, frc::Rotation2d{0.07_rad}},
                180},
           Case{"GH low, facing away 0.8 m out", facingAway(3, sp::kAlgaeLow, 0.8), 180},
           Case{"CD low, facing away 0.8 m out", facingAway(1, sp::kAlgaeLow, 0.8), 180},
           Case{"GH low, facing in 0.8 m out",
                scoring_targets::FacePose(3, sp::kAlgaeLow.standoffM + 0.8, false), 180},
           Case{"IJ high, facing away 0.8 m out", facingAway(4, sp::kAlgaeHigh, 0.8), 0},
       }) {
    FieldRobot r{c.from};
    const int pov = c.pov;
    r.h.Tap([pov](XSim& x, bool v) { x.SetPOV(v ? pov : -1); });
    r.h.Driver().SetRightBumperButton(true);
    ASSERT_TRUE(r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 250)) << c.name;
    r.h.Step(150);
    r.h.Driver().SetRightBumperButton(false);
    EXPECT_EQ(r.ss().GetGoal(), Goal::STOW_ALGAE) << c.name;
    EXPECT_EQ(r.metrics().armReefHits, 0) << c.name << ReefHits();
  }
}

TEST(ReefDepartureTest, BargeLowReefAlgaeScenarioStowsClearOfTheReefBase) {
  // The team scenario "Barge: low reef algae" as the driver drives it: from (3, 2) up past the
  // reef and across to GH, then the low algae with the right bumper held. The align brings the
  // robot in at about 1 m/s; the algae comes in 0.3 m off the face with the robot still rolling,
  // and it coasts another 6 cm in. The stow must not swing the end effector into the base then.
  FieldRobot r{frc::Pose2d{3_m, 2_m, frc::Rotation2d{}}};
  r.h.Step(5);
  r.h.Driver().SetLeftY(-0.8);
  r.h.Step(50);
  r.h.Driver().SetLeftY(0.0);
  r.h.Driver().SetLeftX(-0.7);
  r.h.Step(45);
  r.h.Driver().SetLeftX(0.0);
  r.h.Step(15);
  r.h.Tap([](XSim& x, bool v) { x.SetPOV(v ? 180 : -1); });
  r.h.Driver().SetRightBumperButton(true);
  ASSERT_TRUE(r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 150));
  r.h.Step(100);
  r.h.Driver().SetRightBumperButton(false);
  EXPECT_EQ(r.ss().GetGoal(), Goal::STOW_ALGAE);
  EXPECT_EQ(r.metrics().armReefHits, 0) << ReefHits();
}

// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The arm (elevator stages, end effector, the coral in it) against the field's solids away from
// the reef and the barge: a coral station and the alliance wall stop it at their surface, and the
// sim says what it hit.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "FieldConstants.h"
#include "RobotHarness.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmKinematics.h"
#include "subsystems/arm/ArmSetpoints.h"

namespace sp = arm_setpoints;
namespace fc = field_constants;
using Goal = Superstructure::Goal;

namespace {

/** World points on the end effector's outline (both plates and the middle) and the held coral. */
std::vector<frc::Translation3d> EndEffectorPoints() {
  const auto& world = sim::PhysicsWorld::Get();
  const arm::ArmState a = world.ArmTrue();
  const frc::Pose3d robot = world.TruePose3d();
  std::vector<arm::Point> outline;
  for (std::size_t i = 0; i < arm::kEndEffectorHull.size(); ++i) {
    const auto& p = arm::kEndEffectorHull[i];
    const auto& q = arm::kEndEffectorHull[(i + 1) % arm::kEndEffectorHull.size()];
    for (int k = 0; k < 4; ++k) {
      outline.push_back(
          arm::EndEffectorPoint(a, std::lerp(p[0], q[0], k / 4.0), std::lerp(p[1], q[1], k / 4.0)));
    }
  }
  if (world.HoldsCoral()) {
    const double up = arm::kCoralCenterUpM - world.HeldCoralOffset();
    for (double end : {-0.5, 0.5}) {
      outline.push_back(
          arm::EndEffectorPoint(a, arm::kCoralCenterAlongM, up + end * arm::kCoralLengthM));
    }
  }
  std::vector<frc::Translation3d> out;
  for (const auto& p : outline) {
    for (double across : {-0.12, 0.0, 0.12}) {
      out.push_back(robot
                        .TransformBy(frc::Transform3d{
                            frc::Translation3d{units::meter_t{p.x}, units::meter_t{across},
                                               units::meter_t{p.z}},
                            frc::Rotation3d{}})
                        .Translation());
    }
  }
  return out;
}

/** How far (m) a point is inside the blue left coral station's corner triangle (up to 1.5 m). */
double IntoBlueLeftStation(const frc::Translation3d& p) {
  namespace st = fc::station;
  const double x = p.X().value(), y = p.Y().value(), z = p.Z().value();
  if (z > 1.5) {
    return 0.0;
  }
  // The station fills the corner behind its face (from (AX, AY) to (BX, BY)).
  const double ex = st::kLeftFaceBX - st::kLeftFaceAX, ey = st::kLeftFaceBY - st::kLeftFaceAY;
  const double len = std::hypot(ex, ey);
  // Toward the field from the face is +x.
  double nx = ey / len, ny = -ex / len;
  if (nx < 0) {
    nx = -nx;
    ny = -ny;
  }
  const double behindFace = -((x - st::kLeftFaceAX) * nx + (y - st::kLeftFaceAY) * ny);
  const double depth = std::min({behindFace, x, fc::kFieldWidth - y});
  return std::max(0.0, depth);
}

bool HitMentions(const std::string& what) {
  for (const auto& hit : sim::PhysicsWorld::Get().GetMetrics().hits) {
    if (hit.find(what) != std::string::npos) {
      return true;
    }
  }
  return false;
}

// Every hit the sim recorded, for a failure message.
std::string Hits() {
  std::string all;
  for (const auto& hit : sim::PhysicsWorld::Get().GetMetrics().hits) {
    all += "\n  " + hit;
  }
  return all.empty() ? " none" : all;
}

struct FieldRobot {
  explicit FieldRobot(const frc::Pose2d& pose) : h{false, true} {
    h.C().GetDrivetrain().ResetPose(pose);
    h.Teleop();
    h.Step(10);
  }
  Superstructure& ss() { return h.C().GetSuperstructure(); }
  void Teleport(const frc::Pose2d& pose) {
    h.C().GetDrivetrain().ResetPose(pose);
    h.Step(3);
  }
  RobotHarness h;
};

}  // namespace

TEST(ArmFieldContactTest, CoralStationStopsTheArmAtItsFace) {
  // Score the preload so the station intake can run, then back the bumpers onto the left
  // station's face (no standoff): the station pose swings the end effector over the back into it.
  const auto reef = scoring_targets::BranchPose(3, true, 0, false);
  FieldRobot r{reef.TransformBy(frc::Transform2d{-0.6_m, 0_m, frc::Rotation2d{}})};
  r.Teleport(reef.TransformBy(frc::Transform2d{-0.6_m, 0_m, frc::Rotation2d{}}));
  r.h.Tap([](frc::sim::XboxControllerSim& c, bool v) { c.SetYButton(v); });
  r.h.StepUntil([&] { return r.ss().AtGoal(); }, 175);
  r.Teleport(reef);
  r.h.Driver().SetRightTriggerAxis(1.0);
  r.h.Step(25);
  r.h.Driver().SetRightTriggerAxis(0.0);
  r.h.Step(10);
  ASSERT_FALSE(r.ss().HasCoral());

  r.Teleport(scoring_targets::StationPose(true, 0.0, false));
  r.h.Driver().SetLeftTriggerAxis(1.0);
  double deepest = 0.0;
  for (int loop = 0; loop < 150; ++loop) {
    r.h.Step();
    for (const auto& p : EndEffectorPoints()) {
      deepest = std::max(deepest, IntoBlueLeftStation(p));
    }
  }
  EXPECT_EQ(r.ss().GetGoal(), Goal::INTAKE_STATION);
  EXPECT_LT(deepest, 0.02) << "the end effector went into the coral station";
  EXPECT_TRUE(HitMentions("arm blocked by coral station")) << "hits:" << Hits();
  // It stopped short of the station pose.
  EXPECT_LT(sim::PhysicsWorld::Get().ArmTrue().pivot, sp::kStation.State().pivot - 0.05);
}

TEST(ArmFieldContactTest, AllianceWallStopsTheArmAndTheCoral) {
  // Stowed, the end effector (and the preloaded coral in it) sticks out about 0.28 m past the
  // front bumper, 0.16-0.5 m up. Facing the blue alliance wall, drive at it (field-centric: a
  // for blue a positive left Y (stick pulled back) is toward its wall; squared, 0.5 is a quarter of
  // full speed, clear of the 0.15 deadband): the end effector meets the wall first and stops the
  // robot.
  FieldRobot r{frc::Pose2d{1.3_m, 3.1_m, frc::Rotation2d{180_deg}}};  // between staged corals
  ASSERT_TRUE(r.ss().HasCoral());
  r.h.Driver().SetLeftY(0.5);
  double deepest = 0.0;
  for (int loop = 0; loop < 150; ++loop) {
    r.h.Step();
    for (const auto& p : EndEffectorPoints()) {
      deepest = std::max(deepest, -p.X().value());
    }
  }
  r.h.Driver().SetLeftY(0.0);
  EXPECT_LT(deepest, 0.02) << "the end effector or its coral went into the alliance wall";
  EXPECT_TRUE(HitMentions("arm blocked by alliance wall"))
      << "hits:" << Hits() << "\nrobot at x " << sim::PhysicsWorld::Get().TruePose().X().value();
  // Held off by the end effector, not by its bumpers (0.41 m from its centre).
  EXPECT_GT(sim::PhysicsWorld::Get().TruePose().X().value(), 0.6);
  EXPECT_TRUE(r.ss().HasCoral());
}

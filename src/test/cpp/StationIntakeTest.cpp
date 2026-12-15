// Copyright (c) FRC 3256. Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

/*
 * Loading from a coral station the way a driver does it: drive up to it roughly (not to the
 * scoring target's exact pose), hold the station intake (left trigger), and the human player's
 * coral comes down the chute into the end effector. A real robot has it about a second after the
 * coral drops.
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <string>
#include <tuple>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "sim/PhysicsWorld.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"

namespace sp = arm_setpoints;

namespace {

/** How a driver's stop at the station differs from the exact station pose. */
struct Miss {
  const char* name;
  double lateralM;  // along the station face (robot's left positive)
  double outM;      // farther from the face
  double yawDeg;
};

// Farther out, the coral falls off the lip out of line with the path (which stands 78 deg up at
// the station): 8 cm out puts it 7.8 cm off the axis, past the wheel stacks' inner edges.
constexpr Miss kMisses[] = {
    {"exact", 0, 0, 0},          {"left_15cm", 0.15, 0, 0}, {"right_15cm", -0.15, 0, 0},
    {"out_1cm", 0, 0.01, 0},     {"out_2cm", 0, 0.02, 0},   {"out_3cm", 0, 0.03, 0},
    {"out_4cm", 0, 0.04, 0},     {"turned_6deg", 0, 0, 6},  {"left_30cm", 0.30, 0, 0},
    {"right_30cm", -0.30, 0, 0},
};

using Param = std::tuple<bool /*red*/, bool /*left station*/, Miss>;

std::string Name(const ::testing::TestParamInfo<Param>& info) {
  const auto& [red, left, miss] = info.param;
  return std::string{red ? "Red" : "Blue"} + (left ? "Left_" : "Right_") + miss.name;
}

class StationIntakeTest : public ::testing::TestWithParam<Param> {};

TEST_P(StationIntakeTest, HoldsTheCoralWithinASecondOfTheDrop) {
  const auto& [red, left, miss] = GetParam();
  RobotHarness h{red, true};
  auto& world = sim::PhysicsWorld::Get();
  // Mid-field, away from everything: eject the preload, then go to the station empty.
  const frc::Pose2d open = red ? frc::Pose2d{12.0_m, 2.0_m, frc::Rotation2d{}}
                               : frc::Pose2d{5.5_m, 6.0_m, frc::Rotation2d{}};
  h.C().GetDrivetrain().ResetPose(open);
  h.Teleop();
  h.Step(10);
  h.Driver().SetRightStickButton(true);
  h.Step(40);
  h.Driver().SetRightStickButton(false);
  h.Step(10);
  ASSERT_FALSE(world.HoldsCoral());

  // Where the driver stops: the station pose, missed by `miss` in the robot's frame (its back to
  // the station: out is +x, left is +y).
  const frc::Pose2d target = scoring_targets::StationPose(left, sp::kStation.standoffM, red);
  const frc::Pose2d stop = target.TransformBy(
      frc::Transform2d{frc::Translation2d{units::meter_t{miss.outM}, units::meter_t{miss.lateralM}},
                       frc::Rotation2d{units::degree_t{miss.yawDeg}}});
  h.C().GetDrivetrain().ResetPose(stop);
  h.Step(3);
  const std::size_t before = world.CoralPieces().Pieces().size();
  h.Driver().SetLeftTriggerAxis(1.0);
  double dropped = -1, held = -1;
  for (int loop = 1; loop <= 200 && held < 0; ++loop) {
    h.Step();
    const double t = loop * 0.02;
    if (dropped < 0 && world.CoralPieces().Pieces().size() > before) {
      dropped = t;
    }
    if (world.HoldsCoral()) {
      held = t;
    }
    if (std::getenv("STATION_TRACE") && dropped >= 0) {  // where the dropped coral goes
      const auto& pieces = world.CoralPieces();
      const auto& p = pieces.Pieces().back();
      const auto axis = p.Axis();
      std::string touching;
      for (const auto& c : pieces.LastContacts()) {
        if (c.piece == static_cast<int>(pieces.Pieces().size()) - 1) {
          touching +=
              " " + std::to_string(static_cast<int>(c.source)) + ":" + std::to_string(c.index);
        }
      }
      std::printf(
          "%5.2f coral (%.3f, %.3f, %.3f) axis (%+.2f, %+.2f, %+.2f) v (%+.2f, %+.2f, %+.2f) "
          "state %d touching%s\n",
          t, p.position[0], p.position[1], p.position[2], axis[0], axis[1], axis[2], p.velocity[0],
          p.velocity[1], p.velocity[2], static_cast<int>(p.state), touching.c_str());
    }
  }
  h.Driver().SetLeftTriggerAxis(0.0);
  std::string where;
  if (world.CoralPieces().Pieces().size() > before && held < 0) {
    const auto& p = world.CoralPieces().Pieces().back();
    char text[160];
    std::snprintf(text, sizeof(text),
                  "; the dropped coral is at (%.2f, %.2f, %.2f), robot at (%.2f, %.2f)",
                  p.position[0], p.position[1], p.position[2], world.TruePose().X().value(),
                  world.TruePose().Y().value());
    where = text;
  }
  // The human player drops it once the end effector is at the chute (the arm takes about a second
  // to get there), and the robot has it within a second of the drop.
  ASSERT_GE(dropped, 0) << "no coral came down the chute within 4 s" << where;
  EXPECT_GE(held, 0) << "the coral dropped at t=" << dropped << " s but never got in" << where;
  if (held >= 0) {
    EXPECT_LE(held - dropped, 1.0) << "dropped at t=" << dropped << " s, held at t=" << held;
  }
}

class StationApproachTest : public ::testing::TestWithParam<std::tuple<bool, bool>> {};

// A driver backing in briskly with the station intake held (the arm swinging over the back toward
// the chute as the robot comes in): the drive stops the robot where the arm reaches the face, so
// the arm never touches the station, and the coral still comes in.
TEST_P(StationApproachTest, BackingInKeepsTheArmOffTheStation) {
  const auto& [red, left] = GetParam();
  RobotHarness h{red, true};
  auto& world = sim::PhysicsWorld::Get();
  const frc::Pose2d open = red ? frc::Pose2d{12.0_m, 2.0_m, frc::Rotation2d{}}
                               : frc::Pose2d{5.5_m, 6.0_m, frc::Rotation2d{}};
  h.C().GetDrivetrain().ResetPose(open);
  h.Teleop();
  h.Step(10);
  h.Driver().SetRightStickButton(true);
  h.Step(40);
  h.Driver().SetRightStickButton(false);
  h.Step(10);
  ASSERT_FALSE(world.HoldsCoral());

  // 0.8 m out from the station pose, its back to the station.
  const frc::Pose2d target = scoring_targets::StationPose(left, sp::kStation.standoffM, red);
  h.C().GetDrivetrain().ResetPose(
      target.TransformBy(frc::Transform2d{frc::Translation2d{0.8_m, 0_m}, frc::Rotation2d{}}));
  h.Step(3);
  // Straight back at the station at 60% of full speed. Field-centric sticks, from the driver
  // station's view (blue: pulled back is toward its wall, -x; right is -y; red the other way), each
  // squared by DriverControls (so the stick is the square root of its share).
  const double back = target.Rotation().Radians().value() + std::numbers::pi;
  const double sign = red ? 1.0 : -1.0;
  const auto stick = [](double share) { return std::copysign(std::sqrt(std::abs(share)), share); };
  const int hitsBefore = world.GetMetrics().armFieldHits;
  h.Driver().SetLeftTriggerAxis(1.0);
  h.Driver().SetLeftY(stick(0.6 * sign * std::cos(back)));
  h.Driver().SetLeftX(stick(0.6 * sign * std::sin(back)));
  bool held = false;
  for (int loop = 0; loop < 150 && !held; ++loop) {
    h.Step();
    held = world.HoldsCoral();
  }
  h.Driver().SetLeftY(0.0);
  h.Driver().SetLeftX(0.0);
  h.Driver().SetLeftTriggerAxis(0.0);
  std::string hits;
  for (const auto& hit : world.GetMetrics().hits) {
    hits += "\n  " + hit;
  }
  EXPECT_EQ(world.GetMetrics().armFieldHits, hitsBefore) << hits;
  EXPECT_TRUE(held) << "the coral never came in; robot at (" << world.TruePose().X().value() << ", "
                    << world.TruePose().Y().value() << ")";
}

INSTANTIATE_TEST_SUITE_P(EveryStation, StationApproachTest,
                         ::testing::Combine(::testing::Bool(), ::testing::Bool()),
                         [](const auto& info) {
                           return std::string{std::get<0>(info.param) ? "Red" : "Blue"} +
                                  (std::get<1>(info.param) ? "Left" : "Right");
                         });

INSTANTIATE_TEST_SUITE_P(EveryStation, StationIntakeTest,
                         ::testing::Combine(::testing::Bool(), ::testing::Bool(),
                                            ::testing::ValuesIn(kMisses)),
                         Name);

}  // namespace

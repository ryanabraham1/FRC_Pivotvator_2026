// Copyright (c) FRC 3256. Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

/*
 * Picking a coral up off the carpet the way a driver does it: hold the ground intake (left bumper)
 * and drive over a coral lying in front of the robot. The end effector takes a coral end-on, so the
 * driver lines it up roughly (within 15 deg and a few cm); it has to end up held.
 */

#include <cmath>
#include <numbers>
#include <string>
#include <tuple>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "sim/PhysicsWorld.h"

namespace {

struct Lineup {
  const char* name;
  double yawDeg;    // the coral's axis off the robot's heading
  double lateralM;  // the coral off the robot's centreline
};

constexpr Lineup kLineups[] = {
    {"straight", 0, 0},    {"turned_15deg", 15, 0}, {"turned_minus_15deg", -15, 0},
    {"left_5cm", 0, 0.05}, {"right_5cm", 0, -0.05},
};

using Param = std::tuple<bool /*red*/, Lineup>;

std::string Name(const ::testing::TestParamInfo<Param>& info) {
  const auto& [red, lineup] = info.param;
  return std::string{red ? "Red_" : "Blue_"} + lineup.name;
}

class GroundIntakeTest : public ::testing::TestWithParam<Param> {};

TEST_P(GroundIntakeTest, DrivingOverALyingCoralPicksItUp) {
  const auto& [red, lineup] = GetParam();
  RobotHarness h{red, true};
  auto& world = sim::PhysicsWorld::Get();
  // Open carpet between the reef and the barge, on our side: eject the preload first, away from
  // where the coral will lie.
  const double x = red ? 11.0 : 6.5, y = 1.5;
  const double heading = red ? std::numbers::pi : 0.0;  // facing away from our own wall
  h.C().GetDrivetrain().ResetPose(frc::Pose2d{units::meter_t{x}, units::meter_t{y + 2.0},
                                              frc::Rotation2d{units::radian_t{heading}}});
  h.Teleop();
  h.Step(10);
  h.Driver().SetRightStickButton(true);
  h.Step(40);
  h.Driver().SetRightStickButton(false);
  h.Step(10);
  ASSERT_FALSE(world.HoldsCoral());

  // The coral 1.2 m ahead of the robot, the robot facing it.
  const double c = std::cos(heading), s = std::sin(heading);
  const double cx = x + 1.2 * c - lineup.lateralM * s, cy = y + 1.2 * s + lineup.lateralM * c;
  world.PlaceCoral(cx, cy, heading + lineup.yawDeg * std::numbers::pi / 180);
  h.C().GetDrivetrain().ResetPose(
      frc::Pose2d{units::meter_t{x}, units::meter_t{y}, frc::Rotation2d{units::radian_t{heading}}});
  h.Step(3);
  // Hold the ground intake; once the arm is down, drive slowly forward over it (field-centric: a
  // negative left Y drives away from our own wall, the way the robot faces).
  h.Driver().SetLeftBumperButton(true);
  h.Step(30);
  h.Driver().SetLeftY(-0.45);
  const bool held = h.StepUntil([&] { return world.HoldsCoral(); }, 150);
  h.Driver().SetLeftY(0.0);
  h.Driver().SetLeftBumperButton(false);
  h.Step(10);
  const auto p = world.TruePose();
  EXPECT_TRUE(held) << "the coral at (" << cx << ", " << cy << ") was not picked up; robot at ("
                    << p.X().value() << ", " << p.Y().value() << ")";
  EXPECT_TRUE(world.HoldsCoral());
}

INSTANTIATE_TEST_SUITE_P(EveryLineup, GroundIntakeTest,
                         ::testing::Combine(::testing::Bool(), ::testing::ValuesIn(kLineups)),
                         Name);

}  // namespace

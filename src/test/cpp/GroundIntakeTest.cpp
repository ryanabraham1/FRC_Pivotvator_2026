// Copyright (c) FRC 3256. Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

/*
 * Picking a coral up off the carpet the way a driver does it: hold the ground intake (left bumper)
 * and drive over a coral lying in front of the robot. The end effector takes a coral end-on, so the
 * driver lines it up roughly (within 15 deg and a few cm); it has to end up held. A standing coral
 * is tipped over by the end effector and taken the same way.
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

/*
 * A standing coral (a staged one, or the preload ejected onto its end) taken the same way: hold the
 * ground intake and drive at it. It passes between the wheel stacks, the end effector's body above
 * the coral path pushes it high, so it tips over away from the robot and lies along the path, and
 * the robot drives onto it. (Mayhem before 0.17.1 pushed it at its base from a wheel stack's face
 * that wasn't there, so it was carried along upright and never taken.)
 */
using StandingParam = std::tuple<bool /*red*/, double /*lateral offset, m*/>;

std::string StandingName(const ::testing::TestParamInfo<StandingParam>& info) {
  const auto& [red, lateral] = info.param;
  return std::string{red ? "Red_" : "Blue_"} + "off_" + std::to_string(std::lround(lateral * 100)) +
         "cm";
}

class StandingCoralIntakeTest : public ::testing::TestWithParam<StandingParam> {};

TEST_P(StandingCoralIntakeTest, DrivingIntoAStandingCoralTipsItOverAndPicksItUp) {
  const auto& [red, lateral] = GetParam();
  RobotHarness h{red, true};
  auto& world = sim::PhysicsWorld::Get();
  // Our side's staged coral nearest the right wall, standing on its mark; the robot 1.38 m
  // farther from our own wall, facing it.
  const double coralX = red ? 16.329 : 1.219, coralY = 2.197;
  const double heading = red ? 0.0 : std::numbers::pi;  // facing our own wall
  const double x = red ? coralX - 1.38 : coralX + 1.38, y = coralY + lateral;
  h.C().GetDrivetrain().ResetPose(frc::Pose2d{units::meter_t{x}, units::meter_t{y + 1.2},
                                              frc::Rotation2d{units::radian_t{heading}}});
  h.Teleop();
  h.Step(10);
  // Eject the preload first, 1.2 m to the side of the staged coral's path.
  h.Driver().SetRightStickButton(true);
  h.Step(40);
  h.Driver().SetRightStickButton(false);
  h.Step(10);
  ASSERT_FALSE(world.HoldsCoral());
  h.C().GetDrivetrain().ResetPose(
      frc::Pose2d{units::meter_t{x}, units::meter_t{y}, frc::Rotation2d{units::radian_t{heading}}});
  h.Step(3);
  // Hold the ground intake; once the arm is down, drive at the coral (a positive left Y drives
  // toward our own wall, both alliances).
  h.Driver().SetLeftBumperButton(true);
  h.Step(30);
  h.Driver().SetLeftY(0.5);
  const bool held = h.StepUntil([&] { return world.HoldsCoral(); }, 120);
  h.Driver().SetLeftY(0.0);
  h.Driver().SetLeftBumperButton(false);
  h.Step(10);
  const auto p = world.TruePose();
  EXPECT_TRUE(held) << "the standing coral at (" << coralX << ", " << coralY
                    << ") was not picked up; robot at (" << p.X().value() << ", " << p.Y().value()
                    << ")";
  EXPECT_TRUE(world.HoldsCoral());
}

INSTANTIATE_TEST_SUITE_P(OffCentre, StandingCoralIntakeTest,
                         ::testing::Combine(::testing::Bool(), ::testing::Values(0.01)),
                         StandingName);

}  // namespace

// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Every Mayhem auto in robot.mayhem.json, both alliances, the whole 15 s on the full REEFSCAPE
// field: it must score what it is built to, never touch a wall, the reef or a station, stay
// upright and keep the battery up.

#include <string>
#include <vector>

#include <cstdio>
#include <cstdlib>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "commands/MayhemAutos.h"

namespace {
struct Expected {
  const char* name;
  int minPoints;
  int coralL4;
  int algaeNet;
  /** The plan knocks reef algae off on purpose (L3 under a high algae, as 2910 did). */
  bool knocksReefAlgae = false;
  /** Ends the auto holding a coral for teleop. */
  bool endsHoldingCoral = false;
};
// What each auto scores in the sim (leave + coral + algae).
constexpr Expected kExpected[] = {
    {"Leave", 3, 0, 0},
    {"Center L4", 10, 1, 0},
    {"Center L4 + 2 Barge", 15, 1, 2},
    {"Left 3 Coral L4", 24, 3, 0},
    {"Right 3 Coral L4", 24, 3, 0},
    {"Staged 2 Coral L4", 17, 2, 0},
    {"ABBA 3 Coral", 23, 2, 0, true},
};

struct Param {
  Expected expected;
  bool red;
};
std::vector<Param> AllAutos() {
  std::vector<Param> out;
  for (const auto& e : kExpected) {
    for (bool red : {false, true}) {
      out.push_back({e, red});
    }
  }
  return out;
}
}  // namespace

class AutoTest : public ::testing::TestWithParam<Param> {};

TEST_P(AutoTest, ScoresCleanlyOnTheField) {
  const auto& [e, red] = GetParam();
  RobotHarness h{red, true};
  h.C().GetAutoChooser().Select(e.name);
  h.Step(5);
  ASSERT_EQ(h.C().GetAutoChooser().Selected(), e.name);
  h.Autonomous();
  h.Step(750);  // 15 s: the REEFSCAPE auto period
  // Every routine has to finish inside the period (Mayhem's sim proof checks "auto completes").
  EXPECT_TRUE(h.C().IsAutoCompleted()) << e.name << " did not complete within 15 s";
  h.Disable();
  h.Step(1);  // leave is judged as autonomous ends
  const auto m = sim::PhysicsWorld::Get().GetMetrics();
  std::string events;
  for (const auto& s : m.scores)
    events += "\n  score: " + s;
  for (const auto& s : m.hits)
    events += "\n  " + s;
  if (std::getenv("AUTO_EVENTS")) {
    std::printf("%s (%s): %d points, max tilt %.2f deg%s\n", e.name, red ? "red" : "blue", m.points,
                m.maxTiltDeg, events.c_str());
  }
  EXPECT_GE(m.points, e.minPoints) << events;
  EXPECT_EQ(m.coralScored[3], e.coralL4) << events;
  EXPECT_EQ(m.algaeNet, e.algaeNet) << events;
  EXPECT_EQ(m.wallHits, 0) << events;
  EXPECT_EQ(m.reefHits, 0) << events;
  EXPECT_EQ(m.obstacleHits, 0) << events;
  EXPECT_EQ(m.armHits, 0) << events;
  EXPECT_EQ(m.armReefHits, 0) << events;
  if (!e.knocksReefAlgae) {
    EXPECT_EQ(m.algaeKnockedOff, 0) << events;
  }
  if (e.endsHoldingCoral) {
    EXPECT_TRUE(sim::PhysicsWorld::Get().HoldsCoral()) << events;
  }
  EXPECT_FALSE(m.tippedOver) << events;
  EXPECT_LT(m.maxTiltDeg, 2.0) << events;
  EXPECT_FALSE(m.brownedOut);
  EXPECT_GT(m.minBatteryVolts, 7.5);
}

INSTANTIATE_TEST_SUITE_P(EveryAuto, AutoTest, ::testing::ValuesIn(AllAutos()),
                         [](const ::testing::TestParamInfo<Param>& info) {
                           std::string name = info.param.expected.name;
                           for (auto& c : name) {
                             if (!std::isalnum(static_cast<unsigned char>(c)))
                               c = '_';
                           }
                           return name + (info.param.red ? "_Red" : "_Blue");
                         });

TEST(AutoChooserTest, ListsEveryRoutineInProjectOrder) {
  RobotHarness h;
  const auto options = h.C().GetAutoChooser().Options();
  ASSERT_EQ(options.size(), std::size(mayhem_generated::routines) + 1);  // + "Nothing"
  for (std::size_t i = 0; i < std::size(mayhem_generated::routines); i++) {
    EXPECT_NE(
        std::find(options.begin(), options.end(), std::string{mayhem_generated::routines[i].name}),
        options.end());
  }
}

TEST(AutoChooserTest, EveryAutoActionEventAndSignalIsHandled) {
  RobotHarness h;
  for (const auto& r : mayhem_generated::routines) {
    EXPECT_EQ(suite_autos::UnboundReport(r, h.C().GetDrivetrain(), h.C().GetSuperstructure()), "")
        << r.name;
  }
}

TEST(AutoChooserTest, NothingSelectedDoesNothing) {
  RobotHarness h{false, true};
  h.Autonomous();
  h.Step(100);
  const auto p = sim::PhysicsWorld::Get().TruePose();
  EXPECT_NEAR(p.X().value(), 3.0, 0.02);
  EXPECT_FALSE(h.C().IsAutoRunning());
}

TEST(AutoChooserTest, DisablingMidAutoStopsEverything) {
  RobotHarness h{false, true};
  h.C().GetAutoChooser().Select("Center L4");
  h.Step(5);
  h.Autonomous();
  h.Step(40);  // driving, arm on its way up
  h.Disable();
  h.Step(5);
  EXPECT_FALSE(h.C().IsAutoRunning());
  EXPECT_EQ(h.C().GetSuperstructure().GetGoal(), Superstructure::Goal::STOW);
  EXPECT_EQ(h.C().GetSuperstructure().GetArmPhase(), Superstructure::ArmPhase::IDLE);
}

TEST(AutoPreviewTest, ShowsTheSelectedRoutineForEachAlliance) {
  for (bool red : {false, true}) {
    RobotHarness h{red};
    h.C().GetAutoChooser().Select("Left 3 Coral L4");
    h.Step(3);
    const auto& start = h.C().GetAutoStartPose();
    ASSERT_TRUE(start.has_value());
    // Blue starts near x = 7.2 facing the reef; red is the same, rotated about the field centre.
    EXPECT_NEAR(start->X().value(), red ? 17.548 - 7.2 : 7.2, 0.01);
  }
}

// Robustness: every auto under small, deterministic perturbations (start pose, mass, carpet
// friction, the human player's timing). Prints each run; run with --gtest_also_run_disabled_tests.
TEST(AutoRobustnessTest, DISABLED_EveryAutoUnderPerturbations) {
  const char* only = std::getenv("ROBUST_ONLY");  // a substring of the auto's name
  for (const auto& e : kExpected) {
    if (only && std::string(e.name).find(only) == std::string::npos) {
      continue;
    }
    for (bool red : {false, true}) {
      int ok = 0;
      constexpr int kRuns = 6;
      for (int i = 0; i < kRuns; i++) {
        sim::Perturbation p;
        const double s = (i % 2 ? 1 : -1);
        p.startX = 0.04 * s * ((i / 2) % 2 ? 1 : 0.5);
        p.startY = 0.03 * ((i % 3) - 1);
        p.startYaw = 0.03 * ((i % 3) - 1) * s;
        p.massScale = 1 + 0.05 * (((i + 1) % 3) - 1);
        p.muScale = 1 + 0.10 * (((i + 2) % 3) - 1);
        p.stationDelayScale = 0.8 + 0.1 * i;
        sim::PhysicsWorld::SetNextPerturbation(p);
        RobotHarness h{red, true};
        h.C().GetAutoChooser().Select(e.name);
        h.Step(5);
        h.Autonomous();
        h.Step(750);
        const bool done = h.C().IsAutoCompleted();
        h.Disable();
        h.Step(1);
        const auto m = sim::PhysicsWorld::Get().GetMetrics();
        const bool good = done && m.points >= e.minPoints && m.armHits == 0 && m.armReefHits == 0 &&
                          m.reefHits == 0 && m.maxTiltDeg < 2.0;
        ok += good;
        std::printf("%s %s run %d: %s, %d points, tilt %.1f\n", e.name, red ? "red" : "blue", i,
                    good ? "ok" : "FAIL", m.points, m.maxTiltDeg);
        if (!good) {
          for (const auto& hit : m.hits) {
            std::printf("    %s\n", hit.c_str());
          }
        }
      }
      std::printf("== %s %s: %d/%d\n", e.name, red ? "red" : "blue", ok, kRuns);
    }
  }
  sim::PhysicsWorld::SetNextPerturbation({});
}

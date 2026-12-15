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

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "FieldConstants.h"
#include "RobotHarness.h"
#include "commands/MayhemAutos.h"
#include "subsystems/vision/VisionIOSim.h"

namespace {
struct Expected {
  const char* name;
  int minPoints;
  int coralL4;
  int algaeNet;
  /** Takes a coral off the carpet: the end effector's turn to and from the ground pose is the one
   * move past the 18 in extension limit (kGroundPickupReachM). */
  bool groundPickup = false;
  /** Ends the auto holding a coral for teleop. */
  bool endsHoldingCoral = false;
  /** Reef algae the plan sweeps off on purpose (coming down from L4, to free the L3 under it). */
  int knocksReefAlgae = 0;
};
using test_util::kGroundPickupReachM;
// What each auto scores in the sim (leave + coral + algae).
constexpr Expected kExpected[] = {
    {"Leave", 3, 0, 0},
    {"Center L4", 10, 1, 0},
    {"Center L4 + 3 Barge", 19, 1, 3},
    {"Left 3 Coral L4", 24, 3, 0},
    {"Right 3 Coral L4", 24, 3, 0},
    {"Staged 2 Coral L4", 17, 2, 0, true},
    {"ABBA 4 Coral", 29, 2, 0, true, false, 1},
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

namespace {
/** Run i of the robustness tests: start pose, mass and carpet friction a little off (0: nominal).
 */
sim::Perturbation Perturbed(int i) {
  sim::Perturbation p;
  if (i > 0) {
    const double s = (i % 2 ? 1 : -1);
    p.startX = 0.04 * s * ((i / 2) % 2 ? 1 : 0.5);
    p.startY = 0.03 * ((i % 3) - 1);
    p.startYaw = 0.03 * ((i % 3) - 1) * s;
    p.massScale = 1 + 0.05 * (((i + 1) % 3) - 1);
    p.muScale = 1 + 0.10 * (((i + 2) % 3) - 1);
  }
  return p;
}
}  // namespace

namespace {
/**
 * AUTO_TRACE=1: prints a line whenever the auto's step, the arm's goal or phase, or the rollers
 * change (and every loop between TRACE_FROM and TRACE_TO seconds): time, robot pose and speed, the
 * robot's tilt, the nearest loose coral in the robot's frame (ahead, left, height, how upright),
 * the arm's joints.
 */
void Trace(RobotHarness& h, double t, std::string& last) {
  if (!std::getenv("AUTO_TRACE")) {
    return;
  }
  auto& ss = h.C().GetSuperstructure();
  const std::string now = nt::NetworkTableInstance::GetDefault()
                              .GetEntry("/Mayhem/States/Autonomous/state")
                              .GetString("") +
                          " | " + std::string{ss.GoalName()} + " " +
                          std::string{ss.ArmPhaseName()} + " " + std::string{ss.RollersName()} +
                          (ss.HasCoral() ? " coral" : "");
  const char* from = std::getenv("TRACE_FROM");
  const char* to = std::getenv("TRACE_TO");
  if (now == last && !(from && to && t >= std::atof(from) && t <= std::atof(to))) {
    return;
  }
  last = now;
  const auto p = sim::PhysicsWorld::Get().TruePose();
  const auto v = h.C().GetDrivetrain().GetFieldRelativeSpeeds();
  const auto a = ss.Measured();
  double ahead = 0, left = 0, height = 0, upright = 0, best = 1e9;
  for (const auto& c : sim::PhysicsWorld::Get().CoralPieces().Pieces()) {
    if (c.state == mayhem::sim::CylinderState::Held ||
        c.state == mayhem::sim::CylinderState::Removed) {
      continue;
    }
    const double dx = c.position[0] - p.X().value(), dy = c.position[1] - p.Y().value();
    if (std::hypot(dx, dy) < best) {
      best = std::hypot(dx, dy);
      const double yaw = p.Rotation().Radians().value();
      ahead = dx * std::cos(yaw) + dy * std::sin(yaw);
      left = -dx * std::sin(yaw) + dy * std::cos(yaw);
      height = c.position[2];
      upright = c.Axis()[2];
    }
  }
  std::printf(
      "%6.2f  (%.2f, %.2f, %4.0f) v=%.2f tilt %.1f  coral %.2f %+.2f z%.2f up%+.1f  arm "
      "%5.1f %.2f %6.1f  %s\n",
      t, p.X().value(), p.Y().value(), p.Rotation().Degrees().value(),
      std::hypot(v.vx.value(), v.vy.value()), sim::PhysicsWorld::Get().TiltDegrees(), ahead, left,
      height, upright, a.pivot * 57.2958, a.extension, a.wrist * 57.2958, now.c_str());
}
}  // namespace

class AutoTest : public ::testing::TestWithParam<Param> {};

TEST_P(AutoTest, ScoresCleanlyOnTheField) {
  const auto& [e, red] = GetParam();
  // Tracing one of the perturbed runs (AUTO_PERTURB) under one camera noise (AUTO_SEED).
  if (std::getenv("AUTO_PERTURB") || std::getenv("AUTO_SEED")) {
    const char* i = std::getenv("AUTO_PERTURB");
    sim::Perturbation p = Perturbed(i ? std::atoi(i) : 0);
    if (const char* seed = std::getenv("AUTO_SEED")) {
      p.visionSeed = static_cast<std::uint32_t>(std::strtoul(seed, nullptr, 10));
    }
    sim::PhysicsWorld::SetNextPerturbation(p);
  }
  RobotHarness h{red, true};
  if (const char* gone = std::getenv("AUTO_REMOVE_STAGED")) {  // tracing a missing staged coral
    const auto spot = autos::Resolve(
        {field_constants::staged::kX, field_constants::staged::kY[std::atoi(gone)], 0}, red);
    sim::PhysicsWorld::Get().RemoveStagedCoral(spot.x, spot.y);
  }
  h.C().GetAutoChooser().Select(e.name);
  h.Step(5);
  ASSERT_EQ(h.C().GetAutoChooser().Selected(), e.name);
  h.Autonomous();
  // 15 s: the REEFSCAPE auto period.
  std::string last;
  for (int i = 0; i < 750; i++) {
    h.Step();
    Trace(h, (i + 1) * 0.02, last);
  }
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
    std::printf("%s (%s): %d points, max tilt %.2f deg, max reach %.1f in%s\n", e.name,
                red ? "red" : "blue", m.points, m.maxTiltDeg, m.maxReachM / 0.0254, events.c_str());
  }
  EXPECT_GE(m.points, e.minPoints) << events;
  EXPECT_EQ(m.coralScored[3], e.coralL4) << events;
  EXPECT_EQ(m.algaeNet, e.algaeNet) << events;
  EXPECT_EQ(m.wallHits, 0) << events;
  EXPECT_EQ(m.reefHits, 0) << events;
  EXPECT_EQ(m.obstacleHits, 0) << events;
  EXPECT_EQ(m.armHits, 0) << events;
  EXPECT_EQ(m.armReefHits, 0) << events;
  // Nor into the coral stations, the barge or the walls (driving in to load included).
  EXPECT_EQ(m.armFieldHits, 0) << events;
  EXPECT_EQ(m.algaeKnockedOff, e.knocksReefAlgae) << events;
  // Nothing pushed into a reef algae, and no coral let go at a branch an algae still sat on.
  EXPECT_EQ(m.algaePressed, 0) << events;
  EXPECT_EQ(m.coralBlockedByAlgae, 0) << events;
  EXPECT_LE(m.maxReachM,
            e.groundPickup ? kGroundPickupReachM : arm::kMaxReachM + arm::kReachToleranceM)
      << e.name << " reached " << m.maxReachM / 0.0254 << " in beyond the frame";
  if (e.endsHoldingCoral) {
    EXPECT_TRUE(sim::PhysicsWorld::Get().HoldsCoral()) << events;
  }
  EXPECT_FALSE(m.tippedOver) << events;
  EXPECT_LT(m.maxTiltDeg, 2.0) << events;
  EXPECT_FALSE(m.brownedOut);
  // Drive and arm together sag the battery (accepted: the motors draw what they draw). The line
  // the team accepts is 6.5 V, well above the roboRIO's brownout (4.75 V, Robot.cpp).
  EXPECT_GT(m.minBatteryVolts, 6.5);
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
    EXPECT_EQ(autos::UnboundReport(r, h.C().GetDrivetrain(), h.C().GetSuperstructure()), "")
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
        sim::Perturbation p = Perturbed(i);
        p.stationDelayScale = 0.8 + 0.1 * i;
        sim::PhysicsWorld::SetNextPerturbation(p);
        RobotHarness h{red, true};
        h.C().GetAutoChooser().Select(e.name);
        h.Step(5);
        h.Autonomous();
        double maxTilt = 0.0;
        double tiltAt = 0.0;
        for (int k = 1; k <= 750; ++k) {
          h.Step();
          const double tilt = sim::PhysicsWorld::Get().GetMetrics().maxTiltDeg;
          if (tilt > maxTilt) {
            maxTilt = tilt;
            tiltAt = k * 0.02;
          }
        }
        const bool done = h.C().IsAutoCompleted();
        h.Disable();
        h.Step(1);
        const auto m = sim::PhysicsWorld::Get().GetMetrics();
        const bool good = done && m.points >= e.minPoints && m.armHits == 0 && m.armReefHits == 0 &&
                          m.reefHits == 0 && m.maxTiltDeg < 2.0;
        ok += good;
        std::printf("%s %s run %d: %s, %d points, tilt %.2f at %.2f s\n", e.name,
                    red ? "red" : "blue", i, good ? "ok" : "FAIL", m.points, m.maxTiltDeg, tiltAt);
        if (!good) {
          for (const auto& score : m.scores) {
            std::printf("    %s\n", score.c_str());
          }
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

// The four-coral auto over perturbed runs (start pose, mass, carpet friction) on both alliances,
// under several camera noises (which numbers the simulated cameras add; the same on every
// platform): the staged-coral pickup on the move and the reef algae knock have to work every time,
// not only from the nominal start with one set of noise. AUTO_EVENTS=1 prints each run (pickup
// times, score, tilt) and what went wrong in any that fell short; AUTO_SEED and AUTO_PERTURB trace
// one of them (EveryAuto/AutoTest.ScoresCleanlyOnTheField/ABBA_4_Coral_*).
class AbbaUnderNoiseTest : public ::testing::TestWithParam<std::uint32_t> {};

TEST_P(AbbaUnderNoiseTest, FourCoralUnderPerturbations) {
  constexpr int kRuns = 6;
  int total = 0, allFour = 0;
  for (bool red : {false, true}) {
    for (int i = 0; i < kRuns; i++) {
      sim::Perturbation p = Perturbed(i);
      p.visionSeed = GetParam();
      sim::PhysicsWorld::SetNextPerturbation(p);
      RobotHarness h{red, true};
      h.C().GetAutoChooser().Select("ABBA 4 Coral");
      h.Step(5);
      h.Autonomous();
      double pickup[3] = {-1, -1, -1};
      double tiltAt = 0, tiltMax = 0;
      for (int k = 0; k < 750; k++) {
        h.Step();
        const int n = sim::PhysicsWorld::Get().GetMetrics().intaked;
        if (sim::PhysicsWorld::Get().GetMetrics().maxTiltDeg > tiltMax) {
          tiltMax = sim::PhysicsWorld::Get().GetMetrics().maxTiltDeg;
          tiltAt = (k + 1) * 0.02;
        }
        if (n >= 1 && n <= 3 && pickup[n - 1] < 0) {
          pickup[n - 1] = (k + 1) * 0.02;
        }
      }
      h.Disable();
      h.Step(1);
      const auto m = sim::PhysicsWorld::Get().GetMetrics();
      const int coral = m.coralScored[1] + m.coralScored[2] + m.coralScored[3];
      const std::string run = std::string{red ? "red " : "blue "} + std::to_string(i) +
                              " (AUTO_SEED=" + std::to_string(GetParam()) + ")";
      total++;
      allFour += coral >= 4;
      if (std::getenv("AUTO_EVENTS")) {
        std::printf(
            "run %s: pickups %.2f %.2f %.2f  coral %d  points %d  tilt %.1f at %.2f s  reach "
            "%.1f in  battery %.2f V\n",
            run.c_str(), pickup[0], pickup[1], pickup[2], coral, m.points, m.maxTiltDeg, tiltAt,
            m.maxReachM / 0.0254, m.minBatteryVolts);
        for (std::size_t k = 0; coral < 4 && k < m.hits.size() && k < 8; k++) {
          std::printf("    %s\n", m.hits[k].c_str());
        }
      }
      EXPECT_EQ(m.intaked, 3) << run << ": a staged coral was not taken";
      EXPECT_GE(coral, 3) << run;
      EXPECT_EQ(m.wallHits + m.reefHits + m.obstacleHits + m.armHits + m.armReefHits, 0) << run;
      EXPECT_LT(m.maxTiltDeg, 2.0) << run;
      EXPECT_EQ(m.algaePressed + m.coralBlockedByAlgae, 0) << run;
      EXPECT_LE(m.maxReachM, kGroundPickupReachM) << run;
    }
  }
  sim::PhysicsWorld::SetNextPerturbation({});
  // (A run may place its fourth coral just after the 15 s; most have to make it.)
  EXPECT_GE(allFour, total - 2) << allFour << " of " << total << " runs scored all four in auto";
}

// The noise every other test runs with, and four more.
INSTANTIATE_TEST_SUITE_P(EveryNoise, AbbaUnderNoiseTest,
                         ::testing::Values(VisionIOSim::kDefaultNoiseSeed, 1u, 2u, 3u, 4u),
                         [](const ::testing::TestParamInfo<std::uint32_t>& info) {
                           return "Seed" + std::to_string(info.param);
                         });

// A staged coral that is not there (another robot took it, or it fell): the auto notices at
// once, goes on to the next one and scores what it has, without touching anything.
TEST(AbbaTest, CarriesOnWhenAStagedCoralIsMissing) {
  for (bool red : {false, true}) {
    for (std::size_t gone = 0; gone < field_constants::staged::kY.size(); gone++) {
      RobotHarness h{red, true};
      const auto spot =
          autos::Resolve({field_constants::staged::kX, field_constants::staged::kY[gone], 0}, red);
      sim::PhysicsWorld::Get().RemoveStagedCoral(spot.x, spot.y);
      h.C().GetAutoChooser().Select("ABBA 4 Coral");
      h.Step(5);
      h.Autonomous();
      h.Step(750);
      h.Disable();
      h.Step(1);
      const auto m = sim::PhysicsWorld::Get().GetMetrics();
      const std::string run =
          std::string{red ? "red" : "blue"} + ", staged coral " + std::to_string(gone) + " missing";
      // The preload and at least one of the two that are there.
      EXPECT_GE(m.coralScored[1] + m.coralScored[2] + m.coralScored[3], 2) << run;
      EXPECT_EQ(m.algaePressed + m.coralBlockedByAlgae, 0) << run;
      EXPECT_LE(m.maxReachM, kGroundPickupReachM) << run;
      EXPECT_EQ(m.wallHits + m.reefHits + m.obstacleHits + m.armHits + m.armReefHits, 0) << run;
      EXPECT_LT(m.maxTiltDeg, 2.0) << run;
      EXPECT_FALSE(m.tippedOver) << run;
    }
  }
}

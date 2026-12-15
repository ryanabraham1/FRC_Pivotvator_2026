// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// No goal change sweeps the arm into the reef. From every pose the robot takes at the reef (each
// coral level on both sides, each face's algae), at every face on both alliances, the driver asking
// for any other goal (or the robot going home by itself once it has the algae) never puts the arm
// into the reef while the robot sits where it is: the physics sim's mechanism-vs-field contact
// (Metrics::armReefHits, "arm blocked by reef") stays at zero. The arm may wait (until the robot
// backs off) or take another way; it must not touch.

#include <cmath>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "FieldConstants.h"
#include "RobotHarness.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"

namespace sp = arm_setpoints;
namespace fc = field_constants;
using XSim = frc::sim::XboxControllerSim;

namespace {
using Button = void (*)(XSim&, bool);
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
void HoldLeftTrigger(XSim& c, bool v) { c.SetLeftTriggerAxis(v ? 1.0 : 0.0); }
void HoldLeftBumper(XSim& c, bool v) { c.SetLeftBumperButton(v); }

/** A goal the driver asks for: one tap, or (the intakes) held until the case ends. */
struct Ask {
  const char* name;
  Button button;
  bool held = false;
};
// Holding a coral: every goal the driver's buttons give.
const std::vector<Ask> kCoralAsks = {{"STOW", &PressBack},
                                     {"L1", &PressA},
                                     {"L2", &PressB},
                                     {"L3", &PressX},
                                     {"L4", &PressY},
                                     {"ALGAE_LOW", &PovDown},
                                     {"ALGAE_HIGH", &PovUp},
                                     {"ALGAE_GROUND", &PovLeft},
                                     {"STATION", &HoldLeftTrigger, true},
                                     {"GROUND", &HoldLeftBumper, true}};
// Just took the face's algae: home by itself, or what the driver asks for next.
const std::vector<Ask> kAlgaeAsks = {
    {"HOME", nullptr}, {"STOW", &PressBack}, {"PROCESSOR", &PovRight}, {"BARGE", &PressLeftStick}};

/** A coral scoring pose the robot takes at the reef. */
struct Start {
  const char* name;
  const sp::Setpoint* setpoint;
  Button button;
  bool back = false;
};
const std::vector<Start> kCoralStarts = {
    {"L1", &sp::kL1, &PressA},           {"L2", &sp::kL2, &PressB},
    {"L3", &sp::kL3, &PressX},           {"L4", &sp::kL4, &PressY},
    {"L2", &sp::kL2Back, &PressB, true}, {"L3", &sp::kL3Back, &PressX, true},
    {"L4", &sp::kL4Back, &PressY, true},
};

/** A field robot that is moved (teleported) from case to case. */
struct Robot {
  explicit Robot(bool red) : red{red}, h{red, true} {
    h.C().GetDrivetrain().ResetPose(Open());
    h.Teleop();
    h.Step(10);
  }
  Superstructure& ss() { return h.C().GetSuperstructure(); }
  const sim::Metrics& metrics() { return sim::PhysicsWorld::Get().GetMetrics(); }
  /** Away from the reef, the barge and the walls. */
  frc::Pose2d Open() const {
    const frc::Pose2d blue{6.5_m, 1.2_m, frc::Rotation2d{}};
    return red ? frc::Pose2d{units::meter_t{fc::kFieldLength} - blue.X(),
                             units::meter_t{fc::kFieldWidth} - blue.Y(), frc::Rotation2d{180_deg}}
               : blue;
  }
  void Teleport(const frc::Pose2d& pose) {
    h.C().GetDrivetrain().ResetPose(pose);
    h.Step(3);
  }
  void Tap(Button b) { h.Tap(b); }
  bool StepUntilAtGoal(double seconds) {
    return h.StepUntil([&] { return ss().AtGoal(); }, static_cast<int>(seconds / 0.02));
  }
  /**
   * Steps until the arm has stopped (at its goal, or held where it is), at most {@code seconds}.
   */
  void StepUntilSettled(double seconds) {
    arm::ArmState last = ss().Measured();
    int still = 0;
    for (int i = 0; i < static_cast<int>(seconds / 0.02) && still < 20; i++) {
      h.Step();
      const arm::ArmState now = ss().Measured();
      const bool moved = std::abs(now.pivot - last.pivot) > 0.1 * arm::kDeg ||
                         std::abs(now.extension - last.extension) > 0.001 ||
                         std::abs(now.wrist - last.wrist) > 0.2 * arm::kDeg;
      still = moved ? 0 : still + 1;
      last = now;
    }
  }
  /** Out in the open, stowed, holding one coral and no algae. */
  void Reset() {
    Teleport(Open());
    if (ss().HasAlgae()) {
      h.Driver().SetRightStickButton(true);  // eject
      h.Step(40);
      h.Driver().SetRightStickButton(false);
    }
    Tap(&PressBack);
    StepUntilAtGoal(3.0);
    if (!sim::PhysicsWorld::Get().HoldsCoral()) {
      sim::PhysicsWorld::Get().PreloadCoral();
    }
    h.Step(10);
  }
  /** The first "arm blocked by reef" message after {@code from}, or "" if none. */
  std::string ReefHitSince(int from) {
    if (metrics().armReefHits <= from) {
      return {};
    }
    for (auto it = metrics().hits.rbegin(); it != metrics().hits.rend(); ++it) {
      if (it->find("arm blocked by reef") != std::string::npos) {
        return *it;
      }
    }
    return "armReefHits went up";
  }

  bool red;
  RobotHarness h;
};

frc::Pose2d BackedOut(const frc::Pose2d& at, bool back) {
  return at.TransformBy(
      frc::Transform2d{units::meter_t{back ? 0.6 : -0.6}, 0_m, frc::Rotation2d{}});
}

std::string Name(bool red, int face) {
  return std::string{red ? "red" : "blue"} + " face " + fc::reef::kFaceNames[face];
}

class ReefGoalChangeFromCoral : public ::testing::TestWithParam<std::tuple<bool, int>> {};

// Lined up on a branch with the arm at a level (as the align leaves it), the driver asks for
// another goal.
TEST_P(ReefGoalChangeFromCoral, NoGoalChangeSweepsTheArmIntoTheReef) {
  const auto [red, face] = GetParam();
  Robot r{red};
  std::ostringstream failures;
  int ran = 0;
  for (const Start& start : kCoralStarts) {
    const frc::Pose2d at =
        scoring_targets::BranchPose(face, true, start.setpoint->standoffM, red, start.back);
    for (const Ask& ask : kCoralAsks) {
      if (std::string{ask.name} == start.name) {
        continue;  // the goal it is at (over either side)
      }
      const std::string what =
          Name(red, face) + ": " + std::string{start.setpoint->name} + " -> " + ask.name;
      r.Reset();
      // The arm set short of the reef, then the robot in (as a driver, or the align, does it).
      r.Teleport(BackedOut(at, start.back));
      r.Tap(start.button);
      if (!r.StepUntilAtGoal(3.5) || r.ss().CurrentSetpoint().name != start.setpoint->name) {
        // (An algae resting on that level's branches: the arm does not go there at all.)
        continue;
      }
      const int before = r.metrics().armReefHits;
      r.Teleport(at);
      r.h.Step(5);
      const int hits = r.metrics().armReefHits;
      if (hits != before) {
        failures << what << ": the start pose itself touches the reef\n";
        continue;
      }
      ask.button(r.h.Driver(), true);
      r.h.Step();
      if (!ask.held) {
        ask.button(r.h.Driver(), false);
      }
      r.StepUntilSettled(3.0);
      ran++;
      if (const std::string hit = r.ReefHitSince(hits); !hit.empty()) {
        failures << what << ": " << hit << "\n";
      }
      r.Teleport(BackedOut(at, start.back));
      ask.button(r.h.Driver(), false);
      r.h.Step();
    }
  }
  EXPECT_GT(ran, 30) << Name(red, face);
  EXPECT_EQ(failures.str(), "");
}

INSTANTIATE_TEST_SUITE_P(EveryFace, ReefGoalChangeFromCoral,
                         ::testing::Combine(::testing::Bool(),
                                            ::testing::Range(0, fc::reef::kFaces)),
                         [](const auto& info) {
                           return std::string{std::get<0>(info.param) ? "Red" : "Blue"} +
                                  fc::reef::kFaceNames[std::get<1>(info.param)];
                         });

// The other way round: holding the coral to score, the arm set at its level, the robot may drive
// in to where that level scores. (The coral goes onto the branch there: the drive's keep-out must
// not stop the robot short of it, or the coral misses or lands a level lower.)
TEST(ReefScoringApproach, TheDriveLetsTheRobotInToEveryScoringPose) {
  std::ostringstream failures;
  int ran = 0;
  for (bool red : {false, true}) {
    Robot r{red};
    for (int face : {0, 3}) {
      for (const Start& start : kCoralStarts) {
        const frc::Pose2d at =
            scoring_targets::BranchPose(face, true, start.setpoint->standoffM, red, start.back);
        r.Reset();
        r.Teleport(BackedOut(at, start.back));
        r.Tap(start.button);
        if (!r.StepUntilAtGoal(3.5) || r.ss().CurrentSetpoint().name != start.setpoint->name) {
          continue;  // (an algae on that level's branches: the arm does not go there)
        }
        r.h.Step(5);
        ran++;
        const double scoreGap = scoring_targets::ReefBumperGap(at, red);
        const auto free = r.ss().ReefFreeGap();
        if (free.lo > scoreGap) {
          failures << Name(red, face) << " " << start.setpoint->name << ": the drive stops at "
                   << free.lo << " m, scoring is at " << scoreGap << " m\n";
        }
      }
    }
  }
  EXPECT_GT(ran, 20);
  EXPECT_EQ(failures.str(), "");
}

class ReefGoalChangeFromAlgae : public ::testing::TestWithParam<std::tuple<bool, int>> {};

// Each face's algae taken the way a driver takes it (the right bumper drives the wheels onto the
// ball), then the next goal: home by itself, or the driver's. (A face's algae can be taken once,
// so each next goal gets its own robot, going round all six faces.)
TEST_P(ReefGoalChangeFromAlgae, NoGoalChangeSweepsTheArmIntoTheReef) {
  const auto [red, askIndex] = GetParam();
  const Ask& ask = kAlgaeAsks[askIndex];
  Robot r{red};
  std::ostringstream failures;
  int ran = 0;
  for (int face = 0; face < fc::reef::kFaces; face++) {
    const bool high = fc::reef::kHighAlgae[face];
    const sp::Setpoint& setpoint = high ? sp::kAlgaeHigh : sp::kAlgaeLow;
    const frc::Pose2d at = scoring_targets::FacePose(face, setpoint.standoffM, red);
    const std::string what =
        Name(red, face) + ": " + std::string{setpoint.name} + " -> " + ask.name;
    r.Reset();
    r.Teleport(BackedOut(at, false));
    r.Tap(high ? &PovUp : &PovDown);
    if (!r.StepUntilAtGoal(3.5)) {
      failures << what << ": never reached the algae pose\n";
      continue;
    }
    r.Teleport(at);
    const int hits = r.metrics().armReefHits;
    r.h.Driver().SetRightBumperButton(true);
    const bool took = r.h.StepUntil([&] { return r.ss().HasAlgae(); }, 100);
    r.h.Driver().SetRightBumperButton(false);
    if (!took) {
      failures << what << ": never took the algae\n";
      continue;
    }
    if (ask.button != nullptr) {
      r.Tap(ask.button);
    }
    r.StepUntilSettled(3.0);
    ran++;
    if (const std::string hit = r.ReefHitSince(hits); !hit.empty()) {
      failures << what << ": " << hit << "\n";
    }
  }
  EXPECT_EQ(ran, fc::reef::kFaces) << failures.str();
  EXPECT_EQ(failures.str(), "");
}

INSTANTIATE_TEST_SUITE_P(
    EveryFace, ReefGoalChangeFromAlgae,
    ::testing::Combine(::testing::Bool(), ::testing::Range(0, static_cast<int>(kAlgaeAsks.size()))),
    [](const auto& info) {
      return std::string{std::get<0>(info.param) ? "Red" : "Blue"} + "Then" +
             kAlgaeAsks[std::get<1>(info.param)].name;
    });

}  // namespace

// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// No goal change sweeps the arm into the reef: from every pose the robot takes at the reef
// (each level on both sides, each reef algae), at every face on both alliances, the driver asking
// for any other goal (or the robot going home by itself once it has the algae) never puts the arm
// into the reef while the robot sits where it is (the physics sim's mechanism-vs-field contact:
// armReefHits, "arm blocked by reef").

#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include <frc/Timer.h>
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

/** A goal the driver asks for with one tap. */
struct Ask {
  const char* name;
  Button button;
};
const std::vector<Ask> kCoralGoals = {{"STOW", &PressBack},   {"L1", &PressA},
                                      {"L2", &PressB},        {"L3", &PressX},
                                      {"L4", &PressY},        {"ALGAE_LOW", &PovDown},
                                      {"ALGAE_HIGH", &PovUp}, {"ALGAE_GROUND", &PovLeft}};
// Holding an algae: only these take it (the rest are refused with an algae in the rollers).
const std::vector<Ask> kAlgaeGoals = {{"(home by itself)", nullptr},
                                      {"STOW", &PressBack},
                                      {"PROCESSOR", &PovRight},
                                      {"BARGE", &PressLeftStick}};

/** A pose the robot takes at the reef. */
struct Start {
  const char* name;
  const sp::Setpoint* setpoint;
  Button button;
  bool back = false;
  bool algae = false;
};
const std::vector<Start> kStarts = {
    {"L1", &sp::kL1, &PressA},
    {"L2", &sp::kL2, &PressB},
    {"L3", &sp::kL3, &PressX},
    {"L4", &sp::kL4, &PressY},
    {"L2_BACK", &sp::kL2Back, &PressB, true},
    {"L3_BACK", &sp::kL3Back, &PressX, true},
    {"L4_BACK", &sp::kL4Back, &PressY, true},
    {"ALGAE", nullptr, nullptr, false, true},  // the face's own algae, low or high
};

/**
 * One field robot set at {@code start} at {@code face} (the arm set 0.6 m out, then in, as the
 * align does), then asked for {@code ask}; the robot sits still for 2.5 s. Returns what went wrong
 * (empty if nothing).
 */
std::string RunCase(bool red, int face, const Start& start, const Ask& ask) {
  const bool high = fc::reef::kHighAlgae[face];
  const sp::Setpoint& setpoint =
      start.algae ? (high ? sp::kAlgaeHigh : sp::kAlgaeLow) : *start.setpoint;
  const Button startButton = start.algae ? (high ? &PovUp : &PovDown) : start.button;
  const frc::Pose2d at =
      start.algae ? scoring_targets::FacePose(face, setpoint.standoffM, red)
                  : scoring_targets::BranchPose(face, true, setpoint.standoffM, red, start.back);
  const frc::Pose2d out = at.TransformBy(
      frc::Transform2d{units::meter_t{start.back ? 0.6 : -0.6}, 0_m, frc::Rotation2d{}});

  RobotHarness h{red, true};
  auto& drive = h.C().GetDrivetrain();
  auto& ss = h.C().GetSuperstructure();
  const auto& m = sim::PhysicsWorld::Get().GetMetrics();
  drive.ResetPose(out);
  h.Teleop();
  h.Step(10);
  h.Tap(startButton);
  if (!h.StepUntil([&] { return ss.AtGoal(); }, 175)) {
    return "never reached the start pose";
  }
  drive.ResetPose(at);
  h.Step(3);
  if (start.algae) {
    // The right bumper drives the wheels onto the ball (the last few cm), as in a match; the
    // robot then stays where it took it.
    h.Driver().SetRightBumperButton(true);
    const bool took = h.StepUntil([&] { return ss.HasAlgae(); }, 100);
    h.Driver().SetRightBumperButton(false);
    if (!took) {
      return "never took the algae";
    }
  } else {
    h.Step(10);
  }
  if (m.armReefHits != 0) {
    return "the start pose itself touches the reef";
  }
  if (ask.button != nullptr && !std::getenv("REEF_TRACE")) {
    h.Tap(ask.button);
  }
  if (std::getenv("REEF_TRACE")) {  // DEBUG-TEMP
    for (int i = 0; i < 125; i++) {
      if (ask.button != nullptr && i < 2) ask.button(h.Driver(), i == 0);
      h.Step();
      const auto a = ss.Measured();
      const auto pose = drive.State().Pose;
      std::printf("TRACE T=%.2f t=%.2f goal=%s phase=%s piv=%.1f ext=%.3f wr=%.1f gap=%.3f hits=%d\n",
                  frc::Timer::GetFPGATimestamp().value(), i * 0.02, std::string{ss.GoalName()}.c_str(), std::string{ss.ArmPhaseName()}.c_str(),
                  a.pivot / arm::kDeg, a.extension, a.wrist / arm::kDeg,
                  scoring_targets::ReefBumperGap(pose, red), m.armReefHits);
      if (!m.hits.empty() && i < 5) std::printf("TRACE   %s\n", m.hits.back().c_str());
    }
  } else {
    h.Step(125);
  }
  if (m.armReefHits == 0) {
    return {};
  }
  std::string why;
  for (const auto& hit : m.hits) {
    if (hit.find("arm blocked by reef") != std::string::npos) {
      why = hit;
      break;
    }
  }
  return why;
}
}  // namespace

TEST(ReefGoalChangeTest, NoGoalChangeSweepsTheArmIntoTheReef) {
  int ran = 0;
  std::ostringstream failures;
  for (bool red : {false, true}) {
    for (int face = 0; face < fc::reef::kFaces; face++) {
      for (const Start& start : kStarts) {
        for (const Ask& ask : start.algae ? kAlgaeGoals : kCoralGoals) {
          // (Asking for the goal it is at, over either side, changes nothing.)
          if (!start.algae && std::string{start.name}.rfind(ask.name, 0) == 0) {
            continue;
          }
          if (const char* only = std::getenv("REEF_CASE")) {  // DEBUG-TEMP
            char buf[64];
            std::snprintf(buf, sizeof buf, "%d,%d,%s,%s", red, face, start.name, ask.name);
            if (std::string{only} != buf) continue;
          }
          const std::string why = RunCase(red, face, start, ask);
          ran++;
          if (!why.empty()) {
            failures << (red ? "red" : "blue") << " face " << face << " from " << start.name
                     << " -> " << ask.name << ": " << why << "\n";
          }
        }
      }
    }
  }
  EXPECT_GT(ran, std::getenv("REEF_CASE") ? 0 : 600);
  EXPECT_EQ(failures.str(), "");
}

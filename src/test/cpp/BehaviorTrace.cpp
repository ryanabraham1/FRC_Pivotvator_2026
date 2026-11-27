// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The robot's behavior as a trace, for `tools/verify.sh --same-behavior`: every loop of every auto
// on both alliances and of a scripted teleop session (every button), one line each: the true pose,
// the true arm joints, the pose estimate, the three machines' states, the pieces held and the
// score. verify runs this on the base and on this branch and diffs the two traces; a refactor
// must leave them identical. Not a check by itself (disabled; verify runs it with
// BEHAVIOR_TRACE_OUT set).

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>

#include <gtest/gtest.h>

#include "FieldConstants.h"
#include "RobotHarness.h"
#include "commands/MayhemProject.h"
#include "mayhem/alliance.hpp"

namespace {
struct Trace {
  FILE* f = nullptr;
  Trace() {
    if (const char* p = std::getenv("BEHAVIOR_TRACE_OUT")) {
      f = std::fopen(p, "w");
    }
  }
  ~Trace() {
    if (f) {
      std::fclose(f);
    }
  }
  /** "<run> <loop> x y yaw | pivot extension wrist | estX estY | goal phase rollers coral algae
   * points" */
  void Row(RobotHarness& h, const std::string& tag, int loop) {
    if (!f) {
      return;
    }
    auto& w = sim::PhysicsWorld::Get();
    auto& ss = h.C().GetSuperstructure();
    const auto p = w.TruePose();
    const auto a = w.ArmTrue();
    const auto est = h.C().GetDrivetrain().State().Pose;
    std::fprintf(f, "%s %d %.9g %.9g %.9g | %.9g %.9g %.9g | %.9g %.9g | %s %s %s %d %d %d\n",
                 tag.c_str(), loop, p.X().value(), p.Y().value(), p.Rotation().Radians().value(),
                 a.pivot, a.extension, a.wrist, est.X().value(), est.Y().value(),
                 std::string{ss.GoalName()}.c_str(), std::string{ss.ArmPhaseName()}.c_str(),
                 std::string{ss.RollersName()}.c_str(), ss.HasCoral(), ss.HasAlgae(),
                 w.GetMetrics().points);
  }
};
Trace& T() {
  static Trace t;
  return t;
}
}  // namespace

TEST(BehaviorTrace, DISABLED_EveryAuto) {
  ASSERT_NE(std::getenv("BEHAVIOR_TRACE_OUT"), nullptr) << "run by tools/verify.sh --same-behavior";
  for (const auto& def : mayhem_generated::routines) {
    for (bool red : {false, true}) {
      RobotHarness h{red, true};
      h.C().GetAutoChooser().Select(std::string{def.name});
      h.Step(5);
      h.Autonomous();
      const std::string tag = std::string{def.name} + (red ? "/R" : "/B");
      for (int i = 0; i < 800; i++) {
        h.Step();
        T().Row(h, tag, i);
      }
    }
  }
}

TEST(BehaviorTrace, DISABLED_TeleopSession) {
  ASSERT_NE(std::getenv("BEHAVIOR_TRACE_OUT"), nullptr) << "run by tools/verify.sh --same-behavior";
  for (bool red : {false, true}) {
    RobotHarness h{red, true};
    // Center L4's start pose. (Mayhem's own API, not the robot's: verify runs this file on the
    // base too, so it uses only what both sides have.)
    const auto* def = mayhem::FindRoutine(mayhem_generated::routines, "Center L4");
    const auto p = mayhem::TransformPose(
        def->startPose, red ? mayhem::FieldTransform::Flip : mayhem::FieldTransform::None,
        field_constants::kFieldLength, field_constants::kFieldWidth);
    h.C().GetDrivetrain().ResetPose(
        frc::Pose2d{units::meter_t{p.x}, units::meter_t{p.y}, units::radian_t{p.heading}});
    h.Teleop();
    int loop = 0;
    const std::string tag = red ? "teleop/R" : "teleop/B";
    auto run = [&](int n) {
      for (int i = 0; i < n; i++) {
        h.Step();
        T().Row(h, tag, loop++);
      }
    };
    auto& d = h.Driver();
    run(10);
    d.SetYButton(true);
    run(1);
    d.SetYButton(false);
    d.SetRightBumperButton(true);
    run(150);
    d.SetRightTriggerAxis(1.0);
    run(40);
    d.SetRightTriggerAxis(0.0);
    d.SetRightBumperButton(false);
    d.SetLeftY(0.6);
    d.SetLeftX(-0.3);
    run(40);
    d.SetLeftY(0);
    d.SetLeftX(0);
    d.SetRightX(0.4);
    run(20);
    d.SetRightX(0);
    d.SetPOV(0);
    run(1);
    d.SetPOV(-1);
    d.SetRightBumperButton(true);
    run(200);
    d.SetRightBumperButton(false);
    d.SetPOV(90);
    run(1);
    d.SetPOV(-1);
    d.SetRightBumperButton(true);
    run(250);
    d.SetRightTriggerAxis(1.0);
    run(40);
    d.SetRightTriggerAxis(0.0);
    d.SetRightBumperButton(false);
    d.SetLeftTriggerAxis(1.0);
    d.SetRightBumperButton(true);
    run(350);
    d.SetLeftTriggerAxis(0.0);
    d.SetRightBumperButton(false);
    run(30);
    d.SetBButton(true);
    run(1);
    d.SetBButton(false);
    d.SetLeftY(-0.5);
    run(60);
    d.SetLeftY(0);
    d.SetRightBumperButton(true);
    run(150);
    d.SetRightTriggerAxis(1.0);
    run(40);
    d.SetRightTriggerAxis(0.0);
    d.SetRightBumperButton(false);
    d.SetPOV(270);
    run(1);
    d.SetPOV(-1);
    run(80);
    d.SetLeftStickButton(true);
    run(1);
    d.SetLeftStickButton(false);
    d.SetRightBumperButton(true);
    run(250);
    d.SetRightTriggerAxis(1.0);
    run(40);
    d.SetRightTriggerAxis(0.0);
    d.SetRightBumperButton(false);
    d.SetLeftBumperButton(true);
    run(80);
    d.SetLeftBumperButton(false);
    d.SetRightStickButton(true);
    run(30);
    d.SetRightStickButton(false);
    d.SetBackButton(true);
    run(1);
    d.SetBackButton(false);
    d.SetStartButton(true);
    run(1);
    d.SetStartButton(false);
    run(60);
  }
}

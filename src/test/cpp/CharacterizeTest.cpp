// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Arm characterization in the sim (not part of the normal test run):
//   frcUserProgramTest --gtest_also_run_disabled_tests --gtest_filter='*Characterize*'
// Sweeps each joint's Motion Magic cruise / acceleration over the worst-case moves (stow <-> L4
// over the back with a coral, the ground pose <-> L4 over the back) and prints, per setting: move
// time, overshoot, how long the motors sit at their current limit, battery sag and chassis tilt.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "RobotHarness.h"
#include "sim/PhysicsWorld.h"
#include "subsystems/arm/ArmSetpoints.h"

namespace {
namespace sp = arm_setpoints;
using sim::Mechanism;

struct Profile {
  double pivotCruise, pivotAccel, elevatorCruise, elevatorAccel, wristCruise, wristAccel;
  double swingStartExtension = 0.25, extendWithinDeg = 15.0;
};
struct Result {
  double seconds = 0;          // all moves
  double worstMove = 0;        // slowest single move
  double overshootDeg = 0;     // pivot / wrist past the goal (deg)
  double overshootM = 0;       // elevator past the goal (m)
  double saturated = 0;        // fraction of the time any joint is at its current limit
  double minVolts = 99, maxTilt = 0, minMargin = 1;
  int armHits = 0;
  double minClear = 1;
  bool ok = true;
};

Result RunProfile(const Profile& p) {
  RobotHarness h{false, false};
  auto& world = sim::PhysicsWorld::Get();
  world.SetMotionMagic(Mechanism::kPivot, p.pivotCruise, p.pivotAccel);
  world.SetMotionMagic(Mechanism::kElevator, p.elevatorCruise, p.elevatorAccel);
  world.SetMotionMagic(Mechanism::kWrist, p.wristCruise, p.wristAccel);
  // Facing the blue wall from mid-field, the reef behind: L4 goes over the back.
  h.C().GetDrivetrain().ResetPose(frc::Pose2d{2_m, 6.5_m, frc::Rotation2d{180_deg}});
  h.Teleop();
  h.Step(10);
  auto& ss = h.C().GetSuperstructure();
  ss.SetOverlap({p.swingStartExtension, p.extendWithinDeg});
  Result r;
  int samples = 0, saturatedSamples = 0;
  const auto move = [&](const char* goal, const sp::Setpoint& target) {
    ss.Request(goal);
    h.Step(2);
    int steps = 0;
    const double sign[3] = {0, 0, 0};
    (void)sign;
    const auto start = ss.Measured();
    const arm::ArmState to = target.State();
    while (!ss.AtGoal() && steps < 250) {
      h.Step();
      steps++;
      const auto now = ss.Measured();
      // Past the goal in the direction of travel.
      const auto past = [](double from, double goal, double x) {
        return goal >= from ? x - goal : goal - x;
      };
      r.overshootDeg = std::max(r.overshootDeg, past(start.pivot, to.pivot, now.pivot) / arm::kDeg);
      r.overshootDeg = std::max(r.overshootDeg, past(start.wrist, to.wrist, now.wrist) / arm::kDeg);
      r.overshootM = std::max(r.overshootM, past(start.extension, to.extension, now.extension));
      samples++;
      const double sat = std::max({world.StatorFraction(Mechanism::kPivot),
                                   world.StatorFraction(Mechanism::kElevator),
                                   world.StatorFraction(Mechanism::kWrist)});
      saturatedSamples += sat > 0.98;
      r.minVolts = std::min(r.minVolts, world.BatteryVolts());
      r.maxTilt = std::max(r.maxTilt, world.TiltDegrees());
      r.minMargin = std::min(r.minMargin, world.SupportMargin());
    }
    // Settle: the overshoot that shows after "at goal".
    for (int i = 0; i < 25; i++) {
      h.Step();
      const auto now = ss.Measured();
      const auto past = [](double from, double goal, double x) {
        return goal >= from ? x - goal : goal - x;
      };
      r.overshootDeg = std::max(r.overshootDeg, past(start.pivot, to.pivot, now.pivot) / arm::kDeg);
      r.overshootM = std::max(r.overshootM, past(start.extension, to.extension, now.extension));
      r.maxTilt = std::max(r.maxTilt, world.TiltDegrees());
      r.minMargin = std::min(r.minMargin, world.SupportMargin());
    }
    const double t = (steps + 2) * 0.02;
    r.ok &= steps < 250;
    r.seconds += t;
    r.worstMove = std::max(r.worstMove, t);
  };
  // With the preload: stow -> L4 back -> stow.
  move("L4", sp::kL4Back);
  move("STOW", sp::kStow);
  // Empty (eject it): stow -> ground -> L4 back -> ground.
  h.Driver().SetRightStickButton(true);
  h.Step(40);
  h.Driver().SetRightStickButton(false);
  h.Step(10);
  move("GROUND", sp::kGroundCoral);
  move("L4", sp::kL4Back);
  move("GROUND", sp::kGroundCoral);
  r.saturated = samples > 0 ? static_cast<double>(saturatedSamples) / samples : 0;
  r.armHits = world.GetMetrics().armHits;
  r.minClear = world.GetMetrics().minArmClearance;
  return r;
}

void Print(const char* label, const Profile& p, const Result& r) {
  std::printf(
      "CHAR %-9s piv %.2f/%.1f elev %.1f/%.0f wrist %.2f/%.0f | total %.2fs worst %.2fs | "
      "over %.2fdeg %.3fm | sat %.0f%% | V %.1f | tilt %.2fdeg margin %.3f | swing<%.2f ext<%.0fdeg "
      "clear %.3f hits %d %s\n",
      label, p.pivotCruise, p.pivotAccel, p.elevatorCruise, p.elevatorAccel, p.wristCruise,
      p.wristAccel, r.seconds, r.worstMove, r.overshootDeg, r.overshootM, r.saturated * 100,
      r.minVolts, r.maxTilt, r.minMargin, p.swingStartExtension, p.extendWithinDeg, r.minClear,
      r.armHits, r.ok ? "" : "TIMEOUT");
}
}  // namespace

TEST(Characterize, DISABLED_ArmProfiles) {
  const Profile base{0.60, 2.4, 3.8, 16, 1.6, 9};
  Print("baseline", base, RunProfile(base));
  const char* which = std::getenv("CHAR_JOINT");
  const std::string joint = which ? which : "all";
  if (joint == "all" || joint == "pivot") {
    for (double c : {0.6, 0.7, 0.8, 0.9}) {
      for (double a : {2.4, 3.5, 5.0, 7.0}) {
        Profile p = base;
        p.pivotCruise = c;
        p.pivotAccel = a;
        Print("pivot", p, RunProfile(p));
      }
    }
  }
  if (joint == "all" || joint == "elevator") {
    for (double c : {3.2, 3.6, 4.0, 4.3}) {
      for (double a : {11.0, 16.0, 22.0, 30.0}) {
        Profile p = base;
        p.elevatorCruise = c;
        p.elevatorAccel = a;
        Print("elevator", p, RunProfile(p));
      }
    }
  }
  if (joint == "all" || joint == "wrist") {
    for (double c : {1.4, 1.6, 1.8}) {
      for (double a : {7.0, 10.0, 14.0, 20.0}) {
        Profile p = base;
        p.wristCruise = c;
        p.wristAccel = a;
        Print("wrist", p, RunProfile(p));
      }
    }
  }
  if (joint == "overlap") {
    const Profile tuned{0.60, 2.4, 3.8, 25, 1.6, 9};
    for (double swing : {0.12, 0.25, 0.40, 0.60}) {
      for (double within : {6.0, 15.0, 25.0, 40.0}) {
        Profile p = tuned;
        p.swingStartExtension = swing;
        p.extendWithinDeg = within;
        Print("overlap", p, RunProfile(p));
      }
    }
  }
  if (joint == "compare") {
    Profile original{0.60, 2.4, 3.2, 11, 1.4, 7};
    original.swingStartExtension = 0.12;
    original.extendWithinDeg = 6.0;
    Print("original", original, RunProfile(original));
  }
  if (const char* custom = std::getenv("CHAR_PROFILE")) {
    Profile p{};
    if (std::sscanf(custom, "%lf,%lf,%lf,%lf,%lf,%lf", &p.pivotCruise, &p.pivotAccel,
                    &p.elevatorCruise, &p.elevatorAccel, &p.wristCruise, &p.wristAccel) == 6) {
      Print("custom", p, RunProfile(p));
    }
  }
}

#include "subsystems/AntiTip.h"

TEST(Characterize, DISABLED_TipMargins) {
  // Every pose: the robot's CoM, the room left for the zero-moment point, and the largest pivot
  // acceleration whose reaction uses at most half of it.
  for (const auto& s : {sp::kStow, sp::kStowAlgae, sp::kL1, sp::kL2, sp::kL3, sp::kL4, sp::kL2Back,
                        sp::kL3Back, sp::kL4Back, sp::kStation, sp::kGroundCoral, sp::kAlgaeLow,
                        sp::kAlgaeHigh, sp::kAlgaeGround, sp::kProcessor, sp::kBarge}) {
    for (bool coral : {false, true}) {
      const auto m = anti_tip::Compute(s.State(), arm::HeldPayload(coral, false));
      std::printf("TIP %-12s coral %d  M %.1f kg  com x %+.3f z %.3f  I %.2f  room fwd %.3f back %.3f"
                  "  pivot max %.2f rot/s^2  drive max fwd %.1f back %.1f m/s^2\n",
                  std::string{s.name}.c_str(), coral, m.massKg, m.comX, m.comZ, m.pivotInertia,
                  anti_tip::RoomForward(m), anti_tip::RoomBack(m),
                  anti_tip::MaxPivotAccel(m) / (2 * M_PI),
                  anti_tip::MaxDriveAccel(m, 1, 0, false, 0), anti_tip::MaxDriveAccel(m, -1, 0, false, 0));
    }
  }
}

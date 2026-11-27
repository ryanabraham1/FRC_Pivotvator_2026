// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Property-based driving: a seeded random driver mashes every control on the field, and the
// robot's safety promises are checked every loop. A failure prints the seed and the inputs, so
// the run can be replayed (FUZZ_SEED=<seed>) and turned into a plain regression test.
//
// Opt-in (it finds things the robot does not handle yet): tools/verify.sh --fuzz 200 runs it and
// sorts the findings into new and known (tools/check/fuzz-known.txt).

#include <cmath>
#include <cstdlib>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "TestUtil.h"
#include "subsystems/arm/ArmKinematics.h"

namespace {

int EnvInt(const char* name, int fallback) {
  const char* v = std::getenv(name);
  return v != nullptr && *v != '\0' ? std::atoi(v) : fallback;
}

using XSim = frc::sim::XboxControllerSim;

struct Control {
  const char* name;
  void (*set)(XSim&, bool);
};

const std::vector<Control>& Controls() {
  static const std::vector<Control> controls = {
      {"A (L1)", [](XSim& c, bool v) { c.SetAButton(v); }},
      {"B (L2)", [](XSim& c, bool v) { c.SetBButton(v); }},
      {"X (L3)", [](XSim& c, bool v) { c.SetXButton(v); }},
      {"Y (L4)", [](XSim& c, bool v) { c.SetYButton(v); }},
      {"Back (stow)", [](XSim& c, bool v) { c.SetBackButton(v); }},
      {"LT (station)", [](XSim& c, bool v) { c.SetLeftTriggerAxis(v ? 1.0 : 0.0); }},
      {"RT (score)", [](XSim& c, bool v) { c.SetRightTriggerAxis(v ? 1.0 : 0.0); }},
      {"LB (ground coral)", [](XSim& c, bool v) { c.SetLeftBumperButton(v); }},
      {"RB (align)", [](XSim& c, bool v) { c.SetRightBumperButton(v); }},
      {"LS click (barge)", [](XSim& c, bool v) { c.SetLeftStickButton(v); }},
      {"RS click (eject)", [](XSim& c, bool v) { c.SetRightStickButton(v); }},
      {"POV up (high algae)", [](XSim& c, bool v) { c.SetPOV(v ? 0 : -1); }},
      {"POV down (low algae)", [](XSim& c, bool v) { c.SetPOV(v ? 180 : -1); }},
      {"POV left (ground algae)", [](XSim& c, bool v) { c.SetPOV(v ? 270 : -1); }},
      {"POV right (processor)", [](XSim& c, bool v) { c.SetPOV(v ? 90 : -1); }},
  };
  return controls;
}

/** One random driver session; returns the property violations (empty when the robot held up). */
std::vector<std::string> DriveRandomly(unsigned seed, double seconds, std::string* inputs) {
  std::mt19937 rng{seed};
  std::uniform_real_distribution<double> unit{0.0, 1.0};
  std::uniform_real_distribution<double> stick{-1.0, 1.0};

  RobotHarness h{(seed % 2) == 1, true};
  h.C().GetDrivetrain().ResetPose(frc::Pose2d{units::meter_t{2.5 + 2.0 * unit(rng)},
                                              units::meter_t{1.5 + 5.0 * unit(rng)},
                                              frc::Rotation2d{units::degree_t{360.0 * unit(rng)}}});
  h.Teleop();
  h.Step(10);

  std::ostringstream log;
  std::vector<std::string> broken;
  const auto& m = sim::PhysicsWorld::Get().GetMetrics();
  const int loops = static_cast<int>(seconds / 0.02);
  int holdUntil = 0;
  const Control* held = nullptr;
  for (int i = 0; i < loops && broken.empty(); i++) {
    if (i >= holdUntil) {
      if (held != nullptr) {
        held->set(h.Driver(), false);
      }
      held = &Controls()[rng() % Controls().size()];
      const int hold = 5 + static_cast<int>(rng() % 100);  // 0.1 to 2 s
      const double lx = unit(rng) < 0.6 ? 0.5 * stick(rng) : 0.0;
      const double ly = unit(rng) < 0.6 ? 0.5 * stick(rng) : 0.0;
      const double rx = unit(rng) < 0.4 ? 0.5 * stick(rng) : 0.0;
      h.Driver().SetLeftX(lx);
      h.Driver().SetLeftY(ly);
      h.Driver().SetRightX(rx);
      held->set(h.Driver(), true);
      holdUntil = i + hold;
      log << "  t=" << i * 0.02 << " s: hold " << held->name << " " << hold * 0.02 << " s, sticks ("
          << lx << ", " << ly << ", " << rx << ")\n";
    }
    h.Step();

    const auto pose = sim::PhysicsWorld::Get().TruePose();
    const double t = i * 0.02;
    std::ostringstream at;
    at << " at t=" << t << " s";
    if (!std::isfinite(pose.X().value()) || !std::isfinite(pose.Y().value())) {
      broken.push_back("[pose-not-finite] the robot's pose is not finite" + at.str());
    }
    if (m.armHits > 0) {
      broken.push_back("[arm-hit] the end effector hit the carpet or the bumpers" + at.str() +
                       (m.hits.empty() ? "" : ": " + m.hits.back()));
    }
    if (m.tippedOver) {
      broken.push_back("[tipped] the robot tipped over" + at.str());
    }
    if (m.brownedOut) {
      broken.push_back("[brownout] the battery browned out" + at.str());
    }
    // Any goal may come after a ground pickup, so the bound is the ground sweep's (TestUtil.h).
    if (m.maxReachM > test_util::kGroundPickupReachM) {
      std::ostringstream s;
      s << "[reach] the end effector reached " << m.maxReachM / 0.0254
        << " in past the frame (limit " << test_util::kGroundPickupReachM / 0.0254
        << " in, the ground sweep)" << at.str();
      const auto& ss = h.C().GetSuperstructure();
      const auto a = ss.Measured();
      s << " (goal " << ss.GoalName() << ", " << ss.ArmPhaseName() << "; pivot "
        << a.pivot / arm::kDeg << " deg, extension " << a.extension << " m, wrist "
        << a.wrist / arm::kDeg << " deg)";
      broken.push_back(s.str());
    }
  }
  *inputs = log.str();
  return broken;
}

}  // namespace

TEST(FuzzTest, DISABLED_RandomDriverNeverBreaksTheRobotsSafetyPromises) {
  const int seeds = EnvInt("FUZZ_SEEDS", 3);
  const double seconds = EnvInt("FUZZ_SECONDS", 20);
  const int only = EnvInt("FUZZ_SEED", -1);
  for (int s = 0; s < seeds; s++) {
    const unsigned seed = only >= 0 ? static_cast<unsigned>(only) : 1000u + s;
    std::string inputs;
    const auto broken = DriveRandomly(seed, seconds, &inputs);
    if (!broken.empty()) {
      ADD_FAILURE()
          << "Seed " << seed << ": " << broken.front() << "\nReplay: FUZZ_SEED=" << seed
          << " FUZZ_SECONDS=" << seconds
          << " frcUserProgramTest --gtest_also_run_disabled_tests --gtest_filter='FuzzTest.*'"
          << "\nThen copy the inputs that matter into a named test.\nInputs:\n"
          << inputs;
    }
    if (only >= 0) {
      break;
    }
  }
}

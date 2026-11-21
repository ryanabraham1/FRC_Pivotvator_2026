// Diagnostic runs (printed traces) used while tuning; not part of the regression gate.
#include <cstdio>
#include <cstdlib>

#include <gtest/gtest.h>

#include "RobotHarness.h"
#include "subsystems/ScoringTargets.h"

namespace {
void Trace(RobotHarness& h, double seconds, const char* label) {
  auto& ss = h.C().GetSuperstructure();
  for (int i = 0; i < static_cast<int>(seconds / 0.02); i++) {
    h.Step();
    if (i % 5 == 0) {
      const auto m = ss.Measured();
      const auto g = ss.CurrentSetpoint();
      const auto& w = sim::PhysicsWorld::Get();
      std::printf(
          "%s t=%5.2f goal=%-16s phase=%-10s rollers=%-14s piv=%6.1f/%6.1f ext=%5.3f/%5.3f "
          "wr=%7.1f/%7.1f coral=%d/%d algae=%d/%d pts=%d V=%.1f\n",
          label, i * 0.02, std::string{ss.GoalName()}.c_str(),
          std::string{ss.ArmPhaseName()}.c_str(), std::string{ss.RollersName()}.c_str(),
          m.pivot / arm::kDeg, g.pivotDeg, m.extension, g.extensionM, m.wrist / arm::kDeg,
          g.wristDeg, ss.HasCoral(), w.HoldsCoral(), ss.HasAlgae(), w.HoldsAlgae(),
          w.GetMetrics().points, w.BatteryVolts());
    }
  }
}
}  // namespace

TEST(Tuning, ScoreEachLevel) {
  if (!std::getenv("TUNE"))
    GTEST_SKIP();
  for (int level = 1; level <= 4; level++) {
    RobotHarness h{false, true};
    const auto& sp = level == 1   ? arm_setpoints::kL1
                     : level == 2 ? arm_setpoints::kL2
                     : level == 3 ? arm_setpoints::kL3
                                  : arm_setpoints::kL4;
    const auto pose = scoring_targets::BranchPose(3, true, sp.standoffM, false);
    h.C().GetDrivetrain().ResetPose(pose);
    h.Teleop();
    h.Step(5);
    auto press = [&](auto fn) {
      fn(h.Driver(), true);
      h.Step();
      fn(h.Driver(), false);
    };
    if (level == 1)
      press([](auto& d, bool v) { d.SetAButton(v); });
    if (level == 2)
      press([](auto& d, bool v) { d.SetBButton(v); });
    if (level == 3)
      press([](auto& d, bool v) { d.SetXButton(v); });
    if (level == 4)
      press([](auto& d, bool v) { d.SetYButton(v); });
    char label[8];
    std::snprintf(label, sizeof label, "L%d", level);
    Trace(h, 2.0, label);
    h.Driver().SetRightTriggerAxis(1.0);
    Trace(h, 0.8, label);
    h.Driver().SetRightTriggerAxis(0.0);
    Trace(h, 1.5, label);
    for (const auto& s : sim::PhysicsWorld::Get().GetMetrics().scores)
      std::printf("  SCORE %s\n", s.c_str());
    for (const auto& s : sim::PhysicsWorld::Get().GetMetrics().hits)
      std::printf("  HIT %s\n", s.c_str());
  }
}

TEST(Tuning, ElevatorTrace) {
  if (!std::getenv("TUNE"))
    GTEST_SKIP();
  RobotHarness h{false, true};
  h.Teleop();
  h.Step(5);
  h.Driver().SetYButton(true);
  h.Step();
  h.Driver().SetYButton(false);
  for (int i = 0; i < 150; i++) {
    h.Step();
    const auto& in = h.C().GetElevator().Inputs();
    const auto& p = h.C().GetPivot().Inputs();
    if (i % 4 == 0)
      std::printf(
          "t=%.2f phase=%s ext=%.3f v=%.2f prof=%.3f V=%.2f I=%.0f | piv=%.3f pv=%.3f pprof=%.3f "
          "pV=%.2f pI=%.0f\n",
          i * 0.02, std::string{h.C().GetSuperstructure().ArmPhaseName()}.c_str(), in.position,
          in.velocity, in.profilePosition, in.leaderVoltage, in.statorCurrent, p.position,
          p.velocity, p.profilePosition, p.leaderVoltage, p.statorCurrent);
  }
}

#include "mayhem/sim/mechanisms.hpp"
#include "mayhem/sim/talonfx.hpp"
TEST(Tuning, FollowerSign) {
  using namespace mayhem::sim;
  for (bool opposed : {false, true}) {
    TalonFxConfig cfg;
    TalonFx leader{DcMotor::KrakenX60(), DcMotor::KrakenX60Foc(), cfg},
        follower{DcMotor::KrakenX60(), DcMotor::KrakenX60Foc(), cfg};
    follower.SetLeader(&leader);
    leader.SetControl(VoltageOut{6.0, false});
    follower.SetControl(Follower{1, opposed});
    Roller r{0.001, 1, 0};
    for (int i = 0; i < 2000; i++) {
      double t = leader.Step(0.001, 12, r.RotorPosition(), r.RotorVelocity());
      t += follower.Step(0.001, 12, r.RotorPosition(), r.RotorVelocity());
      r.Step(0.001, t, leader.RotorDamping() + follower.RotorDamping());
    }
    std::printf("opposed=%d speed=%.1f rps leaderI=%.1f followerI=%.1f followerV=%.2f\n", opposed,
                r.RotorVelocity(), leader.StatorCurrent(), follower.StatorCurrent(),
                follower.MotorVoltage());
  }
}

TEST(Tuning, Cycles) {
  if (!std::getenv("TUNE"))
    GTEST_SKIP();
  RobotHarness h{false, true};
  auto& d = h.Driver();
  auto tap = [&](auto fn) {
    fn(d, true);
    h.Step();
    fn(d, false);
    h.Step();
  };
  auto& ss = h.C().GetSuperstructure();
  // Score the preload first so the end effector is empty.
  h.C().GetDrivetrain().ResetPose(scoring_targets::BranchPose(3, true, 0, false));
  h.Teleop();
  h.Step(5);
  tap([](auto& c, bool v) { c.SetYButton(v); });
  h.Step(60);
  d.SetRightTriggerAxis(1);
  h.Step(20);
  d.SetRightTriggerAxis(0);
  h.Step(40);
  // Station.
  h.C().GetDrivetrain().ResetPose(
      scoring_targets::StationPose(true, arm_setpoints::kStation.standoffM, false));
  h.Step(5);
  d.SetLeftTriggerAxis(1);
  Trace(h, 2.0, "STATION");
  d.SetLeftTriggerAxis(0);
  h.Step(30);
  std::printf("after station: hasCoral=%d sim=%d goal=%s\n", ss.HasCoral(),
              sim::PhysicsWorld::Get().HoldsCoral(), std::string{ss.GoalName()}.c_str());
  // Score it on L3, then ground coral.
  h.C().GetDrivetrain().ResetPose(scoring_targets::BranchPose(3, false, 0, false));
  h.Step(5);
  tap([](auto& c, bool v) { c.SetXButton(v); });
  h.Step(70);
  d.SetRightTriggerAxis(1);
  h.Step(20);
  d.SetRightTriggerAxis(0);
  h.Step(40);
  sim::PhysicsWorld::Get().PlaceCoral(3.0, 6.5);
  h.C().GetDrivetrain().ResetPose(frc::Pose2d{2.15_m, 6.5_m, frc::Rotation2d{}});
  h.Step(5);
  d.SetLeftBumperButton(true);
  Trace(h, 1.5, "GROUND");
  d.SetLeftBumperButton(false);
  h.Step(30);
  std::printf("after ground: hasCoral=%d sim=%d goal=%s\n", ss.HasCoral(),
              sim::PhysicsWorld::Get().HoldsCoral(), std::string{ss.GoalName()}.c_str());
  tap([](auto& c, bool v) { c.SetRightStickButton(v); });  // (tap) eject it
  d.SetRightStickButton(true);
  h.Step(30);
  d.SetRightStickButton(false);
  h.Step(10);
  // Low algae at GH, then processor.
  h.C().GetDrivetrain().ResetPose(
      scoring_targets::FacePose(3, arm_setpoints::kAlgaeLow.standoffM, false));
  h.Step(5);
  tap([](auto& c, bool v) { c.SetPOV(v ? 180 : -1); });
  Trace(h, 1.5, "ALGAE_LOW");
  h.C().GetDrivetrain().ResetPose(
      scoring_targets::ProcessorPose(arm_setpoints::kProcessor.standoffM, false));
  h.Step(5);
  tap([](auto& c, bool v) { c.SetPOV(v ? 90 : -1); });
  Trace(h, 1.0, "PROC");
  d.SetRightTriggerAxis(1);
  Trace(h, 0.8, "PROC");
  d.SetRightTriggerAxis(0);
  h.Step(60);
  // High algae at IJ, then barge.
  h.C().GetDrivetrain().ResetPose(
      scoring_targets::FacePose(4, arm_setpoints::kAlgaeHigh.standoffM, false));
  h.Step(5);
  tap([](auto& c, bool v) { c.SetPOV(v ? 0 : -1); });
  Trace(h, 1.5, "ALGAE_HIGH");
  h.C().GetDrivetrain().ResetPose(
      scoring_targets::BargePose(frc::Pose2d{8_m, 6_m, frc::Rotation2d{}}, false));
  h.Step(5);
  tap([](auto& c, bool v) { c.SetLeftStickButton(v); });
  Trace(h, 1.5, "BARGE");
  d.SetRightTriggerAxis(1);
  for (int i = 0; i < 60; i++) {
    h.Step();
    for (const auto& b : sim::PhysicsWorld::Get().GetAlgaeBallsForTest())
      std::printf("FLY t=%.2f (%.2f, %.2f, %.2f) v=(%.2f, %.2f)\n", i * 0.02, b[0], b[1], b[2],
                  b[3], b[5]);
  }
  d.SetRightTriggerAxis(0);
  h.Step(100);
  for (const auto& s : sim::PhysicsWorld::Get().GetMetrics().scores)
    std::printf("  SCORE %s\n", s.c_str());
  for (const auto& s : sim::PhysicsWorld::Get().GetMetrics().hits)
    std::printf("  HIT %s\n", s.c_str());
}

TEST(Tuning, Autos) {
  if (!std::getenv("TUNE"))
    GTEST_SKIP();
  const char* only = std::getenv("AUTO");
  for (const auto& r : mayhem_generated::routines) {
    if (only && std::string{r.name} != only)
      continue;
    RobotHarness h{std::getenv("RED") != nullptr, true};
    h.C().GetAutoChooser().Select(std::string{r.name});
    h.Step(5);
    h.Autonomous();
    std::string lastGoal;
    for (int i = 0; i < 750; i++) {
      h.Step();
      const std::string goal{h.C().GetSuperstructure().GoalName()};
      if (goal != lastGoal && std::getenv("VERBOSE")) {
        const auto p = sim::PhysicsWorld::Get().TruePose();
        std::printf("   t=%.2f goal=%s pose=(%.2f, %.2f, %.0f)\n", i * 0.02, goal.c_str(),
                    p.X().value(), p.Y().value(), p.Rotation().Degrees().value());
        lastGoal = goal;
      }
    }
    const auto& m = sim::PhysicsWorld::Get().GetMetrics();
    h.Disable();
    h.Step(2);
    std::printf(
        "AUTO %-22s points=%d coral L1-4=%d/%d/%d/%d net=%d proc=%d missed=%d tipped=%d "
        "wallHits=%d reefHits=%d minV=%.1f margin=%.2f@%.2f unsupported=%.3fs maxTilt=%.1f\n",
        std::string{r.name}.c_str(), m.points, m.coralScored[0], m.coralScored[1], m.coralScored[2],
        m.coralScored[3], m.algaeNet, m.algaeProcessor, m.coralMissed, m.tippedOver, m.wallHits,
        m.reefHits, m.minBatteryVolts, m.minSupportMargin, m.minSupportMarginAt,
        m.unsupportedSeconds, m.maxTiltDeg);
    for (const auto& s : m.scores)
      std::printf("    SCORE %s\n", s.c_str());
    for (const auto& s : m.hits)
      std::printf("    HIT %s\n", s.c_str());
  }
}

TEST(Tuning, StowAfterEnable) {
  if (!std::getenv("TUNE"))
    GTEST_SKIP();
  RobotHarness h{false, true};
  h.C().GetDrivetrain().ResetPose(frc::Pose2d{3_m, 2_m, frc::Rotation2d{}});
  h.Teleop();
  Trace(h, 1.0, "STOW");
  std::printf("height %.3f speed %.2f\n", h.C().GetSuperstructure().ArmHeight(),
              h.C().ArmLimitedMaxSpeed());
}

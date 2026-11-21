// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "commands/MayhemAutos.h"

#include <algorithm>

#include <frc/Alert.h>
#include <frc/DriverStation.h>
#include <frc/Timer.h>

#include "FieldConstants.h"
#include "commands/MayhemObserver.h"
#include "mayhem/alliance.hpp"
#include "subsystems/Superstructure.h"
#include "subsystems/swerve/Drivetrain.h"

namespace suite_autos {
bool IsRed() { return frc::DriverStation::GetAlliance() == frc::DriverStation::Alliance::kRed; }
frc::Pose2d ToWpi(mayhem::Pose p) {
  return {units::meter_t{p.x}, units::meter_t{p.y}, frc::Rotation2d{units::radian_t{p.heading}}};
}
mayhem::FieldTransform Transform(bool red) {
  // REEFSCAPE is rotationally symmetric: red is the blue routine rotated 180 degrees.
  return red ? mayhem::FieldTransform::Flip : mayhem::FieldTransform::None;
}
mayhem::Pose Resolve(mayhem::Pose p, bool red) {
  return mayhem::TransformPose(p, Transform(red), field_constants::kFieldLength,
                               field_constants::kFieldWidth);
}
const mayhem::RoutineInfo* Find(std::string_view name) {
  return mayhem::FindRoutine(mayhem_generated::routines, name);
}
std::vector<frc::Pose2d> Preview(const mayhem::RoutineInfo& def, bool red) {
  std::vector<frc::Pose2d> path;
  for (const auto& p : mayhem::PreviewPath(def, Transform(red), field_constants::kFieldLength,
                                           field_constants::kFieldWidth))
    path.push_back(ToWpi(p));
  return path;
}

namespace {
using Goal = Superstructure::Goal;

class SuiteRoutine final : public AutoRoutine {
 public:
  SuiteRoutine(const mayhem::RoutineInfo& def, subsystems::Drivetrain& drive, Superstructure& ss)
      : def_(def), drive_(drive), ss_(ss) {
    runner_.Attach(observer_, mayhem_generated::autonomous::manifest,
                   [] { return frc::Timer::GetFPGATimestamp().value(); });
    // Arm poses: ask once, keep asking while the goal machine is elsewhere (it ignores requests
    // it cannot take yet), done when the arm holds the pose. Bound as path events too, so a marker
    // can start the arm moving partway along a path.
    BindGoal("superstructure.prepL1", "L1", Goal::PREP_L1);
    BindGoal("superstructure.prepL2", "L2", Goal::PREP_L2);
    BindGoal("superstructure.prepL3", "L3", Goal::PREP_L3);
    BindGoal("superstructure.prepL4", "L4", Goal::PREP_L4);
    BindGoal("superstructure.prepL4Back", "L4", Goal::PREP_L4, true);
    BindGoal("superstructure.prepL3Back", "L3", Goal::PREP_L3, true);
    BindAlgaeScore("superstructure.barge", "BARGE", Goal::PREP_BARGE);
    BindAlgaeScore("superstructure.processor", "PROCESSOR", Goal::PREP_PROCESSOR);
    // Intakes: done once the piece is held.
    BindAlgaeIntake("superstructure.algaeLow", "ALGAE_LOW", Goal::INTAKE_ALGAE_LOW);
    BindAlgaeIntake("superstructure.algaeHigh", "ALGAE_HIGH", Goal::INTAKE_ALGAE_HIGH);
    BindAlgaeIntake("superstructure.algaeGround", "ALGAE_GROUND", Goal::INTAKE_ALGAE_GROUND);
    BindCoralIntake("superstructure.intakeStation", "STATION", Goal::INTAKE_STATION);
    BindCoralIntake("superstructure.intakeGround", "GROUND", Goal::INTAKE_GROUND);
    // Score whatever is held at the current pose: done when it has left (or when there is nothing
    // to score, so a missed pickup does not stop the rest of the auto).
    runner_
        .Bind("superstructure.score",
              {[this] {
                 scoredAtStart_ = ss_.ScoredCount();
                 ss_.SetAutoScore(true);
               },
               [this] {
                 if (ss_.ScoredCount() > scoredAtStart_ || (!ss_.HasCoral() && !ss_.HasAlgae())) {
                   return mayhem::ActionStatus::Succeeded;
                 }
                 return mayhem::ActionStatus::Running;
               },
               [this](bool) { ss_.SetAutoScore(false); }})
        .Bind("superstructure.stow", mayhem::Instant([this] { ss_.Request("STOW"); }))
        // An intake pose reached: done once the coral is in, or once the arm has been there a
        // moment with nothing coming in (the auto then drives onto it, or moves on).
        .Bind("superstructure.waitIntake",
              {[this] { intakeWaitStart_ = -1; },
               [this] {
                 const double now = frc::Timer::GetFPGATimestamp().value();
                 if (ss_.HasCoral()) {
                   return mayhem::ActionStatus::Succeeded;
                 }
                 if (!ss_.AtGoal() || ss_.CoralSeen()) {
                   intakeWaitStart_ = -1;
                   return mayhem::ActionStatus::Running;
                 }
                 if (intakeWaitStart_ < 0) {
                   intakeWaitStart_ = now;
                 }
                 return now - intakeWaitStart_ > 0.15 ? mayhem::ActionStatus::Succeeded
                                                      : mayhem::ActionStatus::Running;
               },
               [](bool) {}})
        // Hold still until the arm has reached its goal (before driving in to a reef algae).
        .Bind("superstructure.waitArm",
              {[] {},
               [this] {
                 return ss_.AtGoal() ? mayhem::ActionStatus::Succeeded
                                     : mayhem::ActionStatus::Running;
               },
               [](bool) {}})
        .BindSignal("superstructure.hasCoral",
                    [this] { return mayhem::SignalValue{ss_.HasCoral()}; })
        .BindSignal("superstructure.hasAlgae",
                    [this] { return mayhem::SignalValue{ss_.HasAlgae()}; })
        .BindSignal("superstructure.atGoal", [this] { return mayhem::SignalValue{ss_.AtGoal()}; });
    // Built while disabled, when the routine is selected: an ID in the project that nothing here
    // handles is an error before the match, not a failed step during it.
    std::string unbound = runner_.UnboundReport();
    std::replace(unbound.begin(), unbound.end(), '\n', ';');
    unboundAlert_.SetText("Auto \"" + std::string{def_.name} +
                          "\" has unhandled Mayhem IDs: " + unbound);
    unboundAlert_.Set(!unbound.empty());
  }
  std::string Unbound() const { return runner_.UnboundReport(); }
  bool Completed() const override { return runner_.Status() == mayhem::RunStatus::Completed; }
  void Start() override {
    routine_.Apply(Transform(IsRed()));
    drive_.ResetPose(ToWpi(routine_.StartPose()));
    failureHandled_ = false;
    runner_.Start(Velocity());
    statusLog_.Set("Running");
    nameLog_.Set(def_.name);
  }
  void Periodic() override {
    const auto out = runner_.Tick(Pose(), Velocity());
    Output(out);
    const auto status = runner_.Status();
    if (status == mayhem::RunStatus::Failed && !failureHandled_) {
      failureHandled_ = true;
      statusLog_.Set("Failed");
      ss_.StopAll();
    } else if (status == mayhem::RunStatus::Completed) {
      statusLog_.Set("Completed");
    }
    if (const auto* goal = runner_.ActiveGoal())
      targetLog_.Set(ToWpi(goal->pose));
    overrunLog_.Set(static_cast<double>(runner_.Overruns()));
    outputLog_.Set(frc::ChassisSpeeds{units::meters_per_second_t{out.vx},
                                      units::meters_per_second_t{out.vy},
                                      units::radians_per_second_t{out.omega}});
  }
  void Stop() override {
    const bool running = runner_.Status() == mayhem::RunStatus::Running;
    runner_.Cancel();
    Output({});
    if (running)
      statusLog_.Set("Cancelled");
    ss_.SetAutoScore(false);
  }

 private:
  void BindGoal(const char* id, const char* request, Goal goal, bool back = false) {
    runner_.Bind(id, {[this, request, back] {
                        ss_.SetAutoBackSide(back);
                        ss_.Request(request);
                      },
                      [this, request, goal] {
                        if (ss_.GetGoal() != goal) {
                          if (!ss_.HasCoral())
                            return mayhem::ActionStatus::Succeeded;
                          ss_.Request(request);
                          return mayhem::ActionStatus::Running;
                        }
                        return ss_.AtGoal() ? mayhem::ActionStatus::Succeeded
                                            : mayhem::ActionStatus::Running;
                      },
                      [](bool) {}});
  }
  void BindAlgaeScore(const char* id, const char* request, Goal goal) {
    runner_.Bind(id, {[this, request] { ss_.Request(request); },
                      [this, request, goal] {
                        if (!ss_.HasAlgae())
                          return mayhem::ActionStatus::Succeeded;  // nothing to do
                        if (ss_.GetGoal() != goal) {
                          ss_.Request(request);
                          return mayhem::ActionStatus::Running;
                        }
                        return ss_.AtGoal() ? mayhem::ActionStatus::Succeeded
                                            : mayhem::ActionStatus::Running;
                      },
                      [](bool) {}});
  }
  void BindAlgaeIntake(const char* id, const char* request, Goal goal) {
    runner_.Bind(id, {[this, request] { ss_.Request(request); },
                      [this, request, goal] {
                        if (ss_.HasAlgae())
                          return mayhem::ActionStatus::Succeeded;
                        if (ss_.GetGoal() != goal)
                          ss_.Request(request);
                        return mayhem::ActionStatus::Running;
                      },
                      [](bool) {}});
  }
  void BindCoralIntake(const char* id, const char* request, Goal goal) {
    runner_.Bind(id, {[this, request] { ss_.Request(request); },
                      [this, request, goal] {
                        if (ss_.HasCoral())
                          return mayhem::ActionStatus::Succeeded;
                        if (ss_.GetGoal() != goal)
                          ss_.Request(request);
                        return mayhem::ActionStatus::Running;
                      },
                      [](bool) {}});
  }
  mayhem::Pose Pose() const {
    const auto p = drive_.State().Pose;
    return {p.X().value(), p.Y().value(), p.Rotation().Radians().value()};
  }
  mayhem::Velocity Velocity() const {
    const auto v = drive_.GetFieldRelativeSpeeds();
    return {v.vx.value(), v.vy.value(), v.omega.value()};
  }
  void Output(mayhem::Velocity v) {
    drive_.ApplyMayhemSpeeds({units::meters_per_second_t{v.vx}, units::meters_per_second_t{v.vy},
                              units::radians_per_second_t{v.omega}});
  }
  const mayhem::RoutineInfo& def_;
  subsystems::Drivetrain& drive_;
  Superstructure& ss_;
  mayhem::AllianceRoutine routine_{def_, field_constants::kFieldLength,
                                   field_constants::kFieldWidth};
  MayhemObserver observer_{"Autonomous"};  // before the runner, which reports to it
  mayhem::AutoRunner runner_{routine_.View()};
  int scoredAtStart_ = 0;
  double intakeWaitStart_ = -1;
  bool failureHandled_ = false;
  frc::Alert unboundAlert_{"", frc::Alert::AlertType::kError};
  logging::Output<std::string> statusLog_{"Mayhem/Auto/Status"}, nameLog_{"Mayhem/Auto/Name"};
  logging::Output<double> overrunLog_{"Mayhem/Auto/LoopOverruns"};
  logging::Output<frc::Pose2d> targetLog_{"Mayhem/Auto/Target"};
  logging::Output<frc::ChassisSpeeds> outputLog_{"Mayhem/Auto/FieldSpeeds"};
};
}  // namespace
std::unique_ptr<AutoRoutine> Routine(const mayhem::RoutineInfo& def, subsystems::Drivetrain& drive,
                                     Superstructure& ss) {
  return std::make_unique<SuiteRoutine>(def, drive, ss);
}
std::string UnboundReport(const mayhem::RoutineInfo& def, subsystems::Drivetrain& drive,
                          Superstructure& ss) {
  return SuiteRoutine{def, drive, ss}.Unbound();
}
}  // namespace suite_autos

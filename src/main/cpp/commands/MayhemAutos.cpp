// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "commands/MayhemAutos.h"

#include <algorithm>
#include <array>
#include <cmath>

#include <frc/Alert.h>
#include <frc/DriverStation.h>
#include <frc/Timer.h>

#include "Alliance.h"
#include "FieldConstants.h"
#include "commands/MayhemObserver.h"
#include "mayhem/alliance.hpp"
#include "subsystems/Superstructure.h"
#include "subsystems/swerve/Drivetrain.h"

namespace autos {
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
    BindAlgaeScore("superstructure.bargeBack", "BARGE", Goal::PREP_BARGE, true);
    BindAlgaeScore("superstructure.processor", "PROCESSOR", Goal::PREP_PROCESSOR);
    // Intakes: done once the piece is held.
    BindAlgaeIntake("superstructure.algaeLow", "ALGAE_LOW", Goal::INTAKE_ALGAE_LOW);
    BindAlgaeIntake("superstructure.algaeHigh", "ALGAE_HIGH", Goal::INTAKE_ALGAE_HIGH);
    BindAlgaeIntake("superstructure.algaeGround", "ALGAE_GROUND", Goal::INTAKE_ALGAE_GROUND);
    BindCoralIntake("superstructure.intakeStation", "STATION", Goal::INTAKE_STATION);
    BindCoralIntake("superstructure.intakeGround", "GROUND", Goal::INTAKE_GROUND);
    // Staged coral punch pose (knocks it over on the way in): done when the arm holds it.
    runner_.Bind("superstructure.punch", {[this] { ss_.Request("PUNCH"); },
                                          [this] {
                                            if (ss_.HasCoral())
                                              return mayhem::ActionStatus::Succeeded;
                                            if (ss_.GetGoal() != Goal::MARK_PUNCH) {
                                              ss_.Request("PUNCH");
                                              return mayhem::ActionStatus::Running;
                                            }
                                            return ss_.AtGoal() ? mayhem::ActionStatus::Succeeded
                                                                : mayhem::ActionStatus::Running;
                                          },
                                          [](bool) {}});
    // Two strike distances, tuned per approach: Late on the straight runs at a staged coral,
    // Close where ABBA comes at it nearer its spot.
    BindStagedPickup("superstructure.markPickupLate", kStrikeLateM);
    BindStagedPickup("superstructure.markPickupClose", kStrikeCloseM);
    // From here on the arm sweeps the reef algae in its way off as it comes down from a back-side
    // L4 (Superstructure::SetKnockReefAlgae), until the routine ends.
    runner_.Bind("superstructure.knockReefAlgae",
                 mayhem::Instant([this] { ss_.SetKnockReefAlgae(true); }));
    // Steps with a braking profile use the lower of the configured deceleration and the
    // anti-tip limit for the arm's current and requested poses.
    runner_.SetStopDeceleration([this](const mayhem::StopQuery& q) {
      if (q.node->constraints.stopDeceleration <= 0)
        return 0.0;
      return drive_.StopBrake({units::meter_t{q.end.x}, units::meter_t{q.end.y}});
    });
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
        .Bind("superstructure.waitArm", {[] {},
                                         [this] {
                                           return ss_.AtGoal() ? mayhem::ActionStatus::Succeeded
                                                               : mayhem::ActionStatus::Running;
                                         },
                                         [](bool) {}})
        .BindSignal("superstructure.hasCoral",
                    [this] { return mayhem::SignalValue{ss_.HasCoral()}; })
        // The wheels have a coral (seated, or still on its way in).
        .BindSignal("superstructure.coralSeen",
                    [this] { return mayhem::SignalValue{ss_.HasCoral() || ss_.CoralSeen()}; })
        .BindSignal("superstructure.hasAlgae",
                    [this] { return mayhem::SignalValue{ss_.HasAlgae()}; })
        // The arm holds a reef algae pose (the drive in to the algae can go).
        .BindSignal(
            "superstructure.algaeReady",
            [this] {
              const Goal g = ss_.GetGoal();
              return mayhem::SignalValue{
                  (g == Goal::INTAKE_ALGAE_LOW || g == Goal::INTAKE_ALGAE_HIGH) && ss_.AtGoal()};
            })
        // The arm is on its way to the punch pose: on toward the staged coral (the markPickup
        // actions keep the robot off it until the pose is out).
        .BindSignal("superstructure.punchReady",
                    [this] { return mayhem::SignalValue{ss_.GetGoal() == Goal::MARK_PUNCH}; })
        // The staged coral isn't there (or got away): the ground pose is down and nothing has
        // come in, with the robot already past where a coral lying there is taken, or stopped.
        .BindSignal(
            "superstructure.pickupMissed",
            [this] {
              const double now = frc::Timer::GetFPGATimestamp().value();
              const auto v = drive_.GetFieldRelativeSpeeds();
              const bool down =
                  ss_.GetGoal() == Goal::INTAKE_GROUND && ss_.AtGoal() && !ss_.CoralSeen();
              if (!down || std::hypot(v.vx.value(), v.vy.value()) >= 0.08) {
                missSince_ = now;
              }
              return mayhem::SignalValue{
                  down && (now - missSince_ > 0.25 || StagedCoralAhead().first < kPickupMissedM)};
            })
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
    routine_.Apply(Transform(alliance::IsRed()));
    drive_.ResetPose(ToWpi(routine_.StartPose()));
    failureHandled_ = false;
    ss_.SetKnockReefAlgae(false);
    pendingGoal_ = nullptr;
    coralKeepOut_ = coralContact_ = -1;
    runner_.Start(Velocity());
    statusLog_.Set("Running");
    nameLog_.Set(def_.name);
  }
  void Periodic() override {
    if (pendingGoal_) {
      if (ss_.GetGoal() == pendingTarget_ || (!ss_.HasCoral() && !ss_.CoralSeen())) {
        pendingGoal_ = nullptr;  // on its way, or the coral got away
      } else if (ss_.HasCoral()) {
        ss_.SetAutoBackSide(pendingBack_);
        ss_.Request(pendingGoal_);  // (asked until the goal machine takes it)
      }
    }
    const auto raw = runner_.Tick(Pose(), Velocity());
    // The end effector sweeping a reef algae off: the robot stays put, heading too, until it is
    // through (a few cm out or a few degrees round and it passes the algae by).
    const auto out = ss_.KnockingReefAlgae() ? mayhem::Velocity{} : LimitForStagedCoral(raw);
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
    ss_.SetKnockReefAlgae(false);
  }

 private:
  void BindStagedPickup(const char* id, double strikeDistanceM) {
    // Staged coral pickup on the move (a `during` action of the drive through it): the arm waits
    // cocked (the strike pose); when the coral is strikeDistanceM ahead (further, the faster the
    // robot closes) the end effector swings down to the ground pose, its far corner tipping the
    // coral over away from the robot on the way, and the drive carries on, onto the lying coral.
    runner_.Bind(id,
                 {[this] { coralKeepOut_ = coralContact_ = -1; },
                  [this, strikeDistanceM] {
                    coralKeepOut_ = -1;
                    coralContact_ = strikeDistanceM;
                    if (ss_.HasCoral())
                      return mayhem::ActionStatus::Succeeded;
                    const Goal g = ss_.GetGoal();
                    if (g == Goal::MARK_PUNCH && ss_.NearGoal()) {
                      const auto [distance, toward] = StagedCoralAhead();
                      const auto v = drive_.GetFieldRelativeSpeeds();
                      const double closing = v.vx.value() * toward[0] + v.vy.value() * toward[1];
                      if (distance <= strikeDistanceM + kStrikeLeadS * std::max(0.0, closing)) {
                        ss_.Request("GROUND");
                      }
                    } else if (g == Goal::INTAKE_GROUND) {
                      coralContact_ = -1;
                      // Swinging down through the coral: the drive carries on.
                    } else {
                      // The strike pose still on its way: the robot stays back of the strike.
                      if (g != Goal::MARK_PUNCH)
                        ss_.Request("PUNCH");
                      coralKeepOut_ = strikeDistanceM + kStrikeLeadS * kPunchSpeed + kPunchClearM;
                    }
                    return mayhem::ActionStatus::Running;
                  },
                  [this](bool) { coralKeepOut_ = coralContact_ = -1; }});
  }
  void BindGoal(const char* id, const char* request, Goal goal, bool back = false) {
    runner_.Bind(id, {[this, request, back, goal] {
                        // A coral still on its way in (the wheels have it, it isn't seated): the
                        // intake finishes first, then the arm goes.
                        if (ss_.CoralSeen() && !ss_.HasCoral()) {
                          pendingGoal_ = request;
                          pendingTarget_ = goal;
                          pendingBack_ = back;
                          return;
                        }
                        pendingGoal_ = nullptr;
                        ss_.SetAutoBackSide(back);
                        ss_.Request(request);
                      },
                      [this, request, goal] {
                        if (pendingGoal_)
                          return mayhem::ActionStatus::Running;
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
  void BindAlgaeScore(const char* id, const char* request, Goal goal, bool back = false) {
    runner_.Bind(id, {[this, request, back] {
                        ss_.SetAutoBackSide(back);
                        ss_.Request(request);
                      },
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
  /**
   * The staged coral the active step is going for: the spot nearest the step's own goal, or (the
   * approach step, which ends short of it) nearest the goal of the step after it. A goal within
   * kOwnSpotM of a spot is assigned to that spot. Returns the distance from the robot (m) and
   * the unit vector toward the spot.
   */
  std::pair<double, std::array<double, 2>> StagedCoralAhead() const {
    const auto pose = drive_.State().Pose;
    mayhem::Pose aim{pose.X().value(), pose.Y().value(), 0};
    if (const auto* node = runner_.ActiveNode(); node && node->kind == mayhem::NodeKind::Pose) {
      aim = node->goal.pose;
      const auto& routine = runner_.Routine();
      for (std::size_t i = 0; i < routine.transitionCount; i++) {
        if (routine.transitions[i].from != node->id) {
          continue;
        }
        for (std::size_t n = 0; n < routine.nodeCount; n++) {
          if (routine.nodes[n].id == routine.transitions[i].to &&
              routine.nodes[n].kind == mayhem::NodeKind::Pose && SpotDistance(aim) > kOwnSpotM) {
            aim = routine.nodes[n].goal.pose;
          }
        }
        break;
      }
    }
    mayhem::Pose spot = aim;
    double best = 1e9;
    for (double y : field_constants::staged::kY) {
      const auto m = Resolve({field_constants::staged::kX, y, 0}, alliance::IsRed());
      const double d = std::hypot(m.x - aim.x, m.y - aim.y);
      if (d < best) {
        best = d;
        spot = m;
      }
    }
    const double dx = spot.x - pose.X().value(), dy = spot.y - pose.Y().value();
    const double d = std::max(std::hypot(dx, dy), 1e-6);
    return {d, {dx / d, dy / d}};
  }
  /** Distance from a point to the nearest staged coral spot (m). */
  static double SpotDistance(const mayhem::Pose& p) {
    double best = 1e9;
    for (double y : field_constants::staged::kY) {
      const auto m = Resolve({field_constants::staged::kX, y, 0}, alliance::IsRed());
      best = std::min(best, std::hypot(m.x - p.x, m.y - p.y));
    }
    return best;
  }
  /**
   * While the arm is not ready for it (the markPickup actions), the robot comes no closer to the
   * staged coral than coralKeepOut_: its speed toward the coral is capped to what it can brake from
   * in the room left.
   */
  mayhem::Velocity LimitForStagedCoral(mayhem::Velocity v) const {
    if (coralKeepOut_ <= 0 && coralContact_ <= 0) {
      return v;
    }
    const auto [distance, toward] = StagedCoralAhead();
    const double closing = v.vx * toward[0] + v.vy * toward[1];
    double limit = 1e9;
    if (coralKeepOut_ > 0) {
      limit = std::sqrt(2 * kCoralBrake * std::max(0.0, distance - coralKeepOut_ - 0.02));
    }
    if (coralContact_ > 0) {
      // Slowing to the punch speed by the time the end effector's front meets the coral.
      // (From where the robot will be once the wheels follow the command.)
      const auto measured = drive_.GetFieldRelativeSpeeds();
      const double closingNow = measured.vx.value() * toward[0] + measured.vy.value() * toward[1];
      const double room = distance - coralContact_ - std::max(0.0, closingNow) * 0.08;
      limit = std::min(
          limit, std::sqrt(kPunchSpeed * kPunchSpeed + 2 * kPunchBrake * std::max(0.0, room)));
    }
    if (closing > limit) {
      v.vx -= (closing - limit) * toward[0];
      v.vy -= (closing - limit) * toward[1];
    }
    return v;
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
  double missSince_ = 1e18;
  const char* pendingGoal_ = nullptr;
  Goal pendingTarget_ = Goal::STOW;
  bool pendingBack_ = false;
  double coralKeepOut_ = -1, coralContact_ = -1;
  /**
   * Staged coral pickup (distances from the coral's spot to the robot's centre, m; sim-tuned over
   * perturbed runs on both alliances, AbbaUnderNoiseTest.FourCoralUnderPerturbations):
   *  - until the strike pose is ready, the robot stays back of where it strikes (+ kPunchClearM);
   *  - it comes to the strike at no more than kPunchSpeed, braking for that at kPunchBrake;
   *  - the end effector starts down with the coral the strike distance ahead (kStrikeLateM or
   *    kStrikeCloseM), plus kStrikeLeadS of the
   *    robot's closing speed (the swing takes that long to reach the coral's top): the coral then
   *    meets the end effector's far corner at 20 to 30 cm up, part-way through the swing, which
   *    tips it away (too late and the end effector comes down on it; too early and the end
   *    effector, already down, only shoves it along). The timing has about 4 cm either way.
   *  - a lying staged coral is in the wheels before the robot is kPickupMissedM from its spot
   *    (it is pushed up to 0.4 m along first); that close with nothing in, there is none.
   */
  static constexpr double kPickupMissedM = 0.20;
  static constexpr double kOwnSpotM = 0.5;
  static constexpr double kPunchClearM = 0.05, kPunchSpeed = 1.4, kPunchBrake = 2.5,
                          kStrikeLateM = 0.84, kStrikeCloseM = 0.79, kStrikeLeadS = 0.13,
                          kCoralBrake = 3.0;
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
}  // namespace autos

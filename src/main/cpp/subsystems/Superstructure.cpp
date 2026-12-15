// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/Superstructure.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include <frc/DriverStation.h>
#include <frc/Timer.h>

#include "logging/LoggedTracer.h"
#include "subsystems/AntiTip.h"
#include "subsystems/arm/ArmReach.h"
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/Joint.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/arm/WristConstants.h"
#include "subsystems/endeffector/EndEffector.h"
#include "subsystems/endeffector/EndEffectorConstants.h"

namespace sp = arm_setpoints;
namespace ee = end_effector;
using Goal = Superstructure::Goal;
using ArmPhase = Superstructure::ArmPhase;
using Rollers = Superstructure::Rollers;

namespace {
constexpr double kTwoPi = 2 * std::numbers::pi;
double ToRotations(double radians) { return radians / kTwoPi; }
}  // namespace

Superstructure::Superstructure(Joint& pivot, Joint& elevator, Joint& wrist,
                               EndEffector& endEffector)
    : m_pivot{pivot}, m_elevator{elevator}, m_wrist{wrist}, m_endEffector{endEffector} {
  // The clock times Settle(); every declared input is logged each loop for the Mayhem viewer.
  auto clock = [] { return frc::Timer::GetFPGATimestamp().value(); };
  m_goalMachine.Attach(m_goalObserver, clock, mayhem::InputLogging::On);
  m_armMachine.Attach(m_armObserver, clock, mayhem::InputLogging::On);
  m_rollerMachine.Attach(m_rollerObserver, clock, mayhem::InputLogging::On);
}

const sp::Setpoint& Superstructure::SetpointFor(Goal goal, bool back, bool staged) {
  if (staged && goal == Goal::INTAKE_ALGAE_GROUND) {
    return sp::kAlgaeStaged;
  }
  if (back && goal == Goal::PREP_L2) {
    return sp::kL2Back;
  }
  if (back && goal == Goal::PREP_L3) {
    return sp::kL3Back;
  }
  if (back && goal == Goal::PREP_L4) {
    return sp::kL4Back;
  }
  switch (goal) {
    case Goal::STOW:
      return sp::kStow;
    case Goal::STOW_ALGAE:
      return sp::kStowAlgae;
    case Goal::INTAKE_STATION:
      return sp::kStation;
    case Goal::INTAKE_GROUND:
      return sp::kGroundCoral;
    case Goal::MARK_PUNCH:
      return sp::kMarkPunch;
    case Goal::PREP_L1:
      return sp::kL1;
    case Goal::PREP_L2:
      return sp::kL2;
    case Goal::PREP_L3:
      return sp::kL3;
    case Goal::PREP_L4:
      return sp::kL4;
    case Goal::INTAKE_ALGAE_LOW:
      return sp::kAlgaeLow;
    case Goal::INTAKE_ALGAE_HIGH:
      return sp::kAlgaeHigh;
    case Goal::INTAKE_ALGAE_GROUND:
      return sp::kAlgaeGround;
    case Goal::PREP_PROCESSOR:
      return sp::kProcessor;
    case Goal::PREP_BARGE:
      return back ? sp::kBargeBack : sp::kBarge;
  }
  return sp::kStow;
}

bool Superstructure::HasCoral() const { return m_endEffector.HasCoral(); }
bool Superstructure::HasAlgae() const { return m_endEffector.HasAlgae(); }

arm::ArmState Superstructure::Measured() const {
  return {m_pivot.Position() * kTwoPi, m_elevator.Position(), m_wrist.Position() * kTwoPi};
}

bool Superstructure::IsCoralScorePose() const {
  const Goal g = GetGoal();
  return g == Goal::PREP_L1 || g == Goal::PREP_L2 || g == Goal::PREP_L3 || g == Goal::PREP_L4;
}

bool Superstructure::IsAlgaeScorePose() const {
  const Goal g = GetGoal();
  return g == Goal::PREP_PROCESSOR || g == Goal::PREP_BARGE;
}

bool Superstructure::NearGoal() const {
  const arm::ArmState goal = CurrentSetpoint().State(), now = Measured();
  return m_pivotNear && std::abs(now.pivot - goal.pivot) < 4 * arm::kDeg &&
         std::abs(now.extension - goal.extension) < 0.12 &&
         std::abs(now.wrist - goal.wrist) < 12 * arm::kDeg;
}

bool Superstructure::CoralSeen() const { return m_endEffector.CoralSeen(); }

bool Superstructure::ReadyToScore() const {
  return AtGoal() && ((IsCoralScorePose() && HasCoral()) || (IsAlgaeScorePose() && HasAlgae()));
}

// ------------------------------------------------------------------------------- feedforward
double Superstructure::PivotFeedforward(const arm::ArmState& s, const arm::Payload& payload) {
  const double rotorTorque =
      -arm::PivotGravityTorque(s, payload) / (pivot::kGearRatio * pivot::kMotorCount);
  return rotorTorque * pivot::kVoltsPerRotorNm;
}

double Superstructure::ElevatorFeedforward(const arm::ArmState& s, const arm::Payload& payload) {
  const double rotorTorque = -arm::ElevatorGravityForce(s, payload) * elevator::kPulleyRadiusM /
                             (elevator::kGearRatio * elevator::kMotorCount);
  return rotorTorque * elevator::kVoltsPerRotorNm;
}

double Superstructure::SwingWristAngle(const arm::ArmState& now, const arm::ArmState& goal,
                                       double extension, bool holdingAlgae, double pivotStop) {
  const auto clear = [&](double pivot, double wrist) {
    return arm::EndEffectorClearance({pivot, extension, wrist}, holdingAlgae) >=
           sp::kSwingClearanceM;
  };
  constexpr int kSamples = 12;
  for (int i = 0; i <= kSamples; i++) {
    const double t = static_cast<double>(i) / kSamples;
    // Turning to the goal angle where the pivot is now (or as far as it still goes the other way
    // before it turns round, if it is swinging away from the goal), then swinging with it.
    if (!clear(now.pivot, now.wrist + (goal.wrist - now.wrist) * t) ||
        !clear(pivotStop, now.wrist + (goal.wrist - now.wrist) * t) ||
        !clear(now.pivot + (pivotStop - now.pivot) * t, goal.wrist) ||
        !clear(now.pivot + (goal.pivot - now.pivot) * t, goal.wrist)) {
      return sp::kWristTravelDeg * arm::kDeg;
    }
  }
  return goal.wrist;
}

bool Superstructure::PivotNear(bool wasNear, double pivotErrorDeg, double withinDeg) {
  // Hysteresis: near inside 6 deg, far again only beyond 10 deg.
  if (pivotErrorDeg <= withinDeg) {
    return true;
  }
  return wasNear && pivotErrorDeg <= withinDeg + (sp::kPivotFarDeg - sp::kPivotNearDeg);
}

bool Superstructure::PivotNearGoal() const {
  const double pivotError =
      std::abs(m_pivot.Position() - ToRotations(CurrentSetpoint().State().pivot)) * 360.0;
  return PivotNear(m_pivotNear, pivotError, m_overlap.extendWithinDeg);
}

Superstructure::ArmPath Superstructure::RemainingArmPath() const {
  // The sequence ApplyArm runs (elevator in, swing, elevator and wrist out), sampled from where
  // the arm is now.
  const arm::ArmState goal = CurrentSetpoint().State();
  const arm::ArmState now = Measured();
  ArmPath out;
  auto& path = out.poses;
  const auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
  constexpr int kSamples = 10;
  // (For the goal set now: the arm machine updates m_pivotNear for it only after this check.)
  if (PivotNearGoal()) {
    for (int i = 0; i <= kSamples; i++) {
      const double t = static_cast<double>(i) / kSamples;
      path.push_back({lerp(now.pivot, goal.pivot, t), lerp(now.extension, goal.extension, t),
                      lerp(now.wrist, goal.wrist, t)});
    }
    return out;
  }
  const double swingExtension =
      std::min(now.extension, std::max(m_overlap.swingStartExtension, goal.extension));
  const double safeExtension = std::min(goal.extension, sp::kSafeExtensionM - 0.04);
  // The angle ApplyArm turns the wrist to for the swing (from the same extension it uses).
  const double swingWrist = SwingWristAngle(now, goal, std::max(now.extension, safeExtension),
                                            HasAlgae(), PivotStop(now, goal));
  // Over the back at the reef the wrist stays as it is until the pivot has swung out from over
  // the branches (HoldWristOverReef), then turns.
  const bool hold = HoldWristOverReef(now, goal);
  const double exitPivot = sp::kBackExitPivotDeg * arm::kDeg;
  // The wrist turns to its swing angle from the start (ApplyArm, RETRACTING and SWINGING), at its
  // own speed (and ArmReach may hold it part-way), so until the swing is over it may be at any
  // angle of that turn (reef_clearance::AddWristTurn).
  const auto turning = [&](double pivot, double extension) {
    if (!hold) {
      out.turns.push_back({{pivot, extension, now.wrist}, swingWrist});
    }
  };
  // The retract (RETRACTING, the pivot holding): the elevator heads for the safe extension, so
  // it is anywhere between there, the swing extension and where it is now.
  const double retractLo = std::min(swingExtension, safeExtension);
  const double retractHi = std::max(now.extension, safeExtension);
  for (int i = 0; i <= kSamples; i++) {
    const double e = lerp(retractHi, retractLo, static_cast<double>(i) / kSamples);
    path.push_back({now.pivot, e, now.wrist});
    if (!hold) {
      path.push_back({now.pivot, e, swingWrist});
      turning(now.pivot, e);
    }
  }
  out.retractPoses = path.size();
  out.retractTurns = out.turns.size();
  // The swing (ApplyArm, SWINGING): the elevator heads for the safe extension. Coming in, that
  // takes it well under a fifth of the swing (counted at the start extension that long); going
  // out (from further in), it may be anywhere on its way.
  for (int i = 0; i <= 2 * kSamples; i++) {
    const double t = static_cast<double>(i) / (2 * kSamples);
    const double pivot = lerp(now.pivot, goal.pivot, t);
    const double in = t <= 0.2 ? swingExtension : std::min(swingExtension, safeExtension);
    for (const double e : {in, std::max(in, safeExtension)}) {
      if (!hold || pivot <= exitPivot) {
        path.push_back({pivot, e, swingWrist});
        turning(pivot, e);
      }
      if (hold && pivot >= exitPivot - 3 * arm::kDeg) {
        path.push_back({pivot, e, now.wrist});
      }
      if (safeExtension <= in) {
        break;  // (one extension only)
      }
    }
  }
  if (hold) {  // the turn, at the exit angle
    for (int i = 0; i <= kSamples; i++) {
      path.push_back({exitPivot, std::min(swingExtension, safeExtension),
                      lerp(now.wrist, swingWrist, static_cast<double>(i) / kSamples)});
    }
  }
  const double outFrom = std::min(swingExtension, safeExtension);
  for (int i = 0; i <= kSamples; i++) {  // out to the goal
    const double t = static_cast<double>(i) / kSamples;
    path.push_back({goal.pivot, lerp(outFrom, goal.extension, t), lerp(swingWrist, goal.wrist, t)});
    path.push_back({goal.pivot, lerp(outFrom, goal.extension, t), goal.wrist});
  }
  return out;
}

bool Superstructure::HoldWristOverReef(const arm::ArmState& now, const arm::ArmState& goal) const {
  const double exitPivot = sp::kBackExitPivotDeg * arm::kDeg;
  return m_reefGap < 1.0 && m_reefFacing.towardReef < -0.8 && now.pivot > exitPivot &&
         goal.pivot < exitPivot;
}

void Superstructure::SetReefContext(double gap, const reef_clearance::Facing& facing) {
  m_reefGap = gap;
  m_reefFacing = facing;
  UpdateReef();
}

void Superstructure::UpdateReef() {
  namespace rc = reef_clearance;
  const double gap = m_reefGap;
  const rc::Facing& facing = m_reefFacing;
  m_reefTilt = false;
  m_retractClear = false;
  // Sweeping this face's algae off on the way down from a back-side L4: until the elevator is in
  // past it, the robot holds where it was when the sweep began (ReefFreeGap; the auto holds its
  // heading too). The sweep starts only with the face's algae there, and goes on even once the
  // robot counts the algae gone: that is reckoned from the pose estimate, with the end effector
  // only part-way down, and a robot that drifted out then let the end effector pass the algae.
  {
    const arm::ArmState at = Measured();
    const bool holding = m_knockHold;
    m_knockHold = m_knockReefAlgae && (facing.algaeHeight > 0 || holding) &&
                  facing.towardReef < -0.8 && gap < 0.5 &&
                  at.pivot > sp::kBackExitPivotDeg * arm::kDeg &&
                  at.extension > sp::kKnockDoneExtensionM &&
                  CurrentSetpoint().State().pivot < sp::kBackExitPivotDeg * arm::kDeg;
    if (m_knockHold && !holding) {
      m_knockHoldGap = gap;
    }
  }
  if (gap > 1.6) {  // nothing of the arm reaches that far
    m_reefClear = true;
    m_reefClearedFor = CurrentSetpoint().name;
    m_reefFree = {-1e9, 1e9};
    return;
  }
  // The arm well into where this face's algae sits: the algae is not there any more
  // (RobotContainer remembers it per face and stops counting it).
  m_algaeDisplaced = false;
  if (facing.algaeHeight > 0) {
    rc::Facing none = facing;
    none.algaeHeight = -1;
    rc::Blocked with, without;
    rc::AddPose(Measured(), facing, with, -kAlgaeDisplacedDepthM);
    rc::AddPose(Measured(), none, without, -kAlgaeDisplacedDepthM);
    m_algaeDisplaced = rc::IsBlocked(with, gap) && !rc::IsBlocked(without, gap);
  }
  // A goal that is itself into the face's algae (knocking it off on purpose, or taking it): the
  // algae doesn't count.
  rc::Facing f = facing;
  f.holdingCoral = HasCoral();
  if (m_knockReefAlgae) {
    f.algaeHeight = -1;  // to be swept off (SetKnockReefAlgae)
  }
  if (f.algaeHeight > 0) {
    const auto& sp = CurrentSetpoint();
    rc::Blocked atGoal;
    rc::AddPose(sp.State(), f, atGoal, rc::kPoseMarginM);
    if (rc::IsBlocked(atGoal, sp.standoffM + 0.02)) {
      f.algaeHeight = -1;
    }
  }
  // The gaps the rest of the move blocks: the retract's first, then the whole move's.
  const ArmPath arm = RemainingArmPath();
  const arm::ArmState goal = CurrentSetpoint().State();
  // At (or within a hair of) the goal pose itself: ReefClearance.h kPoseMarginM. A held coral
  // doesn't count against the L4 post there: driving in at the goal is the coral going onto it.
  const auto atGoal = [&](const arm::ArmState& a) {
    return std::abs(a.pivot - goal.pivot) < 2 * arm::kDeg &&
           std::abs(a.extension - goal.extension) < 0.02 &&
           std::abs(a.wrist - goal.wrist) < 3 * arm::kDeg;
  };
  rc::Facing scoring = f;
  scoring.holdingCoral = false;
  rc::Blocked retract;
  const auto addPoses = [&](std::size_t from, std::size_t to, rc::Blocked& out) {
    for (std::size_t i = from; i < to; i++) {
      const arm::ArmState& a = arm.poses[i];
      if (atGoal(a)) {
        rc::AddPose(a, scoring, out, rc::kPoseMarginM);
      } else {
        rc::AddPose(a, f, out, rc::kMarginM);
      }
    }
  };
  const auto addTurns = [&](std::size_t from, std::size_t to, rc::Blocked& out) {
    for (std::size_t i = from; i < to; i++) {
      rc::AddWristTurn(arm.turns[i].at, arm.turns[i].toWrist, f, out);
    }
  };
  addPoses(0, arm.retractPoses, retract);
  addTurns(0, arm.retractTurns, retract);
  rc::Blocked blocked = retract;
  addPoses(arm.retractPoses, arm.poses.size(), blocked);
  addTurns(arm.retractTurns, arm.turns.size(), blocked);
  // A move is cleared once, as it starts (from a clear gap for all of it). From then on it isn't
  // stopped part-way (the pivot would brake mid-swing, and a pose held at the goal still counts):
  // the drive keeps the robot out of its blocked gaps, and only the arm's pose now actually
  // touching something stops it (beyond what the pose estimate's noise could explain).
  const std::string_view goalName = CurrentSetpoint().name;
  const bool committed = m_reefClearedFor == goalName && !m_armMachine.Is(ArmPhase::RETRACTING);
  if (committed) {
    rc::Blocked now;
    rc::AddPose(Measured(), atGoal(Measured()) ? scoring : f, now, 0.0);
    m_reefClear = !rc::IsBlocked(now, gap + rc::kPoseNoiseM);
  } else {
    m_reefClear = !rc::IsBlocked(blocked, gap);
  }
  m_reefClearedFor = m_reefClear ? goalName : std::string_view{};
  if (m_reefClear) {
    m_reefFree = rc::FreeAround(blocked, gap);
    return;
  }
  // Over the back with the elevator out (back L4): tilting the pivot forward first takes the end
  // effector out from over the reef where the robot stands, so it doesn't have to back away
  // before the elevator comes in. Allowed if that tilt itself touches nothing.
  if (m_armMachine.Is(ArmPhase::RETRACTING) || !PivotNearGoal()) {
    const arm::ArmState at = Measured();
    const double tilt = sp::kBackExitPivotDeg * arm::kDeg;
    if (facing.towardReef < -0.8 && at.pivot > tilt && goal.pivot < tilt &&
        at.extension > m_overlap.swingStartExtension) {
      rc::Blocked tilting;
      // (From a little way in: where the arm already is, it is; tilting only takes it away.)
      for (int i = 1; i <= 10; i++) {
        rc::AddPose({at.pivot + (tilt - at.pivot) * i / 10.0, at.extension, at.wrist}, f, tilting,
                    rc::kPoseMarginM);
      }
      m_reefTilt = !rc::IsBlocked(tilting, gap);
      // While it tilts, the elevator comes in as far as stays clear at the pivot's angle now
      // (less mass up high, so the tilt itself speeds up); all the way once the angle allows.
      m_reefTiltExtension = at.extension;
      if (m_reefTilt) {
        constexpr int kSteps = 16;
        const double in = std::max(m_overlap.swingStartExtension, 0.0);
        for (int i = 1; i <= kSteps; i++) {
          const double e = at.extension + (in - at.extension) * i / kSteps;
          rc::Blocked b;
          rc::AddPose({at.pivot, e, at.wrist}, f, b,
                      at.extension - e < 0.03 ? rc::kPoseMarginM : rc::kMarginM);
          if (rc::IsBlocked(b, gap)) {
            break;
          }
          m_reefTiltExtension = e;
        }
      }
    }
  }
  // The swing waits (RETRACTING) until the robot moves to a gap the whole move is clear from. The
  // retract itself (the elevator in, the wrist turning, the pivot holding) goes on as soon as it
  // is clear on its own: the swing is then checked from where the arm really is by the time it
  // starts (the wrist's turn done, or as far as it got). Until then the elevator and wrist hold
  // where they are.
  m_retractClear = m_armMachine.Is(ArmPhase::RETRACTING) && arm.retractPoses > 0 && !m_reefTilt &&
                   !m_knockHold && !rc::IsBlocked(retract, gap);
  // Only the pose the arm holds (and the retract it is on) limits the drive. Already into
  // something: out only.
  rc::Blocked now;
  rc::AddPose(Measured(), atGoal(Measured()) ? scoring : f, now, rc::kPoseMarginM);
  if (m_retractClear) {
    now.insert(now.end(), retract.begin(), retract.end());
  }
  m_reefFree = rc::IsBlocked(now, gap) ? rc::Interval{gap, 1e9} : rc::FreeAround(now, gap);
}

double Superstructure::PivotStop(const arm::ArmState& now, const arm::ArmState& goal) const {
  // Swinging away from the goal (the goal changed mid-swing): where the pivot stops before it
  // turns round, at its profile's acceleration.
  const double v = m_pivot.Velocity() * 2 * std::numbers::pi;
  const double a = std::max(m_pivotAccel, pivot::kMinAccelRotPerS2) * 2 * std::numbers::pi;
  if (v * (goal.pivot - now.pivot) >= 0) {
    return now.pivot;
  }
  return now.pivot + v * std::abs(v) / (2 * a);
}

double Superstructure::WristFeedforward(const arm::ArmState& s, const arm::Payload& payload) {
  return -arm::WristGravityTorque(s, payload) / wrist::kGearRatio * wrist::kVoltsPerRotorNm;
}

// ----------------------------------------------------------------------------------- machines
void Superstructure::UpdateGoalMachine(bool enabled) {
  auto& in = m_goalMachine.In();
  in.enabled = enabled;
  in.stopAll = m_stopAll;
  in.stationPressed = m_operator.stationPressed;
  in.stationReleased = m_operator.stationReleased;
  in.groundPressed = m_operator.groundPressed;
  in.groundReleased = m_operator.groundReleased;
  in.l1Pressed = m_operator.l1Pressed;
  in.l2Pressed = m_operator.l2Pressed;
  in.l3Pressed = m_operator.l3Pressed;
  in.l4Pressed = m_operator.l4Pressed;
  in.algaeHighPressed = m_operator.algaeHighPressed;
  in.algaeLowPressed = m_operator.algaeLowPressed;
  in.algaeGroundPressed = m_operator.algaeGroundPressed;
  in.processorPressed = m_operator.processorPressed;
  in.bargePressed = m_operator.bargePressed;
  in.stowPressed = m_operator.stowPressed;
  in.autoRequest = m_autoRequest;
  in.hasCoral = HasCoral();
  in.hasAlgae = HasAlgae();
  in.pieceReleased = m_pieceReleased;
  m_goalMachine.Settle();
}

void Superstructure::UpdateArmMachine(bool enabled) {
  const sp::Setpoint& goal = CurrentSetpoint();
  const arm::ArmState target = goal.State();
  m_pivotNear = PivotNearGoal();
  const bool atGoal = m_atGoalDebouncer.Calculate(
      m_pivotNear && m_pivot.AtPosition(ToRotations(target.pivot)) &&
      m_elevator.AtPosition(target.extension) && m_wrist.AtPosition(ToRotations(target.wrist)));
  const ArmPhase before = m_armMachine.Current();
  auto& in = m_armMachine.In();
  in.enabled = enabled;
  in.pivotNear = m_pivotNear;
  in.extensionSafe = m_elevator.Position() <= m_overlap.swingStartExtension;
  in.reefClear = m_reefClear;
  in.atGoal = atGoal;
  m_armMachine.Settle();
  if (m_armMachine.Is(ArmPhase::RETRACTING) && before != ArmPhase::RETRACTING) {
    m_retractHoldPivot = m_pivot.Position();
  }
}

void Superstructure::UpdateRollerMachine(bool enabled) {
  const Goal g = GetGoal();
  const Rollers before = m_rollerMachine.Current();
  auto& in = m_rollerMachine.In();
  in.enabled = enabled;
  in.scoreHeld = m_operator.scoreHeld;
  in.ejectHeld = m_operator.ejectHeld;
  in.autoScore = m_autoScore;
  in.hasCoral = HasCoral();
  in.hasAlgae = HasAlgae();
  in.wantCoral = g == Goal::INTAKE_STATION || g == Goal::INTAKE_GROUND;
  in.wantAlgae =
      g == Goal::INTAKE_ALGAE_LOW || g == Goal::INTAKE_ALGAE_HIGH || g == Goal::INTAKE_ALGAE_GROUND;
  in.coralScorePose = IsCoralScorePose();
  in.algaeScorePose = IsAlgaeScorePose();
  in.armAtGoal = AtGoal();
  m_rollerMachine.Settle();
  // A piece left the end effector at a scoring pose: the goal machine sends the arm home next loop.
  const bool coralOut =
      before == Rollers::SCORING_CORAL && m_rollerMachine.Is(Rollers::IDLE) && !HasCoral();
  const bool algaeOut =
      before == Rollers::SCORING_ALGAE && m_rollerMachine.Is(Rollers::IDLE) && !HasAlgae();
  m_pieceReleased = coralOut || algaeOut;
  if (m_pieceReleased) {
    m_scored++;
  }
}

// ------------------------------------------------------------------------------------ outputs
void Superstructure::ApplyArm() {
  if (m_armMachine.Is(ArmPhase::IDLE)) {
    m_pivot.Off();
    m_elevator.Off();
    m_wrist.Off();
    return;
  }
  const arm::ArmState goal = CurrentSetpoint().State();
  const arm::ArmState now = Measured();
  // Gravity feedforward at the measured pose (the CAD mass model, ArmKinematics.h).
  // The held piece adds to the loads (coral 1.5 lb, algae 1.4 lb at their spots in the end
  // effector).
  const arm::Payload payload = arm::HeldPayload(HasCoral(), HasAlgae());
  const double pivotFf = PivotFeedforward(now, payload);
  // Anti-tip: the pivot's acceleration for this pose (its reaction on the frame may use at most
  // half the room the robot's balance has left), within the configured profile.
  m_mass = anti_tip::Compute(now, payload);
  m_pivotAccel = std::clamp(anti_tip::MaxPivotAccel(m_mass) / (2 * std::numbers::pi),
                            pivot::kMinAccelRotPerS2, pivot::kAccelRotPerS2);
  const bool rearBarge = GetGoal() == Goal::PREP_BARGE && m_backSide;
  if (GetGoal() == Goal::PREP_BARGE) {
    // Keep the pivot's reaction down while the drivetrain and wrist are also moving.
    constexpr double kBargePivotAccelRotPerS2 = 1.55;
    m_pivotAccel = std::min(m_pivotAccel, kBargePivotAccelRotPerS2);
  }
  const double elevatorFf = ElevatorFeedforward(now, payload);
  const double wristFf = WristFeedforward(now, payload);
  const double safeExtension = std::min(goal.extension, sp::kSafeExtensionM - 0.04);
  // RETRACTING: the elevator and wrist move once the whole move, or the retract on its own, is
  // clear at the reef (UpdateReef).
  const bool retractMoves = m_reefClear || m_retractClear;
  if ((retractMoves && !m_knockHold) || !m_armMachine.Is(ArmPhase::RETRACTING)) {
    m_reefHoldValid = false;
  }
  const double swingWrist = SwingWristAngle(now, goal, std::max(now.extension, safeExtension),
                                            HasAlgae(), PivotStop(now, goal));
  // Leaving the reef over the back: the wrist stays where it was until the pivot is out from over
  // the branches.
  const bool holdWrist = HoldWristOverReef(now, goal);
  if (holdWrist && !m_wristHeld) {
    m_wristHeldAt = now.wrist;
  }
  m_wristHeld = holdWrist;
  const double travelWrist = holdWrist ? m_wristHeldAt : swingWrist;
  // Where the elevator and wrist stopped when the arm had to hold at the reef (kept until it
  // moves).
  const auto holdReefPose = [this](const arm::ArmState& at) {
    if (!m_reefHoldValid) {
      m_reefHoldExtension = at.extension;
      m_reefHoldWrist = at.wrist;
      m_reefHoldValid = true;
    }
  };
  // The elevator and wrist toward (extension, wristTarget), held inside the extension limit
  // (ArmReach.h) with the pivot on its way to pivotTarget.
  const auto command = [&](double pivotTarget, double extension, double wristTarget) {
    const auto plan = arm_reach::Next({.now = now,
                                       .pivotVelocity = m_pivot.Velocity() * kTwoPi,
                                       .pivotTarget = pivotTarget,
                                       .extension = extension,
                                       .wristTarget = wristTarget,
                                       .goalWrist = goal.wrist,
                                       .rearBarge = rearBarge,
                                       .holdingAlgae = HasAlgae()});
    m_elevator.SetPosition(plan.extension, elevatorFf);
    if (rearBarge) {
      // The loaded wrist turns nearly a quarter rotation as the chassis backs toward the net.
      m_wrist.SetPosition(ToRotations(plan.wrist), wristFf, 1.05, 4.5);
    } else {
      m_wrist.SetPosition(ToRotations(plan.wrist), wristFf);
    }
  };
  switch (m_armMachine.Current()) {
    case ArmPhase::RETRACTING:
      // The pivot holds, or (back L4 at the reef) tilts forward out from over it.
      if (m_reefTilt && !m_knockHold) {
        m_retractHoldPivot = ToRotations(sp::kBackExitPivotDeg * arm::kDeg);
      }
      if (m_knockHold) {
        // Sweeping the reef algae off (SetKnockReefAlgae): pivot and wrist as they scored, the
        // elevator straight in, the end effector coming down the reef's face through the algae.
        // Tilted a little off the scoring angle: straight down, the end effector grazes the
        // branch it just scored on.
        holdReefPose(now);
        const double knockPivot = m_retractHoldPivot - sp::kKnockTiltDeg / 360.0;
        m_pivot.SetPosition(knockPivot, pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
        command(knockPivot * kTwoPi, safeExtension, m_reefHoldWrist);
        break;
      }
      m_pivot.SetPosition(m_retractHoldPivot, pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
      if (retractMoves) {
        command(m_retractHoldPivot * kTwoPi, safeExtension, travelWrist);
      } else {
        // Still at the reef: the elevator and wrist hold too (coming in, the end effector would
        // slide down the elevator through a high algae under L4).
        holdReefPose(now);
        command(
            m_retractHoldPivot * kTwoPi,
            m_reefTilt ? std::min(m_reefHoldExtension, m_reefTiltExtension) : m_reefHoldExtension,
            m_reefHoldWrist);
      }
      break;
    case ArmPhase::SWINGING:
      m_pivot.SetPosition(ToRotations(goal.pivot), pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
      command(goal.pivot, safeExtension, travelWrist);
      break;
    case ArmPhase::EXTENDING:
    case ArmPhase::HOLDING:
    default:
      m_pivot.SetPosition(ToRotations(goal.pivot), pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
      command(goal.pivot, goal.extension, goal.wrist);
      break;
  }
}

void Superstructure::ApplyRollers() {
  if (!frc::DriverStation::IsEnabled()) {
    m_endEffector.Off();
    return;
  }
  const Goal g = GetGoal();
  double coral = HasCoral() ? ee::kCoralHoldVolts : 0.0;
  double algae = HasAlgae() ? ee::kAlgaeHoldVolts : 0.0;
  // Scoring and ejecting push a coral out past the CANranges, which otherwise stop the wheels.
  bool coralIgnoreLimits = false;
  switch (m_rollerMachine.Current()) {
    case Rollers::INTAKING_CORAL: {
      coral = g == Goal::INTAKE_GROUND ? ee::kCoralGroundIntakeVolts : ee::kCoralStationIntakeVolts;
      // A CANrange has the coral coming in: the rest of the way at index speed, so the CANrange
      // at the other end stops it (the Talon's limit) right in the middle. Seen by one end only,
      // toward the other (a coral the end effector came down onto may lie past the middle).
      if (m_endEffector.CoralSeen()) {
        const int side = m_endEffector.CoralSide();
        coral =
            side != 0 ? side * ee::kCoralIndexVolts : std::copysign(ee::kCoralIndexVolts, coral);
      }
      break;
    }
    case Rollers::INTAKING_ALGAE:
      algae = ee::kAlgaeIntakeVolts;
      break;
    case Rollers::SCORING_CORAL:
      coral = g == Goal::PREP_L1 ? ee::kCoralL1ScoreVolts : ee::kCoralScoreVolts;
      // Back-side levels: out of the far end (the wheels turning the pulling-in way).
      if (CurrentSetpoint().farEnd) {
        coral = -coral;
      }
      coralIgnoreLimits = true;
      break;
    case Rollers::SCORING_ALGAE:
      algae = g == Goal::PREP_BARGE ? ee::kAlgaeBargeVolts : ee::kAlgaeProcessorVolts;
      break;
    case Rollers::EJECTING:
      coral = algae = ee::kEjectVolts;
      coralIgnoreLimits = true;
      break;
    case Rollers::IDLE:
    default:
      break;
  }
  m_endEffector.SetVoltages(coral, algae, coralIgnoreLimits);
}

void Superstructure::Periodic() {
  const bool enabled = frc::DriverStation::IsEnabled();
  if (!enabled) {
    m_operator = {};
    m_autoScore = false;
  }
  // Goal first (driver and auto requests are events: used by the first step only), then the arm
  // sequence toward that goal, then the rollers.
  UpdateGoalMachine(enabled);
  UpdateReef();  // for the goal just set
  UpdateArmMachine(enabled);
  UpdateRollerMachine(enabled);
  ApplyArm();
  ApplyRollers();

  // Slow phases are reported, never acted on.
  const bool armSlow = !m_armMachine.Is(ArmPhase::HOLDING) && !m_armMachine.Is(ArmPhase::IDLE) &&
                       m_armMachine.StateTime() > kArmSlowWarnSeconds;
  const bool scoreSlow =
      (m_rollerMachine.Is(Rollers::SCORING_CORAL) || m_rollerMachine.Is(Rollers::SCORING_ALGAE)) &&
      m_rollerMachine.StateTime() > kScoreSlowWarnSeconds;
  m_armSlowAlert.Set(armSlow);
  m_scoreSlowAlert.Set(scoreSlow);
  m_faultLog.Set(armSlow     ? "Arm has not reached its goal"
                 : scoreSlow ? "Piece has not left the end effector"
                             : "");
  // One-loop requests are used up.
  m_autoRequest.clear();
  m_stopAll = false;
  Publish();
  logging::LoggedTracer::Record("Superstructure");
}

void Superstructure::Publish() {
  const auto& goal = CurrentSetpoint();
  const arm::ArmState now = Measured();
  m_goalLog.Set(std::string{m_goalMachine.StateName()});
  m_armPhaseLog.Set(std::string{m_armMachine.StateName()});
  m_rollersLog.Set(std::string{m_rollerMachine.StateName()});
  m_goalPivotLog.Set(goal.pivotDeg);
  m_goalExtensionLog.Set(goal.extensionM);
  m_goalWristLog.Set(goal.wristDeg);
  m_pivotLog.Set(now.pivot / arm::kDeg);
  m_extensionLog.Set(now.extension);
  m_wristLog.Set(now.wrist / arm::kDeg);
  m_armHeightLog.Set(arm::ArmTopHeight(now));
  m_atGoalLog.Set(AtGoal());
  m_readyLog.Set(ReadyToScore());
  m_scoredLog.Set(m_scored);
  m_componentsLog.Set(
      std::vector<frc::Pose3d>{arm::ComponentPose(now, arm::Component::kFixedStage),
                               arm::ComponentPose(now, arm::Component::kStage1),
                               arm::ComponentPose(now, arm::Component::kCarriage),
                               arm::ComponentPose(now, arm::Component::kEndEffector)});
}

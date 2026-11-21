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
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/Joint.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/AntiTip.h"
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

const sp::Setpoint& Superstructure::SetpointFor(Goal goal, bool back) {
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
      return sp::kBarge;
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
                                       double extension, bool holdingAlgae) {
  const auto clear = [&](double pivot, double wrist) {
    return arm::EndEffectorClearance({pivot, extension, wrist}, holdingAlgae) >=
           sp::kSwingClearanceM;
  };
  constexpr int kSamples = 12;
  for (int i = 0; i <= kSamples; i++) {
    const double t = static_cast<double>(i) / kSamples;
    // Turning to the goal angle where the pivot is now, then swinging with it.
    if (!clear(now.pivot, now.wrist + (goal.wrist - now.wrist) * t) ||
        !clear(now.pivot + (goal.pivot - now.pivot) * t, goal.wrist)) {
      return sp::kWristTravelDeg * arm::kDeg;
    }
  }
  return goal.wrist;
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
  const double pivotError = std::abs(m_pivot.Position() - ToRotations(target.pivot)) * 360.0;
  // Hysteresis: near inside 6 deg, far again only beyond 10 deg.
  if (pivotError <= m_overlap.extendWithinDeg) {
    m_pivotNear = true;
  } else if (pivotError > m_overlap.extendWithinDeg + (sp::kPivotFarDeg - sp::kPivotNearDeg)) {
    m_pivotNear = false;
  }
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
  // The held piece adds to the loads (coral 1.5 lb, algae 1.4 lb at their spots in the end effector).
  const arm::Payload payload = arm::HeldPayload(HasCoral(), HasAlgae());
  const double pivotFf = PivotFeedforward(now, payload);
  // Anti-tip: the pivot's acceleration for this pose (its reaction on the frame may use at most
  // half the room the robot's balance has left), within the configured profile.
  m_mass = anti_tip::Compute(now, payload);
  m_pivotAccel = std::clamp(anti_tip::MaxPivotAccel(m_mass) / (2 * std::numbers::pi),
                            pivot::kMinAccelRotPerS2, pivot::kAccelRotPerS2);
  const double elevatorFf = ElevatorFeedforward(now, payload);
  const double wristFf = WristFeedforward(now, payload);
  const double safeExtension = std::min(goal.extension, sp::kSafeExtensionM - 0.04);
  if (m_reefClear || !m_armMachine.Is(ArmPhase::RETRACTING)) {
    m_reefHoldValid = false;
  }
  const double swingWrist =
      SwingWristAngle(now, goal, std::max(now.extension, safeExtension), HasAlgae());
  switch (m_armMachine.Current()) {
    case ArmPhase::RETRACTING:
      m_pivot.SetPosition(m_retractHoldPivot, pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
      // Still at the reef: the elevator and wrist hold too (coming in, the end effector slides down the
      // elevator through a high algae under L4).
      if (m_reefClear) {
        m_elevator.SetPosition(safeExtension, elevatorFf);
      } else {
        if (!m_reefHoldValid) {
          m_reefHoldExtension = now.extension;
          m_reefHoldWrist = now.wrist;
          m_reefHoldValid = true;
        }
        m_elevator.SetPosition(m_reefHoldExtension, elevatorFf);
      }
      m_wrist.SetPosition(ToRotations(m_reefClear ? swingWrist : m_reefHoldWrist), wristFf);
      break;
    case ArmPhase::SWINGING:
      m_pivot.SetPosition(ToRotations(goal.pivot), pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
      m_elevator.SetPosition(safeExtension, elevatorFf);
      m_wrist.SetPosition(ToRotations(swingWrist), wristFf);
      break;
    case ArmPhase::EXTENDING:
    case ArmPhase::HOLDING:
    default:
      m_pivot.SetPosition(ToRotations(goal.pivot), pivotFf, pivot::kCruiseRotPerS, m_pivotAccel);
      m_elevator.SetPosition(goal.extension, elevatorFf);
      m_wrist.SetPosition(ToRotations(goal.wrist), wristFf);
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
      // at the other end stops it (the Talon's limit) right in the middle.
      if (m_endEffector.CoralSeen()) {
        coral = std::copysign(ee::kCoralIndexVolts, coral);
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

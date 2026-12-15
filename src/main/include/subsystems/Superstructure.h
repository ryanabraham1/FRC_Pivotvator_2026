// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <numbers>

#include "subsystems/AntiTip.h"
#include "subsystems/ReefClearance.h"

#include <string>
#include <string_view>
#include <vector>

#include <frc/Alert.h>
#include <frc/filter/Debouncer.h>
#include <frc/geometry/Pose3d.h>

#include "commands/MayhemObserver.h"
#include "commands/MayhemProject.h"
#include "logging/Logger.h"
#include "subsystems/arm/ArmComponents.h"
#include "subsystems/arm/ArmKinematics.h"
#include "subsystems/arm/ArmSetpoints.h"

class Joint;
class EndEffector;

/**
 * Runs the robot's three Mayhem state machines (robot.mayhem.json, spec in
 * tools/mayhem/machines.json) and drives the arm and rollers from their states:
 *  - Superstructure: the goal (stowed, an intake pose, or a scoring pose), from driver buttons and
 *    auto requests; getting a piece or scoring it brings it home.
 *  - ArmSequence: how the arm gets there safely (elevator in before a long pivot swing).
 *  - EndEffector: what the rollers do (intake, hold, score, eject).
 * Each loop: SetOperatorInputs() and the auto's requests, then Periodic().
 */
class Superstructure {
 public:
  using Goal = mayhem_generated::Superstructure::State;
  using ArmPhase = mayhem_generated::ArmSequence::State;
  using Rollers = mayhem_generated::EndEffector::State;

  Superstructure(Joint& pivot, Joint& elevator, Joint& wrist, EndEffector& endEffector);

  /** The driver's buttons this loop: presses/releases are edges, helds are levels. */
  struct OperatorInputs {
    bool stationPressed = false, stationReleased = false;  // left trigger
    bool groundPressed = false, groundReleased = false;    // left bumper
    bool l1Pressed = false, l2Pressed = false, l3Pressed = false, l4Pressed = false;  // A B X Y
    bool algaeHighPressed = false, algaeLowPressed = false;  // D-pad up / down
    bool algaeGroundPressed = false;                         // D-pad left
    bool processorPressed = false;                           // D-pad right
    bool bargePressed = false;                               // left stick
    bool stowPressed = false;                                // back
    bool scoreHeld = false;                                  // right trigger
    bool ejectHeld = false;                                  // right stick
  };
  /** Call once per loop before Periodic(); all false while disabled or during an auto. */
  void SetOperatorInputs(const OperatorInputs& inputs) { m_operator = inputs; }

  // Autonomous requests, applied by the next Periodic().
  /** Ask for a goal by its name in the Superstructure machine's autoRequest input ("L4", ...). */
  void Request(std::string_view goal) { m_autoRequest = std::string{goal}; }
  void SetAutoScore(bool scoring) { m_autoScore = scoring; }
  /** Everything home and off (the auto ended or failed, or test mode started). */
  void StopAll() {
    m_stopAll = true;
    m_autoScore = false;
  }

  /** Ticks the state machines and drives the mechanisms. Call once per loop, after the inputs. */
  void Periodic();

  Goal GetGoal() const { return m_goalMachine.Current(); }
  ArmPhase GetArmPhase() const { return m_armMachine.Current(); }
  Rollers GetRollers() const { return m_rollerMachine.Current(); }
  std::string_view GoalName() const { return m_goalMachine.StateName(); }
  std::string_view ArmPhaseName() const { return m_armMachine.StateName(); }
  std::string_view RollersName() const { return m_rollerMachine.StateName(); }
  /** {@code back}: the L2-L4 pose over the back of the robot. */
  static const arm_setpoints::Setpoint& SetpointFor(Goal goal, bool back = false,
                                                    bool staged = false);
  const arm_setpoints::Setpoint& CurrentSetpoint() const {
    return SetpointFor(GetGoal(), m_backSide, m_stagedAlgae);
  }

  /**
   * Where the robot is relative to the nearest reef face (bumper gap, m, and how the arm faces it).
   * Works out the gaps the rest of the arm's move would reach into the reef from
   * (ReefClearance.h): the arm only starts a long move from a free gap, and ReefFreeGap() says how
   * far the robot may move in or out meanwhile.
   */
  void SetReefContext(double gap, const reef_clearance::Facing& facing);
  /** The arm is well into where the nearest face's algae sits: that algae has been knocked off. */
  bool ReefAlgaeDisplaced() const { return m_algaeDisplaced; }
  /** The free stretch of reef gaps around the robot's for the rest of the arm's move (m). */
  reef_clearance::Interval ReefFreeGap() const {
    // Sweeping the algae off (SetKnockReefAlgae): the robot stays where it was when the sweep
    // began until the end effector has come down through it.
    return m_knockHold ? reef_clearance::Interval{m_reefFree.lo,
                                                  std::min(m_reefFree.hi, m_knockHoldGap + 0.01)}
                       : m_reefFree;
  }
  /**
   * The end effector is coming down the reef's face through its algae (SetKnockReefAlgae): the
   * robot is to stay put, heading included, until it is through.
   */
  bool KnockingReefAlgae() const { return m_knockHold; }
  /**
   * Autos: the reef algae in the arm's way is to be swept off. Leaving a back-side L4, the
   * algae then does not count as in the way, and the robot stays put while the end effector
   * comes down the reef's face through it (out from the reef, which is what takes it off its
   * branches), so the L3 branches under it are free for a coral.
   */
  void SetKnockReefAlgae(bool knock) { m_knockReefAlgae = knock; }
  /** A wrist turn: from pose {@code at} (its wrist angle) to {@code toWrist} (rad). */
  struct WristTurn {
    arm::ArmState at;
    double toWrist = 0;
  };
  /**
   * The rest of the move (robot frame), for the reef check: the poses it goes through, and the
   * poses the wrist may be anywhere on a turn at. The first retractPoses poses and retractTurns
   * turns are the retract (the elevator in, the pivot holding).
   */
  struct ArmPath {
    std::vector<arm::ArmState> poses;
    std::vector<WristTurn> turns;
    std::size_t retractPoses = 0;
    std::size_t retractTurns = 0;
  };
  ArmPath RemainingArmPath() const;
  /** Where the pivot stops if it is swinging away from {@code goal} (rad). */
  double PivotStop(const arm::ArmState& now, const arm::ArmState& goal) const;
  /** The whole robot's mass state at the measured arm pose (anti-tip). */
  const anti_tip::MassState& Mass() const { return m_mass; }
  /** The same with the arm at its goal pose (what the robot must be able to stop with). */
  anti_tip::MassState GoalMass() const {
    return anti_tip::Compute(CurrentSetpoint().State(), arm::HeldPayload(HasCoral(), HasAlgae()));
  }
  /** The pivot's current profile acceleration (rad/s^2) and whether it is swinging. */
  double PivotAccelRad() const { return m_pivotAccel * 2 * std::numbers::pi; }
  bool PivotSwinging() const { return !m_pivotNear; }
  /**
   * Whether the pivot counts as at its goal's angle (the arm moves its elevator and wrist there,
   * without the swing sequence): within {@code withinDeg}, and once near, until beyond it by the
   * near/far hysteresis.
   */
  static bool PivotNear(bool wasNear, double pivotErrorDeg, double withinDeg);
  /**
   * How much the arm's motions overlap (characterization): the pivot may start swinging once the
   * elevator is in under {@code swingStartExtension} (m; it keeps coming in to the swing
   * extension), and the elevator starts out once the pivot is within {@code extendWithinDeg}.
   */
  struct Overlap {
    double swingStartExtension = arm_setpoints::kSwingStartExtensionM;
    double extendWithinDeg = arm_setpoints::kPivotNearDeg;
  };
  void SetOverlap(const Overlap& overlap) { m_overlap = overlap; }
  /** Score L2/L3 over the back (out of the end effector's far end), not the front. */
  void SetBackSide(bool back) { m_backSide = back; }
  /** Ground algae: take it off a staged coral (ArmSetpoints.h kAlgaeStaged), not the carpet. */
  void SetStagedAlgae(bool staged) { m_stagedAlgae = staged; }
  bool BackSide() const { return m_backSide; }
  /** The side the auto asked for (prepL2-L4 front, prepL4Back back). */
  void SetAutoBackSide(bool back) { m_autoBackSide = back; }
  bool AutoBackSide() const { return m_autoBackSide; }

  bool HasCoral() const;
  /** A coral CANrange sees a coral (one coming in, or held). */
  bool CoralSeen() const;
  bool HasAlgae() const;
  /** The arm is holding the goal pose. */
  bool AtGoal() const { return m_armMachine.Is(ArmPhase::HOLDING); }
  /** The pivot is at the goal angle and the elevator and wrist are nearly there. */
  bool NearGoal() const;
  /** Pieces scored (coral or algae released at a scoring pose) since boot. */
  int ScoredCount() const { return m_scored; }
  /** Measured joint angles. */
  arm::ArmState Measured() const;
  /** How high the arm reaches right now (m); drive speed is limited as it rises. */
  double ArmHeight() const { return arm::ArmTopHeight(Measured()); }
  /** Ready-to-score light: holding a piece at a scoring pose. */
  bool ReadyToScore() const;

  static std::string_view ToString(Goal goal) {
    return mayhem_generated::Superstructure::Machine::Name(goal);
  }

  /** Volts each joint needs to hold the arm still against gravity at {@code state}. */
  static double PivotFeedforward(const arm::ArmState& state, const arm::Payload& payload = {});
  static double ElevatorFeedforward(const arm::ArmState& state, const arm::Payload& payload = {});
  static double WristFeedforward(const arm::ArmState& state, const arm::Payload& payload = {});
  /**
   * Wrist angle (rad) to hold while the pivot swings from {@code now} to {@code goal} with the
   * elevator at {@code extension}: the goal angle if the end effector (and a held algae) stays
   * clear of the carpet and bumpers turning there and swinging with it, else in line with the
   * elevator (the CAD stow angle), turning once the pivot has arrived.
   */
  static double SwingWristAngle(const arm::ArmState& now, const arm::ArmState& goal,
                                double extension, bool holdingAlgae, double pivotStop);

 private:
  void UpdateGoalMachine(bool enabled);
  void UpdateArmMachine(bool enabled);
  void UpdateRollerMachine(bool enabled);
  void ApplyArm();
  void ApplyRollers();
  bool IsCoralScorePose() const;
  bool IsAlgaeScorePose() const;
  void Publish();

  Joint& m_pivot;
  Joint& m_elevator;
  Joint& m_wrist;
  EndEffector& m_endEffector;

  OperatorInputs m_operator;
  std::string m_autoRequest;
  bool m_autoScore = false, m_stopAll = false;
  bool m_pieceReleased = false;
  int m_scored = 0;
  bool m_pivotNear = false;
  /** PivotNear for the goal set now (m_pivotNear is the arm machine's, from its last update). */
  bool PivotNearGoal() const;
  bool m_everEnabled = false;
  bool m_reefClear = true;
  /** RETRACTING, the whole move not yet clear: the retract on its own is (UpdateReef). */
  bool m_retractClear = false;
  bool m_reefTilt = false;
  double m_reefTiltExtension = 0;
  bool m_algaeDisplaced = false;
  /** The arm this far (m) into a reef algae's sphere has pushed it off. */
  static constexpr double kAlgaeDisplacedDepthM = 0.06;
  bool HoldWristOverReef(const arm::ArmState& now, const arm::ArmState& goal) const;
  bool m_wristHeld = false;
  double m_wristHeldAt = 0;
  reef_clearance::Interval m_reefFree{-1e9, 1e9};
  bool m_knockReefAlgae = false, m_knockHold = false;
  /** The reef gap when the sweep began (m). */
  double m_knockHoldGap = 0;
  double m_reefGap = 1e9;
  std::string_view m_reefClearedFor;
  reef_clearance::Facing m_reefFacing;
  void UpdateReef();
  anti_tip::MassState m_mass{anti_tip::kBaseMassKg, 0, 0.14, 4.0};
  double m_pivotAccel = 0.0;
  Overlap m_overlap;
  bool m_backSide = false;
  bool m_stagedAlgae = false;
  bool m_autoBackSide = false;
  bool m_reefHoldValid = false;
  double m_reefHoldExtension = 0;
  double m_reefHoldWrist = 0;
  double m_retractHoldPivot = 0;  // rotations: where the pivot waits while the elevator comes in

  MayhemObserver m_goalObserver{"Superstructure"}, m_armObserver{"ArmSequence"},
      m_rollerObserver{"EndEffector"};
  mayhem_generated::Superstructure::Machine m_goalMachine;
  mayhem_generated::ArmSequence::Machine m_armMachine;
  mayhem_generated::EndEffector::Machine m_rollerMachine;

  frc::Debouncer m_atGoalDebouncer{0.04_s, frc::Debouncer::DebounceType::kRising};
  static constexpr double kArmSlowWarnSeconds = 3.0;
  static constexpr double kScoreSlowWarnSeconds = 1.5;
  frc::Alert m_armSlowAlert{"Arm: has not reached its goal.", frc::Alert::AlertType::kWarning};
  frc::Alert m_scoreSlowAlert{"End effector: piece has not left.", frc::Alert::AlertType::kWarning};

  logging::Output<std::string> m_goalLog{"Superstructure/Goal"};
  logging::Output<std::string> m_armPhaseLog{"Superstructure/ArmPhase"};
  logging::Output<std::string> m_rollersLog{"Superstructure/EndEffector"};
  logging::Output<double> m_goalPivotLog{"Superstructure/GoalPivotDegrees"};
  logging::Output<double> m_goalExtensionLog{"Superstructure/GoalExtensionMeters"};
  logging::Output<double> m_goalWristLog{"Superstructure/GoalWristDegrees"};
  logging::Output<double> m_pivotLog{"Superstructure/PivotDegrees"};
  logging::Output<double> m_extensionLog{"Superstructure/ExtensionMeters"};
  logging::Output<double> m_wristLog{"Superstructure/WristDegrees"};
  logging::Output<double> m_armHeightLog{"Superstructure/ArmHeightMeters"};
  logging::Output<bool> m_atGoalLog{"Superstructure/AtGoal"};
  logging::Output<bool> m_readyLog{"Superstructure/ReadyToScore"};
  logging::Output<double> m_scoredLog{"Superstructure/Scored"};
  /** The arm's three moving parts as AdvantageScope components (measured), robot frame. */
  logging::Output<std::vector<frc::Pose3d>> m_componentsLog{"Superstructure/Components"};
  logging::Output<std::string> m_faultLog{"Superstructure/Fault"};
};

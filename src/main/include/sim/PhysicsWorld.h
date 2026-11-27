// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <string>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Translation3d.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include "logging/Logger.h"
#include "mayhem/sim/battery.hpp"
#include "mayhem/sim/canrange.hpp"
#include "mayhem/sim/cylinder_pieces.hpp"
#include "mayhem/sim/field.hpp"
#include "mayhem/sim/game_pieces.hpp"
#include "mayhem/sim/mechanisms.hpp"
#include "mayhem/sim/swerve.hpp"
#include "mayhem/sim/talonfx.hpp"
#include "subsystems/arm/ArmKinematics.h"

namespace sim {

/** The simulated mechanisms, one plant each. */
enum class Mechanism { kPivot, kElevator, kWrist, kCoralRollers, kAlgaeRoller };

/**
 * The drivetrain's side of the simulation. Phoenix applies the drivetrain's request and samples
 * odometry on its 250 Hz odometry thread; the world calls this every 4 ms of simulated time
 * instead.
 */
class DriveHooks {
 public:
  virtual ~DriveHooks() = default;
  virtual void ControlTick(double fpgaSeconds) = 0;
};

/** Perturbations of the nominal robot, for Monte Carlo runs. */
struct Perturbation {
  double massScale = 1, muScale = 1, batteryResistanceScale = 1, batteryVoltageOffset = 0;
  double startX = 0, startY = 0, startYaw = 0;
  double visionNoise = 0.02;
  /** Multiplies the human player's coral station delay. */
  double stationDelayScale = 1;
};

/** What happened during a run, for tests, the Mayhem sim proof and Monte Carlo reports. */
struct Metrics {
  // Field names the Mayhem review probe reads: shotsFired = pieces released at a scoring pose,
  // intaked = pieces picked up, scoredOwnHub = pieces scored for our alliance.
  int shotsFired = 0, intaked = 0, scoredOwnHub = 0;
  std::array<int, 4> coralScored{};  // L1..L4
  int algaeNet = 0, algaeProcessor = 0, coralMissed = 0, algaeMissed = 0;
  int points = 0, autoPoints = 0;
  bool left = false;  // left the starting zone in auto
  int wallHits = 0, reefHits = 0, obstacleHits = 0;
  /** The end effector (or a held algae) driven into the carpet or the bumpers. */
  int armHits = 0;
  /** The elevator or end effector driven into a reef's branches (inside the branch tips). */
  int armReefHits = 0;
  /** Reef algae the end effector knocked off the pipes instead of taking. */
  int algaeKnockedOff = 0;
  /**
   * Times the end effector (or the coral in it) was pushed into a reef algae toward the reef: it
   * is wedged against the pipes behind it, so it stays, and a coral cannot go past it.
   */
  int algaePressed = 0;
  /** Corals let go at a branch an algae still sat on (they don't go on). */
  int coralBlockedByAlgae = 0;
  /** Staged algae knocked off their coral (picking up a staged coral does this on purpose). */
  int stagedAlgaeKnockedOff = 0;
  double minArmClearance = 1;
  double maxImpulse = 0, worstWallImpulse = 0;
  double beachedSeconds = 0, maxTiltDeg = 0, minBatteryVolts = 99, maxTotalCurrent = 0;
  /** The furthest the end effector has been beyond the frame perimeter (m; 2025 G415: 18 in). */
  double maxReachM = 0;
  /** Smallest margin of the CoM inside the wheels' support polygon (m; negative: tipping). */
  double minSupportMargin = 1, minSupportMarginAt = 0;
  /** Time with fewer than three wheels down or the CoM outside them (s). */
  double unsupportedSeconds = 0;
  bool tippedOver = false, brownedOut = false;
  std::map<std::string, int> contacts;
  /** Each hit or event worth reading: "<what> at t=<s> robot (x, y, heading) ...", in order. */
  std::vector<std::string> hits;
  /** Each score: "<piece> <where> at t=<s>". */
  std::vector<std::string> scores;
};

/**
 * The simulated robot and field: mayhem::sim (vendored from Mayhem) running the drivetrain, the
 * pivot / elevator / wrist (coupled through the CAD mass model), the rollers, the battery, the
 * REEFSCAPE field and every coral and algae, on simulated time. The robot code keeps commanding its
 * real Phoenix devices; each loop the world reads every motor's applied control into Mayhem's
 * TalonFX emulator (configured from the same TalonFXConfiguration) and steps 20 x 1 ms.
 *
 * Exists only in simulation: created by the first Get(), destroyed with the robot.
 */
class PhysicsWorld {
 public:
  static PhysicsWorld& Get();
  static bool Exists();
  static void Destroy();
  static void SetNextPerturbation(const Perturbation& p);
  /** Whether the next world has the REEFSCAPE field (walls, reefs, stations, pieces) or is an
   * empty carpet (unit tests of robot logic). */
  static void SetNextFieldEnabled(bool enabled);
  bool FieldEnabled() const { return m_fieldEnabled; }

  void AttachMotor(Mechanism mechanism, ctre::phoenix6::hardware::TalonFX& device,
                   const ctre::phoenix6::configs::TalonFXConfiguration& config,
                   const mayhem::sim::DcMotor& trapezoidal, const mayhem::sim::DcMotor& foc);
  const mayhem::sim::TalonFx& Motor(const ctre::phoenix6::hardware::TalonFX& device) const;
  /** Characterization: a mechanism's Motion Magic cruise / acceleration on its emulated Talons. */
  void SetMotionMagic(Mechanism mechanism, double cruise, double acceleration);
  /** Largest stator current of a mechanism's motors as a fraction of their limit (0..1). */
  double StatorFraction(Mechanism mechanism) const;
  double TiltDegrees() const;
  double SupportMargin() const;
  void SetMechanismPosition(const ctre::phoenix6::hardware::TalonFX& device, double rotations);

  mayhem::sim::SwerveSim& Swerve() { return *m_swerve; }
  void SetDriveHooks(DriveHooks* hooks) { m_driveHooks = hooks; }

  /** One robot loop of physics (20 x 1 ms). Called from Robot::SimulationPeriodic. */
  void Step(double loopSeconds);

  frc::Pose2d TruePose() const;
  frc::Pose3d TruePose3d() const;
  void SetTruePose(const frc::Pose2d& pose);
  void OnOdometryReset(const frc::Pose2d& pose);
  void KeepPoseOnReset(bool keep) { m_keepPoseOnReset = keep; }

  /** The arm's true joint angles (the plants, not the encoders). */
  arm::ArmState ArmTrue() const;
  bool HoldsCoral() const { return m_coral.state != Held::kNone; }
  /** Every coral on the field (tests and traces). */
  const mayhem::sim::CylinderPieces& CoralPieces() const { return *m_coralPieces; }
  /** Coral roller position (roller rotations; positive pulls in through the open end). */
  double CoralRollerRotations() const { return m_coralRoller.Position() / (2 * std::numbers::pi); }
  /**
   * What a coral CANrange (open end or far end, across the coral path) last measured (m, 100 Hz):
   * the coral's side if one is in front of it, else the far wheel stack.
   */
  double CoralRangeM(bool openEnd) const {
    const double d = (openEnd ? m_openRange : m_farRange).Distance();
    return std::isfinite(d) ? d : 4.0;
  }
  /** How far the held coral is from centred along its path (m, toward the open end; tests). */
  double HeldCoralOffset() const { return m_coral.s; }
  bool HoldsAlgae() const { return m_algae.state != Held::kNone; }
  /** Puts a coral in the end effector (the match preload). */
  void PreloadCoral();
  /** Puts an algae in the end effector (tests). */
  void PreloadAlgae();
  /** Places a loose coral / algae on the carpet (tests). */
  void PlaceCoral(double x, double y);
  /** Takes the staged coral nearest (x, y) off the field with its algae (another robot took it). */
  void RemoveStagedCoral(double x, double y);
  void PlaceAlgae(double x, double y);
  double BatteryVolts() const { return m_battery.BusVoltage(); }
  const Metrics& GetMetrics() const { return m_metrics; }
  const Perturbation& GetPerturbation() const { return m_perturbation; }
  double SimSeconds() const { return m_time; }
  /** Branch occupancy for an alliance: [face][left?0:1][level L2..L4 = 0..2]. */
  bool BranchScored(bool red, int face, bool left, int level) const;
  /** Loose algae in flight: x, y, z, vx, vy, vz each (tests). */
  std::vector<std::array<double, 6>> GetAlgaeBallsForTest() const {
    std::vector<std::array<double, 6>> out;
    for (const auto& b : m_algaeBalls->Balls()) {
      if (b.state == mayhem::sim::PieceState::Flying) {
        out.push_back({b.position[0], b.position[1], b.position[2], b.velocity[0], b.velocity[1],
                       b.velocity[2]});
      }
    }
    return out;
  }

 private:
  PhysicsWorld();
  struct MotorEntry;
  enum class Held { kNone, kEntering, kSeated, kLeaving };
  struct HeldPiece {
    Held state = Held::kNone;
    double s = 0;  // m from seated, toward the outside
  };
  struct FixedAlgae {
    double x, y, z;
    bool present = true;
    /** The end effector is pressing it further into the reef (counted once per press). */
    bool pressed = false;
  };

  void ReadControls();
  void StepMechanisms(double dt, double bus);
  void ApplyArmLoadToChassis();
  /** What the end effector holds, as a payload on the arm. */
  arm::Payload HeldPayload() const;
  void StepGame(double dt);
  void StepCoral(double dt);
  void StepAlgae(double dt);
  void CheckHeldAlgaeBargeContact();
  void StepAlgaeFlight(double dt);
  // Coral (PhysicsWorldCoral.cpp): every coral is a rigid cylinder (mayhem::sim::CylinderPieces)
  // pushed by the bumpers, the arm and the end effector and stopped by the reef's pipes; the end
  // effector's wheels take one only when it reaches them lined up, and one that goes onto a
  // branch slides down the pipe.
  void SetupCoral();
  void UpdateCoralColliders(double dt);
  /** A loose coral reaching an opening of the coral path, lined up, while the wheels pull that way.
   */
  bool TryIntakeCoral(double volts);
  void StepStation(double dt, double volts);
  /** The reef algae that starts on this face is still there. */
  bool ReefAlgaePresent(bool red, int face) const;
  int m_blockedPiece = -1;
  void StepLooseCoral(double dt);
  void StepCoralOnBranches(double dt);
  /** Out of the wheels through the open end (+1) or the far end (-1). */
  void ReleaseCoral(int side = 1);
  /**
   * A coral (centre c, axis d) whose bore a free branch's tip is going into, lined up with the
   * pipe: onto the branch it goes, sliding down it. Returns true if it did.
   */
  bool TryBranch(int piece, const mayhem::sim::Vec3& c, const mayhem::sim::Vec3& d,
                 const mayhem::sim::Vec3& velocity);
  mayhem::sim::Vec3 CoralDirectionWorld() const;
  mayhem::sim::Vec3 HeldCoralCenter() const;
  void ReleaseAlgae();
  /** End-effector frame (along, up, lateral) to world, and back, at the robot's true pose. */
  mayhem::sim::Vec3 EeToWorld(const arm::ArmState& a, const mayhem::sim::Vec3& e) const;
  mayhem::sim::Vec3 WorldToEe(const arm::ArmState& a, const mayhem::sim::Vec3& w) const;
  void AddPoints(int points, const std::string& what);
  void UpdateMetrics(double dt);
  void Publish();
  MotorEntry* Find(const ctre::phoenix6::hardware::TalonFX& device) const;
  double RollerVolts(Mechanism mechanism) const;
  bool WeAreRed() const;
  /** World point of a robot-frame arm point (x forward, z up) at the robot's true pose. */
  mayhem::sim::Vec3 ArmPointWorld(arm::Point p) const;
  mayhem::sim::Vec3 EndEffectorDirectionWorld() const;

  Perturbation m_perturbation;
  std::vector<std::unique_ptr<MotorEntry>> m_motors;
  mayhem::sim::Arm m_pivotPlant;
  mayhem::sim::Elevator m_elevatorPlant;
  mayhem::sim::Arm m_wristPlant;
  mayhem::sim::Roller m_coralRoller, m_algaeRoller;
  std::unique_ptr<mayhem::sim::SwerveSim> m_swerve;
  mayhem::sim::Battery m_battery;
  mayhem::sim::Terrain m_terrain;
  mayhem::sim::Obstacles m_obstacles;
  std::unique_ptr<mayhem::sim::GamePieces> m_algaeBalls;
  std::vector<bool> m_algaeScoredInNet;
  std::vector<bool> m_algaeTouchingNet;
  int m_robotIndex = 0;
  DriveHooks* m_driveHooks = nullptr;
  bool m_keepPoseOnReset = false;
  bool m_fieldEnabled = true;
  bool m_brownedOut = false;
  bool m_wasBeached = false;
  bool m_wasAuto = false;
  arm::Point m_stowedArmCom;
  double m_time = 0;
  double m_stationTimer = 0;

  HeldPiece m_coral, m_algae;
  /** The gripped algae's centre in the end-effector frame (along, up, lateral). */
  mayhem::sim::Vec3 m_algaeEe{0, 0, 0};
  /** World velocity of the algae seat (robot and arm motion), for what the wheels push or fling. */
  mayhem::sim::Vec3 m_algaeSeatWorld{0, 0, 0}, m_algaeSeatVelocity{0, 0, 0};
  bool m_algaeSeatValid = false;
  bool m_armTouching = false;
  // The arm's momentum and angular momentum (ApplyArmLoadToChassis).
  std::array<arm::Point, 5> m_armPartsPrev{};
  double m_eeAnglePrev = 0;
  std::array<double, 3> m_armMomentum{}, m_armReaction{};
  bool m_armPartsValid = false;
  double m_lastArmReactionTorque = 0;
  bool m_armInReef = false, m_armInBarge = false;
  // Contact slop for the sampled arm outline and the polygonal net surface.
  static constexpr double kArmContactSlopM = 0.007;
  struct ArmFieldOverlap {
    double reef = 0;
    double barge = 0;
  };
  ArmFieldOverlap ArmOverlap(const arm::ArmState& state) const;
  double HeldCoralPostOverlap(const arm::ArmState& state, double offset) const;
  void RecordArmFieldContact(bool reef, bool barge);
  bool m_coralInPost = false;
  double CoralRangeNow(bool openEnd) const;
  /** The two coral CANranges (the coral Talon's remote hardware limits), at their 100 Hz. */
  mayhem::sim::CanRange m_openRange, m_farRange;

  std::unique_ptr<mayhem::sim::CylinderPieces> m_coralPieces;
  /** The field for coral: walls, stations, the reef's base, trough and core (pipes: colliders). */
  mayhem::sim::Obstacles m_coralObstacles;
  int m_coralRobot = 0;
  struct CoralColliders {
    int elevator = -1, eeBody = -1, eeLeft = -1, eeRight = -1, held = -1;
    double stackY = 0;
  } m_coralColliders;
  struct FramePrev {
    double pivot = 0, eeAngle = 0;
    arm::Point wrist;
    mayhem::sim::Vec3 heldCenter{0, 0, 0};
    bool valid = false;
  } m_framePrev;
  mayhem::sim::Vec3 m_heldCoralVelocity{0, 0, 0};
  int m_heldCoralPiece = -1;
  /** Staged coral and the algae balanced on it (m_fixedAlgae index). */
  struct StagedCoral {
    int piece, algae;
    double x, y;
    bool knocked = false;
  };
  std::vector<StagedCoral> m_stagedCoral;
  /** Coral our robot let go of, watched until it scores or lands. */
  struct Shot {
    int piece;
    double time;
  };
  std::vector<Shot> m_shots;
  /** A coral on a branch: s from the tip down the pipe (its centre), v down it. */
  struct OnBranch {
    int piece, alliance, face, side, level;
    mayhem::sim::Vec3 tip, up;  // the pipe's tip, and its direction (toward the tip)
    double s, v, sMax;
    int collider;
    bool resting = false, counted = false;
  };
  std::vector<OnBranch> m_onBranch;
  std::vector<FixedAlgae> m_fixedAlgae;
  /** [alliance][face][side][L2..L4] */
  std::array<std::array<std::array<std::array<bool, 3>, 2>, 6>, 2> m_branches{};
  std::array<int, 2> m_trough{};

  Metrics m_metrics;
  std::set<std::string> m_touching;

  logging::Output<frc::Pose3d> m_poseLog{"Sim/RobotPose"};
  logging::Output<std::vector<frc::Pose3d>> m_componentsLog{"Sim/Components"};
  logging::Output<std::vector<frc::Pose3d>> m_coralLog{"Sim/Coral"};
  logging::Output<std::vector<frc::Translation3d>> m_algaeLog{"Sim/Algae"};
  logging::Output<std::vector<frc::Translation3d>> m_fuelLog{"Sim/Fuel"};
  logging::Output<std::vector<frc::Translation3d>> m_flyingLog{"Sim/FlyingFuel"};
  logging::Output<double> m_batteryLog{"Sim/BatteryVolts"};
  logging::Output<double> m_currentLog{"Sim/TotalCurrentAmps"};
  logging::Output<double> m_heightLog{"Sim/RobotHeightMeters"};
  logging::Output<double> m_tiltLog{"Sim/TiltDegrees"};
  logging::Output<double> m_armTorqueLog{"Sim/ArmReactionTorqueNm"};
  logging::Output<double> m_armForceLog{"Sim/ArmReactionForceN"};
  logging::Output<double> m_marginLog{"Sim/SupportMargin"};
  logging::Output<bool> m_beachedLog{"Sim/Beached"};
  logging::Output<std::vector<double>> m_wheelLoadLog{"Sim/WheelNormalForces"};
  logging::Output<std::string> m_contactLog{"Sim/Contacts"};
  logging::Output<bool> m_holdsCoralLog{"Sim/HoldsCoral"};
  logging::Output<bool> m_holdsAlgaeLog{"Sim/HoldsAlgae"};
  logging::Output<double> m_pointsLog{"Sim/Points"};
  logging::Output<double> m_autoPointsLog{"Sim/AutoPoints"};
  logging::Output<std::vector<double>> m_coralScoredLog{"Sim/CoralScored"};
  logging::Output<double> m_algaeNetLog{"Sim/AlgaeNet"};
  logging::Output<double> m_algaeProcessorLog{"Sim/AlgaeProcessor"};
  logging::Output<std::string> m_lastScoreLog{"Sim/LastScore"};
};

}  // namespace sim

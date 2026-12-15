// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <memory>
#include <utility>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/kinematics/SwerveModuleState.h>

#include "logging/Logger.h"
#include "subsystems/AntiTip.h"
#include "subsystems/swerve/generated/TunerConstants.h"

namespace sim {
class DrivetrainSim;
}

namespace subsystems {

/**
 * The Phoenix 6 swerve drivetrain. Each loop RobotContainer picks one control (driver, auto-align
 * or the auto) and calls exactly one drive method. Every command goes through the anti-tip and
 * reef keep-out limits.
 *
 * SwerveDrivetrain::GetState() copies the whole state under a lock, and the robot code reads the
 * pose many times per loop, so State() keeps one copy per loop (refreshed after
 * InvalidateStateCache(), called at the start of each loop, and after anything that moves the pose
 * estimate).
 */
class Drivetrain : public TunerConstants::TunerSwerveDrivetrain {
 public:
  using SwerveDriveState = TunerConstants::TunerSwerveDrivetrain::SwerveDriveState;

  template <typename... Arg>
  explicit Drivetrain(Arg&&... args)
      : TunerConstants::TunerSwerveDrivetrain{std::forward<Arg>(args)...} {
    Init();
  }
  ~Drivetrain() override;

  /** Cached drivetrain state, at most one GetState() copy per loop. */
  const SwerveDriveState& State();
  void InvalidateStateCache() { m_stateValid = false; }
  frc::ChassisSpeeds GetFieldRelativeSpeeds();

  /** Call once per loop before any drive method: operator perspective and logging. */
  void Periodic();

  // Drive methods: one per loop.
  /**
   * Straight to {@code target} (blue-origin field frame), never faster than it can stop in the
   * distance left, with the translation speed capped at {@code maxSpeed} m/s and the turn rate at
   * {@code maxOmega} rad/s. Returns true once within the given tolerances.
   */
  bool DriveToPose(const frc::Pose2d& target, double maxSpeed, double maxOmega,
                   double toleranceMeters = 0.025, double toleranceRadians = 0.03);
  /** Blue-origin field speeds from Mayhem's path follower. */
  void ApplyMayhemSpeeds(frc::ChassisSpeeds speeds);

  /**
   * What the robot can brake at (m/s^2) on its way to a stop at {@code stopAt}: a share of the
   * anti-tip limit for the arm's pose now and at its goal (the arm is usually rising on the way
   * in), against the direction of travel. Mayhem's path follower brakes to this
   * (AutoRunner::SetStopDeceleration), so the robot arrives at the limit and stops on the point
   * instead of overshooting it.
   */
  double StopBrake(const frc::Translation2d& stopAt);

  /** What the anti-tip limit needs each loop: the robot's mass state and the pivot's swing. */
  struct TipState {
    anti_tip::MassState mass;
    bool pivotSwinging = false;
    double pivotAccel = 0;  // rad/s^2
    /** The mass state with the arm at its goal pose. */
    anti_tip::MassState goalMass{anti_tip::kBaseMassKg, 0, 0.14, 4.0};
  };
  void SetTipState(const TipState& state) { m_tip = state; }
  /**
   * Anti-tip: a field-relative velocity command whose change from the last command (over one
   * 20 ms loop) stays within the acceleration the robot's balance allows in that direction.
   */
  frc::ChassisSpeeds LimitForTip(const frc::ChassisSpeeds& field);

  /**
   * A keep-out along a face's normal: the robot's speed along {@code (nx, ny)} (the face's normal
   * into the field, field frame) is capped so it can still stop at either end of the free stretch
   * [lo, hi] (m, measured the way {@code gap}, where it is now, is). {@code planForGoal}: plan
   * the stop with the braking the anti-tip limit allows with the arm at its goal pose too (where
   * the arm swings out the way the robot is going, that allowance shrinks as it swings).
   */
  struct KeepOut {
    bool active = false;
    double nx = 1, ny = 0, gap = 0, lo = -1e9, hi = 1e9;
    bool planForGoal = false;
  };
  /**
   * Reef keep-out for the arm's move (Superstructure::ReefFreeGap): the robot may drive straight
   * in while the arm moves, but never to a bumper gap the arm would reach into the reef from.
   */
  void SetReefKeepOut(const KeepOut& keepOut) { m_reefKeepOut = keepOut; }
  /**
   * Coral station keep-out (StationClearance.h): the robot's centre stays out from the nearest
   * station's face as far as its arm reaches toward it.
   */
  void SetStationKeepOut(const KeepOut& keepOut) { m_stationKeepOut = keepOut; }

  /**
   * Phoenix's SetControl. In simulation the request goes to sim::DrivetrainSim, which applies it
   * every 4 ms of simulated time (Phoenix's odometry thread cannot follow stepped time).
   */
  template <typename Request>
  void SetControl(Request&& request) {
    if (m_sim) {
      SimSetControl(request);
    } else {
      TunerSwerveDrivetrain::SetControl(std::forward<Request>(request));
    }
  }

  void ResetPose(frc::Pose2d const& pose) override;
  void SeedFieldCentric(frc::Rotation2d const& rotation = frc::Rotation2d{}) override;
  /** Adds a vision measurement. The timestamp is in the FPGA timebase (converted here). */
  void AddVisionMeasurement(frc::Pose2d visionRobotPose, units::second_t timestamp,
                            std::array<double, 3> visionMeasurementStdDevs) override;

  /**
   * Stops the odometry thread and parks the drivetrain on a request it owns. Phoenix's
   * SetControl(request&) keeps a reference that the odometry thread re-applies at 250 Hz, so this
   * must run before any request object owned elsewhere is destroyed. Called by ~RobotContainer
   * and by the destructor.
   */
  void Shutdown();

 private:
  void Init();
  void SimSetControl(const ctre::phoenix6::swerve::requests::SwerveRequest& request);
  frc::ChassisSpeeds LimitForKeepOut(const KeepOut& k, const frc::ChassisSpeeds& field,
                                     logging::Output<double>& inLog,
                                     logging::Output<double>& outLog);
  void LogState(const SwerveDriveState& state);

  /** Simulation only: the drivetrain on the physics engine (see sim/DrivetrainSim.h). */
  std::unique_ptr<sim::DrivetrainSim> m_sim;
  SwerveDriveState m_state{};
  bool m_stateValid = false;
  bool m_shutDown = false;
  /** The operator perspective has been set from the alliance at least once. */
  bool m_perspectiveSet = false;
  /** A drive method that aims ran since the last Periodic() (logged as AutoAlign/Running). */
  bool m_aligning = false;

  TipState m_tip{anti_tip::MassState{anti_tip::kBaseMassKg, 0, 0.14, 4.0}};
  KeepOut m_reefKeepOut, m_stationKeepOut;
  /** The anti-tip slew's last command (field frame, m/s). */
  std::array<double, 2> m_tipCommand{0, 0};
  bool m_tipCommandValid = false;
  /** Stopping on a path's end point: the share of the anti-tip limit used to brake and its cap
   * (m/s^2). */
  static constexpr double kStopBrakeShare = 0.75, kStopBrakeMax = 3.0;

  ctre::phoenix6::swerve::requests::ApplyFieldSpeeds m_mayhemRequest;
  ctre::phoenix6::swerve::requests::ApplyFieldSpeeds m_alignRequest =
      ctre::phoenix6::swerve::requests::ApplyFieldSpeeds{}.WithDriveRequestType(
          ctre::phoenix6::swerve::DriveRequestType::Velocity);
  ctre::phoenix6::swerve::requests::Idle m_idleRequest;

  logging::Output<frc::Pose2d> m_poseLog{"DriveState/Pose"};
  logging::Output<frc::ChassisSpeeds> m_speedsLog{"DriveState/Speeds"};
  logging::Output<std::vector<frc::SwerveModuleState>> m_moduleStatesLog{"DriveState/ModuleStates"};
  logging::Output<std::vector<frc::SwerveModuleState>> m_moduleTargetsLog{
      "DriveState/ModuleTargets"};
  logging::Output<std::vector<frc::SwerveModulePosition>> m_modulePositionsLog{
      "DriveState/ModulePositions"};
  logging::Output<double> m_odometryHzLog{"DriveState/OdometryFrequency"};
  logging::Output<frc::Pose2d> m_alignTargetLog{"AutoAlign/Target"};
  logging::Output<bool> m_alignRunningLog{"AutoAlign/Running"};
  logging::Output<double> m_alignErrorLog{"AutoAlign/ErrorMeters"};
  logging::Output<double> m_tipAccelLog{"Drivetrain/AntiTipAccelLimit"};
  logging::Output<double> m_reefKeepOutInLog{"Drivetrain/ReefKeepOut/MaxIn"};
  logging::Output<double> m_reefKeepOutOutLog{"Drivetrain/ReefKeepOut/MaxOut"};
  logging::Output<double> m_stationKeepOutInLog{"Drivetrain/StationKeepOut/MaxIn"};
  logging::Output<double> m_stationKeepOutOutLog{"Drivetrain/StationKeepOut/MaxOut"};
};

}  // namespace subsystems

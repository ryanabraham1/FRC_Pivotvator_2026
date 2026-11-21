// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>

#include <memory>
#include <optional>
#include <string>

#include <frc/geometry/Transform2d.h>
#include <frc/smartdashboard/Field2d.h>
#include <ctre/phoenix6/swerve/SwerveRequest.hpp>

#include "Constants.h"
#include "Telemetry.h"
#include "commands/AutoChooser.h"
#include "commands/MayhemAutos.h"
#include "subsystems/Superstructure.h"
#include "subsystems/arm/Joint.h"
#include "subsystems/endeffector/EndEffector.h"
#include "subsystems/swerve/Drivetrain.h"
#include "subsystems/vision/Vision.h"
#include "utils/EdgeDetector.h"
#include "utils/MappedXboxController.h"

/**
 * The robot: drivetrain, vision, the pivotvator arm (pivot, elevator, wrist), the end effector and
 * the superstructure that runs them, the driver's controls and the Mayhem autos.
 *
 * Driver (Xbox, port 0):
 *   left stick / right stick X   drive (field-centric) / turn
 *   left trigger (hold)          coral station intake          left bumper (hold)  ground coral
 *   A / B / X / Y                L1 / L2 / L3 / L4              right trigger (hold) score
 *   D-pad up / down / left       high / low reef algae, ground algae
 *   D-pad right                  processor                      left stick click    barge
 *   right bumper (hold)          auto-align to the goal's target (nearest branch, face, station,
 *                                processor or barge spot)
 *   right stick click (hold)     eject everything               back                stow
 *   start                        reset field-centric heading
 */
class RobotContainer {
 public:
  RobotContainer();
  ~RobotContainer();

  void BeginLoop();
  /** The whole robot loop: inputs, buttons, autonomous, drive, then the superstructure. */
  void Periodic();

  enum class DriveMode { kNormal, kAlign };
  DriveMode GetDriveMode() const { return m_driveMode; }
  bool IsAutoRunning() const { return m_runningAuto != nullptr; }
  /** The autonomous routine running now has finished all its steps. */
  bool IsAutoCompleted() const { return m_runningAuto != nullptr && m_runningAuto->Completed(); }

  Superstructure& GetSuperstructure() { return m_superstructure; }
  subsystems::Drivetrain& GetDrivetrain() { return m_drivetrain; }
  Joint& GetPivot() { return m_pivot; }
  Joint& GetElevator() { return m_elevator; }
  Joint& GetWrist() { return m_wrist; }
  EndEffector& GetEndEffector() { return m_endEffector; }
  Vision& GetVision() { return m_vision; }
  AutoChooser& GetAutoChooser() { return m_mayhemAutoChooser; }
  frc::Field2d& GetField() { return m_field2d; }
  const std::optional<frc::Pose2d>& GetAutoStartPose() const { return m_autoStartPose; }
  bool IsAtAutoStartPose() const { return m_autoAtStart; }
  /** The pose the right bumper drives to right now, if the goal has one. */
  const std::optional<frc::Pose2d>& GetAlignTarget() const { return m_alignTarget; }
  /** Top translation speed (m/s) allowed with the arm where it is. */
  double ArmLimitedMaxSpeed() const;

  static constexpr double kAutoStartToleranceMeters = 0.15;
  static constexpr double kAutoStartToleranceDegrees = 5.0;

 public:
  MappedXboxController m_driverController{constants::controller::kDriverControllerPort, "Driver"};
  MappedXboxController m_operatorController{constants::controller::kOperatorControllerPort,
                                            "Operator"};

 private:
  void ConfigureMayhemAutoChooser();
  void ConfigureSwerve();
  void SampleDriverButtons();
  void UpdateDriverButtons();
  void UpdateAutonomous();
  void UpdateDrive();
  void UpdateScoringSide();
  void UpdateAlignTarget();
  void UpdateAutoPreview();
  /** Field-centric driver request, scaled to the arm-height speed limit and slew limited. */
  ctre::phoenix6::swerve::requests::FieldCentric& DriveRequest();

  AutoChooser m_mayhemAutoChooser;
  Telemetry m_logger;

  Joint m_pivot;
  Joint m_elevator;
  Joint m_wrist;
  EndEffector m_endEffector;
  subsystems::Drivetrain m_drivetrain;
  Vision m_vision;
  Superstructure m_superstructure;

  frc::Field2d m_field2d;
  frc::FieldObject2d* m_autoPathObject = m_field2d.GetObject("AutoPath");
  frc::FieldObject2d* m_autoStartObject = m_field2d.GetObject("AutoStart");
  frc::FieldObject2d* m_alignTargetObject = m_field2d.GetObject("AlignTarget");
  bool m_autoPreviewShown = false;
  std::string m_autoPreviewName;
  bool m_autoPreviewRed = false;
  std::optional<frc::Pose2d> m_autoStartPose;
  bool m_autoAtStart = false;
  std::optional<frc::Pose2d> m_alignTarget;
  /** The align target is backed into (station, reef back side): its outside is ahead of it. */
  bool m_alignBackIn = false;
  Superstructure::Goal m_sideChosenFor = Superstructure::Goal::STOW;
  /** Driven in with the arm at its goal: no more waiting back for the arm on this target. */
  bool m_alignCommitted = false;
  /** Last loop's align reached its target (within DriveToPose's tolerances). */
  bool m_aligned = false;
  /** Right trigger let through to the end effector: held while lining up, it waits for the robot
   * to arrive, then stays through the release even if the robot is nudged off. */
  bool m_scoreLatched = false;
  logging::Output<double> m_reefFreeLoLog{"Superstructure/ReefFreeGap/Lo"};
  logging::Output<double> m_reefFreeHiLog{"Superstructure/ReefFreeGap/Hi"};
  logging::Output<double> m_autoStartDistanceLog{"Auto/StartPoseErrorMeters"};
  logging::Output<double> m_autoStartHeadingLog{"Auto/StartPoseErrorDegrees"};
  logging::Output<bool> m_autoAtStartLog{"Auto/AtStartPose"};
  logging::Output<std::string> m_alignTargetNameLog{"AutoAlign/TargetName"};
  logging::Output<bool> m_alignedLog{"AutoAlign/Aligned"};
  logging::Output<double> m_maxSpeedLog{"Drive/ArmLimitedMaxSpeed"};

  AutoRoutine* m_runningAuto = nullptr;
  bool m_autoEnabled = false;
  DriveMode m_driveMode = DriveMode::kNormal;
  EdgeDetector m_a, m_b, m_x, m_y, m_leftTrigger, m_rightTrigger, m_leftBumper, m_rightBumper,
      m_povUp, m_povDown, m_povLeft, m_povRight, m_leftStick, m_rightStick, m_back, m_start;
  logging::Output<std::string> m_driveModeLog{"Drive/Mode"};
  /** Last driver translation command (operator frame, m/s), for the acceleration limit. */
  double m_lastVx = 0, m_lastVy = 0;

  ctre::phoenix6::swerve::requests::FieldCentric m_drive;
  /** Reef faces whose algae the arm has knocked off (this alliance's reef, face index). */
  std::array<bool, 6> m_reefAlgaeGone{};
};

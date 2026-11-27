// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <optional>
#include <string>

#include <frc/geometry/Pose2d.h>
#include <frc/smartdashboard/Field2d.h>

#include "AutoAlign.h"
#include "DriverControls.h"
#include "commands/AutoChooser.h"
#include "logging/Logger.h"
#include "subsystems/Superstructure.h"
#include "subsystems/arm/Joint.h"
#include "subsystems/endeffector/EndEffector.h"
#include "subsystems/swerve/Drivetrain.h"
#include "subsystems/vision/Vision.h"

/**
 * The robot: drivetrain, vision, the pivotvator arm (pivot, elevator, wrist), the end effector and
 * the superstructure that runs them, the driver's controls (DriverControls.h), auto-align and the
 * Mayhem autos. There is no command scheduler: Periodic() runs the whole loop in a fixed order.
 */
class RobotContainer {
 public:
  RobotContainer();
  ~RobotContainer();
  RobotContainer(const RobotContainer&) = delete;
  RobotContainer& operator=(const RobotContainer&) = delete;

  /** Call first in every loop, before the Phoenix signals are refreshed. */
  void BeginLoop() { m_drivetrain.InvalidateStateCache(); }
  /** The whole robot loop: inputs, requests, autonomous, drive, then the superstructure. */
  void Periodic();

  enum class DriveMode { kNormal, kAlign };
  DriveMode GetDriveMode() const { return m_driveMode; }
  bool IsAutoRunning() const { return m_runningAuto != nullptr; }
  /** The autonomous routine running now has finished all its steps. */
  bool IsAutoCompleted() const { return m_runningAuto != nullptr && m_runningAuto->Completed(); }
  /** Where the selected auto starts (this alliance), while disabled. */
  const std::optional<frc::Pose2d>& GetAutoStartPose() const { return m_autoStartPose; }
  bool IsAtAutoStartPose() const { return m_autoAtStart; }
  /** Top translation speed (m/s) allowed with the arm where it is. */
  double ArmLimitedMaxSpeed() const;
  bool DriverConnected() const { return m_controls.Connected(); }

  Superstructure& GetSuperstructure() { return m_superstructure; }
  subsystems::Drivetrain& GetDrivetrain() { return m_drivetrain; }
  Joint& GetPivot() { return m_pivot; }
  Vision& GetVision() { return m_vision; }
  AutoChooser& GetAutoChooser() { return m_autoChooser; }

  static constexpr double kAutoStartToleranceMeters = 0.15;
  static constexpr double kAutoStartToleranceDegrees = 5.0;

 private:
  void UpdateScoringSide();
  void UpdateReefContext();
  void UpdateDriverRequests();
  void UpdateAutonomous();
  void UpdateDrive();
  void UpdateAutoPreview();

  Joint m_pivot;
  Joint m_elevator;
  Joint m_wrist;
  EndEffector m_endEffector;
  subsystems::Drivetrain m_drivetrain;
  Vision m_vision;
  Superstructure m_superstructure;
  DriverControls m_controls;
  AutoChooser m_autoChooser;

  frc::Field2d m_field;
  frc::FieldObject2d* m_autoPathObject = m_field.GetObject("AutoPath");
  frc::FieldObject2d* m_autoStartObject = m_field.GetObject("AutoStart");
  AutoAlign m_align{m_field.GetObject("AlignTarget")};

  DriveMode m_driveMode = DriveMode::kNormal;
  /**
   * Right trigger let through to the end effector: held while lining up, it waits for the robot
   * to arrive, then stays through the release even if the robot is nudged off.
   */
  bool m_scoreLatched = false;
  /** The goal the scoring side was last chosen for. */
  Superstructure::Goal m_sideChosenFor = Superstructure::Goal::STOW;
  /** Reef faces whose algae the arm has knocked off (this alliance's reef, face index). */
  std::array<bool, 6> m_reefAlgaeGone{};

  AutoRoutine* m_runningAuto = nullptr;
  bool m_autoEnabled = false;
  bool m_autoPreviewShown = false;
  std::string m_autoPreviewName;
  bool m_autoPreviewRed = false;
  std::optional<frc::Pose2d> m_autoStartPose;
  bool m_autoAtStart = false;

  logging::Output<std::string> m_driveModeLog{"Drive/Mode"};
  logging::Output<double> m_reefFreeLoLog{"Superstructure/ReefFreeGap/Lo"};
  logging::Output<double> m_reefFreeHiLog{"Superstructure/ReefFreeGap/Hi"};
  logging::Output<double> m_autoStartDistanceLog{"Auto/StartPoseErrorMeters"};
  logging::Output<double> m_autoStartHeadingLog{"Auto/StartPoseErrorDegrees"};
  logging::Output<bool> m_autoAtStartLog{"Auto/AtStartPose"};
};

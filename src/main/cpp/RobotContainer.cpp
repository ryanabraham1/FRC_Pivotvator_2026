// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "RobotContainer.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <span>
#include <vector>

#include <frc/DriverStation.h>
#include <frc/RobotBase.h>
#include <frc/smartdashboard/SmartDashboard.h>

#include "FieldConstants.h"
#include "commands/MayhemAutos.h"
#include "sim/PhysicsWorld.h"
#include "sim/SimMechs.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/JointIOSim.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/arm/WristConstants.h"
#include "subsystems/endeffector/EndEffectorIOSim.h"
#include "subsystems/swerve/SwerveConstants.h"
#include "subsystems/vision/VisionConstants.h"
#include "subsystems/vision/VisionIOSim.h"
#ifndef ROBOT_DESKTOP_BUILD
#include "subsystems/vision/VisionIOPhotonVision.h"
#endif

namespace {
bool IsSim() { return frc::RobotBase::IsSimulation(); }

std::unique_ptr<JointIO> MakeJointIO(JointSpec spec, sim::Mechanism mechanism) {
  if (IsSim()) {
    return std::make_unique<JointIOSim>(std::move(spec), mechanism);
  }
  return std::make_unique<JointIOTalonFX>(std::move(spec));
}

std::unique_ptr<EndEffectorIO> MakeEndEffectorIO() {
  if (IsSim()) {
    return std::make_unique<EndEffectorIOSim>();
  }
  return std::make_unique<EndEffectorIOTalonFX>();
}

std::vector<std::unique_ptr<VisionIO>> MakeVisionIO() {
  std::vector<std::unique_ptr<VisionIO>> io;
  for (const auto& camera : vision::kCameras) {
    if (IsSim()) {
      // The camera sees the robot's true pose (plus noise), not the pose estimate.
      io.push_back(std::make_unique<VisionIOSim>(
          camera.robotToCamera, [] { return sim::PhysicsWorld::Get().TruePose(); },
          sim::PhysicsWorld::Get().GetPerturbation().visionNoise));
    } else {
#ifndef ROBOT_DESKTOP_BUILD
      io.push_back(std::make_unique<VisionIOPhotonVision>(camera.name, camera.robotToCamera));
#endif
    }
  }
  return io;
}

constexpr double kTwoPi = 2 * std::numbers::pi;
}  // namespace

RobotContainer::RobotContainer()
    : m_pivot{pivot::Spec(), MakeJointIO(pivot::Spec(), sim::Mechanism::kPivot)},
      m_elevator{elevator::Spec(), MakeJointIO(elevator::Spec(), sim::Mechanism::kElevator)},
      m_wrist{wrist::Spec(), MakeJointIO(wrist::Spec(), sim::Mechanism::kWrist)},
      m_endEffector{MakeEndEffectorIO()},
      m_drivetrain{TunerConstants::CreateDrivetrain()},
      m_vision{[this](const frc::Pose2d& pose, units::second_t timestamp,
                      const std::array<double, 3>& stdDevs) {
                 m_drivetrain.AddVisionMeasurement(pose, timestamp, stdDevs);
               },
               MakeVisionIO()},
      m_superstructure{m_pivot, m_elevator, m_wrist, m_endEffector} {
  // The robot boots stowed: elevator flat on its hardstops and fully in, rollers folded up.
  const auto stow = arm_setpoints::kStow.State();
  m_pivot.ResetPosition(stow.pivot / kTwoPi);
  m_elevator.ResetPosition(stow.extension);
  m_wrist.ResetPosition(stow.wrist / kTwoPi);
  // The project's routine order is the chooser order.
  for (const auto& definition : mayhem_generated::routines) {
    const auto* def = &definition;
    m_autoChooser.AddRoutine(std::string{def->name}, [this, def] {
      return suite_autos::Routine(*def, m_drivetrain, m_superstructure);
    });
  }
  frc::SmartDashboard::PutData("Mayhem Auto Chooser", &m_autoChooser);
  frc::SmartDashboard::PutData("Field Visualize", &m_field);
  if (IsSim()) {
    SimMechs::GetInstance().PublishToNT();
  }
}

RobotContainer::~RobotContainer() {
  // Before any member goes away: the drivetrain holds references to requests owned elsewhere.
  m_drivetrain.Shutdown();
  if (IsSim()) {
    sim::PhysicsWorld::Destroy();
  }
}

double RobotContainer::ArmLimitedMaxSpeed() const {
  namespace au = swerve_constants::arm_up;
  const double h = m_superstructure.ArmHeight();
  const double f = std::clamp(
      (h - au::kArmHeightFullSpeed) / (au::kArmHeightSlow - au::kArmHeightFullSpeed), 0.0, 1.0);
  return swerve_constants::kMaxSpeed * (1.0 - f * (1.0 - au::kArmUpSpeedFraction));
}

void RobotContainer::Periodic() {
  // Inputs: the mechanisms, then the drivetrain and vision into the pose estimate.
  m_pivot.Periodic();
  m_elevator.Periodic();
  m_wrist.Periodic();
  m_endEffector.Periodic();
  m_drivetrain.Periodic();
  m_vision.Periodic();

  // What the superstructure and the drive need to know (from last loop's buttons), then this
  // loop's buttons, the auto, and the drive.
  const bool red = suite_autos::IsRed();
  UpdateScoringSide();
  m_align.UpdateTarget(m_superstructure, m_drivetrain.State().Pose, red);
  m_drivetrain.SetTipState({m_superstructure.Mass(), m_superstructure.PivotSwinging(),
                            m_superstructure.PivotAccelRad(), m_superstructure.GoalMass()});
  UpdateReefContext();
  UpdateDriverRequests();
  UpdateAutonomous();
  UpdateDrive();
  m_driveModeLog.Set(IsAutoRunning()                    ? "Auto"
                     : m_driveMode == DriveMode::kAlign ? "Align"
                                                        : "Normal");
  m_superstructure.Periodic();

  m_field.SetRobotPose(m_drivetrain.State().Pose);
  if (IsSim()) {
    SimMechs::GetInstance().Update(m_superstructure.Measured(),
                                   m_superstructure.CurrentSetpoint().State(),
                                   m_superstructure.HasCoral(), m_superstructure.HasAlgae());
  }
  UpdateAutoPreview();
}

void RobotContainer::UpdateScoringSide() {
  using Goal = Superstructure::Goal;
  const auto& buttons = m_controls.Get();
  const Goal goal = m_superstructure.GetGoal();
  const bool level = goal == Goal::PREP_L2 || goal == Goal::PREP_L3 || goal == Goal::PREP_L4;
  const bool enteringGoal = goal != m_sideChosenFor;
  const frc::Pose2d& pose = m_drivetrain.State().Pose;
  const bool red = suite_autos::IsRed();
  if (goal == Goal::PREP_BARGE) {
    // The barge: the end that faces the net, held once the driver is aiming or scoring.
    const bool aimingOrScoring =
        buttons.rightBumper.Get() || m_scoreLatched ||
        m_superstructure.GetRollers() == Superstructure::Rollers::SCORING_ALGAE;
    if (IsAutoRunning()) {
      m_superstructure.SetBackSide(m_superstructure.AutoBackSide());
    } else if (enteringGoal || !aimingOrScoring) {
      const auto facingNet = scoring_targets::BargePose(pose, red).Rotation();
      const double forward = (pose.Rotation() - facingNet).Cos();
      // Keep the current side within about 10 degrees of sideways, so the preset doesn't chatter.
      constexpr double kSideDeadband = 0.17;
      const double threshold = m_superstructure.BackSide() ? kSideDeadband : -kSideDeadband;
      m_superstructure.SetBackSide(forward < (enteringGoal ? 0.0 : threshold));
    }
  } else if (level && enteringGoal) {
    // L2-L4: over the back when the reef is behind the robot as the level is picked, then kept,
    // so the arm never flips while lining up. Autos say which side they want.
    m_superstructure.SetBackSide(IsAutoRunning() ? m_superstructure.AutoBackSide()
                                                 : scoring_targets::ReefIsBehind(pose, red));
  } else if (!level) {
    m_superstructure.SetBackSide(false);
  }
  m_sideChosenFor = goal;
  // Ground algae lined up on a staged coral (right bumper): its algae, not the carpet's. Kept for
  // the rest of this intake, so letting go of the bumper never lowers the end effector onto the
  // coral.
  if (goal != Goal::INTAKE_ALGAE_GROUND) {
    m_superstructure.SetStagedAlgae(false);
  } else if (!IsAutoRunning() && buttons.rightBumper.Get() && m_align.Target()) {
    m_superstructure.SetStagedAlgae(true);
  }
}

void RobotContainer::UpdateReefContext() {
  // The reef against the arm's move, from its real pipes (ReefClearance.h): the arm starts a move
  // only from a clear distance, and the drive keeps the robot in the clear stretch while it
  // moves, so the robot can drive straight in as the arm rises.
  namespace reef = field_constants::reef;
  const frc::Pose2d pose = m_drivetrain.State().Pose;
  const bool red = suite_autos::IsRed();
  const double gap = scoring_targets::ReefBumperGap(pose, red);
  const int face = scoring_targets::NearestReefFace(pose, red);
  const auto faceIndex = static_cast<std::size_t>(face);
  const double n = reef::FaceNormal(face, red);
  reef_clearance::Facing facing;
  // Into the reef is against the face's outward normal.
  facing.towardReef = -std::cos(pose.Rotation().Radians().value() - n);
  facing.algaeHeight = reef::kHighAlgae[face] ? reef::kHighAlgaeHeight : reef::kLowAlgaeHeight;
  // An algae the arm has been through is gone (until the robot is disabled: a new match).
  if (frc::DriverStation::IsDisabled()) {
    m_reefAlgaeGone.fill(false);
  }
  if (m_reefAlgaeGone[faceIndex]) {
    facing.algaeHeight = -1;
  }
  m_superstructure.SetReefContext(gap, facing);
  const bool near = gap < 1.0;
  if (near && m_superstructure.ReefAlgaeDisplaced()) {
    m_reefAlgaeGone[faceIndex] = true;
  }
  // Near the reef the bumpers stay off it too: scoring poses stand kContactGapM (2 cm) off, and
  // the drive may not come closer than 1.2 cm.
  const auto free = m_superstructure.ReefFreeGap();
  m_drivetrain.SetReefKeepOut(
      {near, std::cos(n), std::sin(n), gap, near ? std::max(free.lo, 0.012) : free.lo, free.hi});
  m_reefFreeLoLog.Set(std::max(free.lo, -1.0));
  m_reefFreeHiLog.Set(std::min(free.hi, 5.0));
}

void RobotContainer::UpdateDriverRequests() {
  m_controls.Sample();
  const auto& buttons = m_controls.Get();
  // Presses while disabled, or during an auto, do nothing (and are not remembered for later).
  if (!frc::DriverStation::IsEnabled() || IsAutoRunning()) {
    m_superstructure.SetOperatorInputs({});
    m_driveMode = DriveMode::kNormal;
    m_scoreLatched = false;
    return;
  }
  // Right trigger held while lining up (right bumper): score the moment the robot arrives and the
  // arm is set, not wherever it is when the arm gets there. Not lining up: score at once.
  const bool lining = buttons.rightBumper.Get() && m_align.Target();
  m_scoreLatched = buttons.rightTrigger.Get() && (m_scoreLatched || !lining || m_align.Aligned());
  m_superstructure.SetOperatorInputs(m_controls.ArmInputs(m_scoreLatched));
  if (buttons.start.Rose()) {
    m_drivetrain.SeedFieldCentric();
  }
  m_driveMode = lining ? DriveMode::kAlign : DriveMode::kNormal;
}

void RobotContainer::UpdateAutonomous() {
  m_autoChooser.Periodic();
  const bool autoEnabled = frc::DriverStation::IsAutonomousEnabled();
  if (autoEnabled && !m_autoEnabled) {
    m_runningAuto = m_autoChooser.SelectedRoutine();
    if (m_runningAuto != nullptr) {
      m_runningAuto->Start();
    }
  } else if (!autoEnabled && m_runningAuto != nullptr) {
    m_runningAuto->Stop();
    m_runningAuto = nullptr;
  }
  m_autoEnabled = autoEnabled;
  if (m_runningAuto != nullptr) {
    m_runningAuto->Periodic();
  }
}

void RobotContainer::UpdateDrive() {
  if (!frc::DriverStation::IsEnabled() || IsAutoRunning()) {
    m_controls.ResetSlew(0, 0);
    return;
  }
  const bool red = suite_autos::IsRed();
  if (m_driveMode == DriveMode::kAlign && m_align.Target()) {
    m_align.Drive(m_drivetrain, m_superstructure,
                  std::min(swerve_constants::align::kMaxSpeed, ArmLimitedMaxSpeed()), red);
    // Hand back to the driver smoothly (operator frame = field frame for blue, flipped for red).
    const auto v = m_drivetrain.GetFieldRelativeSpeeds();
    const double sign = red ? -1.0 : 1.0;
    m_controls.ResetSlew(sign * v.vx.value(), sign * v.vy.value());
    return;
  }
  m_align.Release();
  m_drivetrain.SetControl(m_controls.DriveRequest(m_drivetrain, ArmLimitedMaxSpeed(), red));
}

void RobotContainer::UpdateAutoPreview() {
  if (!frc::DriverStation::IsDisabled()) {
    if (m_autoPreviewShown) {
      m_autoPathObject->SetPoses(std::span<const frc::Pose2d>{});
      m_autoStartObject->SetPoses(std::span<const frc::Pose2d>{});
      m_autoPreviewShown = false;
      m_autoStartPose.reset();
    }
    return;
  }
  // Disabled: the selected auto's path and start pose on the dashboard field, redrawn when the
  // selection or the alliance changes, and whether the robot is placed at the start.
  const std::string& selected = m_autoChooser.Selected();
  const bool red = suite_autos::IsRed();
  if (!m_autoPreviewShown || selected != m_autoPreviewName || red != m_autoPreviewRed) {
    m_autoPreviewShown = true;
    m_autoPreviewName = selected;
    m_autoPreviewRed = red;
    m_autoStartPose.reset();
    std::vector<frc::Pose2d> path;
    if (const auto* def = suite_autos::Find(selected)) {
      m_autoStartPose = suite_autos::ToWpi(suite_autos::Resolve(def->startPose, red));
      path = suite_autos::Preview(*def, red);
    }
    m_autoPathObject->SetPoses(path);
    if (m_autoStartPose) {
      m_autoStartObject->SetPose(*m_autoStartPose);
    } else {
      m_autoStartObject->SetPoses(std::span<const frc::Pose2d>{});
    }
  }
  m_autoAtStart = false;
  if (m_autoStartPose) {
    const frc::Pose2d& pose = m_drivetrain.State().Pose;
    const double distance = pose.Translation().Distance(m_autoStartPose->Translation()).value();
    const double heading =
        std::abs((pose.Rotation() - m_autoStartPose->Rotation()).Degrees().value());
    m_autoStartDistanceLog.Set(distance);
    m_autoStartHeadingLog.Set(heading);
    m_autoAtStart = distance <= kAutoStartToleranceMeters && heading <= kAutoStartToleranceDegrees;
    m_autoAtStartLog.Set(m_autoAtStart);
  }
}

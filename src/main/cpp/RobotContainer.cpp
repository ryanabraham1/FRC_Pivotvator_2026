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

#include "Alliance.h"

#include "commands/MayhemAutos.h"
#include "sim/PhysicsWorld.h"
#include "sim/SimMechs.h"
#include "subsystems/ReefTracker.h"
#include "subsystems/ScoringSide.h"
#include "subsystems/StationClearance.h"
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
          sim::PhysicsWorld::Get().GetPerturbation().visionNoise,
          sim::PhysicsWorld::Get().GetPerturbation().visionSeed));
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
      return autos::Routine(*def, m_drivetrain, m_superstructure);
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
  const bool red = alliance::IsRed();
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
  const auto& buttons = m_controls.Get();
  const auto goal = m_superstructure.GetGoal();
  const bool aiming = buttons.rightBumper.Get() && m_align.Target();
  const auto back = scoring_side::BackSide(
      {.goal = goal,
       .chosenFor = m_sideChosenFor,
       .backSideNow = m_superstructure.BackSide(),
       .autoRunning = IsAutoRunning(),
       .autoBackSide = m_superstructure.AutoBackSide(),
       .aimingOrScoring = buttons.rightBumper.Get() || m_scoreLatched ||
                          m_superstructure.GetRollers() == Superstructure::Rollers::SCORING_ALGAE,
       .robot = m_drivetrain.State().Pose,
       .red = alliance::IsRed()});
  if (back) {
    m_superstructure.SetBackSide(*back);
  }
  m_sideChosenFor = goal;
  if (const auto staged = scoring_side::StagedAlgae(goal, IsAutoRunning(), aiming)) {
    m_superstructure.SetStagedAlgae(*staged);
  }
}

void RobotContainer::UpdateReefContext() {
  // The reef against the arm's move, from its real pipes (ReefClearance.h): the arm starts a move
  // only from a clear distance, and the drive keeps the robot in the clear stretch while it
  // moves, so the robot can drive straight in as the arm rises.
  const auto reef =
      m_reef.Update(m_drivetrain.State().Pose, alliance::IsRed(), frc::DriverStation::IsDisabled());
  m_superstructure.SetReefContext(reef.gap, reef.facing);
  if (reef.Near() && m_superstructure.ReefAlgaeDisplaced()) {
    m_reef.AlgaeKnockedOff(reef);
  }
  const auto free = m_superstructure.ReefFreeGap();
  m_drivetrain.SetReefKeepOut(ReefTracker::KeepOut(reef, free));
  m_reefFreeLoLog.Set(std::max(free.lo, -1.0));
  m_reefFreeHiLog.Set(std::min(free.hi, 5.0));
  // The coral stations: out as far as the arm reaches toward them, where it is and anywhere on the
  // rest of its move (StationClearance.h). Mid-swing, before the wrist has turned, the end
  // effector reaches further back than at either end.
  const frc::Pose2d pose = m_drivetrain.State().Pose;
  if (!station_clearance::Nearest(pose.X().value(), pose.Y().value()).active) {
    m_drivetrain.SetStationKeepOut({});
    return;
  }
  const auto path = m_superstructure.RemainingArmPath();
  std::vector<arm::ArmState> poses = path.poses;
  poses.push_back(m_superstructure.Measured());
  poses.push_back(m_superstructure.CurrentSetpoint().State());
  for (const auto& turn : path.turns) {
    for (int i = 1; i <= 4; i++) {
      arm::ArmState at = turn.at;
      at.wrist += (turn.toWrist - turn.at.wrist) * i / 4.0;
      poses.push_back(at);
    }
  }
  const auto station = station_clearance::For(pose.X().value(), pose.Y().value(),
                                              pose.Rotation().Radians().value(), poses);
  m_drivetrain.SetStationKeepOut(
      {station.active, station.nx, station.ny, station.gap, station.lo, 1e9, true});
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
  const bool red = alliance::IsRed();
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
  const bool red = alliance::IsRed();
  if (!m_autoPreviewShown || selected != m_autoPreviewName || red != m_autoPreviewRed) {
    m_autoPreviewShown = true;
    m_autoPreviewName = selected;
    m_autoPreviewRed = red;
    m_autoStartPose.reset();
    std::vector<frc::Pose2d> path;
    if (const auto* def = autos::Find(selected)) {
      m_autoStartPose = autos::ToWpi(autos::Resolve(def->startPose, red));
      path = autos::Preview(*def, red);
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

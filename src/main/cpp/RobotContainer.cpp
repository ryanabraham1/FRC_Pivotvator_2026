// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "RobotContainer.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include <frc/DriverStation.h>
#include <frc/RobotBase.h>
#include <frc/smartdashboard/SmartDashboard.h>

#include "FieldConstants.h"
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

using namespace swerve_constants;

namespace {
bool IsSim() { return frc::RobotBase::IsSimulation(); }

JointHardware PivotHardware() {
  JointHardware h;
  h.name = "Pivot";
  h.leaderId = pivot::kLeaderMotorId;
  for (std::size_t i = 0; i < pivot::kFollowerMotorIds.size(); i++) {
    h.followers.emplace_back(pivot::kFollowerMotorIds[i], pivot::kFollowerOpposed[i]);
  }
  h.config = pivot::MotorConfigs();
  h.useFoc = pivot::kUseFOC;
  h.configRetries = pivot::kFlashConfigRetries;
  h.updateFrequency = pivot::kUpdateFrequency;
  h.mechanism = sim::Mechanism::kPivot;
  return h;
}

JointHardware ElevatorHardware() {
  JointHardware h;
  h.name = "Elevator";
  h.leaderId = elevator::kLeaderMotorId;
  h.followers.emplace_back(elevator::kFollowerMotorId, elevator::kFollowerOpposed);
  h.config = elevator::MotorConfigs();
  h.useFoc = elevator::kUseFOC;
  h.configRetries = elevator::kFlashConfigRetries;
  h.updateFrequency = elevator::kUpdateFrequency;
  h.mechanism = sim::Mechanism::kElevator;
  return h;
}

JointHardware WristHardware() {
  JointHardware h;
  h.name = "Wrist";
  h.leaderId = wrist::kMotorId;
  h.config = wrist::MotorConfigs();
  h.useFoc = wrist::kUseFOC;
  h.configRetries = wrist::kFlashConfigRetries;
  h.updateFrequency = wrist::kUpdateFrequency;
  h.mechanism = sim::Mechanism::kWrist;
  h.krakenX44 = true;
  return h;
}

std::unique_ptr<JointIO> MakeJointIO(JointHardware hardware) {
  if (IsSim()) {
    return std::make_unique<JointIOSim>(std::move(hardware));
  }
  return std::make_unique<JointIOTalonFX>(std::move(hardware));
}

std::unique_ptr<EndEffectorIO> MakeEndEffectorIO() {
  if (IsSim()) {
    return std::make_unique<EndEffectorIOSim>();
  }
  return std::make_unique<EndEffectorIOTalonFX>();
}

std::vector<std::unique_ptr<VisionIO>> MakeVisionIO() {
  std::vector<std::unique_ptr<VisionIO>> io;
  const std::pair<std::string_view, frc::Transform3d> cameras[] = {
      {vision::kFrontLeftCam, vision::kRobotToFrontLeftCam},
      {vision::kFrontRightCam, vision::kRobotToFrontRightCam}};
  for (const auto& [name, transform] : cameras) {
    if (IsSim()) {
      if (constants::feature_flags::kSimulateVision) {
        // The camera sees the robot's true pose (plus noise), not the pose estimate.
        io.push_back(std::make_unique<VisionIOSim>(
            transform, [] { return sim::PhysicsWorld::Get().TruePose(); },
            sim::PhysicsWorld::Get().GetPerturbation().visionNoise));
      } else {
        io.push_back(std::make_unique<VisionIO>());
      }
    } else {
#ifndef ROBOT_DESKTOP_BUILD
      io.push_back(std::make_unique<VisionIOPhotonVision>(name, transform));
#else
      io.push_back(std::make_unique<VisionIO>());
#endif
    }
  }
  return io;
}

/** sign(v) * v^2, inverted: the driver's squared stick response (stick forward is -1). */
double SquareInput(double v) { return -std::copysign(v * v, v); }
constexpr double kTwoPi = 2 * std::numbers::pi;
}  // namespace

RobotContainer::RobotContainer()
    : m_logger{TunerConstants::kSpeedAt12Volts.value()},
      m_pivot{true,
              "Pivot",
              MakeJointIO(PivotHardware()),
              pivot::kToleranceRotations,
              pivot::kMinRotations,
              pivot::kMaxRotations},
      m_elevator{true,
                 "Elevator",
                 MakeJointIO(ElevatorHardware()),
                 elevator::kToleranceMeters,
                 elevator::kMinMeters,
                 elevator::kMaxMeters},
      m_wrist{true,
              "Wrist",
              MakeJointIO(WristHardware()),
              wrist::kToleranceRotations,
              wrist::kMinRotations,
              wrist::kMaxRotations},
      m_endEffector{true, MakeEndEffectorIO()},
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
  ConfigureMayhemAutoChooser();
  ConfigureSwerve();
  // Buttons' starting state, so a button already down at startup is not a press.
  SampleDriverButtons();
  frc::SmartDashboard::PutData("Field Visualize", &m_field2d);
  if (IsSim()) {
    SimMechs::GetInstance().PublishToNT();
  }
}

void RobotContainer::ConfigureMayhemAutoChooser() {
  // The project's routine order is the chooser order.
  for (const auto& definition : mayhem_generated::routines) {
    const auto* def = &definition;
    m_mayhemAutoChooser.AddRoutine(std::string{def->name}, [this, def] {
      return suite_autos::Routine(*def, m_drivetrain, m_superstructure);
    });
  }
  frc::SmartDashboard::PutData("Mayhem Auto Chooser", &m_mayhemAutoChooser);
}

void RobotContainer::ConfigureSwerve() {
  // Translation deadband is applied to the stick's request in DriveRequest(), before the slew and
  // anti-tip ramps: here it would zero the ramp's first small steps, so the wheels never start.
  m_drive.WithDeadband(units::meters_per_second_t{0})
      .WithRotationalDeadband(units::radians_per_second_t{deadbandMultiplier * MaxAngularRate})
      .WithDriveRequestType(ctre::phoenix6::swerve::DriveRequestType::Velocity);
  m_drivetrain.RegisterTelemetry([this](const subsystems::Drivetrain::SwerveDriveState& state) {
    m_logger.Telemeterize(state);
  });
}

double RobotContainer::ArmLimitedMaxSpeed() const {
  namespace au = arm_up;
  const double h = m_superstructure.ArmHeight();
  const double f = std::clamp(
      (h - au::kArmHeightFullSpeed) / (au::kArmHeightSlow - au::kArmHeightFullSpeed), 0.0, 1.0);
  return MaxSpeed * (1.0 - f * (1.0 - au::kArmUpSpeedFraction));
}

ctre::phoenix6::swerve::requests::FieldCentric& RobotContainer::DriveRequest() {
  namespace au = arm_up;
  auto& hid = m_driverController;
  const double maxSpeed = ArmLimitedMaxSpeed();
  const double accelFraction = 1.0 - (1.0 - maxSpeed / MaxSpeed) / (1.0 - au::kArmUpSpeedFraction) *
                                         (1.0 - au::kArmUpAccelFraction);
  const double maxStep = au::kMaxDriverAccel * accelFraction * 0.02;
  double vx = SquareInput(hid.GetLeftY()) * maxSpeed;
  double vy = SquareInput(hid.GetLeftX()) * maxSpeed;
  if (std::hypot(vx, vy) < deadbandMultiplier * MaxSpeed) {
    vx = vy = 0;
  }
  // Driver slew limit, on the requested velocity vector.
  const double dx = vx - m_lastVx, dy = vy - m_lastVy;
  const double step = std::hypot(dx, dy);
  const double scale = step > maxStep ? maxStep / step : 1.0;
  m_lastVx += dx * scale;
  m_lastVy += dy * scale;
  // Anti-tip (field frame: the operator's frame is flipped for red).
  {
    const double sign = suite_autos::IsRed() ? -1.0 : 1.0;
    const auto limited = m_drivetrain.LimitForTip(frc::ChassisSpeeds{
        units::meters_per_second_t{sign * m_lastVx}, units::meters_per_second_t{sign * m_lastVy},
        0_rad_per_s});
    m_lastVx = sign * limited.vx.value();
    m_lastVy = sign * limited.vy.value();
  }
  m_maxSpeedLog.Set(maxSpeed);
  return m_drive.WithVelocityX(units::meters_per_second_t{m_lastVx})
      .WithVelocityY(units::meters_per_second_t{m_lastVy})
      .WithRotationalRate(units::radians_per_second_t{-hid.GetRightX() * MaxAngularRate});
}

void RobotContainer::SampleDriverButtons() {
  auto& c = m_driverController;
  m_a.Update(c.GetAButton());
  m_b.Update(c.GetBButton());
  m_x.Update(c.GetXButton());
  m_y.Update(c.GetYButton());
  m_leftTrigger.Update(c.GetLeftTriggerAxis() > 0.5);
  m_rightTrigger.Update(c.GetRightTriggerAxis() > 0.5);
  m_leftBumper.Update(c.GetLeftBumperButton());
  m_rightBumper.Update(c.GetRightBumperButton());
  const int pov = c.GetPOV();
  m_povUp.Update(pov == 0);
  m_povRight.Update(pov == 90);
  m_povDown.Update(pov == 180);
  m_povLeft.Update(pov == 270);
  m_leftStick.Update(c.GetLeftStickButton());
  m_rightStick.Update(c.GetRightStickButton());
  m_back.Update(c.GetBackButton());
  m_start.Update(c.GetStartButton());
}

void RobotContainer::UpdateDriverButtons() {
  SampleDriverButtons();
  // Presses while disabled, or during an auto, do nothing (and are not remembered for later).
  if (!frc::DriverStation::IsEnabled() || IsAutoRunning()) {
    m_superstructure.SetOperatorInputs({});
    m_driveMode = DriveMode::kNormal;
    m_scoreLatched = false;
    return;
  }
  // Right trigger held while lining up (right bumper): score the moment the robot arrives and the
  // arm is set, not wherever it is when the arm gets there. Not lining up: score at once.
  const bool lining = m_rightBumper.Get() && m_alignTarget;
  m_scoreLatched = m_rightTrigger.Get() && (m_scoreLatched || !lining || m_aligned);
  m_superstructure.SetOperatorInputs({.stationPressed = m_leftTrigger.Rose(),
                                      .stationReleased = m_leftTrigger.Fell(),
                                      .groundPressed = m_leftBumper.Rose(),
                                      .groundReleased = m_leftBumper.Fell(),
                                      .l1Pressed = m_a.Rose(),
                                      .l2Pressed = m_b.Rose(),
                                      .l3Pressed = m_x.Rose(),
                                      .l4Pressed = m_y.Rose(),
                                      .algaeHighPressed = m_povUp.Rose(),
                                      .algaeLowPressed = m_povDown.Rose(),
                                      .algaeGroundPressed = m_povLeft.Rose(),
                                      .processorPressed = m_povRight.Rose(),
                                      .bargePressed = m_leftStick.Rose(),
                                      .stowPressed = m_back.Rose(),
                                      .scoreHeld = m_scoreLatched,
                                      .ejectHeld = m_rightStick.Get()});
  if (m_start.Rose()) {
    m_drivetrain.SeedFieldCentric();
  }
  m_driveMode = m_rightBumper.Get() && m_alignTarget ? DriveMode::kAlign : DriveMode::kNormal;
}

void RobotContainer::UpdateAutonomous() {
  m_mayhemAutoChooser.Periodic();
  const bool autoEnabled = frc::DriverStation::IsAutonomousEnabled();
  if (autoEnabled && !m_autoEnabled) {
    m_runningAuto = m_mayhemAutoChooser.SelectedRoutine();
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

void RobotContainer::UpdateScoringSide() {
  // L2-L4: over the back when the reef is behind the robot as the level is picked (then kept, so
  // the arm never flips while lining up).
  using Goal = Superstructure::Goal;
  const Goal goal = m_superstructure.GetGoal();
  const bool level = goal == Goal::PREP_L2 || goal == Goal::PREP_L3 || goal == Goal::PREP_L4;
  const bool enteringGoal = goal != m_sideChosenFor;
  if (goal == Goal::PREP_BARGE) {
    const bool aimingOrScoring = m_rightBumper.Get() || m_scoreLatched ||
                                 m_superstructure.GetRollers() == Superstructure::Rollers::SCORING_ALGAE;
    if (IsAutoRunning()) {
      m_superstructure.SetBackSide(m_superstructure.AutoBackSide());
    } else if (enteringGoal || !aimingOrScoring) {
      const auto pose = m_drivetrain.State().Pose;
      const auto facingNet = scoring_targets::BargePose(pose, suite_autos::IsRed()).Rotation();
      const double forward = (pose.Rotation() - facingNet).Cos();
      // Keep the current side within about 10 degrees of sideways to avoid preset chatter.
      constexpr double kSideDeadband = 0.17;
      const double threshold = m_superstructure.BackSide() ? kSideDeadband : -kSideDeadband;
      m_superstructure.SetBackSide(forward < (enteringGoal ? 0.0 : threshold));
    }
  } else if (level && enteringGoal) {
    // Autos say which side they want; the driver gets the side the reef is on.
    m_superstructure.SetBackSide(
        IsAutoRunning()
            ? m_superstructure.AutoBackSide()
            : scoring_targets::ReefIsBehind(m_drivetrain.State().Pose, suite_autos::IsRed()));
  } else if (!level) {
    m_superstructure.SetBackSide(false);
  }
  m_sideChosenFor = goal;
  // Ground algae lined up on a staged coral (right bumper): its algae, not the carpet's. Kept
  // for the rest of this intake, so letting go of the bumper never lowers the end effector onto
  // the coral.
  if (goal != Goal::INTAKE_ALGAE_GROUND) {
    m_superstructure.SetStagedAlgae(false);
  } else if (!IsAutoRunning() && m_rightBumper.Get() && m_alignTarget) {
    m_superstructure.SetStagedAlgae(true);
  }
}

void RobotContainer::UpdateAlignTarget() {
  const auto target = scoring_targets::For(m_superstructure.GetGoal(), m_superstructure.HasCoral(),
                                           m_drivetrain.State().Pose, suite_autos::IsRed(),
                                           m_superstructure.BackSide());
  if (target) {
    if (!m_alignTarget || m_alignBackIn != target->backIn ||
        m_alignTarget->Translation().Distance(target->pose.Translation()).value() > 0.05) {
      m_alignCommitted = false;  // a new target
    }
    m_alignTarget = target->pose;
    m_alignBackIn = target->backIn;
    m_alignTargetNameLog.Set(target->name);
    m_alignTargetObject->SetPose(target->pose);
  } else {
    m_alignTarget.reset();
    m_alignTargetNameLog.Set("");
    m_alignTargetObject->SetPoses(std::span<const frc::Pose2d>{});
  }
}

void RobotContainer::UpdateDrive() {
  if (!frc::DriverStation::IsEnabled() || IsAutoRunning()) {
    m_lastVx = m_lastVy = 0;
    return;
  }
  if (m_driveMode == DriveMode::kAlign && m_alignTarget) {
    const double maxSpeed = std::min(align::kMaxSpeed, ArmLimitedMaxSpeed());
    // Come in square: off to the side of the target's lane, first go to a point backed out along
    // its heading, so the straight line in never clips the reef or a station corner.
    const frc::Pose2d& pose = m_drivetrain.State().Pose;
    const frc::Translation2d rel =
        (pose.Translation() - m_alignTarget->Translation()).RotateBy(-m_alignTarget->Rotation());
    // Outward from the target (away from the reef / station / wall), in its own frame: behind it
    // when the robot faces in, ahead of it when it backs in.
    const double outward = m_alignBackIn ? 1.0 : -1.0;
    const double out = outward * rel.X().value();
    const auto backedOut = [&](double distance) {
      return m_alignTarget->TransformBy(
          frc::Transform2d{units::meter_t{outward * distance}, 0_m, frc::Rotation2d{}});
    };
    const bool highAlgae = m_superstructure.GetGoal() == Superstructure::Goal::INTAKE_ALGAE_HIGH;
    // Leave room for the elevator to pass the branch tips before driving in for high algae.
    constexpr double kHighAlgaeWaitM = 0.30;
    const double armWaitDistance = highAlgae ? kHighAlgaeWaitM : align::kArmWaitDistance;
    const bool armReady = highAlgae ? m_superstructure.NearGoal() : m_superstructure.AtGoal();
    const bool inLane = out > -0.05 && std::abs(rel.Y().value()) < align::kLaneHalfWidth;
    if (!inLane && pose.Translation().Distance(m_alignTarget->Translation()).value() > 0.10) {
      m_drivetrain.DriveToPose(backedOut(align::kApproachDistance), maxSpeed, align::kMaxOmega,
                               0.08, 0.1);
      m_aligned = false;
      m_alignedLog.Set(false);
    } else if (!m_alignCommitted && !armReady &&
               (highAlgae || (out < armWaitDistance &&
                             scoring_targets::ReefBumperGap(*m_alignTarget, suite_autos::IsRed()) > 0.5))) {
      // Wait in the lane for the arm to clear the structure. The reef keep-out also limits
      // the approach as the arm passes through individual pipe heights.
      m_drivetrain.DriveToPose(backedOut(armWaitDistance), maxSpeed, align::kMaxOmega);
      m_aligned = false;
      m_alignedLog.Set(false);
    } else {
      m_aligned = m_drivetrain.DriveToPose(*m_alignTarget, maxSpeed, align::kMaxOmega);
      m_alignedLog.Set(m_aligned);
      // Driven in with the arm set: stay in while the arm finishes (e.g. lowering onto a staged
      // coral) instead of backing out to wait again.
      if (m_superstructure.AtGoal() && out < align::kCommitDistance) {
        m_alignCommitted = true;
      }
    }
    const auto v = m_drivetrain.GetFieldRelativeSpeeds();
    // Hand back to the driver smoothly (operator frame = field frame for blue, flipped for red).
    const double sign = suite_autos::IsRed() ? -1.0 : 1.0;
    m_lastVx = sign * v.vx.value();
    m_lastVy = sign * v.vy.value();
    return;
  }
  m_aligned = false;
  m_alignedLog.Set(false);
  m_alignCommitted = false;
  m_drivetrain.SetControl(DriveRequest());
}

RobotContainer::~RobotContainer() {
  // Before any member goes away: the drivetrain holds references to requests owned here.
  m_drivetrain.Shutdown();
  if (IsSim()) {
    sim::PhysicsWorld::Destroy();
  }
}

void RobotContainer::BeginLoop() { m_drivetrain.InvalidateStateCache(); }

void RobotContainer::Periodic() {
  // Inputs first: mechanisms, then the drivetrain and vision into the pose estimate.
  m_pivot.Periodic();
  m_elevator.Periodic();
  m_wrist.Periodic();
  m_endEffector.Periodic();
  m_drivetrain.Periodic();
  m_vision.Periodic();

  // Requests, then control.
  UpdateScoringSide();
  UpdateAlignTarget();
  m_drivetrain.SetTipState({m_superstructure.Mass(), m_superstructure.PivotSwinging(),
                            m_superstructure.PivotAccelRad(), m_superstructure.GoalMass()});
  {
    // The reef against the arm's move, from its real pipes (ReefClearance.h): the arm starts a
    // move only from a clear distance, and the drive keeps the robot in the clear stretch while
    // it moves, so the robot can drive straight in as the arm rises.
    const frc::Pose2d pose = m_drivetrain.State().Pose;
    const bool red = suite_autos::IsRed();
    const double gap = scoring_targets::ReefBumperGap(pose, red);
    const int face = scoring_targets::NearestReefFace(pose, red);
    namespace reef = field_constants::reef;
    const double n = reef::FaceNormal(face, red);
    reef_clearance::Facing facing;
    // Into the reef is against the face's outward normal.
    facing.towardReef = -std::cos(pose.Rotation().Radians().value() - n);
    facing.algaeHeight = reef::kHighAlgae[face] ? reef::kHighAlgaeHeight : reef::kLowAlgaeHeight;
    // An algae the arm has been through is gone (until the robot is disabled: a new match).
    if (frc::DriverStation::IsDisabled()) {
      m_reefAlgaeGone.fill(false);
    }
    if (m_reefAlgaeGone[static_cast<std::size_t>(face)]) {
      facing.algaeHeight = -1;
    }
    m_superstructure.SetReefContext(gap, facing);
    if (gap < 1.0 && m_superstructure.ReefAlgaeDisplaced()) {
      m_reefAlgaeGone[static_cast<std::size_t>(face)] = true;
    }
    const auto free = m_superstructure.ReefFreeGap();
    // Near the reef the bumpers stay off it too: scoring poses stand kContactGapM (2 cm) off, and
    // the drive may not come closer than 1.2 cm.
    const bool near = gap < 1.0;
    m_drivetrain.SetReefKeepOut({near, std::cos(n), std::sin(n), gap,
                                 near ? std::max(free.lo, 0.012) : free.lo, free.hi});
    m_reefFreeLoLog.Set(std::max(free.lo, -1.0));
    m_reefFreeHiLog.Set(std::min(free.hi, 5.0));
  }
  UpdateDriverButtons();
  UpdateAutonomous();
  UpdateDrive();
  m_driveModeLog.Set(IsAutoRunning()                    ? "Auto"
                     : m_driveMode == DriveMode::kAlign ? "Align"
                                                        : "Normal");
  m_superstructure.Periodic();

  m_field2d.SetRobotPose(m_drivetrain.State().Pose);
  if (IsSim()) {
    SimMechs::GetInstance().Update(m_superstructure.Measured(),
                                   m_superstructure.CurrentSetpoint().State(),
                                   m_superstructure.HasCoral(), m_superstructure.HasAlgae());
  }
  UpdateAutoPreview();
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
  const std::string& selected = m_mayhemAutoChooser.Selected();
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
  if (m_autoStartPose) {
    const frc::Pose2d& pose = m_drivetrain.State().Pose;
    const double distance = pose.Translation().Distance(m_autoStartPose->Translation()).value();
    const double heading =
        std::abs((pose.Rotation() - m_autoStartPose->Rotation()).Degrees().value());
    m_autoStartDistanceLog.Set(distance);
    m_autoStartHeadingLog.Set(heading);
    m_autoAtStart = distance <= kAutoStartToleranceMeters && heading <= kAutoStartToleranceDegrees;
    m_autoAtStartLog.Set(m_autoAtStart);
  } else {
    m_autoAtStart = false;
  }
}

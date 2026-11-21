// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/swerve/Drivetrain.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>

#include <frc/DriverStation.h>
#include <frc/MathUtil.h>
#include <frc/RobotController.h>
#include <frc/geometry/Translation2d.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <ctre/phoenix6/Utils.hpp>

#include "logging/LoggedTracer.h"
#include "sim/DrivetrainSim.h"
#include "subsystems/swerve/SwerveConstants.h"
#include "utils/DSReport.h"
#include "utils/PhoenixUtil.h"

namespace subsystems {

using namespace ctre::phoenix6;

void Drivetrain::Init() {
  m_headingController.EnableContinuousInput(-std::numbers::pi, std::numbers::pi);
  using namespace ctre::phoenix6::swerve;
  m_suiteRequest.WithDriveRequestType(DriveRequestType::Velocity)
      .WithForwardPerspective(requests::ForwardPerspectiveValue::BlueAlliance)
      .WithDesaturateWheelSpeeds(true);
  m_suiteRequest.WheelForceFeedforwardsX.assign(4, 0_N);
  m_suiteRequest.WheelForceFeedforwardsY.assign(4, 0_N);
  // Dashboard alerts for any swerve device that drops off the CANivore.
  static constexpr std::array<const char*, 4> kModuleNames = {"front left", "front right",
                                                              "back left", "back right"};
  for (size_t i = 0; i < GetModules().size() && i < kModuleNames.size(); i++) {
    const std::string module = std::string{"Swerve "} + kModuleNames[i];
    phoenix_util::WatchDevice(GetModule(i).GetDriveMotor(), module + " drive motor");
    phoenix_util::WatchDevice(GetModule(i).GetSteerMotor(), module + " steer motor");
    phoenix_util::WatchDevice(GetModule(i).GetEncoder(), module + " CANcoder");
  }
  phoenix_util::WatchDevice(GetPigeon2(), "Pigeon 2");
  if (frc::RobotBase::IsSimulation()) {
    // The physics engine drives the simulated drivetrain on simulated time; Phoenix's odometry
    // thread and device simulation would run on the wall clock (see sim/DrivetrainSim.h).
    GetOdometryThread().Stop();
    m_sim =
        std::make_unique<::sim::DrivetrainSim>([this] { return GetOperatorForwardDirection(); });
  }
}

Drivetrain::~Drivetrain() { Shutdown(); }

void Drivetrain::Shutdown() {
  if (m_shutDown) {
    return;
  }
  m_shutDown = true;
  if (m_simNotifier) {
    m_simNotifier->Stop();
  }
  GetOdometryThread().Stop();
  SetControl(m_idleRequest);
  m_sim.reset();
}

const Drivetrain::SwerveDriveState& Drivetrain::State() {
  if (!m_stateValid) {
    m_state = m_sim ? m_sim->State() : GetState();
    m_stateValid = true;
  }
  return m_state;
}

void Drivetrain::SimSetControl(const swerve::requests::SwerveRequest& request) {
  m_sim->SetControl(request);
}

void Drivetrain::RegisterTelemetry(std::function<void(SwerveDriveState const&)> telemetryFunction) {
  if (m_sim) {
    m_simTelemetry = std::move(telemetryFunction);
  } else {
    TunerSwerveDrivetrain::RegisterTelemetry(std::move(telemetryFunction));
  }
}

frc::ChassisSpeeds Drivetrain::GetFieldRelativeSpeeds() {
  const auto& st = State();
  return frc::ChassisSpeeds::FromRobotRelativeSpeeds(st.Speeds, st.Pose.Rotation());
}

namespace {
/** The reef keep-out plans its stops with at most this braking (m/s^2), and at most 0.7 of what
 * the anti-tip model allows in that direction (a little under the align's kBrakeAccel, so the
 * keep-out, not the align, sets the last bit of a reef approach). */
constexpr double kReefKeepOutMaxBrake = 4.5;
}  // namespace

frc::ChassisSpeeds Drivetrain::LimitForReef(const frc::ChassisSpeeds& field) {
  const auto& k = m_reefKeepOut;
  if (!k.active) {
    m_reefKeepOutInLog.Set(-1);
    m_reefKeepOutOutLog.Set(-1);
    return field;
  }
  // Braking toward an end of the free stretch: within what the anti-tip slew after this allows
  // in that direction (so it can follow), with some to spare.
  const double yaw = State().Pose.Rotation().Radians().value();
  const auto brakeToward = [&](double sign) {  // braking along sign * outward normal
    const double ux = sign * (k.nx * std::cos(yaw) + k.ny * std::sin(yaw));
    const double uy = sign * (-k.nx * std::sin(yaw) + k.ny * std::cos(yaw));
    return std::min(kReefKeepOutMaxBrake, 0.7 * anti_tip::MaxDriveAccel(m_tip.mass, ux, uy, m_tip.pivotSwinging,
                                                       m_tip.pivotAccel));
  };
  const double brakeIn = brakeToward(1.0), brakeOut = brakeToward(-1.0);
  const double vx = field.vx.value(), vy = field.vy.value();
  const double out = vx * k.nx + vy * k.ny;  // away from the reef
  // From where the robot will be once the wheels follow the command (their velocity loops lag
  // ~60 ms), with 5 mm in hand.
  constexpr double kLagS = 0.06, kSpareM = 0.005;
  const auto measured = GetFieldRelativeSpeeds();
  const double vOut = measured.vx.value() * k.nx + measured.vy.value() * k.ny;
  const double roomIn = k.gap - k.lo - kSpareM - std::max(0.0, -vOut) * kLagS;
  const double roomOut = k.hi - k.gap - kSpareM - std::max(0.0, vOut) * kLagS;
  const double maxIn = std::sqrt(2 * brakeIn * std::max(0.0, roomIn));
  const double maxOut = std::sqrt(2 * brakeOut * std::max(0.0, roomOut));
  m_reefKeepOutInLog.Set(std::min(maxIn, 10.0));
  m_reefKeepOutOutLog.Set(std::min(maxOut, 10.0));
  const double limited = std::clamp(out, -maxIn, maxOut);
  if (limited == out) {
    return field;
  }
  const double d = limited - out;
  return frc::ChassisSpeeds{units::meters_per_second_t{vx + d * k.nx},
                            units::meters_per_second_t{vy + d * k.ny}, field.omega};
}

frc::ChassisSpeeds Drivetrain::LimitForTip(const frc::ChassisSpeeds& requested) {
  constexpr double kLoop = 0.02;
  const frc::ChassisSpeeds field = LimitForReef(requested);
  // A slew on the command itself (from the last limited command), so the wheels' velocity loops
  // follow a ramp; re-synced to the measured velocity if they drift apart (a bump, a new mode).
  const auto measured = GetFieldRelativeSpeeds();
  if (!m_tipCommandValid ||
      std::hypot(m_tipCommand[0] - measured.vx.value(), m_tipCommand[1] - measured.vy.value()) >
          0.5) {
    m_tipCommand = {measured.vx.value(), measured.vy.value()};
  }
  m_tipCommandValid = true;
  const double dvx = field.vx.value() - m_tipCommand[0];
  const double dvy = field.vy.value() - m_tipCommand[1];
  const double dv = std::hypot(dvx, dvy);
  if (dv < 1e-4) {
    m_tipCommand = {field.vx.value(), field.vy.value()};
    return field;
  }
  // The change's direction in the robot's frame.
  const double yaw = State().Pose.Rotation().Radians().value();
  const double ux = (dvx * std::cos(yaw) + dvy * std::sin(yaw)) / dv;
  const double uy = (-dvx * std::sin(yaw) + dvy * std::cos(yaw)) / dv;
  const double accel =
      anti_tip::MaxDriveAccel(m_tip.mass, ux, uy, m_tip.pivotSwinging, m_tip.pivotAccel);
  m_tipAccelLog.Set(accel);
  const double step = accel * kLoop;
  if (dv <= step) {
    m_tipCommand = {field.vx.value(), field.vy.value()};
    return field;
  }
  const double scale = step / dv;
  m_tipCommand = {m_tipCommand[0] + dvx * scale, m_tipCommand[1] + dvy * scale};
  return frc::ChassisSpeeds{units::meters_per_second_t{m_tipCommand[0]},
                            units::meters_per_second_t{m_tipCommand[1]}, field.omega};
}

void Drivetrain::ApplyMayhemSpeeds(frc::ChassisSpeeds speeds) {
  m_suiteRequest.Speeds = LimitForTip(speeds);
  SetControl(m_suiteRequest);
}

void Drivetrain::ApplyMayhemSpeeds(frc::ChassisSpeeds speeds, const frc::Translation2d& stopAt) {
  const auto& pose = State().Pose;
  const double ex = stopAt.X().value() - pose.X().value();
  const double ey = stopAt.Y().value() - pose.Y().value();
  const double distance = std::hypot(ex, ey);
  const double vx = speeds.vx.value(), vy = speeds.vy.value();
  const double speed = std::hypot(vx, vy);
  if (speed > 1e-3 && distance > 1e-3) {
    // Braking is an acceleration against the direction of travel (robot frame).
    const double yaw = pose.Rotation().Radians().value();
    const double ux = -(ex * std::cos(yaw) + ey * std::sin(yaw)) / distance;
    const double uy = -(-ex * std::sin(yaw) + ey * std::cos(yaw)) / distance;
    const double brake =
        kStopBrakeShare *
        std::min({kStopBrakeMax,
                  anti_tip::MaxDriveAccel(m_tip.mass, ux, uy, m_tip.pivotSwinging, m_tip.pivotAccel),
                  anti_tip::MaxDriveAccel(m_tip.goalMass, ux, uy, false, 0)});
    // From where the robot will be once the wheels follow (their velocity loops lag ~60 ms).
    const auto measured = GetFieldRelativeSpeeds();
    const double closing = (measured.vx.value() * ex + measured.vy.value() * ey) / distance;
    const double room = std::max(0.0, distance - std::max(0.0, closing) * kStopLagS);
    const double limit = std::sqrt(2 * brake * room);
    m_stopSpeedLog.Set(limit);
    if (speed > limit) {
      speeds.vx = units::meters_per_second_t{vx * limit / speed};
      speeds.vy = units::meters_per_second_t{vy * limit / speed};
    }
  }
  ApplyMayhemSpeeds(speeds);
}

void Drivetrain::ResetPose(frc::Pose2d const& pose) {
  if (m_sim) {
    m_sim->ResetPose(pose);
  } else {
    TunerSwerveDrivetrain::ResetPose(pose);
  }
  InvalidateStateCache();
}

void Drivetrain::SeedFieldCentric(frc::Rotation2d const& rotation) {
  if (m_sim) {
    m_sim->SeedFieldCentric(rotation);
  } else {
    TunerSwerveDrivetrain::SeedFieldCentric(rotation);
  }
  InvalidateStateCache();
}

void Drivetrain::AddVisionMeasurement(frc::Pose2d visionRobotPose, units::second_t timestamp) {
  if (m_sim) {
    m_sim->AddVisionMeasurement(visionRobotPose, timestamp.value(), std::nullopt);
  } else {
    TunerSwerveDrivetrain::AddVisionMeasurement(std::move(visionRobotPose),
                                                utils::FPGAToCurrentTime(timestamp));
  }
  InvalidateStateCache();
}

void Drivetrain::AddVisionMeasurement(frc::Pose2d visionRobotPose, units::second_t timestamp,
                                      std::array<double, 3> visionMeasurementStdDevs) {
  if (m_sim) {
    m_sim->AddVisionMeasurement(visionRobotPose, timestamp.value(), visionMeasurementStdDevs);
  } else {
    TunerSwerveDrivetrain::AddVisionMeasurement(
        std::move(visionRobotPose), utils::FPGAToCurrentTime(timestamp), visionMeasurementStdDevs);
  }
  InvalidateStateCache();
}

void Drivetrain::PidToPose(const frc::Pose2d& target) {
  m_autoAlignTargetLog.Set(target);
  m_aligning = true;
  const auto& pose = State().Pose;
  SetControl(m_pathApplyFieldSpeeds.WithSpeeds(frc::ChassisSpeeds{
      units::meters_per_second_t{m_xController.Calculate(pose.X().value(), target.X().value())},
      units::meters_per_second_t{m_yController.Calculate(pose.Y().value(), target.Y().value())},
      units::radians_per_second_t{m_headingController.Calculate(
          pose.Rotation().Radians().value(), target.Rotation().Radians().value())}}));
}

bool Drivetrain::DriveToPose(const frc::Pose2d& target, double maxSpeed, double maxOmega,
                             double toleranceMeters, double toleranceRadians) {
  m_autoAlignTargetLog.Set(target);
  m_aligning = true;
  const auto& pose = State().Pose;
  const double ex = target.X().value() - pose.X().value();
  const double ey = target.Y().value() - pose.Y().value();
  const double distance = std::hypot(ex, ey);
  // Proportional on distance, capped, and never faster than the robot can stop in the distance
  // left (so it arrives without bumping what it lines up on); straight at the target. The stop is
  // planned within what the anti-tip model allows for braking along the way in (0.7 of it, as the
  // reef keep-out does): hard with the arm down, gently with it up or swinging.
  double brake = swerve_constants::align::kBrakeAccel;
  if (distance > 1e-6) {
    const double yaw = pose.Rotation().Radians().value();
    const double bx = -ex / distance, by = -ey / distance;  // braking: away from the target
    const double ux = bx * std::cos(yaw) + by * std::sin(yaw);
    const double uy = -bx * std::sin(yaw) + by * std::cos(yaw);
    brake = std::min(brake, 0.7 * anti_tip::MaxDriveAccel(m_tip.mass, ux, uy, m_tip.pivotSwinging,
                                                          m_tip.pivotAccel));
  }
  const double speed = std::min({maxSpeed, swerve_constants::align::kTranslationKP * distance,
                                 std::sqrt(2 * brake * distance)});
  const double vx = distance > 1e-6 ? speed * ex / distance : 0.0;
  const double vy = distance > 1e-6 ? speed * ey / distance : 0.0;
  const double headingError =
      frc::AngleModulus(target.Rotation().Radians() - pose.Rotation().Radians()).value();
  const double omega =
      std::clamp(swerve_constants::align::kRotationKP * headingError, -maxOmega, maxOmega);
  m_autoAlignErrorLog.Set(distance);
  SetControl(m_pathApplyFieldSpeeds.WithSpeeds(LimitForTip(
      frc::ChassisSpeeds{units::meters_per_second_t{vx}, units::meters_per_second_t{vy},
                         units::radians_per_second_t{omega}})));
  return distance <= toleranceMeters && std::abs(headingError) <= toleranceRadians;
}

void Drivetrain::Periodic() {
  /*
   * Periodically try to apply the operator perspective. If we haven't applied it before, apply it
   * regardless of DS state (corrects the perspective if the robot code restarts mid-match).
   * Otherwise only while disabled, so driving behavior doesn't change until an explicit disable.
   */
  if (!m_hasAppliedOperatorPerspective || frc::DriverStation::IsDisabled()) {
    if (auto allianceColor = frc::DriverStation::GetAlliance()) {
      SetOperatorPerspectiveForward(*allianceColor == frc::DriverStation::Alliance::kRed
                                        ? kRedAlliancePerspectiveRotation
                                        : kBlueAlliancePerspectiveRotation);
      m_hasAppliedOperatorPerspective = true;
    }
  }

  // A drive method that ran last loop and not since has been replaced by another control.
  m_autoAlignRunningLog.Set(m_aligning);
  m_aligning = false;
  if (m_characterizing && !m_characterizedLastLoop) {
    EndWheelRadiusCharacterization();
  }
  m_characterizedLastLoop = false;

  const auto& st = State();
  if (m_simTelemetry) {
    m_simTelemetry(st);
  }
  m_previousSpeeds = frc::ChassisSpeeds::FromRobotRelativeSpeeds(st.Speeds, st.RawHeading);
  m_previousTime = st.Timestamp;

  m_lastGyroYawLog.Set(m_lastGyroYawRads);
  m_accumGyroYawLog.Set(m_accumGyroYawRads);
  m_averageWheelPositionLog.Set(m_averageWheelPosition);
  m_startWheelPositionsLog.Set(std::span<const double>{m_startWheelPositions});
  m_effectiveWheelRadiusLog.Set(m_currentEffectiveWheelRadius);

  logging::LoggedTracer::Record("Drivetrain");
}

void Drivetrain::StepSimulation(units::second_t dt) {
  /* use the measured time delta, get battery voltage from WPILib */
  UpdateSimState(dt, frc::RobotController::GetBatteryVoltage());
}

void Drivetrain::StartSimThread() {
  m_lastSimTime = utils::GetCurrentTime();
  /* Run simulation at a faster rate so PID gains behave more reasonably */
  m_simNotifier = std::make_unique<frc::Notifier>([this] {
    const units::second_t currentTime = utils::GetCurrentTime();
    const auto deltaTime = currentTime - m_lastSimTime;
    m_lastSimTime = currentTime;
    StepSimulation(deltaTime);
  });
  m_simNotifier->StartPeriodic(kSimLoopPeriod);
}

double Drivetrain::GyroYawRads() {
  return GetPigeon2().GetYaw().GetValueAsDouble() * std::numbers::pi / 180.0;
}

double Drivetrain::ModulePosition(size_t i) {
  return GetModule(i).GetPosition(true).distance.value() * TunerConstants::kDriveRotationsPerMeter;
}

void Drivetrain::WheelRadiusCharacterization(double omegaDirection) {
  /* wheel radius characterization schtuffs */
  constexpr double kCharacterizationSpeed = 1.5;
  m_characterizedLastLoop = true;
  if (!m_characterizing) {
    m_characterizing = true;
    m_lastGyroYawRads = GyroYawRads();
    m_accumGyroYawRads = 0;
    m_currentEffectiveWheelRadius = 0;
    m_averageWheelPosition = 0;
    for (size_t i = 0; i < GetModules().size(); i++) {
      m_startWheelPositions[i] = ModulePosition(i);
    }
    m_omegaLimiter.Reset(0);
    return;
  }
  SetControl(m_characterizationRequest.WithRotationalRate(units::radians_per_second_t{
      m_omegaLimiter.Calculate(kCharacterizationSpeed * omegaDirection)}));
  m_accumGyroYawRads +=
      frc::AngleModulus(units::radian_t{GyroYawRads() - m_lastGyroYawRads}).value();
  m_lastGyroYawRads = GyroYawRads();
  m_averageWheelPosition = 0;
  for (size_t i = 0; i < GetModules().size(); i++) {
    m_averageWheelPosition += std::abs(ModulePosition(i) - m_startWheelPositions[i]);
  }
  m_averageWheelPosition = m_averageWheelPosition / 4.0;
  m_currentEffectiveWheelRadius =
      (m_accumGyroYawRads * TunerConstants::kDriveRadius) / m_averageWheelPosition;
  std::printf("Average Wheel Position: %f\n", m_averageWheelPosition);
}

void Drivetrain::EndWheelRadiusCharacterization() {
  if (!m_characterizing) {
    return;
  }
  m_characterizing = false;
  SetControl(m_characterizationRequest.WithRotationalRate(0_rad_per_s));
  if (std::abs(m_accumGyroYawRads) <= std::numbers::pi * 2.0) {
    std::printf("not enough data for characterization %f\navgWheelPos: %fradians\n",
                m_accumGyroYawRads, m_averageWheelPosition);
  } else {
    std::printf(
        "effective wheel radius: %f inches\naccumGryoYawRads: %fradians\navgWheelPos: "
        "%fradians\n",
        m_currentEffectiveWheelRadius, m_accumGyroYawRads, m_averageWheelPosition);
  }
}

}  // namespace subsystems

subsystems::Drivetrain TunerConstants::CreateDrivetrain() {
  return subsystems::Drivetrain{DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight};
}

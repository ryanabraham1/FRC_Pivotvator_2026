// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/swerve/Drivetrain.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

#include <frc/DriverStation.h>
#include <frc/MathUtil.h>
#include <frc/RobotBase.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <wpi/sendable/Sendable.h>
#include <wpi/sendable/SendableBuilder.h>
#include <ctre/phoenix6/Utils.hpp>

#include "Alliance.h"
#include "logging/LoggedTracer.h"
#include "sim/DrivetrainSim.h"
#include "subsystems/swerve/SwerveConstants.h"
#include "utils/PhoenixUtil.h"

namespace subsystems {

using namespace ctre::phoenix6;

namespace {
constexpr std::array<const char*, 4> kModuleNames = {"Front Left", "Front Right", "Back Left",
                                                     "Back Right"};

/**
 * Elastic's "SwerveDrive" widget: each module's angle and speed, and the robot's heading.
 * SmartDashboard keeps the widget for the life of the program, so there is one, reading the
 * drivetrain that exists now (tests make one robot after another).
 */
class SwerveWidget : public wpi::Sendable {
 public:
  static SwerveWidget& Get() {
    static SwerveWidget* widget = [] {
      auto* w = new SwerveWidget;
      frc::SmartDashboard::PutData("Swerve", w);
      return w;
    }();
    return *widget;
  }
  Drivetrain* drive = nullptr;

  void InitSendable(wpi::SendableBuilder& builder) override {
    builder.SetSmartDashboardType("SwerveDrive");
    for (std::size_t i = 0; i < kModuleNames.size(); i++) {
      const std::string name = kModuleNames[i];
      builder.AddDoubleProperty(
          name + " Angle", [this, i] { return Module(i).angle.Radians().value(); }, nullptr);
      builder.AddDoubleProperty(
          name + " Velocity", [this, i] { return Module(i).speed.value(); }, nullptr);
    }
    builder.AddDoubleProperty(
        "Robot Angle",
        [this] { return drive ? drive->State().Pose.Rotation().Radians().value() : 0.0; }, nullptr);
  }

 private:
  frc::SwerveModuleState Module(std::size_t i) const {
    if (drive == nullptr || i >= drive->State().ModuleStates.size()) {
      return {};
    }
    return drive->State().ModuleStates[i];
  }
};
}  // namespace

void Drivetrain::Init() {
  m_mayhemRequest.WithDriveRequestType(swerve::DriveRequestType::Velocity)
      .WithForwardPerspective(swerve::requests::ForwardPerspectiveValue::BlueAlliance)
      .WithDesaturateWheelSpeeds(true);
  m_mayhemRequest.WheelForceFeedforwardsX.assign(4, 0_N);
  m_mayhemRequest.WheelForceFeedforwardsY.assign(4, 0_N);
  for (std::size_t i = 0; i < GetModules().size() && i < kModuleNames.size(); i++) {
    const std::string module = std::string{"Swerve "} + kModuleNames[i];
    phoenix_util::WatchDevice(GetModule(i).GetDriveMotor(), module + " drive motor");
    phoenix_util::WatchDevice(GetModule(i).GetSteerMotor(), module + " steer motor");
    phoenix_util::WatchDevice(GetModule(i).GetEncoder(), module + " CANcoder");
  }
  phoenix_util::WatchDevice(GetPigeon2(), "Pigeon 2");
  SwerveWidget::Get().drive = this;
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
  if (SwerveWidget::Get().drive == this) {
    SwerveWidget::Get().drive = nullptr;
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

frc::ChassisSpeeds Drivetrain::GetFieldRelativeSpeeds() {
  const auto& st = State();
  return frc::ChassisSpeeds::FromRobotRelativeSpeeds(st.Speeds, st.Pose.Rotation());
}

namespace {
/** A keep-out plans its stops with at most this braking (m/s^2), and at most 0.7 of what the
 * anti-tip model allows in that direction (a little under the align's kBrakeAccel, so the
 * keep-out, not the align, sets the last bit of a reef or station approach). */
constexpr double kKeepOutMaxBrake = 4.5;
}  // namespace

frc::ChassisSpeeds Drivetrain::LimitForKeepOut(const KeepOut& k, const frc::ChassisSpeeds& field,
                                               logging::Output<double>& inLog,
                                               logging::Output<double>& outLog) {
  if (!k.active) {
    inLog.Set(-1);
    outLog.Set(-1);
    return field;
  }
  // Braking toward an end of the free stretch: within what the anti-tip slew after this allows
  // in that direction (so it can follow), with some to spare.
  const double yaw = State().Pose.Rotation().Radians().value();
  const auto brakeToward = [&](double sign) {  // braking along sign * outward normal
    const double ux = sign * (k.nx * std::cos(yaw) + k.ny * std::sin(yaw));
    const double uy = sign * (-k.nx * std::sin(yaw) + k.ny * std::cos(yaw));
    const double now =
        anti_tip::MaxDriveAccel(m_tip.mass, ux, uy, m_tip.pivotSwinging, m_tip.pivotAccel);
    const double atGoal =
        k.planForGoal ? anti_tip::MaxDriveAccel(m_tip.goalMass, ux, uy, false, 0) : now;
    return std::min(kKeepOutMaxBrake, 0.7 * std::min(now, atGoal));
  };
  const double brakeIn = brakeToward(1.0), brakeOut = brakeToward(-1.0);
  const double vx = field.vx.value(), vy = field.vy.value();
  const double out = vx * k.nx + vy * k.ny;  // away from the face
  // From where the robot will be once the wheels follow the command (their velocity loops lag
  // ~60 ms), with 5 mm in hand.
  constexpr double kLagS = 0.06, kSpareM = 0.005;
  const auto measured = GetFieldRelativeSpeeds();
  const double vOut = measured.vx.value() * k.nx + measured.vy.value() * k.ny;
  const double roomIn = k.gap - k.lo - kSpareM - std::max(0.0, -vOut) * kLagS;
  const double roomOut = k.hi - k.gap - kSpareM - std::max(0.0, vOut) * kLagS;
  const double maxIn = std::sqrt(2 * brakeIn * std::max(0.0, roomIn));
  const double maxOut = std::sqrt(2 * brakeOut * std::max(0.0, roomOut));
  inLog.Set(std::min(maxIn, 10.0));
  outLog.Set(std::min(maxOut, 10.0));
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
  const frc::ChassisSpeeds field = LimitForKeepOut(
      m_stationKeepOut,
      LimitForKeepOut(m_reefKeepOut, requested, m_reefKeepOutInLog, m_reefKeepOutOutLog),
      m_stationKeepOutInLog, m_stationKeepOutOutLog);
  // A slew on the command itself (from the last limited command), so the wheels' velocity loops
  // follow a ramp; re-synced to the measured velocity if they drift apart (a bump, a new mode).
  const auto measured = GetFieldRelativeSpeeds();
  if (!m_tipCommandValid || std::hypot(m_tipCommand[0] - measured.vx.value(),
                                       m_tipCommand[1] - measured.vy.value()) > 0.5) {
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
  m_mayhemRequest.Speeds = LimitForTip(speeds);
  SetControl(m_mayhemRequest);
}

double Drivetrain::StopBrake(const frc::Translation2d& stopAt) {
  const auto& pose = State().Pose;
  const double ex = stopAt.X().value() - pose.X().value();
  const double ey = stopAt.Y().value() - pose.Y().value();
  const double distance = std::hypot(ex, ey);
  if (distance < 1e-3) {
    return kStopBrakeShare * kStopBrakeMax;
  }
  // Braking is an acceleration against the direction of travel (robot frame).
  const double yaw = pose.Rotation().Radians().value();
  const double ux = -(ex * std::cos(yaw) + ey * std::sin(yaw)) / distance;
  const double uy = -(-ex * std::sin(yaw) + ey * std::cos(yaw)) / distance;
  return kStopBrakeShare * std::min({kStopBrakeMax,
                                     anti_tip::MaxDriveAccel(m_tip.mass, ux, uy,
                                                             m_tip.pivotSwinging, m_tip.pivotAccel),
                                     anti_tip::MaxDriveAccel(m_tip.goalMass, ux, uy, false, 0)});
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

bool Drivetrain::DriveToPose(const frc::Pose2d& target, double maxSpeed, double maxOmega,
                             double toleranceMeters, double toleranceRadians) {
  m_alignTargetLog.Set(target);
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
  m_alignErrorLog.Set(distance);
  SetControl(m_alignRequest.WithSpeeds(
      LimitForTip(frc::ChassisSpeeds{units::meters_per_second_t{vx}, units::meters_per_second_t{vy},
                                     units::radians_per_second_t{omega}})));
  return distance <= toleranceMeters && std::abs(headingError) <= toleranceRadians;
}

void Drivetrain::Periodic() {
  // The operator perspective follows the alliance: set once as soon as it is known (also after a
  // code restart mid-match), then only while disabled, so it never flips under the driver.
  if (!m_perspectiveSet || frc::DriverStation::IsDisabled()) {
    if (const auto red = alliance::Red()) {
      SetOperatorPerspectiveForward(*red ? frc::Rotation2d{180_deg} : frc::Rotation2d{0_deg});
      m_perspectiveSet = true;
    }
  }
  // An aiming drive method that ran last loop and not since has been replaced by another control.
  m_alignRunningLog.Set(m_aligning);
  m_aligning = false;
  LogState(State());
  logging::LoggedTracer::Record("Drivetrain");
}

void Drivetrain::LogState(const SwerveDriveState& state) {
  m_poseLog.Set(state.Pose);
  m_speedsLog.Set(state.Speeds);
  m_moduleStatesLog.Set(std::span<const frc::SwerveModuleState>{state.ModuleStates});
  m_moduleTargetsLog.Set(std::span<const frc::SwerveModuleState>{state.ModuleTargets});
  m_modulePositionsLog.Set(std::span<const frc::SwerveModulePosition>{state.ModulePositions});
  if (state.OdometryPeriod > 0_s) {
    m_odometryHzLog.Set(1.0 / state.OdometryPeriod.value());
  }
}

}  // namespace subsystems

subsystems::Drivetrain TunerConstants::CreateDrivetrain() {
  return subsystems::Drivetrain{DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight};
}

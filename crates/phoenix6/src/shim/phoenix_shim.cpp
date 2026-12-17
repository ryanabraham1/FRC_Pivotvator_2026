// extern "C" shim over CTRE Phoenix 6 (C++20, v26.3.0) for the Rust phoenix6 crate's roboRIO
// backend. See phoenix_shim.h. This and phoenix_shim_generated.inc are the only C++ left in
// the robot program.

#include "phoenix_shim.h"

#include <array>
#include <cstring>
#include <memory>
#include <mutex>
#include <set>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/CANrange.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/SignalLogger.hpp>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/Utils.hpp>
#include <ctre/phoenix6/swerve/SwerveDrivetrain.hpp>

namespace {

using ctre::phoenix::StatusCode;
using ctre::phoenix6::BaseStatusSignal;
using ctre::phoenix6::CANBus;
using ctre::phoenix6::hardware::CANcoder;
using ctre::phoenix6::hardware::CANrange;
using ctre::phoenix6::hardware::Pigeon2;
using ctre::phoenix6::hardware::TalonFX;

// CANBus keeps a string_view of its name: the names live here for the whole program.
std::string_view InternBusName(const char* name) {
  static std::mutex mutex;
  static std::set<std::string> names;
  std::lock_guard<std::mutex> lock{mutex};
  return *names.emplace(name ? name : "").first;
}

constexpr int32_t kTalonFX = 0;
constexpr int32_t kCANcoder = 1;
constexpr int32_t kCANrange = 2;
constexpr int32_t kPigeon2 = 3;

#include "phoenix_shim_generated.inc"

ctre::phoenix6::hardware::ParentDevice* AsParent(int32_t kind, void* device) {
  switch (kind) {
    case kTalonFX:
      return static_cast<TalonFX*>(device);
    case kCANcoder:
      return static_cast<CANcoder*>(device);
    case kCANrange:
      return static_cast<CANrange*>(device);
    case kPigeon2:
      return static_cast<Pigeon2*>(device);
    default:
      return nullptr;
  }
}

std::vector<BaseStatusSignal*> Signals(void* const* signals, int32_t count) {
  std::vector<BaseStatusSignal*> out;
  out.reserve(count);
  for (int32_t i = 0; i < count; i++) {
    out.push_back(static_cast<BaseStatusSignal*>(signals[i]));
  }
  return out;
}

// --- swerve ---------------------------------------------------------------------------------
namespace sw = ctre::phoenix6::swerve;
namespace req = ctre::phoenix6::swerve::requests;
using ModuleConstants = sw::SwerveModuleConstants<ctre::phoenix6::configs::TalonFXConfiguration,
                                                  ctre::phoenix6::configs::TalonFXConfiguration,
                                                  ctre::phoenix6::configs::CANcoderConfiguration>;
using Drivetrain = sw::SwerveDrivetrain<TalonFX, TalonFX, CANcoder>;

struct SwerveHandle {
  std::unique_ptr<Drivetrain> drivetrain;
};

ModuleConstants ToCpp(const phx_SwerveModuleConstants& m) {
  ModuleConstants c{};
  c.SteerMotorId = m.SteerMotorId;
  c.DriveMotorId = m.DriveMotorId;
  c.EncoderId = m.EncoderId;
  c.EncoderOffset = units::angle::turn_t{m.EncoderOffset};
  c.LocationX = units::meter_t{m.LocationX};
  c.LocationY = units::meter_t{m.LocationY};
  c.DriveMotorInverted = m.DriveMotorInverted != 0;
  c.SteerMotorInverted = m.SteerMotorInverted != 0;
  c.EncoderInverted = m.EncoderInverted != 0;
  c.DriveMotorGearRatio = m.DriveMotorGearRatio;
  c.SteerMotorGearRatio = m.SteerMotorGearRatio;
  c.CouplingGearRatio = m.CouplingGearRatio;
  c.WheelRadius = units::meter_t{m.WheelRadius};
  c.SteerMotorGains = to_cpp(m.SteerMotorGains);
  c.DriveMotorGains = to_cpp(m.DriveMotorGains);
  c.SteerMotorClosedLoopOutput =
      static_cast<sw::ClosedLoopOutputType>(m.SteerMotorClosedLoopOutput);
  c.DriveMotorClosedLoopOutput =
      static_cast<sw::ClosedLoopOutputType>(m.DriveMotorClosedLoopOutput);
  c.SlipCurrent = units::ampere_t{m.SlipCurrent};
  c.SpeedAt12Volts = units::meters_per_second_t{m.SpeedAt12Volts};
  c.DriveMotorType = static_cast<sw::DriveMotorArrangement>(m.DriveMotorType);
  c.SteerMotorType = static_cast<sw::SteerMotorArrangement>(m.SteerMotorType);
  c.FeedbackSource = static_cast<sw::SteerFeedbackType>(m.FeedbackSource);
  c.DriveMotorInitialConfigs = to_cpp(m.DriveMotorInitialConfigs);
  c.SteerMotorInitialConfigs = to_cpp(m.SteerMotorInitialConfigs);
  c.EncoderInitialConfigs = to_cpp(m.EncoderInitialConfigs);
  c.SteerInertia = units::kilogram_square_meter_t{m.SteerInertia};
  c.DriveInertia = units::kilogram_square_meter_t{m.DriveInertia};
  c.SteerFrictionVoltage = units::volt_t{m.SteerFrictionVoltage};
  c.DriveFrictionVoltage = units::volt_t{m.DriveFrictionVoltage};
  return c;
}

template <std::size_t... I>
Drivetrain* MakeDrivetrain(const sw::SwerveDrivetrainConstants& constants, double hz,
                           const std::array<double, 3>& odom, const std::array<double, 3>& vision,
                           const std::vector<ModuleConstants>& modules, std::index_sequence<I...>) {
  return new Drivetrain{constants, units::hertz_t{hz}, odom, vision, modules[I]...};
}

std::vector<units::newton_t> Forces(const double* values, int32_t count) {
  std::vector<units::newton_t> out;
  for (int32_t i = 0; values != nullptr && i < count; i++) {
    out.push_back(units::newton_t{values[i]});
  }
  return out;
}

void SetHeading(ctre::phoenix6::swerve::PhoenixPIDController& pid, const phx_SwerveRequest& r) {
  pid.SetPID(r.HeadingP, r.HeadingI, r.HeadingD);
  pid.SetIZone(r.HeadingIZone);
  if (r.HeadingContinuous) {
    pid.EnableContinuousInput(r.HeadingMinInput, r.HeadingMaxInput);
  } else {
    pid.DisableContinuousInput();
  }
  pid.SetTolerance(r.HeadingPositionTolerance, r.HeadingVelocityTolerance);
  pid.SetIntegratorRange(r.HeadingMinIntegral, r.HeadingMaxIntegral);
}

template <class R>
void Common(R& o, const phx_SwerveRequest& r) {
  o.DriveRequestType = static_cast<sw::DriveRequestType>(r.DriveRequestType);
  o.SteerRequestType = static_cast<sw::SteerRequestType>(r.SteerRequestType);
}

}  // namespace

extern "C" {

void* phx_device_new(int32_t kind, int32_t id, const char* canbus) {
  const CANBus bus{InternBusName(canbus)};
  switch (kind) {
    case kTalonFX:
      return new TalonFX{id, bus};
    case kCANcoder:
      return new CANcoder{id, bus};
    case kCANrange:
      return new CANrange{id, bus};
    case kPigeon2:
      return new Pigeon2{id, bus};
    default:
      return nullptr;
  }
}

void phx_device_free(int32_t kind, void* device) {
  switch (kind) {
    case kTalonFX:
      delete static_cast<TalonFX*>(device);
      break;
    case kCANcoder:
      delete static_cast<CANcoder*>(device);
      break;
    case kCANrange:
      delete static_cast<CANrange*>(device);
      break;
    case kPigeon2:
      delete static_cast<Pigeon2*>(device);
      break;
    default:
      break;
  }
}

int32_t phx_device_apply_config(int32_t kind, void* device, int32_t config_kind,
                                const void* configs, double timeout_seconds) {
  return apply_config(kind, device, config_kind, configs, timeout_seconds);
}

int32_t phx_device_set_position(int32_t kind, void* device, double value, double timeout_seconds) {
  const units::second_t timeout{timeout_seconds};
  switch (kind) {
    case kTalonFX:
      return static_cast<TalonFX*>(device)->SetPosition(units::turn_t{value}, timeout);
    case kCANcoder:
      return static_cast<CANcoder*>(device)->SetPosition(units::turn_t{value}, timeout);
    case kPigeon2:
      return static_cast<Pigeon2*>(device)->SetYaw(units::degree_t{value}, timeout);
    default:
      return StatusCode::InvalidParamValue;
  }
}

int32_t phx_device_is_connected(int32_t kind, void* device, double max_latency_seconds) {
  auto* d = AsParent(kind, device);
  return d != nullptr && d->IsConnected(units::second_t{max_latency_seconds}) ? 1 : 0;
}

int32_t phx_device_optimize_bus_utilization(int32_t kind, void* device, double frequency_hz,
                                            double timeout_seconds) {
  auto* d = AsParent(kind, device);
  if (d == nullptr)
    return StatusCode::InvalidParamValue;
  return d->OptimizeBusUtilization(units::hertz_t{frequency_hz}, units::second_t{timeout_seconds});
}

int32_t phx_device_reset_signal_frequencies(int32_t kind, void* device, double timeout_seconds) {
  auto* d = AsParent(kind, device);
  if (d == nullptr)
    return StatusCode::InvalidParamValue;
  return d->ResetSignalFrequencies(units::second_t{timeout_seconds});
}

void* phx_device_signal(int32_t kind, void* device, int32_t index) {
  switch (kind) {
    case kTalonFX:
      return signal_of(*static_cast<TalonFX*>(device), index);
    case kCANcoder:
      return signal_of(*static_cast<CANcoder*>(device), index);
    case kCANrange:
      return signal_of(*static_cast<CANrange*>(device), index);
    case kPigeon2:
      return signal_of(*static_cast<Pigeon2*>(device), index);
    default:
      return nullptr;
  }
}

int32_t phx_talonfx_set_control(void* talonfx, int32_t control_kind, const void* request) {
  return set_control(*static_cast<TalonFX*>(talonfx), control_kind, request);
}

int32_t phx_signals_refresh(void* const* signals, int32_t count, double timeout_seconds) {
  auto list = Signals(signals, count);
  if (list.empty())
    return StatusCode::OK;
  const std::span<BaseStatusSignal* const> span{list.data(), list.size()};
  if (timeout_seconds > 0) {
    return BaseStatusSignal::WaitForAll(units::second_t{timeout_seconds}, span);
  }
  return BaseStatusSignal::RefreshAll(span);
}

int32_t phx_signals_set_update_frequency(void* const* signals, int32_t count, double frequency_hz,
                                         double timeout_seconds) {
  auto list = Signals(signals, count);
  if (list.empty())
    return StatusCode::OK;
  int32_t out = StatusCode::OK;
  for (auto* s : list) {
    const int32_t status =
        s->SetUpdateFrequency(units::hertz_t{frequency_hz}, units::second_t{timeout_seconds});
    if (out == StatusCode::OK)
      out = status;
  }
  return out;
}

void phx_signal_read(void* signal, double* value, double* timestamp, int32_t* timestamp_valid,
                     int32_t* status) {
  const auto* s = static_cast<BaseStatusSignal*>(signal);
  *value = s->GetValueAsDouble();
  const auto& t = s->GetTimestamp();
  *timestamp = t.GetTime().value();
  *timestamp_valid = t.IsValid() ? 1 : 0;
  *status = s->GetStatus();
}

double phx_signal_applied_frequency(void* signal) {
  return static_cast<BaseStatusSignal*>(signal)->GetAppliedUpdateFrequency().value();
}

double phx_current_time_seconds(void) { return ctre::phoenix6::utils::GetCurrentTime().value(); }

int32_t phx_signal_logger_set_path(const char* path) {
  return ctre::phoenix6::SignalLogger::SetPath(path);
}
int32_t phx_signal_logger_start(void) { return ctre::phoenix6::SignalLogger::Start(); }
int32_t phx_signal_logger_stop(void) { return ctre::phoenix6::SignalLogger::Stop(); }
int32_t phx_signal_logger_enable_auto_logging(int32_t enable) {
  return ctre::phoenix6::SignalLogger::EnableAutoLogging(enable != 0);
}
int32_t phx_signal_logger_write_string(const char* name, const char* value) {
  return ctre::phoenix6::SignalLogger::WriteString(name, value);
}
int32_t phx_signal_logger_write_double(const char* name, double value, const char* units) {
  return ctre::phoenix6::SignalLogger::WriteDouble(name, value, units);
}
int32_t phx_signal_logger_write_boolean(const char* name, int32_t value) {
  return ctre::phoenix6::SignalLogger::WriteBoolean(name, value != 0);
}
int32_t phx_signal_logger_write_integer(const char* name, int64_t value, const char* units) {
  return ctre::phoenix6::SignalLogger::WriteInteger(name, value, units);
}

void* phx_swerve_new(const phx_SwerveDrivetrainConstants* constants,
                     const phx_SwerveModuleConstants* modules, int32_t module_count,
                     double odometry_frequency_hz, const double odometry_std_devs[3],
                     const double vision_std_devs[3]) {
  sw::SwerveDrivetrainConstants c{};
  c.CANBusName = InternBusName(constants->CANBusName);
  c.Pigeon2Id = constants->Pigeon2Id;
  if (constants->HasPigeon2Configs) {
    c.Pigeon2Configs = to_cpp(constants->Pigeon2Configs);
  }
  std::vector<ModuleConstants> list;
  for (int32_t i = 0; i < module_count; i++) {
    list.push_back(ToCpp(modules[i]));
  }
  const std::array<double, 3> odom{odometry_std_devs[0], odometry_std_devs[1],
                                   odometry_std_devs[2]};
  const std::array<double, 3> vision{vision_std_devs[0], vision_std_devs[1], vision_std_devs[2]};
  auto handle = std::make_unique<SwerveHandle>();
  switch (module_count) {
    case 2:
      handle->drivetrain.reset(MakeDrivetrain(c, odometry_frequency_hz, odom, vision, list,
                                              std::make_index_sequence<2>{}));
      break;
    case 3:
      handle->drivetrain.reset(MakeDrivetrain(c, odometry_frequency_hz, odom, vision, list,
                                              std::make_index_sequence<3>{}));
      break;
    case 4:
      handle->drivetrain.reset(MakeDrivetrain(c, odometry_frequency_hz, odom, vision, list,
                                              std::make_index_sequence<4>{}));
      break;
    default:
      return nullptr;
  }
  return handle.release();
}

void phx_swerve_free(void* drivetrain) { delete static_cast<SwerveHandle*>(drivetrain); }

void phx_swerve_set_control(void* drivetrain, const phx_SwerveRequest* r) {
  auto& d = *static_cast<SwerveHandle*>(drivetrain)->drivetrain;
  const frc::Translation2d center{units::meter_t{r->CenterOfRotationX},
                                  units::meter_t{r->CenterOfRotationY}};
  const auto perspective = static_cast<req::ForwardPerspectiveValue>(r->ForwardPerspective);
  switch (r->kind) {
    case 0:
      d.SetControl(req::Idle{});
      break;
    case 1: {
      req::SwerveDriveBrake o{};
      Common(o, *r);
      d.SetControl(std::move(o));
      break;
    }
    case 2: {
      req::FieldCentric o{};
      Common(o, *r);
      o.VelocityX = units::meters_per_second_t{r->VelocityX};
      o.VelocityY = units::meters_per_second_t{r->VelocityY};
      o.RotationalRate = units::radians_per_second_t{r->RotationalRate};
      o.Deadband = units::meters_per_second_t{r->Deadband};
      o.RotationalDeadband = units::radians_per_second_t{r->RotationalDeadband};
      o.CenterOfRotation = center;
      o.DesaturateWheelSpeeds = r->DesaturateWheelSpeeds != 0;
      o.ForwardPerspective = perspective;
      d.SetControl(std::move(o));
      break;
    }
    case 3: {
      req::RobotCentric o{};
      Common(o, *r);
      o.VelocityX = units::meters_per_second_t{r->VelocityX};
      o.VelocityY = units::meters_per_second_t{r->VelocityY};
      o.RotationalRate = units::radians_per_second_t{r->RotationalRate};
      o.Deadband = units::meters_per_second_t{r->Deadband};
      o.RotationalDeadband = units::radians_per_second_t{r->RotationalDeadband};
      o.CenterOfRotation = center;
      o.DesaturateWheelSpeeds = r->DesaturateWheelSpeeds != 0;
      d.SetControl(std::move(o));
      break;
    }
    case 4: {
      req::PointWheelsAt o{};
      Common(o, *r);
      o.ModuleDirection = frc::Rotation2d{units::radian_t{r->ModuleDirection}};
      d.SetControl(std::move(o));
      break;
    }
    case 5: {
      req::ApplyRobotSpeeds o{};
      Common(o, *r);
      o.Speeds = frc::ChassisSpeeds{units::meters_per_second_t{r->SpeedsVx},
                                    units::meters_per_second_t{r->SpeedsVy},
                                    units::radians_per_second_t{r->SpeedsOmega}};
      o.WheelForceFeedforwardsX =
          Forces(r->WheelForceFeedforwardsX, r->WheelForceFeedforwardsXCount);
      o.WheelForceFeedforwardsY =
          Forces(r->WheelForceFeedforwardsY, r->WheelForceFeedforwardsYCount);
      o.CenterOfRotation = center;
      o.DesaturateWheelSpeeds = r->DesaturateWheelSpeeds != 0;
      d.SetControl(std::move(o));
      break;
    }
    case 6: {
      req::ApplyFieldSpeeds o{};
      Common(o, *r);
      o.Speeds = frc::ChassisSpeeds{units::meters_per_second_t{r->SpeedsVx},
                                    units::meters_per_second_t{r->SpeedsVy},
                                    units::radians_per_second_t{r->SpeedsOmega}};
      o.WheelForceFeedforwardsX =
          Forces(r->WheelForceFeedforwardsX, r->WheelForceFeedforwardsXCount);
      o.WheelForceFeedforwardsY =
          Forces(r->WheelForceFeedforwardsY, r->WheelForceFeedforwardsYCount);
      o.CenterOfRotation = center;
      o.DesaturateWheelSpeeds = r->DesaturateWheelSpeeds != 0;
      o.ForwardPerspective = perspective;
      d.SetControl(std::move(o));
      break;
    }
    case 7: {
      req::FieldCentricFacingAngle o{};
      Common(o, *r);
      o.VelocityX = units::meters_per_second_t{r->VelocityX};
      o.VelocityY = units::meters_per_second_t{r->VelocityY};
      o.TargetDirection = frc::Rotation2d{units::radian_t{r->TargetDirection}};
      o.TargetRateFeedforward = units::radians_per_second_t{r->TargetRateFeedforward};
      o.Deadband = units::meters_per_second_t{r->Deadband};
      o.RotationalDeadband = units::radians_per_second_t{r->RotationalDeadband};
      o.MaxAbsRotationalRate = units::radians_per_second_t{r->MaxAbsRotationalRate};
      o.CenterOfRotation = center;
      o.DesaturateWheelSpeeds = r->DesaturateWheelSpeeds != 0;
      o.ForwardPerspective = perspective;
      o.TargetDirectionPerspective =
          static_cast<req::TargetDirectionPerspectiveValue>(r->TargetDirectionPerspective);
      SetHeading(o.HeadingController, *r);
      d.SetControl(std::move(o));
      break;
    }
    case 8: {
      req::RobotCentricFacingAngle o{};
      Common(o, *r);
      o.VelocityX = units::meters_per_second_t{r->VelocityX};
      o.VelocityY = units::meters_per_second_t{r->VelocityY};
      o.TargetDirection = frc::Rotation2d{units::radian_t{r->TargetDirection}};
      o.TargetRateFeedforward = units::radians_per_second_t{r->TargetRateFeedforward};
      o.Deadband = units::meters_per_second_t{r->Deadband};
      o.RotationalDeadband = units::radians_per_second_t{r->RotationalDeadband};
      o.MaxAbsRotationalRate = units::radians_per_second_t{r->MaxAbsRotationalRate};
      o.CenterOfRotation = center;
      o.DesaturateWheelSpeeds = r->DesaturateWheelSpeeds != 0;
      o.ForwardPerspective = perspective;
      SetHeading(o.HeadingController, *r);
      d.SetControl(std::move(o));
      break;
    }
    case 9:
      d.SetControl(req::SysIdSwerveTranslation{}.WithVolts(units::volt_t{r->VoltsToApply}));
      break;
    case 10:
      d.SetControl(req::SysIdSwerveRotation{}.WithRotationalRate(
          units::radians_per_second_t{r->RotationalRate}));
      break;
    case 11:
      d.SetControl(req::SysIdSwerveSteerGains{}.WithVolts(units::volt_t{r->VoltsToApply}));
      break;
    default:
      break;
  }
}

void phx_swerve_get_state(void* drivetrain, phx_SwerveDriveState* state,
                          phx_SwerveModuleState* module_states,
                          phx_SwerveModuleState* module_targets,
                          phx_SwerveModulePosition* module_positions, int32_t module_count) {
  const auto s = static_cast<SwerveHandle*>(drivetrain)->drivetrain->GetState();
  state->PoseX = s.Pose.X().value();
  state->PoseY = s.Pose.Y().value();
  state->PoseRotation = s.Pose.Rotation().Radians().value();
  state->SpeedsVx = s.Speeds.vx.value();
  state->SpeedsVy = s.Speeds.vy.value();
  state->SpeedsOmega = s.Speeds.omega.value();
  state->RawHeading = s.RawHeading.Radians().value();
  state->Timestamp = s.Timestamp.value();
  state->OdometryPeriod = s.OdometryPeriod.value();
  state->SuccessfulDaqs = s.SuccessfulDaqs;
  state->FailedDaqs = s.FailedDaqs;
  for (int32_t i = 0; i < module_count; i++) {
    const auto n = static_cast<std::size_t>(i);
    if (n < s.ModuleStates.size()) {
      module_states[i] = {s.ModuleStates[n].speed.value(),
                          s.ModuleStates[n].angle.Radians().value()};
    }
    if (n < s.ModuleTargets.size()) {
      module_targets[i] = {s.ModuleTargets[n].speed.value(),
                           s.ModuleTargets[n].angle.Radians().value()};
    }
    if (n < s.ModulePositions.size()) {
      module_positions[i] = {s.ModulePositions[n].distance.value(),
                             s.ModulePositions[n].angle.Radians().value()};
    }
  }
}

void phx_swerve_reset_pose(void* drivetrain, double x, double y, double rotation) {
  static_cast<SwerveHandle*>(drivetrain)
      ->drivetrain->ResetPose(frc::Pose2d{units::meter_t{x}, units::meter_t{y},
                                          frc::Rotation2d{units::radian_t{rotation}}});
}

void phx_swerve_seed_field_centric(void* drivetrain, double rotation) {
  static_cast<SwerveHandle*>(drivetrain)
      ->drivetrain->SeedFieldCentric(frc::Rotation2d{units::radian_t{rotation}});
}

void phx_swerve_set_operator_perspective_forward(void* drivetrain, double rotation) {
  static_cast<SwerveHandle*>(drivetrain)
      ->drivetrain->SetOperatorPerspectiveForward(frc::Rotation2d{units::radian_t{rotation}});
}

void phx_swerve_add_vision_measurement(void* drivetrain, double x, double y, double rotation,
                                       double timestamp, const double* std_devs) {
  auto& d = *static_cast<SwerveHandle*>(drivetrain)->drivetrain;
  const frc::Pose2d pose{units::meter_t{x}, units::meter_t{y},
                         frc::Rotation2d{units::radian_t{rotation}}};
  if (std_devs != nullptr) {
    d.AddVisionMeasurement(pose, units::second_t{timestamp},
                           std::array<double, 3>{std_devs[0], std_devs[1], std_devs[2]});
  } else {
    d.AddVisionMeasurement(pose, units::second_t{timestamp});
  }
}

void phx_swerve_set_std_devs(void* drivetrain, int32_t state, const double std_devs[3]) {
  auto& d = *static_cast<SwerveHandle*>(drivetrain)->drivetrain;
  const std::array<double, 3> v{std_devs[0], std_devs[1], std_devs[2]};
  if (state) {
    d.SetStateStdDevs(v);
  } else {
    d.SetVisionMeasurementStdDevs(v);
  }
}

void phx_swerve_odometry(void* drivetrain, int32_t start) {
  auto& thread = static_cast<SwerveHandle*>(drivetrain)->drivetrain->GetOdometryThread();
  if (start) {
    thread.Start();
  } else {
    thread.Stop();
  }
}

}  // extern "C"

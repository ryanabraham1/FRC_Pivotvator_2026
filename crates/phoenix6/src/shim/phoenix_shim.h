/*
 * extern "C" shim over CTRE Phoenix 6 (C++, v26.3.0) for the Rust phoenix6 crate's roboRIO
 * backend. The Rust side (src/ffi.rs) declares exactly these functions.
 *
 * Devices: kind 0 = TalonFX, 1 = CANcoder, 2 = CANrange, 3 = Pigeon2. A device handle is the
 * C++ object (new'd here, deleted by phx_device_free). Signal handles are the device's own
 * BaseStatusSignal objects: valid while the device lives.
 *
 * Status returns are ctre::phoenix::StatusCode values (0 = OK).
 */
#pragma once

#include <stdint.h>

#include "phoenix_shim_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --- devices ----------------------------------------------------------------------------- */
void* phx_device_new(int32_t kind, int32_t id, const char* canbus);
void phx_device_free(int32_t kind, void* device);
int32_t phx_device_apply_config(int32_t kind, void* device, int32_t config_kind,
                                const void* configs, double timeout_seconds);
int32_t phx_device_set_position(int32_t kind, void* device, double value, double timeout_seconds);
int32_t phx_device_is_connected(int32_t kind, void* device, double max_latency_seconds);
int32_t phx_device_optimize_bus_utilization(int32_t kind, void* device, double frequency_hz,
                                            double timeout_seconds);
int32_t phx_device_reset_signal_frequencies(int32_t kind, void* device, double timeout_seconds);
/* The device's signal number `index` (the order of the generated getters), or NULL. */
void* phx_device_signal(int32_t kind, void* device, int32_t index);
/* control_kind: enum phx_ControlKind; request: the matching phx_<Request>. */
int32_t phx_talonfx_set_control(void* talonfx, int32_t control_kind, const void* request);

/* --- status signals ---------------------------------------------------------------------- */
/* RefreshAll (timeout 0) or WaitForAll(timeout). */
int32_t phx_signals_refresh(void* const* signals, int32_t count, double timeout_seconds);
int32_t phx_signals_set_update_frequency(void* const* signals, int32_t count, double frequency_hz,
                                         double timeout_seconds);
void phx_signal_read(void* signal, double* value, double* timestamp, int32_t* timestamp_valid,
                     int32_t* status);
double phx_signal_applied_frequency(void* signal);
double phx_current_time_seconds(void);

/* --- SignalLogger -------------------------------------------------------------------------- */
int32_t phx_signal_logger_set_path(const char* path);
int32_t phx_signal_logger_start(void);
int32_t phx_signal_logger_stop(void);
int32_t phx_signal_logger_enable_auto_logging(int32_t enable);
int32_t phx_signal_logger_write_string(const char* name, const char* value);
int32_t phx_signal_logger_write_double(const char* name, double value, const char* units);
int32_t phx_signal_logger_write_boolean(const char* name, int32_t value);
int32_t phx_signal_logger_write_integer(const char* name, int64_t value, const char* units);

/* --- swerve ------------------------------------------------------------------------------- */
typedef struct phx_SwerveModuleConstants {
  int32_t SteerMotorId, DriveMotorId, EncoderId;
  double EncoderOffset, LocationX, LocationY;
  int32_t DriveMotorInverted, SteerMotorInverted, EncoderInverted;
  double DriveMotorGearRatio, SteerMotorGearRatio, CouplingGearRatio, WheelRadius;
  phx_Slot0Configs SteerMotorGains, DriveMotorGains;
  int32_t SteerMotorClosedLoopOutput, DriveMotorClosedLoopOutput;
  double SlipCurrent, SpeedAt12Volts;
  int32_t DriveMotorType, SteerMotorType, FeedbackSource;
  phx_TalonFXConfiguration DriveMotorInitialConfigs, SteerMotorInitialConfigs;
  phx_CANcoderConfiguration EncoderInitialConfigs;
  double SteerInertia, DriveInertia, SteerFrictionVoltage, DriveFrictionVoltage;
} phx_SwerveModuleConstants;

typedef struct phx_SwerveDrivetrainConstants {
  const char* CANBusName;
  int32_t Pigeon2Id;
  int32_t HasPigeon2Configs;
  phx_Pigeon2Configuration Pigeon2Configs;
} phx_SwerveDrivetrainConstants;

/* Every swerve request in one struct; `kind` says which (see the Rust SwerveRequest order:
 * 0 Idle, 1 SwerveDriveBrake, 2 FieldCentric, 3 RobotCentric, 4 PointWheelsAt,
 * 5 ApplyRobotSpeeds, 6 ApplyFieldSpeeds, 7 FieldCentricFacingAngle, 8 RobotCentricFacingAngle,
 * 9 SysIdSwerveTranslation, 10 SysIdSwerveRotation, 11 SysIdSwerveSteerGains). */
typedef struct phx_SwerveRequest {
  int32_t kind;
  double VelocityX, VelocityY, RotationalRate, Deadband, RotationalDeadband;
  double CenterOfRotationX, CenterOfRotationY;
  int32_t DriveRequestType, SteerRequestType, DesaturateWheelSpeeds, ForwardPerspective,
      TargetDirectionPerspective;
  double TargetDirection, TargetRateFeedforward, MaxAbsRotationalRate, ModuleDirection;
  double SpeedsVx, SpeedsVy, SpeedsOmega;
  const double* WheelForceFeedforwardsX;
  const double* WheelForceFeedforwardsY;
  int32_t WheelForceFeedforwardsXCount, WheelForceFeedforwardsYCount;
  double HeadingP, HeadingI, HeadingD, HeadingIZone;
  int32_t HeadingContinuous;
  double HeadingMinInput, HeadingMaxInput, HeadingPositionTolerance, HeadingVelocityTolerance;
  double HeadingMinIntegral, HeadingMaxIntegral;
  double VoltsToApply;
} phx_SwerveRequest;

typedef struct phx_SwerveModuleState {
  double speed, angle; /* m/s, rad */
} phx_SwerveModuleState;

typedef struct phx_SwerveModulePosition {
  double distance, angle; /* m, rad */
} phx_SwerveModulePosition;

typedef struct phx_SwerveDriveState {
  double PoseX, PoseY, PoseRotation;
  double SpeedsVx, SpeedsVy, SpeedsOmega;
  double RawHeading, Timestamp, OdometryPeriod;
  int32_t SuccessfulDaqs, FailedDaqs;
} phx_SwerveDriveState;

void* phx_swerve_new(const phx_SwerveDrivetrainConstants* constants,
                     const phx_SwerveModuleConstants* modules, int32_t module_count,
                     double odometry_frequency_hz, const double odometry_std_devs[3],
                     const double vision_std_devs[3]);
void phx_swerve_free(void* drivetrain);
void phx_swerve_set_control(void* drivetrain, const phx_SwerveRequest* request);
/* Fills `state` and the module arrays (each `module_count` long). */
void phx_swerve_get_state(void* drivetrain, phx_SwerveDriveState* state,
                          phx_SwerveModuleState* module_states,
                          phx_SwerveModuleState* module_targets,
                          phx_SwerveModulePosition* module_positions, int32_t module_count);
void phx_swerve_reset_pose(void* drivetrain, double x, double y, double rotation);
void phx_swerve_seed_field_centric(void* drivetrain, double rotation);
void phx_swerve_set_operator_perspective_forward(void* drivetrain, double rotation);
void phx_swerve_add_vision_measurement(void* drivetrain, double x, double y, double rotation,
                                       double timestamp, const double* std_devs /* NULL: none */);
void phx_swerve_set_std_devs(void* drivetrain, int32_t state /* 1 state, 0 vision */,
                             const double std_devs[3]);
void phx_swerve_odometry(void* drivetrain, int32_t start);

#ifdef __cplusplus
}
#endif

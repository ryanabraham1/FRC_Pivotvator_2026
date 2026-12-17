//! roboRIO backend: `extern "C"` bindings to the Phoenix 6 shim (`src/shim/phoenix_shim.h`)
//! and the backend functions built on them. The only `unsafe` code in the crate is here.

#![allow(non_camel_case_types, non_snake_case)]

use std::ffi::{c_char, c_void, CString};

use wpimath::{Pose2d, Rotation2d, SwerveModulePosition, SwerveModuleState, Translation2d};

use crate::ffi_types::*;
use crate::signal_logger::SignalLoggerEvent;
use crate::status_code::StatusCode;
use crate::swerve::requests::SwerveRequest;
use crate::swerve::{SwerveDriveState, SwerveDrivetrainConstants, SwerveModuleConstants};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_SwerveModuleConstants {
    pub SteerMotorId: i32,
    pub DriveMotorId: i32,
    pub EncoderId: i32,
    pub EncoderOffset: f64,
    pub LocationX: f64,
    pub LocationY: f64,
    pub DriveMotorInverted: i32,
    pub SteerMotorInverted: i32,
    pub EncoderInverted: i32,
    pub DriveMotorGearRatio: f64,
    pub SteerMotorGearRatio: f64,
    pub CouplingGearRatio: f64,
    pub WheelRadius: f64,
    pub SteerMotorGains: phx_Slot0Configs,
    pub DriveMotorGains: phx_Slot0Configs,
    pub SteerMotorClosedLoopOutput: i32,
    pub DriveMotorClosedLoopOutput: i32,
    pub SlipCurrent: f64,
    pub SpeedAt12Volts: f64,
    pub DriveMotorType: i32,
    pub SteerMotorType: i32,
    pub FeedbackSource: i32,
    pub DriveMotorInitialConfigs: phx_TalonFXConfiguration,
    pub SteerMotorInitialConfigs: phx_TalonFXConfiguration,
    pub EncoderInitialConfigs: phx_CANcoderConfiguration,
    pub SteerInertia: f64,
    pub DriveInertia: f64,
    pub SteerFrictionVoltage: f64,
    pub DriveFrictionVoltage: f64,
}

#[repr(C)]
pub struct phx_SwerveDrivetrainConstants {
    pub CANBusName: *const c_char,
    pub Pigeon2Id: i32,
    pub HasPigeon2Configs: i32,
    pub Pigeon2Configs: phx_Pigeon2Configuration,
}

#[repr(C)]
pub struct phx_SwerveRequest {
    pub kind: i32,
    pub VelocityX: f64,
    pub VelocityY: f64,
    pub RotationalRate: f64,
    pub Deadband: f64,
    pub RotationalDeadband: f64,
    pub CenterOfRotationX: f64,
    pub CenterOfRotationY: f64,
    pub DriveRequestType: i32,
    pub SteerRequestType: i32,
    pub DesaturateWheelSpeeds: i32,
    pub ForwardPerspective: i32,
    pub TargetDirectionPerspective: i32,
    pub TargetDirection: f64,
    pub TargetRateFeedforward: f64,
    pub MaxAbsRotationalRate: f64,
    pub ModuleDirection: f64,
    pub SpeedsVx: f64,
    pub SpeedsVy: f64,
    pub SpeedsOmega: f64,
    pub WheelForceFeedforwardsX: *const f64,
    pub WheelForceFeedforwardsY: *const f64,
    pub WheelForceFeedforwardsXCount: i32,
    pub WheelForceFeedforwardsYCount: i32,
    pub HeadingP: f64,
    pub HeadingI: f64,
    pub HeadingD: f64,
    pub HeadingIZone: f64,
    pub HeadingContinuous: i32,
    pub HeadingMinInput: f64,
    pub HeadingMaxInput: f64,
    pub HeadingPositionTolerance: f64,
    pub HeadingVelocityTolerance: f64,
    pub HeadingMinIntegral: f64,
    pub HeadingMaxIntegral: f64,
    pub VoltsToApply: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct phx_SwerveModuleState {
    pub speed: f64,
    pub angle: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct phx_SwerveModulePosition {
    pub distance: f64,
    pub angle: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct phx_SwerveDriveState {
    pub PoseX: f64,
    pub PoseY: f64,
    pub PoseRotation: f64,
    pub SpeedsVx: f64,
    pub SpeedsVy: f64,
    pub SpeedsOmega: f64,
    pub RawHeading: f64,
    pub Timestamp: f64,
    pub OdometryPeriod: f64,
    pub SuccessfulDaqs: i32,
    pub FailedDaqs: i32,
}

extern "C" {
    fn phx_device_new(kind: i32, id: i32, canbus: *const c_char) -> *mut c_void;
    fn phx_device_free(kind: i32, device: *mut c_void);
    fn phx_device_apply_config(
        kind: i32,
        device: *mut c_void,
        config_kind: i32,
        configs: *const c_void,
        timeout_seconds: f64,
    ) -> i32;
    fn phx_device_set_position(kind: i32, device: *mut c_void, value: f64, timeout: f64) -> i32;
    fn phx_device_is_connected(kind: i32, device: *mut c_void, max_latency: f64) -> i32;
    fn phx_device_optimize_bus_utilization(
        kind: i32,
        device: *mut c_void,
        frequency_hz: f64,
        timeout_seconds: f64,
    ) -> i32;
    fn phx_device_reset_signal_frequencies(kind: i32, device: *mut c_void, timeout: f64) -> i32;
    fn phx_device_signal(kind: i32, device: *mut c_void, index: i32) -> *mut c_void;
    fn phx_talonfx_set_control(talonfx: *mut c_void, kind: i32, request: *const c_void) -> i32;

    fn phx_signals_refresh(signals: *const *mut c_void, count: i32, timeout: f64) -> i32;
    fn phx_signals_set_update_frequency(
        signals: *const *mut c_void,
        count: i32,
        frequency_hz: f64,
        timeout: f64,
    ) -> i32;
    fn phx_signal_read(
        signal: *mut c_void,
        value: *mut f64,
        timestamp: *mut f64,
        timestamp_valid: *mut i32,
        status: *mut i32,
    );
    fn phx_signal_applied_frequency(signal: *mut c_void) -> f64;
    fn phx_current_time_seconds() -> f64;

    fn phx_signal_logger_set_path(path: *const c_char) -> i32;
    fn phx_signal_logger_start() -> i32;
    fn phx_signal_logger_stop() -> i32;
    fn phx_signal_logger_enable_auto_logging(enable: i32) -> i32;
    fn phx_signal_logger_write_string(name: *const c_char, value: *const c_char) -> i32;
    fn phx_signal_logger_write_double(name: *const c_char, value: f64, units: *const c_char)
        -> i32;
    fn phx_signal_logger_write_boolean(name: *const c_char, value: i32) -> i32;
    fn phx_signal_logger_write_integer(
        name: *const c_char,
        value: i64,
        units: *const c_char,
    ) -> i32;

    fn phx_swerve_new(
        constants: *const phx_SwerveDrivetrainConstants,
        modules: *const phx_SwerveModuleConstants,
        module_count: i32,
        odometry_frequency_hz: f64,
        odometry_std_devs: *const f64,
        vision_std_devs: *const f64,
    ) -> *mut c_void;
    fn phx_swerve_free(drivetrain: *mut c_void);
    fn phx_swerve_set_control(drivetrain: *mut c_void, request: *const phx_SwerveRequest);
    fn phx_swerve_get_state(
        drivetrain: *mut c_void,
        state: *mut phx_SwerveDriveState,
        module_states: *mut phx_SwerveModuleState,
        module_targets: *mut phx_SwerveModuleState,
        module_positions: *mut phx_SwerveModulePosition,
        module_count: i32,
    );
    fn phx_swerve_reset_pose(drivetrain: *mut c_void, x: f64, y: f64, rotation: f64);
    fn phx_swerve_seed_field_centric(drivetrain: *mut c_void, rotation: f64);
    fn phx_swerve_set_operator_perspective_forward(drivetrain: *mut c_void, rotation: f64);
    fn phx_swerve_add_vision_measurement(
        drivetrain: *mut c_void,
        x: f64,
        y: f64,
        rotation: f64,
        timestamp: f64,
        std_devs: *const f64,
    );
    fn phx_swerve_set_std_devs(drivetrain: *mut c_void, state: i32, std_devs: *const f64);
    fn phx_swerve_odometry(drivetrain: *mut c_void, start: i32);
}

fn cstr(s: &str) -> CString {
    CString::new(s.replace('\0', "")).unwrap_or_default()
}

/// Data pointer of a boxed FFI payload.
fn payload_ptr(b: &dyn std::any::Any) -> *const c_void {
    b as *const dyn std::any::Any as *const c_void
}

pub(crate) fn current_time_seconds() -> f64 {
    // SAFETY: no arguments; Phoenix's time source.
    unsafe { phx_current_time_seconds() }
}

pub(crate) fn signal_logger(e: &SignalLoggerEvent) -> StatusCode {
    // SAFETY: every pointer is a live CString for the duration of the call.
    let code = unsafe {
        match e {
            SignalLoggerEvent::SetPath(p) => phx_signal_logger_set_path(cstr(p).as_ptr()),
            SignalLoggerEvent::Start => phx_signal_logger_start(),
            SignalLoggerEvent::Stop => phx_signal_logger_stop(),
            SignalLoggerEvent::EnableAutoLogging(b) => {
                phx_signal_logger_enable_auto_logging(*b as i32)
            }
            SignalLoggerEvent::WriteString(n, v) => {
                phx_signal_logger_write_string(cstr(n).as_ptr(), cstr(v).as_ptr())
            }
            SignalLoggerEvent::WriteDouble(n, v, u) => {
                phx_signal_logger_write_double(cstr(n).as_ptr(), *v, cstr(u).as_ptr())
            }
            SignalLoggerEvent::WriteBoolean(n, v) => {
                phx_signal_logger_write_boolean(cstr(n).as_ptr(), *v as i32)
            }
            SignalLoggerEvent::WriteInteger(n, v, u) => {
                phx_signal_logger_write_integer(cstr(n).as_ptr(), *v, cstr(u).as_ptr())
            }
        }
    };
    StatusCode(code)
}

/// The backend functions (same signatures as the simulation ones in `crate::backend`).
pub(crate) mod backend {
    use super::*;
    use crate::configs_apply::Configuration;
    use crate::controls::ControlRequest;
    use crate::hardware::{DeviceKind, DeviceState};
    use crate::status_signal::BaseStatusSignal;

    pub(crate) fn device_created(state: &mut DeviceState) {
        let bus = cstr(&state.key.bus);
        // SAFETY: `bus` outlives the call; the shim copies the name.
        state.ffi = unsafe { phx_device_new(state.key.kind as i32, state.key.id, bus.as_ptr()) };
    }

    pub(crate) fn device_dropped(state: &mut DeviceState) {
        if !state.ffi.is_null() {
            // SAFETY: the handle came from phx_device_new with this kind and is freed once.
            unsafe { phx_device_free(state.key.kind as i32, state.ffi) };
            state.ffi = std::ptr::null_mut();
        }
    }

    pub(crate) fn signal_handle(state: &DeviceState, index: i32) -> *mut c_void {
        if state.ffi.is_null() {
            return std::ptr::null_mut();
        }
        // SAFETY: live device handle of this kind.
        unsafe { phx_device_signal(state.key.kind as i32, state.ffi, index) }
    }

    fn handles(signals: &[BaseStatusSignal]) -> Vec<*mut c_void> {
        signals
            .iter()
            .map(|s| s.state.borrow().ffi)
            .filter(|p| !p.is_null())
            .collect()
    }

    pub(crate) fn refresh_signals(
        signals: &[BaseStatusSignal],
        timeout_seconds: f64,
    ) -> StatusCode {
        let list = handles(signals);
        // SAFETY: the handles belong to devices kept alive by the registry.
        let out = unsafe { phx_signals_refresh(list.as_ptr(), list.len() as i32, timeout_seconds) };
        for s in signals {
            let mut st = s.state.borrow_mut();
            if st.ffi.is_null() {
                st.status = StatusCode::RX_TIMEOUT;
                continue;
            }
            let (mut value, mut time, mut valid, mut status) = (0.0, 0.0, 0, 0);
            // SAFETY: live signal handle; out-pointers are locals.
            unsafe { phx_signal_read(st.ffi, &mut value, &mut time, &mut valid, &mut status) };
            if value != st.value || time != st.timestamp {
                st.has_updated = true;
            }
            st.value = value;
            st.timestamp = time;
            st.received = valid != 0;
            st.status = StatusCode(status);
        }
        StatusCode(out)
    }

    pub(crate) fn set_update_frequency(
        signals: &[BaseStatusSignal],
        frequency_hz: f64,
        timeout_seconds: f64,
    ) -> StatusCode {
        let list = handles(signals);
        // SAFETY: live signal handles.
        let out = unsafe {
            phx_signals_set_update_frequency(
                list.as_ptr(),
                list.len() as i32,
                frequency_hz,
                timeout_seconds,
            )
        };
        for s in signals {
            let mut st = s.state.borrow_mut();
            st.update_frequency = if st.ffi.is_null() {
                frequency_hz
            } else {
                // SAFETY: live signal handle.
                unsafe { phx_signal_applied_frequency(st.ffi) }
            };
        }
        StatusCode(out)
    }

    pub(crate) fn is_connected(state: &DeviceState, max_latency_seconds: f64) -> bool {
        // SAFETY: live device handle (or null, which the shim rejects).
        !state.ffi.is_null()
            && unsafe {
                phx_device_is_connected(state.key.kind as i32, state.ffi, max_latency_seconds)
            } != 0
    }

    pub(crate) fn optimize_bus_utilization(
        state: &DeviceState,
        freq_hz: f64,
        timeout_seconds: f64,
    ) -> StatusCode {
        // SAFETY: live device handle.
        StatusCode(unsafe {
            phx_device_optimize_bus_utilization(
                state.key.kind as i32,
                state.ffi,
                freq_hz,
                timeout_seconds,
            )
        })
    }

    pub(crate) fn reset_signal_frequencies(state: &DeviceState) -> StatusCode {
        // SAFETY: live device handle.
        StatusCode(unsafe {
            phx_device_reset_signal_frequencies(state.key.kind as i32, state.ffi, 0.1)
        })
    }

    pub(crate) fn set_control(state: &DeviceState, request: &ControlRequest) -> StatusCode {
        if state.key.kind != DeviceKind::TalonFX || state.ffi.is_null() {
            return StatusCode::INVALID_PARAM_VALUE;
        }
        let (kind, _payload, ptr) = control_payload(request);
        // SAFETY: `ptr` points into `_payload`, alive until the end of this function.
        StatusCode(unsafe { phx_talonfx_set_control(state.ffi, kind, ptr) })
    }

    pub(crate) fn apply_config<C: Configuration>(
        state: &DeviceState,
        configs: &C,
        timeout_seconds: f64,
    ) -> StatusCode {
        let payload = configs.to_ffi();
        let ptr = payload_ptr(&*payload);
        // SAFETY: `ptr` points into `payload`, the phx_ struct matching C::KIND.
        StatusCode(unsafe {
            phx_device_apply_config(
                state.key.kind as i32,
                state.ffi,
                C::KIND,
                ptr,
                timeout_seconds,
            )
        })
    }

    pub(crate) fn set_position(
        state: &DeviceState,
        value: f64,
        timeout_seconds: f64,
    ) -> StatusCode {
        // SAFETY: live device handle.
        StatusCode(unsafe {
            phx_device_set_position(state.key.kind as i32, state.ffi, value, timeout_seconds)
        })
    }
}

// --- swerve ---------------------------------------------------------------------------------

fn module_constants(m: &SwerveModuleConstants) -> phx_SwerveModuleConstants {
    phx_SwerveModuleConstants {
        SteerMotorId: m.steer_motor_id,
        DriveMotorId: m.drive_motor_id,
        EncoderId: m.encoder_id,
        EncoderOffset: m.encoder_offset,
        LocationX: m.location_x,
        LocationY: m.location_y,
        DriveMotorInverted: m.drive_motor_inverted as i32,
        SteerMotorInverted: m.steer_motor_inverted as i32,
        EncoderInverted: m.encoder_inverted as i32,
        DriveMotorGearRatio: m.drive_motor_gear_ratio,
        SteerMotorGearRatio: m.steer_motor_gear_ratio,
        CouplingGearRatio: m.coupling_gear_ratio,
        WheelRadius: m.wheel_radius,
        SteerMotorGains: (&m.steer_motor_gains).into(),
        DriveMotorGains: (&m.drive_motor_gains).into(),
        SteerMotorClosedLoopOutput: m.steer_motor_closed_loop_output as i32,
        DriveMotorClosedLoopOutput: m.drive_motor_closed_loop_output as i32,
        SlipCurrent: m.slip_current,
        SpeedAt12Volts: m.speed_at12_volts,
        DriveMotorType: m.drive_motor_type as i32,
        SteerMotorType: m.steer_motor_type as i32,
        FeedbackSource: m.feedback_source as i32,
        DriveMotorInitialConfigs: (&m.drive_motor_initial_configs).into(),
        SteerMotorInitialConfigs: (&m.steer_motor_initial_configs).into(),
        EncoderInitialConfigs: (&m.encoder_initial_configs).into(),
        SteerInertia: m.steer_inertia,
        DriveInertia: m.drive_inertia,
        SteerFrictionVoltage: m.steer_friction_voltage,
        DriveFrictionVoltage: m.drive_friction_voltage,
    }
}

pub(crate) fn swerve_new(
    constants: &SwerveDrivetrainConstants,
    frequency_hz: f64,
    odometry_std_devs: [f64; 3],
    vision_std_devs: [f64; 3],
    modules: &[SwerveModuleConstants],
) -> *mut c_void {
    let bus = cstr(&constants.can_bus_name);
    let c = phx_SwerveDrivetrainConstants {
        CANBusName: bus.as_ptr(),
        Pigeon2Id: constants.pigeon2_id,
        HasPigeon2Configs: constants.pigeon2_configs.is_some() as i32,
        Pigeon2Configs: (&constants.pigeon2_configs.unwrap_or_default()).into(),
    };
    let list: Vec<phx_SwerveModuleConstants> = modules.iter().map(module_constants).collect();
    // SAFETY: all pointers are to locals that outlive the call; the shim copies everything.
    unsafe {
        phx_swerve_new(
            &c,
            list.as_ptr(),
            list.len() as i32,
            frequency_hz,
            odometry_std_devs.as_ptr(),
            vision_std_devs.as_ptr(),
        )
    }
}

pub(crate) fn swerve_free(drivetrain: *mut c_void) {
    if !drivetrain.is_null() {
        // SAFETY: handle from phx_swerve_new, freed once (by the owning Inner's Drop).
        unsafe { phx_swerve_free(drivetrain) };
    }
}

pub(crate) fn swerve_set_control(drivetrain: *mut c_void, request: &SwerveRequest) {
    if drivetrain.is_null() {
        return;
    }
    let mut r = phx_SwerveRequest {
        kind: 0,
        VelocityX: 0.0,
        VelocityY: 0.0,
        RotationalRate: 0.0,
        Deadband: 0.0,
        RotationalDeadband: 0.0,
        CenterOfRotationX: 0.0,
        CenterOfRotationY: 0.0,
        DriveRequestType: 0,
        SteerRequestType: 1,
        DesaturateWheelSpeeds: 1,
        ForwardPerspective: 0,
        TargetDirectionPerspective: 0,
        TargetDirection: 0.0,
        TargetRateFeedforward: 0.0,
        MaxAbsRotationalRate: 0.0,
        ModuleDirection: 0.0,
        SpeedsVx: 0.0,
        SpeedsVy: 0.0,
        SpeedsOmega: 0.0,
        WheelForceFeedforwardsX: std::ptr::null(),
        WheelForceFeedforwardsY: std::ptr::null(),
        WheelForceFeedforwardsXCount: 0,
        WheelForceFeedforwardsYCount: 0,
        HeadingP: 0.0,
        HeadingI: 0.0,
        HeadingD: 0.0,
        HeadingIZone: f64::INFINITY,
        HeadingContinuous: 0,
        HeadingMinInput: 0.0,
        HeadingMaxInput: 0.0,
        HeadingPositionTolerance: 0.05,
        HeadingVelocityTolerance: f64::INFINITY,
        HeadingMinIntegral: -1.0,
        HeadingMaxIntegral: 1.0,
        VoltsToApply: 0.0,
    };
    let center = |r: &mut phx_SwerveRequest, c: Translation2d| {
        r.CenterOfRotationX = c.x;
        r.CenterOfRotationY = c.y;
    };
    let heading = |r: &mut phx_SwerveRequest, h: &crate::swerve::PhoenixPIDController| {
        r.HeadingP = h.get_p();
        r.HeadingI = h.get_i();
        r.HeadingD = h.get_d();
        r.HeadingIZone = h.get_i_zone();
        r.HeadingContinuous = h.is_continuous_input_enabled() as i32;
        let (lo, hi) = h.get_continuous_input_range();
        r.HeadingMinInput = lo;
        r.HeadingMaxInput = hi;
        r.HeadingPositionTolerance = h.get_position_tolerance();
        r.HeadingVelocityTolerance = h.get_velocity_tolerance();
        let (ilo, ihi) = h.get_integrator_range();
        r.HeadingMinIntegral = ilo;
        r.HeadingMaxIntegral = ihi;
    };
    match request {
        SwerveRequest::Idle(_) => r.kind = 0,
        SwerveRequest::SwerveDriveBrake(x) => {
            r.kind = 1;
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
        }
        SwerveRequest::FieldCentric(x) => {
            r.kind = 2;
            r.VelocityX = x.velocity_x;
            r.VelocityY = x.velocity_y;
            r.RotationalRate = x.rotational_rate;
            r.Deadband = x.deadband;
            r.RotationalDeadband = x.rotational_deadband;
            center(&mut r, x.center_of_rotation);
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
            r.DesaturateWheelSpeeds = x.desaturate_wheel_speeds as i32;
            r.ForwardPerspective = x.forward_perspective as i32;
        }
        SwerveRequest::RobotCentric(x) => {
            r.kind = 3;
            r.VelocityX = x.velocity_x;
            r.VelocityY = x.velocity_y;
            r.RotationalRate = x.rotational_rate;
            r.Deadband = x.deadband;
            r.RotationalDeadband = x.rotational_deadband;
            center(&mut r, x.center_of_rotation);
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
            r.DesaturateWheelSpeeds = x.desaturate_wheel_speeds as i32;
        }
        SwerveRequest::PointWheelsAt(x) => {
            r.kind = 4;
            r.ModuleDirection = x.module_direction.radians();
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
        }
        SwerveRequest::ApplyRobotSpeeds(x) => {
            r.kind = 5;
            r.SpeedsVx = x.speeds.vx;
            r.SpeedsVy = x.speeds.vy;
            r.SpeedsOmega = x.speeds.omega;
            r.WheelForceFeedforwardsX = x.wheel_force_feedforwards_x.as_ptr();
            r.WheelForceFeedforwardsXCount = x.wheel_force_feedforwards_x.len() as i32;
            r.WheelForceFeedforwardsY = x.wheel_force_feedforwards_y.as_ptr();
            r.WheelForceFeedforwardsYCount = x.wheel_force_feedforwards_y.len() as i32;
            center(&mut r, x.center_of_rotation);
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
            r.DesaturateWheelSpeeds = x.desaturate_wheel_speeds as i32;
        }
        SwerveRequest::ApplyFieldSpeeds(x) => {
            r.kind = 6;
            r.SpeedsVx = x.speeds.vx;
            r.SpeedsVy = x.speeds.vy;
            r.SpeedsOmega = x.speeds.omega;
            r.WheelForceFeedforwardsX = x.wheel_force_feedforwards_x.as_ptr();
            r.WheelForceFeedforwardsXCount = x.wheel_force_feedforwards_x.len() as i32;
            r.WheelForceFeedforwardsY = x.wheel_force_feedforwards_y.as_ptr();
            r.WheelForceFeedforwardsYCount = x.wheel_force_feedforwards_y.len() as i32;
            center(&mut r, x.center_of_rotation);
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
            r.DesaturateWheelSpeeds = x.desaturate_wheel_speeds as i32;
            r.ForwardPerspective = x.forward_perspective as i32;
        }
        SwerveRequest::FieldCentricFacingAngle(x) => {
            r.kind = 7;
            r.VelocityX = x.velocity_x;
            r.VelocityY = x.velocity_y;
            r.TargetDirection = x.target_direction.radians();
            r.TargetRateFeedforward = x.target_rate_feedforward;
            r.Deadband = x.deadband;
            r.RotationalDeadband = x.rotational_deadband;
            r.MaxAbsRotationalRate = x.max_abs_rotational_rate;
            center(&mut r, x.center_of_rotation);
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
            r.DesaturateWheelSpeeds = x.desaturate_wheel_speeds as i32;
            r.ForwardPerspective = x.forward_perspective as i32;
            r.TargetDirectionPerspective = x.target_direction_perspective as i32;
            heading(&mut r, &x.heading_controller);
        }
        SwerveRequest::RobotCentricFacingAngle(x) => {
            r.kind = 8;
            r.VelocityX = x.velocity_x;
            r.VelocityY = x.velocity_y;
            r.TargetDirection = x.target_direction.radians();
            r.TargetRateFeedforward = x.target_rate_feedforward;
            r.Deadband = x.deadband;
            r.RotationalDeadband = x.rotational_deadband;
            r.MaxAbsRotationalRate = x.max_abs_rotational_rate;
            center(&mut r, x.center_of_rotation);
            r.DriveRequestType = x.drive_request_type as i32;
            r.SteerRequestType = x.steer_request_type as i32;
            r.DesaturateWheelSpeeds = x.desaturate_wheel_speeds as i32;
            r.ForwardPerspective = x.forward_perspective as i32;
            heading(&mut r, &x.heading_controller);
        }
        SwerveRequest::SysIdSwerveTranslation(x) => {
            r.kind = 9;
            r.VoltsToApply = x.volts_to_apply;
        }
        SwerveRequest::SysIdSwerveRotation(x) => {
            r.kind = 10;
            r.RotationalRate = x.rotational_rate;
        }
        SwerveRequest::SysIdSwerveSteerGains(x) => {
            r.kind = 11;
            r.VoltsToApply = x.volts_to_apply;
        }
    }
    // SAFETY: `r` and the force vectors it points into live until the call returns; the
    // shim copies them into the request object it gives Phoenix.
    unsafe { phx_swerve_set_control(drivetrain, &r) };
}

pub(crate) fn swerve_get_state(drivetrain: *mut c_void, module_count: usize) -> SwerveDriveState {
    let mut s = phx_SwerveDriveState::default();
    let mut states = vec![phx_SwerveModuleState::default(); module_count];
    let mut targets = vec![phx_SwerveModuleState::default(); module_count];
    let mut positions = vec![phx_SwerveModulePosition::default(); module_count];
    if !drivetrain.is_null() {
        // SAFETY: out-buffers are `module_count` long.
        unsafe {
            phx_swerve_get_state(
                drivetrain,
                &mut s,
                states.as_mut_ptr(),
                targets.as_mut_ptr(),
                positions.as_mut_ptr(),
                module_count as i32,
            )
        };
    }
    let state = |m: &phx_SwerveModuleState| SwerveModuleState {
        speed: m.speed,
        angle: Rotation2d::from_radians(m.angle),
    };
    SwerveDriveState {
        pose: Pose2d::new(
            Translation2d::new(s.PoseX, s.PoseY),
            Rotation2d::from_radians(s.PoseRotation),
        ),
        speeds: wpimath::ChassisSpeeds::new(s.SpeedsVx, s.SpeedsVy, s.SpeedsOmega),
        module_states: states.iter().map(state).collect(),
        module_targets: targets.iter().map(state).collect(),
        module_positions: positions
            .iter()
            .map(|p| SwerveModulePosition {
                distance: p.distance,
                angle: Rotation2d::from_radians(p.angle),
            })
            .collect(),
        raw_heading: Rotation2d::from_radians(s.RawHeading),
        timestamp: s.Timestamp,
        odometry_period: s.OdometryPeriod,
        successful_daqs: s.SuccessfulDaqs,
        failed_daqs: s.FailedDaqs,
    }
}

pub(crate) fn swerve_reset_pose(drivetrain: *mut c_void, pose: Pose2d) {
    if !drivetrain.is_null() {
        // SAFETY: live drivetrain handle.
        unsafe {
            phx_swerve_reset_pose(
                drivetrain,
                pose.translation.x,
                pose.translation.y,
                pose.rotation.radians(),
            )
        };
    }
}

pub(crate) fn swerve_seed_field_centric(drivetrain: *mut c_void, rotation: f64) {
    if !drivetrain.is_null() {
        // SAFETY: live drivetrain handle.
        unsafe { phx_swerve_seed_field_centric(drivetrain, rotation) };
    }
}

pub(crate) fn swerve_set_operator_perspective_forward(drivetrain: *mut c_void, rotation: f64) {
    if !drivetrain.is_null() {
        // SAFETY: live drivetrain handle.
        unsafe { phx_swerve_set_operator_perspective_forward(drivetrain, rotation) };
    }
}

pub(crate) fn swerve_add_vision_measurement(
    drivetrain: *mut c_void,
    pose: Pose2d,
    timestamp: f64,
    std_devs: Option<[f64; 3]>,
) {
    if drivetrain.is_null() {
        return;
    }
    let ptr = std_devs.as_ref().map_or(std::ptr::null(), |s| s.as_ptr());
    // SAFETY: live drivetrain handle; `ptr` is null or 3 doubles alive for the call.
    unsafe {
        phx_swerve_add_vision_measurement(
            drivetrain,
            pose.translation.x,
            pose.translation.y,
            pose.rotation.radians(),
            timestamp,
            ptr,
        )
    };
}

pub(crate) fn swerve_set_std_devs(drivetrain: *mut c_void, state: bool, std_devs: [f64; 3]) {
    if !drivetrain.is_null() {
        // SAFETY: live drivetrain handle; 3 doubles.
        unsafe { phx_swerve_set_std_devs(drivetrain, state as i32, std_devs.as_ptr()) };
    }
}

pub(crate) fn swerve_odometry(drivetrain: *mut c_void, start: bool) {
    if !drivetrain.is_null() {
        // SAFETY: live drivetrain handle.
        unsafe { phx_swerve_odometry(drivetrain, start as i32) };
    }
}

/// The `#[repr(C)]` mirrors have the C structs' sizes (values from the shim headers compiled
/// with clang for a 64-bit host; run with `--features roborio` and
/// `RUSTFLAGS="-C link-arg=-Wl,-undefined,dynamic_lookup"` on macOS, as nothing links the shim).
#[cfg(all(test, target_pointer_width = "64"))]
mod layout {
    use super::*;
    use std::mem::{offset_of, size_of};

    #[test]
    fn mirrors_match_the_c_layout() {
        assert_eq!(size_of::<phx_TalonFXConfiguration>(), 696);
        assert_eq!(size_of::<phx_CANcoderConfiguration>(), 40);
        assert_eq!(size_of::<phx_CANrangeConfiguration>(), 88);
        assert_eq!(size_of::<phx_Pigeon2Configuration>(), 80);
        assert_eq!(size_of::<phx_MotionMagicVoltage>(), 64);
        assert_eq!(size_of::<phx_Follower>(), 16);
        assert_eq!(size_of::<phx_SwerveModuleConstants>(), 1752);
        assert_eq!(
            offset_of!(phx_SwerveModuleConstants, EncoderInitialConfigs),
            1680
        );
        assert_eq!(size_of::<phx_SwerveDrivetrainConstants>(), 96);
        assert_eq!(size_of::<phx_SwerveRequest>(), 264);
        assert_eq!(offset_of!(phx_SwerveRequest, VoltsToApply), 256);
        assert_eq!(size_of::<phx_SwerveDriveState>(), 80);
    }
}

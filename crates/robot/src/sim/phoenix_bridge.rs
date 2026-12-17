//! `mayhem/sim/phoenix6.hpp`: the mayhem::sim Phoenix 6 bridge, from the Rust `phoenix6` crate's
//! types.
//!
//! In simulation the robot keeps calling `set_control` on its real `phoenix6::TalonFX` objects;
//! each loop the sim reads what each motor was told and drives the emulator from it:
//!
//! ```text
//! if let Some(request) = from_applied(&talon.get_applied_control()?) { emulator.set_control(request) }
//! emulator.configure(&from_phoenix_talon(&talon_config));
//! ```
//!
//! Hardware limits: [`from_phoenix_talon`] reads HardwareLimitSwitchConfigs (enable, type, source,
//! remote sensor ID, autoset) and [`from_applied`] each request's LimitForwardMotion,
//! LimitReverseMotion, IgnoreHardwareLimits and IgnoreSoftwareLimits. For a RemoteCANrange limit,
//! emulate the CANrange and attach it; it measures at its own rate and the Talon sees that.
//!
//! Follower / StrictFollower map to `Follower{leader_id, opposed}` / `StrictFollower{leader_id}`;
//! resolve the leader with `TalonFx::set_leader`. Unsupported requests (DutyCycle closed loops,
//! Differential*, Dynamic*, music) return `None`.
//!
//! Swerve: Phoenix's SwerveModuleImpl reads its steer angle from status signals, which lag under
//! stepped time, so the module math cannot run in simulation. Convert the drivetrain's current
//! SwerveRequest with [`from_request`] instead and apply it with
//! `mayhem_sim::swerve_requests::SwerveRequestEmulator`, which reproduces Phoenix's request and
//! module math against the engine's exact module angles.

use mayhem_sim::canrange::UpdateMode;
use mayhem_sim::swerve_requests as ms;
use mayhem_sim::talonfx::{
    self as mt, Gravity, HardwareLimitConfig, LimitSource, Neutral, SlotGains, StaticSign,
    TalonFxConfig,
};
use mayhem_sim::{CanRangeConfig, Vec2};
use phoenix6::configs::{
    CANrangeConfiguration, Slot0Configs, Slot1Configs, Slot2Configs, TalonFXConfiguration,
};
use phoenix6::controls::ControlRequest as PhoenixRequest;
use phoenix6::signals::{
    ForwardLimitSourceValue, ForwardLimitTypeValue, GravityTypeValue, InvertedValue,
    MotorAlignmentValue, NeutralModeValue, ReverseLimitSourceValue, ReverseLimitTypeValue,
    StaticFeedforwardSignValue, UpdateModeValue,
};
use phoenix6::swerve::requests as pr;
use phoenix6::swerve::{DriveRequestType, SteerRequestType};
use wpimath::Translation2d;

// ------------------------------------------------------------------------- phoenix_detail

/// `phoenix_detail::Slot`.
#[allow(clippy::too_many_arguments)]
fn slot(
    k_p: f64,
    k_i: f64,
    k_d: f64,
    k_s: f64,
    k_v: f64,
    k_a: f64,
    k_g: f64,
    arm_cosine: bool,
    closed_loop_sign: bool,
    offset: f64,
) -> SlotGains {
    SlotGains {
        k_p,
        k_i,
        k_d,
        k_s,
        k_v,
        k_a,
        k_g,
        gravity: if arm_cosine {
            Gravity::ArmCosine
        } else {
            Gravity::ElevatorStatic
        },
        static_sign: if closed_loop_sign {
            StaticSign::ClosedLoopSign
        } else {
            StaticSign::VelocitySign
        },
        gravity_arm_position_offset: offset,
    }
}

/// `phoenix_detail::FromSlot` (Slot0/1/2Configs share their fields).
macro_rules! from_slot {
    ($s:expr) => {{
        let s = &$s;
        slot(
            s.k_p,
            s.k_i,
            s.k_d,
            s.k_s,
            s.k_v,
            s.k_a,
            s.k_g,
            s.gravity_type == GravityTypeValue::ArmCosine,
            s.static_feedforward_sign == StaticFeedforwardSignValue::UseClosedLoopSign,
            s.gravity_arm_position_offset,
        )
    }};
}

/// `phoenix_detail::FromSource` (forward).
fn from_forward_source(s: ForwardLimitSourceValue) -> LimitSource {
    match s {
        ForwardLimitSourceValue::RemoteTalonFX => LimitSource::RemoteTalonFX,
        ForwardLimitSourceValue::RemoteCANifier => LimitSource::RemoteCANifier,
        ForwardLimitSourceValue::RemoteCANcoder => LimitSource::RemoteCANcoder,
        ForwardLimitSourceValue::RemoteCANrange => LimitSource::RemoteCANrange,
        ForwardLimitSourceValue::RemoteCANdiS1 => LimitSource::RemoteCANdiS1,
        ForwardLimitSourceValue::RemoteCANdiS2 => LimitSource::RemoteCANdiS2,
        ForwardLimitSourceValue::Disabled => LimitSource::Disabled,
        #[allow(unreachable_patterns)]
        _ => LimitSource::LimitSwitchPin,
    }
}

/// `phoenix_detail::FromSource` (reverse).
fn from_reverse_source(s: ReverseLimitSourceValue) -> LimitSource {
    match s {
        ReverseLimitSourceValue::RemoteTalonFX => LimitSource::RemoteTalonFX,
        ReverseLimitSourceValue::RemoteCANifier => LimitSource::RemoteCANifier,
        ReverseLimitSourceValue::RemoteCANcoder => LimitSource::RemoteCANcoder,
        ReverseLimitSourceValue::RemoteCANrange => LimitSource::RemoteCANrange,
        ReverseLimitSourceValue::RemoteCANdiS1 => LimitSource::RemoteCANdiS1,
        ReverseLimitSourceValue::RemoteCANdiS2 => LimitSource::RemoteCANdiS2,
        ReverseLimitSourceValue::Disabled => LimitSource::Disabled,
        #[allow(unreachable_patterns)]
        _ => LimitSource::LimitSwitchPin,
    }
}

/// `phoenix_detail::Limit`.
fn limit(
    enable: bool,
    normally_closed: bool,
    source: LimitSource,
    remote_id: i32,
    autoset: bool,
    autoset_value: f64,
) -> HardwareLimitConfig {
    HardwareLimitConfig {
        enable,
        normally_closed,
        source,
        remote_sensor_id: remote_id,
        autoset_position_enable: autoset,
        autoset_position_value: autoset_value,
    }
}

/// `phoenix_detail::WithLimits`: copies a Phoenix request's limit parameters onto the emulator
/// request.
macro_rules! with_limits {
    ($out:expr, $in:expr) => {{
        let mut out = $out;
        let r = &$in;
        out.limit_forward_motion = r.limit_forward_motion;
        out.limit_reverse_motion = r.limit_reverse_motion;
        out.ignore_hardware_limits = r.ignore_hardware_limits;
        out.ignore_software_limits = r.ignore_software_limits;
        out
    }};
}

// ------------------------------------------------------------------------------- configs

/// Phoenix TalonFXConfiguration -> emulator config (the fields the emulator models).
/// (`FromPhoenix(const TalonFXConfiguration&)`.)
pub fn from_phoenix_talon(c: &TalonFXConfiguration) -> TalonFxConfig {
    let mut t = TalonFxConfig {
        slots: [
            from_slot!(c.slot0),
            from_slot!(c.slot1),
            from_slot!(c.slot2),
        ],
        ..TalonFxConfig::default()
    };
    t.inverted = c.motor_output.inverted == InvertedValue::ClockwisePositive;
    t.neutral = if c.motor_output.neutral_mode == NeutralModeValue::Brake {
        Neutral::Brake
    } else {
        Neutral::Coast
    };
    t.peak_forward_duty_cycle = c.motor_output.peak_forward_duty_cycle;
    t.peak_reverse_duty_cycle = c.motor_output.peak_reverse_duty_cycle;
    t.sensor_to_mechanism_ratio = c.feedback.sensor_to_mechanism_ratio;
    t.rotor_to_sensor_ratio = c.feedback.rotor_to_sensor_ratio;
    t.continuous_wrap = c.closed_loop_general.continuous_wrap;
    t.stator_limit_enable = c.current_limits.stator_current_limit_enable;
    t.stator_limit = c.current_limits.stator_current_limit;
    t.supply_limit_enable = c.current_limits.supply_current_limit_enable;
    t.supply_limit = c.current_limits.supply_current_limit;
    t.supply_lower_limit = c.current_limits.supply_current_lower_limit;
    t.supply_lower_time = c.current_limits.supply_current_lower_time;
    t.peak_forward_voltage = c.voltage.peak_forward_voltage;
    t.peak_reverse_voltage = c.voltage.peak_reverse_voltage;
    t.peak_forward_torque_current = c.torque_current.peak_forward_torque_current;
    t.peak_reverse_torque_current = c.torque_current.peak_reverse_torque_current;
    t.mm_cruise_velocity = c.motion_magic.motion_magic_cruise_velocity;
    t.mm_acceleration = c.motion_magic.motion_magic_acceleration;
    t.mm_jerk = c.motion_magic.motion_magic_jerk;
    t.mm_expo_kv = c.motion_magic.motion_magic_expo_k_v;
    t.mm_expo_ka = c.motion_magic.motion_magic_expo_k_a;
    t.forward_soft_limit_enable = c.software_limit_switch.forward_soft_limit_enable;
    t.reverse_soft_limit_enable = c.software_limit_switch.reverse_soft_limit_enable;
    t.forward_soft_limit_threshold = c.software_limit_switch.forward_soft_limit_threshold;
    t.reverse_soft_limit_threshold = c.software_limit_switch.reverse_soft_limit_threshold;
    let h = &c.hardware_limit_switch;
    t.forward_hardware_limit = limit(
        h.forward_limit_enable,
        h.forward_limit_type == ForwardLimitTypeValue::NormallyClosed,
        from_forward_source(h.forward_limit_source),
        h.forward_limit_remote_sensor_id,
        h.forward_limit_autoset_position_enable,
        h.forward_limit_autoset_position_value,
    );
    t.reverse_hardware_limit = limit(
        h.reverse_limit_enable,
        h.reverse_limit_type == ReverseLimitTypeValue::NormallyClosed,
        from_reverse_source(h.reverse_limit_source),
        h.reverse_limit_remote_sensor_id,
        h.reverse_limit_autoset_position_enable,
        h.reverse_limit_autoset_position_value,
    );
    t
}

/// Phoenix CANrangeConfiguration -> CanRange config (proximity threshold/hysteresis, update
/// rate). (`FromPhoenix(const CANrangeConfiguration&)`.)
pub fn from_phoenix_canrange(c: &CANrangeConfiguration) -> CanRangeConfig {
    CanRangeConfig {
        proximity_threshold: c.proximity_params.proximity_threshold,
        proximity_hysteresis: c.proximity_params.proximity_hysteresis,
        update_mode: if c.tof_params.update_mode == UpdateModeValue::ShortRangeUserFreq {
            UpdateMode::ShortRangeUserFreq
        } else if c.tof_params.update_mode == UpdateModeValue::LongRangeUserFreq {
            UpdateMode::LongRangeUserFreq
        } else {
            UpdateMode::ShortRange100Hz
        },
        update_frequency: c.tof_params.update_frequency,
    }
}

/// Slot0Configs (e.g. TunerConstants' steerGains/driveGains) -> SlotGains.
/// (`FromPhoenix(const Slot0Configs&)`.)
pub fn from_phoenix_slot0(s: &Slot0Configs) -> SlotGains {
    from_slot!(*s)
}

/// Slot1Configs -> SlotGains.
pub fn from_phoenix_slot1(s: &Slot1Configs) -> SlotGains {
    from_slot!(*s)
}

/// Slot2Configs -> SlotGains.
pub fn from_phoenix_slot2(s: &Slot2Configs) -> SlotGains {
    from_slot!(*s)
}

// ---------------------------------------------------------------------------- controls

/// The request a TalonFX was last given (`TalonFX::get_applied_control()`) -> emulator request.
/// (`FromApplied`.)
pub fn from_applied(request: &PhoenixRequest) -> Option<mt::ControlRequest> {
    use mt::ControlRequest as R;
    Some(match request {
        PhoenixRequest::NeutralOut(_) => R::NeutralOut(mt::NeutralOut),
        PhoenixRequest::CoastOut(_) => R::CoastOut(mt::CoastOut),
        PhoenixRequest::StaticBrake(_) => R::StaticBrake(mt::StaticBrake),
        PhoenixRequest::DutyCycleOut(x) => R::DutyCycleOut(with_limits!(
            mt::DutyCycleOut {
                output: x.output,
                enable_foc: x.enable_foc,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::VoltageOut(x) => R::VoltageOut(with_limits!(
            mt::VoltageOut {
                volts: x.output,
                enable_foc: x.enable_foc,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::TorqueCurrentFOC(x) => R::TorqueCurrentFOC(with_limits!(
            mt::TorqueCurrentFOC {
                amps: x.output,
                max_abs_duty_cycle: x.max_abs_duty_cycle,
                deadband: x.deadband,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::VelocityVoltage(x) => R::VelocityVoltage(with_limits!(
            mt::VelocityVoltage {
                velocity: x.velocity,
                acceleration: x.acceleration,
                feed_forward: x.feed_forward,
                slot: x.slot,
                enable_foc: x.enable_foc,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::PositionVoltage(x) => R::PositionVoltage(with_limits!(
            mt::PositionVoltage {
                position: x.position,
                velocity: x.velocity,
                feed_forward: x.feed_forward,
                slot: x.slot,
                enable_foc: x.enable_foc,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::MotionMagicVoltage(x) => R::MotionMagicVoltage(with_limits!(
            mt::MotionMagicVoltage {
                position: x.position,
                feed_forward: x.feed_forward,
                slot: x.slot,
                enable_foc: x.enable_foc,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::MotionMagicExpoVoltage(x) => R::MotionMagicExpoVoltage(with_limits!(
            mt::MotionMagicExpoVoltage {
                position: x.position,
                feed_forward: x.feed_forward,
                slot: x.slot,
                enable_foc: x.enable_foc,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::MotionMagicVelocityVoltage(x) => {
            R::MotionMagicVelocityVoltage(with_limits!(
                mt::MotionMagicVelocityVoltage {
                    velocity: x.velocity,
                    acceleration: x.acceleration,
                    feed_forward: x.feed_forward,
                    slot: x.slot,
                    enable_foc: x.enable_foc,
                    ..Default::default()
                },
                x
            ))
        }
        PhoenixRequest::VelocityTorqueCurrentFOC(x) => R::VelocityTorqueCurrentFOC(with_limits!(
            mt::VelocityTorqueCurrentFOC {
                velocity: x.velocity,
                acceleration: x.acceleration,
                feed_forward: x.feed_forward,
                slot: x.slot,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::PositionTorqueCurrentFOC(x) => R::PositionTorqueCurrentFOC(with_limits!(
            mt::PositionTorqueCurrentFOC {
                position: x.position,
                velocity: x.velocity,
                feed_forward: x.feed_forward,
                slot: x.slot,
                ..Default::default()
            },
            x
        )),
        PhoenixRequest::MotionMagicTorqueCurrentFOC(x) => {
            R::MotionMagicTorqueCurrentFOC(with_limits!(
                mt::MotionMagicTorqueCurrentFOC {
                    position: x.position,
                    feed_forward: x.feed_forward,
                    slot: x.slot,
                    ..Default::default()
                },
                x
            ))
        }
        PhoenixRequest::MotionMagicExpoTorqueCurrentFOC(x) => {
            R::MotionMagicExpoTorqueCurrentFOC(with_limits!(
                mt::MotionMagicExpoTorqueCurrentFOC {
                    position: x.position,
                    feed_forward: x.feed_forward,
                    slot: x.slot,
                    ..Default::default()
                },
                x
            ))
        }
        PhoenixRequest::MotionMagicVelocityTorqueCurrentFOC(x) => {
            R::MotionMagicVelocityTorqueCurrentFOC(with_limits!(
                mt::MotionMagicVelocityTorqueCurrentFOC {
                    velocity: x.velocity,
                    acceleration: x.acceleration,
                    feed_forward: x.feed_forward,
                    slot: x.slot,
                    ..Default::default()
                },
                x
            ))
        }
        PhoenixRequest::Follower(x) => R::Follower(mt::Follower {
            leader_id: x.leader_id,
            opposed: x.motor_alignment == MotorAlignmentValue::Opposed,
        }),
        PhoenixRequest::StrictFollower(x) => R::StrictFollower(mt::StrictFollower {
            leader_id: x.leader_id,
        }),
        _ => return None,
    })
}

// ------------------------------------------------------------------------ swerve requests

fn drive(t: DriveRequestType) -> ms::DriveRequestType {
    if t == DriveRequestType::Velocity {
        ms::DriveRequestType::Velocity
    } else {
        ms::DriveRequestType::OpenLoopVoltage
    }
}

fn steer(t: SteerRequestType) -> ms::SteerRequestType {
    if t == SteerRequestType::MotionMagicExpo {
        ms::SteerRequestType::MotionMagicExpo
    } else {
        ms::SteerRequestType::Position
    }
}

fn perspective(v: pr::ForwardPerspectiveValue) -> ms::ForwardPerspective {
    if v == pr::ForwardPerspectiveValue::OperatorPerspective {
        ms::ForwardPerspective::OperatorPerspective
    } else {
        ms::ForwardPerspective::BlueAlliance
    }
}

fn center(t: &Translation2d) -> Vec2 {
    [t.x, t.y]
}

fn gains(pid: &phoenix6::swerve::PhoenixPIDController) -> ms::HeadingGains {
    ms::HeadingGains {
        k_p: pid.get_p(),
        k_i: pid.get_i(),
        k_d: pid.get_d(),
        i_zone: pid.get_i_zone(),
    }
}

fn forces(v: &[f64]) -> Vec<f64> {
    v.to_vec()
}

/// `FromRequest(const Idle&)`.
pub fn from_request_idle(_r: &pr::Idle) -> ms::SwerveRequest {
    ms::SwerveRequest::Idle(ms::Idle)
}

/// `FromRequest(const SwerveDriveBrake&)`.
pub fn from_request_swerve_drive_brake(r: &pr::SwerveDriveBrake) -> ms::SwerveRequest {
    ms::SwerveRequest::SwerveDriveBrake(ms::SwerveDriveBrake {
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
    })
}

/// `FromRequest(const PointWheelsAt&)`.
pub fn from_request_point_wheels_at(r: &pr::PointWheelsAt) -> ms::SwerveRequest {
    ms::SwerveRequest::PointWheelsAt(ms::PointWheelsAt {
        module_direction: r.module_direction.radians(),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
    })
}

/// `FromRequest(const FieldCentric&)`.
pub fn from_request_field_centric(r: &pr::FieldCentric) -> ms::SwerveRequest {
    let o = ms::FieldCentric {
        velocity_x: r.velocity_x,
        velocity_y: r.velocity_y,
        rotational_rate: r.rotational_rate,
        deadband: r.deadband,
        rotational_deadband: r.rotational_deadband,
        center_of_rotation: center(&r.center_of_rotation),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
        desaturate_wheel_speeds: r.desaturate_wheel_speeds,
        forward_perspective: perspective(r.forward_perspective),
    };
    ms::SwerveRequest::FieldCentric(o)
}

/// `FromRequest(const RobotCentric&)`.
pub fn from_request_robot_centric(r: &pr::RobotCentric) -> ms::SwerveRequest {
    let o = ms::RobotCentric {
        velocity_x: r.velocity_x,
        velocity_y: r.velocity_y,
        rotational_rate: r.rotational_rate,
        deadband: r.deadband,
        rotational_deadband: r.rotational_deadband,
        center_of_rotation: center(&r.center_of_rotation),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
        desaturate_wheel_speeds: r.desaturate_wheel_speeds,
    };
    ms::SwerveRequest::RobotCentric(o)
}

/// `FromRequest(const ApplyRobotSpeeds&)`.
pub fn from_request_apply_robot_speeds(r: &pr::ApplyRobotSpeeds) -> ms::SwerveRequest {
    let o = ms::ApplyRobotSpeeds {
        speeds: ms::ChassisSpeeds {
            vx: r.speeds.vx,
            vy: r.speeds.vy,
            omega: r.speeds.omega,
        },
        wheel_force_feedforwards_x: forces(&r.wheel_force_feedforwards_x),
        wheel_force_feedforwards_y: forces(&r.wheel_force_feedforwards_y),
        center_of_rotation: center(&r.center_of_rotation),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
        desaturate_wheel_speeds: r.desaturate_wheel_speeds,
    };
    ms::SwerveRequest::ApplyRobotSpeeds(o)
}

/// `FromRequest(const ApplyFieldSpeeds&)`.
pub fn from_request_apply_field_speeds(r: &pr::ApplyFieldSpeeds) -> ms::SwerveRequest {
    let o = ms::ApplyFieldSpeeds {
        speeds: ms::ChassisSpeeds {
            vx: r.speeds.vx,
            vy: r.speeds.vy,
            omega: r.speeds.omega,
        },
        wheel_force_feedforwards_x: forces(&r.wheel_force_feedforwards_x),
        wheel_force_feedforwards_y: forces(&r.wheel_force_feedforwards_y),
        center_of_rotation: center(&r.center_of_rotation),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
        desaturate_wheel_speeds: r.desaturate_wheel_speeds,
        forward_perspective: perspective(r.forward_perspective),
    };
    ms::SwerveRequest::ApplyFieldSpeeds(o)
}

/// `FromRequest(const FieldCentricFacingAngle&)`.
pub fn from_request_field_centric_facing_angle(
    r: &pr::FieldCentricFacingAngle,
) -> ms::SwerveRequest {
    let o = ms::FieldCentricFacingAngle {
        velocity_x: r.velocity_x,
        velocity_y: r.velocity_y,
        target_direction: r.target_direction.radians(),
        target_rate_feedforward: r.target_rate_feedforward,
        deadband: r.deadband,
        rotational_deadband: r.rotational_deadband,
        max_abs_rotational_rate: r.max_abs_rotational_rate,
        center_of_rotation: center(&r.center_of_rotation),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
        desaturate_wheel_speeds: r.desaturate_wheel_speeds,
        forward_perspective: perspective(r.forward_perspective),
        target_direction_perspective: if r.target_direction_perspective
            == pr::TargetDirectionPerspectiveValue::BlueAlliance
        {
            ms::TargetDirectionPerspective::BlueAlliance
        } else {
            ms::TargetDirectionPerspective::UseForwardPerspective
        },
        heading_controller: gains(&r.heading_controller),
    };
    ms::SwerveRequest::FieldCentricFacingAngle(o)
}

/// `FromRequest(const RobotCentricFacingAngle&)`.
pub fn from_request_robot_centric_facing_angle(
    r: &pr::RobotCentricFacingAngle,
) -> ms::SwerveRequest {
    let o = ms::RobotCentricFacingAngle {
        velocity_x: r.velocity_x,
        velocity_y: r.velocity_y,
        target_direction: r.target_direction.radians(),
        target_rate_feedforward: r.target_rate_feedforward,
        deadband: r.deadband,
        rotational_deadband: r.rotational_deadband,
        max_abs_rotational_rate: r.max_abs_rotational_rate,
        center_of_rotation: center(&r.center_of_rotation),
        drive_request_type: drive(r.drive_request_type),
        steer_request_type: steer(r.steer_request_type),
        desaturate_wheel_speeds: r.desaturate_wheel_speeds,
        forward_perspective: perspective(r.forward_perspective),
        heading_controller: gains(&r.heading_controller),
    };
    ms::SwerveRequest::RobotCentricFacingAngle(o)
}

/// Any SwerveRequest the bridge knows; `None` for SysId requests (`FromRequest(const
/// SwerveRequest&)`).
pub fn from_request(r: &pr::SwerveRequest) -> Option<ms::SwerveRequest> {
    Some(match r {
        pr::SwerveRequest::Idle(x) => from_request_idle(x),
        pr::SwerveRequest::SwerveDriveBrake(x) => from_request_swerve_drive_brake(x),
        pr::SwerveRequest::PointWheelsAt(x) => from_request_point_wheels_at(x),
        pr::SwerveRequest::FieldCentric(x) => from_request_field_centric(x),
        pr::SwerveRequest::RobotCentric(x) => from_request_robot_centric(x),
        pr::SwerveRequest::ApplyRobotSpeeds(x) => from_request_apply_robot_speeds(x),
        pr::SwerveRequest::ApplyFieldSpeeds(x) => from_request_apply_field_speeds(x),
        pr::SwerveRequest::FieldCentricFacingAngle(x) => from_request_field_centric_facing_angle(x),
        pr::SwerveRequest::RobotCentricFacingAngle(x) => from_request_robot_centric_facing_angle(x),
        _ => return None,
    })
}

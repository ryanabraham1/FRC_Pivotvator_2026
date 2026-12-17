//! Behavior tests for the sim build of the Phoenix 6 port: config defaults against the v26.3.0
//! headers, control and swerve request builders, the thread-local device registry, status
//! signals and the swerve drivetrain handle.

use phoenix6::configs::*;
use phoenix6::controls::*;
use phoenix6::hardware::talonfx_signal;
use phoenix6::signals::*;
use phoenix6::swerve::requests::*;
use phoenix6::swerve::*;
use phoenix6::*;
use wpimath::{Pose2d, Rotation2d, Translation2d};

const BUS: &str = "canivore";

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

// ---------------------------------------------------------------------------------------------
// Config defaults (each value read from the matching v26.3.0 *Configs.hpp).

#[test]
fn current_limits_defaults_match_the_header() {
    let c = CurrentLimitsConfigs::new();
    assert_eq!(c.stator_current_limit, 120.0);
    assert!(c.stator_current_limit_enable);
    assert_eq!(c.supply_current_limit, 70.0);
    assert!(c.supply_current_limit_enable);
    assert_eq!(c.supply_current_lower_limit, 40.0);
    assert_eq!(c.supply_current_lower_time, 1.0);
}

#[test]
fn motion_magic_defaults_match_the_header() {
    let c = MotionMagicConfigs::new();
    assert_eq!(c.motion_magic_cruise_velocity, 0.0);
    assert_eq!(c.motion_magic_acceleration, 0.0);
    assert_eq!(c.motion_magic_jerk, 0.0);
    assert_eq!(c.motion_magic_expo_k_v, 0.12);
    assert_eq!(c.motion_magic_expo_k_a, 0.1);
}

#[test]
fn hardware_limit_switch_defaults_match_the_header() {
    let c = HardwareLimitSwitchConfigs::new();
    assert_eq!(c.forward_limit_type, ForwardLimitTypeValue::NormallyOpen);
    assert_eq!(
        c.forward_limit_source,
        ForwardLimitSourceValue::LimitSwitchPin
    );
    assert!(c.forward_limit_enable);
    assert!(!c.forward_limit_autoset_position_enable);
    assert_eq!(c.reverse_limit_type, ReverseLimitTypeValue::NormallyOpen);
    assert!(c.reverse_limit_enable);
}

#[test]
fn motor_output_defaults_match_the_header() {
    let c = MotorOutputConfigs::new();
    assert_eq!(c.neutral_mode, NeutralModeValue::Coast);
    assert_eq!(c.inverted, InvertedValue::CounterClockwisePositive);
    assert_eq!(c.peak_forward_duty_cycle, 1.0);
    assert_eq!(c.peak_reverse_duty_cycle, -1.0);
}

#[test]
fn slot0_defaults_match_the_header() {
    let c = Slot0Configs::new();
    assert_eq!(c.k_p, 0.0);
    assert_eq!(c.gravity_type, GravityTypeValue::ElevatorStatic);
    assert_eq!(
        c.static_feedforward_sign,
        StaticFeedforwardSignValue::UseVelocitySign
    );
}

#[test]
fn feedback_defaults_match_the_header() {
    let c = FeedbackConfigs::new();
    assert_eq!(c.sensor_to_mechanism_ratio, 1.0);
    assert_eq!(c.rotor_to_sensor_ratio, 1.0);
    assert_eq!(
        c.feedback_sensor_source,
        FeedbackSensorSourceValue::RotorSensor
    );
    assert_eq!(c.feedback_remote_sensor_id, 0);
}

#[test]
fn voltage_and_torque_current_defaults_match_the_header() {
    assert_eq!(VoltageConfigs::new().peak_forward_voltage, 16.0);
    assert_eq!(VoltageConfigs::new().peak_reverse_voltage, -16.0);
    assert_eq!(
        TorqueCurrentConfigs::new().peak_forward_torque_current,
        800.0
    );
    assert_eq!(
        TorqueCurrentConfigs::new().peak_reverse_torque_current,
        -800.0
    );
}

#[test]
fn tof_params_defaults_match_the_header() {
    let c = ToFParamsConfigs::new();
    assert_eq!(c.update_mode, UpdateModeValue::ShortRange100Hz);
    assert_eq!(c.update_frequency, 50.0);
}

#[test]
fn magnet_sensor_defaults_match_the_header() {
    let c = MagnetSensorConfigs::new();
    assert_eq!(
        c.sensor_direction,
        SensorDirectionValue::CounterClockwisePositive
    );
    assert_eq!(c.magnet_offset, 0.0);
    assert_eq!(c.absolute_sensor_discontinuity_point, 0.5);
}

#[test]
fn closed_loop_and_soft_limit_defaults_match_the_header() {
    assert!(!ClosedLoopGeneralConfigs::new().continuous_wrap);
    let s = SoftwareLimitSwitchConfigs::new();
    assert!(!s.forward_soft_limit_enable);
    assert!(!s.reverse_soft_limit_enable);
}

#[test]
fn device_configurations_future_proof_and_nest_the_group_defaults() {
    let t = TalonFXConfiguration::new();
    assert!(t.future_proof_configs);
    assert_eq!(t.current_limits, CurrentLimitsConfigs::new());
    assert_eq!(t.slot2, Slot2Configs::new());
    assert_eq!(TalonFXConfiguration::default(), t);
    assert!(CANcoderConfiguration::new().future_proof_configs);
    assert!(CANrangeConfiguration::new().future_proof_configs);
    assert!(Pigeon2Configuration::new().future_proof_configs);
}

#[test]
fn config_builders_are_const_and_chain() {
    const SLOT: Slot0Configs = Slot0Configs::new()
        .with_k_p(12.0)
        .with_k_g(0.3)
        .with_gravity_type(GravityTypeValue::ArmCosine);
    assert_eq!(SLOT.k_p, 12.0);
    assert_eq!(SLOT.k_g, 0.3);
    assert_eq!(SLOT.gravity_type, GravityTypeValue::ArmCosine);
    assert_eq!(SLOT.k_d, 0.0);
}

#[test]
fn signal_enums_round_trip_their_values() {
    assert_eq!(NeutralModeValue::Brake.value(), 1);
    assert_eq!(
        NeutralModeValue::from_value(0),
        Some(NeutralModeValue::Coast)
    );
    assert_eq!(
        InvertedValue::ClockwisePositive.to_str(),
        "Clockwise_Positive"
    );
    assert_eq!(GravityTypeValue::ArmCosine.to_string(), "Arm_Cosine");
}

#[test]
fn status_codes_have_phoenix_values_and_names() {
    assert!(StatusCode::OK.is_ok());
    assert_eq!(StatusCode::RX_TIMEOUT.value(), -1003);
    assert!(StatusCode::RX_TIMEOUT.is_error());
    assert_eq!(StatusCode::OK.get_name(), "OK");
    assert_eq!(StatusCode(123456).get_name(), "Unknown");
}

// ---------------------------------------------------------------------------------------------
// Control requests.

#[test]
fn motion_magic_voltage_defaults_and_builders() {
    let r = MotionMagicVoltage::new(2.5);
    assert_eq!(r.position, 2.5);
    assert!(r.enable_foc);
    assert_eq!(r.slot, 0);
    assert_eq!(r.feed_forward, 0.0);
    assert_eq!(r.update_freq_hz, 100.0);
    let r = r.with_slot(1).with_feed_forward(0.4).with_position(3.0);
    assert_eq!((r.slot, r.feed_forward, r.position), (1, 0.4, 3.0));
    assert_eq!(r.get_name(), "MotionMagicVoltage");
}

#[test]
fn follower_updates_at_20_hz() {
    let r = Follower::new(3, MotorAlignmentValue::Opposed);
    assert_eq!(r.leader_id, 3);
    assert_eq!(r.motor_alignment, MotorAlignmentValue::Opposed);
    assert_eq!(r.update_freq_hz, 20.0);
}

#[test]
fn control_request_enum_wraps_each_request() {
    let req: ControlRequest = VoltageOut::new(6.0).into();
    assert_eq!(req.get_name(), "VoltageOut");
    assert_eq!(req.update_freq_hz(), 100.0);
    let by_ref: ControlRequest = (&DutyCycleOut::new(0.5)).into();
    assert_eq!(by_ref, ControlRequest::DutyCycleOut(DutyCycleOut::new(0.5)));
    assert_eq!(ControlRequest::EmptyControl.get_name(), "EmptyControl");
}

// ---------------------------------------------------------------------------------------------
// The sim device registry.

#[test]
fn devices_with_the_same_id_share_state() {
    sim::reset();
    let bus = CANBus::new(BUS);
    let a = TalonFX::new(5, &bus);
    let b = TalonFX::new(5, &bus);
    a.set_control(VoltageOut::new(3.0));
    assert_eq!(
        b.get_applied_control(),
        Some(ControlRequest::VoltageOut(VoltageOut::new(3.0)))
    );
    assert_eq!(
        sim::talonfx_applied_control(BUS, 5),
        Some(ControlRequest::VoltageOut(VoltageOut::new(3.0)))
    );
    assert!(sim::exists(DeviceKind::TalonFX, BUS, 5));
    assert!(!sim::exists(DeviceKind::TalonFX, "", 5));
    assert_eq!(a.get_device_id(), 5);
    assert_eq!(a.get_network().get_name(), BUS);
}

#[test]
fn applying_one_group_leaves_the_others_alone() {
    sim::reset();
    let motor = TalonFX::new(7, &CANBus::new(BUS));
    let full = TalonFXConfiguration::new()
        .with_slot0(Slot0Configs::new().with_k_p(4.0))
        .with_motor_output(MotorOutputConfigs::new().with_neutral_mode(NeutralModeValue::Brake));
    assert!(motor.get_configurator().apply(&full).is_ok());
    assert!(motor
        .get_configurator()
        .apply(&CurrentLimitsConfigs::new().with_stator_current_limit(40.0))
        .is_ok());

    let stored = sim::talonfx_config(BUS, 7).unwrap();
    assert_eq!(stored.slot0.k_p, 4.0);
    assert_eq!(stored.motor_output.neutral_mode, NeutralModeValue::Brake);
    assert_eq!(stored.current_limits.stator_current_limit, 40.0);
    assert_eq!(sim::config_apply_count(DeviceKind::TalonFX, BUS, 7), 2);

    let mut read_back = Slot0Configs::new();
    assert!(motor.get_configurator().refresh(&mut read_back).is_ok());
    assert_eq!(read_back.k_p, 4.0);
}

#[test]
fn signals_only_change_on_refresh() {
    sim::reset();
    let motor = TalonFX::new(1, &CANBus::new(BUS));
    let position = motor.get_position(false);
    assert_eq!(position.get_value(), 0.0);

    sim::set_talonfx_position(BUS, 1, 2.0);
    assert_eq!(position.get_value(), 0.0, "not refreshed yet");
    position.refresh();
    assert_eq!(position.get_value(), 2.0);
    assert!(position.get_status().is_ok());
    assert_eq!(position.get_name(), "Position");
    assert_eq!(position.get_units(), "rotations");

    // A getter called with refresh = true reads the latest value right away.
    sim::set_talonfx_position(BUS, 1, 3.0);
    assert_eq!(motor.get_position(true).get_value(), 3.0);
    assert_eq!(
        sim::get_signal(DeviceKind::TalonFX, BUS, 1, talonfx_signal::POSITION),
        Some(3.0)
    );
}

#[test]
fn refresh_all_and_update_frequency_for_all() {
    sim::reset();
    let motor = TalonFX::new(2, &CANBus::new(BUS));
    let position = motor.get_position(false);
    let velocity = motor.get_velocity(false);
    sim::set_talonfx_position(BUS, 2, 1.5);
    sim::set_talonfx_velocity(BUS, 2, -4.0);
    let all: [BaseStatusSignal; 2] = [position.clone().into(), velocity.clone().into()];
    assert!(BaseStatusSignal::refresh_all(&all).is_ok());
    assert_eq!(position.get_value(), 1.5);
    assert_eq!(velocity.get_value(), -4.0);

    assert!(BaseStatusSignal::set_update_frequency_for_all(50.0, &all).is_ok());
    assert_eq!(position.get_applied_update_frequency(), 50.0);
    assert_eq!(velocity.get_applied_update_frequency(), 50.0);
}

#[test]
fn a_disconnected_device_times_out() {
    sim::reset();
    let motor = TalonFX::new(3, &CANBus::new(BUS));
    assert!(motor.is_connected());
    sim::set_connected(DeviceKind::TalonFX, BUS, 3, false);
    assert!(!motor.is_connected());
    let position = motor.get_position(true);
    assert_eq!(position.get_status(), StatusCode::RX_TIMEOUT);
    assert!(motor
        .get_configurator()
        .apply(&TalonFXConfiguration::new())
        .is_error());
}

#[test]
fn set_position_is_recorded_and_moves_the_signal() {
    sim::reset();
    let motor = TalonFX::new(4, &CANBus::new(BUS));
    assert!(motor.set_position(1.25).is_ok());
    assert_eq!(
        sim::last_set_position(DeviceKind::TalonFX, BUS, 4),
        Some((1.25, 1))
    );
    assert_eq!(motor.get_position(true).get_value(), 1.25);

    let pigeon = Pigeon2::new(9, &CANBus::new(BUS));
    assert!(pigeon.set_yaw(90.0).is_ok());
    assert!(close(pigeon.get_rotation2d().degrees(), 90.0));
}

#[test]
fn enum_and_bool_signals_read_back() {
    sim::reset();
    let range = CANrange::new(11, &CANBus::new(BUS));
    sim::set_canrange_distance(BUS, 11, 0.3);
    sim::set_canrange_is_detected(BUS, 11, true);
    assert_eq!(range.get_distance(true).get_value(), 0.3);
    assert!(range.get_is_detected(true).get_value());
}

#[test]
fn optimize_bus_utilization_is_recorded() {
    sim::reset();
    let encoder = CANcoder::new(21, &CANBus::new(BUS));
    // ParentDevice.hpp: OptimizeBusUtilization(optimizedFreqHz = 4_Hz, timeout = 100_ms).
    assert!(encoder.optimize_bus_utilization().is_ok());
    assert_eq!(
        sim::optimized_bus_utilization(DeviceKind::CANcoder, BUS, 21),
        Some(4.0)
    );
}

#[test]
fn reset_clears_the_registry() {
    sim::reset();
    let _motor = TalonFX::new(30, &CANBus::new(BUS));
    assert!(!sim::devices().is_empty());
    sim::reset();
    assert!(sim::devices().is_empty());
}

// ---------------------------------------------------------------------------------------------
// Swerve.

#[test]
fn field_centric_defaults_match_the_header() {
    let r = FieldCentric::new();
    assert_eq!(r.drive_request_type, DriveRequestType::OpenLoopVoltage);
    assert_eq!(r.steer_request_type, SteerRequestType::Position);
    assert!(r.desaturate_wheel_speeds);
    assert_eq!(
        r.forward_perspective,
        ForwardPerspectiveValue::OperatorPerspective
    );
    let r = r.with_velocity_x(1.0).with_rotational_rate(2.0);
    assert_eq!((r.velocity_x, r.rotational_rate), (1.0, 2.0));
}

#[test]
fn apply_field_speeds_defaults_to_the_blue_alliance() {
    assert_eq!(
        ApplyFieldSpeeds::new().forward_perspective,
        ForwardPerspectiveValue::BlueAlliance
    );
    assert!(ApplyRobotSpeeds::default().desaturate_wheel_speeds);
}

#[test]
fn facing_angle_requests_wrap_the_heading() {
    let r = FieldCentricFacingAngle::new().with_heading_pid(5.0, 0.0, 0.1);
    assert!(r.heading_controller.is_continuous_input_enabled());
    let (lo, hi) = r.heading_controller.get_continuous_input_range();
    assert!(close(lo, -std::f64::consts::PI) && close(hi, std::f64::consts::PI));
    assert_eq!(r.heading_controller.get_p(), 5.0);
    assert_eq!(r.heading_controller.get_d(), 0.1);
    assert!(RobotCentricFacingAngle::new()
        .heading_controller
        .is_continuous_input_enabled());
}

#[test]
fn phoenix_pid_controller_defaults() {
    let pid = PhoenixPIDController::new(1.0, 2.0, 3.0);
    assert_eq!(pid.get_i_zone(), f64::INFINITY);
    assert_eq!(pid.get_integrator_range(), (-1.0, 1.0));
    assert_eq!(pid.get_position_tolerance(), 0.05);
    assert_eq!(pid.get_velocity_tolerance(), f64::INFINITY);
    assert!(!pid.is_continuous_input_enabled());
}

#[test]
fn swerve_request_enum_names() {
    let r: SwerveRequest = FieldCentric::new().into();
    assert_eq!(r.get_name(), "FieldCentric");
    assert_eq!(SwerveRequest::default().get_name(), "Idle");
}

const FACTORY: SwerveModuleConstantsFactory = SwerveModuleConstantsFactory::new()
    .with_drive_motor_gear_ratio(6.75)
    .with_steer_motor_gear_ratio(21.43)
    .with_wheel_radius(0.05)
    .with_slip_current(80.0)
    .with_speed_at12_volts(4.7)
    .with_steer_motor_gains(Slot0Configs::new().with_k_p(100.0))
    .with_drive_motor_gains(Slot0Configs::new().with_k_p(0.1));

const FRONT_LEFT: SwerveModuleConstants =
    FACTORY.create_module_constants(2, 1, 3, 0.25, 0.3, 0.3, false, true, false);

#[test]
fn factory_builds_module_constants_in_a_const() {
    let front_left = FRONT_LEFT;
    assert_eq!(FRONT_LEFT.steer_motor_id, 2);
    assert_eq!(FRONT_LEFT.drive_motor_id, 1);
    assert_eq!(FRONT_LEFT.encoder_id, 3);
    assert_eq!(FRONT_LEFT.encoder_offset, 0.25);
    assert!(front_left.steer_motor_inverted);
    assert_eq!(FRONT_LEFT.drive_motor_gear_ratio, 6.75);
    assert_eq!(FRONT_LEFT.steer_motor_gear_ratio, 21.43);
    assert_eq!(FRONT_LEFT.slip_current, 80.0);
    assert_eq!(FRONT_LEFT.steer_motor_gains.k_p, 100.0);
    assert_eq!(FRONT_LEFT.feedback_source, SteerFeedbackType::FusedCANcoder);
    assert_eq!(SwerveModuleConstants::new().steer_inertia, 0.01);
    assert_eq!(SwerveModuleConstants::new().drive_inertia, 0.035);
}

fn drivetrain() -> SwerveDrivetrain {
    sim::reset();
    let constants = SwerveDrivetrainConstants::new()
        .with_can_bus_name(BUS)
        .with_pigeon2_id(13);
    let mut back_right = FRONT_LEFT;
    back_right.steer_motor_id = 5;
    back_right.drive_motor_id = 4;
    back_right.encoder_id = 6;
    SwerveDrivetrain::new(&constants, &[FRONT_LEFT, back_right])
}

#[test]
fn drivetrain_configures_its_modules_like_phoenix() {
    let dt = drivetrain();
    assert_eq!(dt.get_modules().len(), 2);
    let drive = sim::talonfx_config(BUS, 1).unwrap();
    assert_eq!(drive.motor_output.neutral_mode, NeutralModeValue::Brake);
    assert_eq!(drive.slot0.k_p, 0.1);
    assert_eq!(drive.current_limits.stator_current_limit, 80.0);
    assert!(drive.current_limits.stator_current_limit_enable);
    assert_eq!(drive.torque_current.peak_reverse_torque_current, -80.0);

    let steer = sim::talonfx_config(BUS, 2).unwrap();
    assert_eq!(steer.feedback.feedback_remote_sensor_id, 3);
    assert_eq!(
        steer.feedback.feedback_sensor_source,
        FeedbackSensorSourceValue::FusedCANcoder
    );
    assert_eq!(steer.feedback.rotor_to_sensor_ratio, 21.43);
    assert!(steer.closed_loop_general.continuous_wrap);
    assert_eq!(
        steer.motor_output.inverted,
        InvertedValue::ClockwisePositive
    );
    assert!(close(
        steer.motion_magic.motion_magic_expo_k_v,
        0.12 * 21.43
    ));

    let encoder = sim::cancoder_config(BUS, 3).unwrap();
    assert_eq!(encoder.magnet_sensor.magnet_offset, 0.25);
    assert_eq!(dt.get_pigeon2().get_device_id(), 13);
}

#[test]
fn drivetrain_keeps_the_request_and_records_resets() {
    let dt = drivetrain();
    assert_eq!(dt.get_control().get_name(), "Idle");
    dt.set_control(FieldCentric::new().with_velocity_x(2.0));
    match dt.get_control() {
        SwerveRequest::FieldCentric(r) => assert_eq!(r.velocity_x, 2.0),
        other => panic!("expected FieldCentric, got {}", other.get_name()),
    }

    dt.set_operator_perspective_forward(Rotation2d::from_degrees(180.0));
    dt.seed_field_centric(Rotation2d::default());
    assert!(close(dt.get_state().pose.rotation.degrees().abs(), 180.0));

    let pose = Pose2d::new(Translation2d::new(1.0, 2.0), Rotation2d::from_degrees(30.0));
    dt.reset_pose(pose);
    assert_eq!(dt.get_state().pose, pose);
    let events = dt.sim_take_events();
    assert_eq!(events.len(), 2);
    assert!(matches!(events[1], SwerveSimEvent::ResetPose(p) if p == pose));
    assert!(dt.sim_take_events().is_empty());
}

#[test]
fn sim_drivetrain_state_comes_from_the_sim() {
    let dt = drivetrain();
    let state = SwerveDriveState {
        pose: Pose2d::new(Translation2d::new(3.0, 4.0), Rotation2d::default()),
        ..SwerveDriveState::default()
    };
    sim::set_swerve_drive_state(&dt, state.clone());
    assert_eq!(dt.get_state().pose, state.pose);
    // CAN 2.0 bus name heuristics: a named bus is treated as CAN FD (250 Hz odometry).
    assert!(dt.get_odometry_frequency() > 0.0);
}

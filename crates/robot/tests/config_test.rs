//! Every mechanism's Phoenix configuration and JointSpec hold the numbers the C++ sets
//! (`*Constants.h` `MotorConfigs()` / `Spec()`, `EndEffectorConstants.h`), written out here as
//! literals so a changed constant shows up as a failing test.

use phoenix6::configs::TalonFXConfiguration;
use phoenix6::signals::{
    ForwardLimitSourceValue, InvertedValue, NeutralModeValue, ReverseLimitSourceValue,
    UpdateModeValue,
};
use robot::subsystems::arm::joint_spec::{Follower, JointSpec};
use robot::subsystems::arm::{elevator_constants, pivot_constants, wrist_constants};
use robot::subsystems::endeffector::end_effector_constants as end_effector;

/// Slot 0 (kS, kV, kA, kP, kI, kD, kG), Motion Magic (cruise, accel), current limits (stator,
/// supply, supply lower, lower time), sensor-to-mechanism ratio.
struct Expected {
    slot0: [f64; 7],
    motion_magic: [f64; 2],
    current: [f64; 4],
    ratio: f64,
    soft_limits: [f64; 2],
}

fn check_motor(c: &TalonFXConfiguration, e: &Expected) {
    let s = &c.slot0;
    assert_eq!([s.k_s, s.k_v, s.k_a, s.k_p, s.k_i, s.k_d, s.k_g], e.slot0);
    assert_eq!(
        [
            c.motion_magic.motion_magic_cruise_velocity,
            c.motion_magic.motion_magic_acceleration
        ],
        e.motion_magic
    );
    let l = &c.current_limits;
    assert!(l.stator_current_limit_enable && l.supply_current_limit_enable);
    assert_eq!(
        [
            l.stator_current_limit,
            l.supply_current_limit,
            l.supply_current_lower_limit,
            l.supply_current_lower_time
        ],
        e.current
    );
    assert_eq!(c.motor_output.neutral_mode, NeutralModeValue::Brake);
    assert_eq!(
        c.motor_output.inverted,
        InvertedValue::CounterClockwisePositive
    );
    assert_eq!(c.feedback.sensor_to_mechanism_ratio, e.ratio);
    let sl = &c.software_limit_switch;
    assert!(sl.forward_soft_limit_enable && sl.reverse_soft_limit_enable);
    assert_eq!(
        [
            sl.reverse_soft_limit_threshold,
            sl.forward_soft_limit_threshold
        ],
        e.soft_limits
    );
}

fn check_spec(s: &JointSpec, name: &str, leader: i32, followers: &[(i32, bool)], x44: bool) {
    assert_eq!(s.name, name);
    assert_eq!(s.leader_id, leader);
    let f: Vec<(i32, bool)> = s
        .followers
        .iter()
        .map(|f: &Follower| (f.id, f.opposed))
        .collect();
    assert_eq!(f, followers);
    assert_eq!(s.kraken_x44, x44);
    assert!(!s.foc);
    assert!(s.dynamic_profile_foc);
    assert_eq!(s.update_frequency, 100.0);
}

#[test]
fn elevator_config_and_spec_match_the_cpp() {
    let ratio = (50.0 / 12.0) / elevator_constants::PULLEY_CIRCUMFERENCE_M;
    check_motor(
        &elevator_constants::motor_configs(),
        &Expected {
            slot0: [0.0, 2.75, 0.05, 55.0, 0.0, 0.8, 0.0],
            motion_magic: [3.8, 16.0],
            current: [80.0, 50.0, 35.0, 1.0],
            ratio,
            soft_limits: [0.0, elevator_constants::MAX_METERS],
        },
    );
    let s = elevator_constants::spec();
    check_spec(&s, "Elevator", 24, &[(25, true)], false);
    assert_eq!(s.tolerance, 0.015);
    assert_eq!(
        [s.min_position, s.max_position],
        [0.0, elevator_constants::MAX_METERS]
    );
    assert_eq!(s.config, elevator_constants::motor_configs());
}

#[test]
fn pivot_config_and_spec_match_the_cpp() {
    check_motor(
        &pivot_constants::motor_configs(),
        &Expected {
            slot0: [0.0, 13.0, 0.19, 260.0, 0.0, 9.0, 0.0],
            motion_magic: [0.60, 2.4],
            current: [80.0, 40.0, 30.0, 1.0],
            ratio: (64.0 / 12.0) * (62.0 / 16.0) * (64.0 / 12.0),
            soft_limits: [-0.004, 145.0 / 360.0],
        },
    );
    let s = pivot_constants::spec();
    check_spec(
        &s,
        "Pivot",
        20,
        &[(21, false), (22, true), (23, true)],
        false,
    );
    assert_eq!(s.tolerance, 1.5 / 360.0);
    assert_eq!([s.min_position, s.max_position], [-0.004, 145.0 / 360.0]);
}

#[test]
fn wrist_config_and_spec_match_the_cpp() {
    check_motor(
        &wrist_constants::motor_configs(),
        &Expected {
            slot0: [0.0, 6.4, 0.037, 170.0, 0.0, 2.0, 0.0],
            motion_magic: [1.6, 9.0],
            current: [60.0, 35.0, 25.0, 1.0],
            ratio: wrist_constants::GEAR_RATIO,
            soft_limits: [-200.0 / 360.0, 62.0 / 360.0],
        },
    );
    let s = wrist_constants::spec();
    check_spec(&s, "Wrist", 26, &[], true);
    assert_eq!(s.tolerance, 2.0 / 360.0);
    assert_eq!(
        [s.min_position, s.max_position],
        [-200.0 / 360.0, 62.0 / 360.0]
    );
}

#[test]
fn end_effector_configs_match_the_cpp() {
    let range = end_effector::coral_range_configs();
    assert_eq!(
        range.tof_params.update_mode,
        UpdateModeValue::ShortRange100Hz
    );
    assert_eq!(range.proximity_params.proximity_threshold, 0.10);
    assert_eq!(range.proximity_params.proximity_hysteresis, 0.01);

    let coral = end_effector::coral_motor_configs();
    assert_eq!(coral.motor_output.neutral_mode, NeutralModeValue::Brake);
    assert_eq!(
        coral.motor_output.inverted,
        InvertedValue::CounterClockwisePositive
    );
    assert!(coral.current_limits.stator_current_limit_enable);
    assert_eq!(coral.current_limits.stator_current_limit, 40.0);
    assert!(coral.current_limits.supply_current_limit_enable);
    assert_eq!(coral.current_limits.supply_current_limit, 30.0);
    assert_eq!(
        coral.feedback.sensor_to_mechanism_ratio,
        (40.0 / 12.0) * (40.0 / 14.0)
    );

    let leader = end_effector::coral_leader_configs();
    let h = &leader.hardware_limit_switch;
    assert_eq!(
        h.forward_limit_source,
        ForwardLimitSourceValue::RemoteCANrange
    );
    assert_eq!(h.forward_limit_remote_sensor_id, 31);
    assert!(h.forward_limit_enable);
    assert_eq!(
        h.reverse_limit_source,
        ReverseLimitSourceValue::RemoteCANrange
    );
    assert_eq!(h.reverse_limit_remote_sensor_id, 30);
    assert!(h.reverse_limit_enable);
    // Everything else is the coral motors' configuration.
    let mut rest = leader;
    rest.hardware_limit_switch = coral.hardware_limit_switch;
    assert_eq!(rest, coral);

    let algae = end_effector::algae_motor_configs();
    assert_eq!(algae.motor_output.neutral_mode, NeutralModeValue::Brake);
    assert_eq!(
        algae.motor_output.inverted,
        InvertedValue::CounterClockwisePositive
    );
    assert_eq!(algae.current_limits.stator_current_limit, 60.0);
    assert_eq!(algae.current_limits.supply_current_limit, 40.0);
    assert_eq!(
        algae.feedback.sensor_to_mechanism_ratio,
        (52.0 / 12.0) * (22.0 / 14.0)
    );
}

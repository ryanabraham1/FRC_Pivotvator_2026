//! `subsystems/arm/ElevatorConstants.h` (namespace `elevator`): the two-stage belt-in-tube
//! elevator on the pivot: two Kraken X60s at its base. Mechanism position is metres of carriage
//! travel (SensorToMechanismRatio is rotor rotations per metre).
//!
//! Gearing from the CAD: each X60's 12t pinion drives a 50t gear; the two 50t gears mesh with
//! each other (so the motors turn opposite ways) and each turns a 36t HTD 5 mm pulley (0.180 m of
//! belt per turn). Continuous rigging: the carriage moves with the belt.
//!
//! Units: metres (the mechanism position), as in the C++.

use super::arm_kinematics;
use super::joint_spec::{Follower, JointSpec};
use phoenix6::configs::{
    CurrentLimitsConfigs, FeedbackConfigs, MotionMagicConfigs, MotorOutputConfigs, Slot0Configs,
    SoftwareLimitSwitchConfigs, TalonFXConfiguration,
};
use phoenix6::signals::{InvertedValue, NeutralModeValue};

pub const LEADER_MOTOR_ID: i32 = 24;
pub const FOLLOWER_MOTOR_ID: i32 = 25;
/// The follower's 50t gear meshes with the leader's, so it turns the other way.
pub const FOLLOWER_OPPOSED: bool = true;

pub const PULLEY_TEETH: f64 = 36.0;
pub const BELT_PITCH_M: f64 = 0.005;
pub const PULLEY_CIRCUMFERENCE_M: f64 = PULLEY_TEETH * BELT_PITCH_M;
pub const GEAR_RATIO: f64 = 50.0 / 12.0;
/// Rotor rotations per metre of carriage travel.
pub const ROTATIONS_PER_METER: f64 = GEAR_RATIO / PULLEY_CIRCUMFERENCE_M;
pub const PULLEY_RADIUS_M: f64 = PULLEY_CIRCUMFERENCE_M / (2.0 * std::f64::consts::PI);
pub const MOTOR_COUNT: i32 = 2;

pub const MIN_METERS: f64 = 0.0;
pub const MAX_METERS: f64 = arm_kinematics::MAX_EXTENSION_M - 0.005;
/// In position within this much [m].
pub const TOLERANCE_METERS: f64 = 0.015;
/// Kraken X60 trapezoidal: volts per N m of rotor torque.
pub const VOLTS_PER_ROTOR_NM: f64 = 12.0 / 7.09;

/// The Talons' configuration.
pub fn motor_configs() -> TalonFXConfiguration {
    TalonFXConfiguration::new()
        .with_slot0(
            Slot0Configs::new()
                .with_k_s(0.0)
                .with_k_v(2.75)
                .with_k_a(0.05)
                .with_k_p(55.0)
                .with_k_i(0.0)
                .with_k_d(0.8)
                .with_k_g(0.0), // gravity: FeedForward from the mass model and pivot angle
        )
        .with_motor_output(
            MotorOutputConfigs::new()
                .with_neutral_mode(NeutralModeValue::Brake)
                .with_inverted(InvertedValue::CounterClockwisePositive),
        )
        // Motion Magic units are mechanism units: m/s and m/s^2 here.
        .with_motion_magic(
            MotionMagicConfigs::new()
                // Sim characterization (CharacterizeTest): clean to 4.3 m/s, 30 m/s^2 with the arm
                // reaction on the chassis; ~88% / 53% of that (20-25 sag the battery under 7.5 V
                // with the drive in the staged autos).
                .with_motion_magic_cruise_velocity(3.8)
                .with_motion_magic_acceleration(16.0),
        )
        .with_current_limits(
            CurrentLimitsConfigs::new()
                .with_stator_current_limit_enable(true)
                .with_stator_current_limit(80.0)
                .with_supply_current_limit_enable(true)
                .with_supply_current_limit(50.0)
                .with_supply_current_lower_limit(35.0)
                .with_supply_current_lower_time(1.0),
        )
        .with_software_limit_switch(
            SoftwareLimitSwitchConfigs::new()
                .with_forward_soft_limit_enable(true)
                .with_forward_soft_limit_threshold(MAX_METERS)
                .with_reverse_soft_limit_enable(true)
                .with_reverse_soft_limit_threshold(MIN_METERS),
        )
        .with_feedback(FeedbackConfigs::new().with_sensor_to_mechanism_ratio(ROTATIONS_PER_METER))
}

/// The elevator's hardware.
pub fn spec() -> JointSpec {
    JointSpec {
        name: "Elevator".to_string(),
        leader_id: LEADER_MOTOR_ID,
        followers: vec![Follower {
            id: FOLLOWER_MOTOR_ID,
            opposed: FOLLOWER_OPPOSED,
        }],
        config: motor_configs(),
        kraken_x44: false,
        foc: false,
        dynamic_profile_foc: true, // unused: the elevator runs the configured profile
        update_frequency: 100.0,
        tolerance: TOLERANCE_METERS,
        min_position: MIN_METERS,
        max_position: MAX_METERS,
    }
}

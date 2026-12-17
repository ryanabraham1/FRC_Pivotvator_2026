//! `subsystems/arm/WristConstants.h` (namespace `wrist`): the wrist at the end of the carriage:
//! one Kraken X44 (CAD x -0.036, on the carriage) through a 12t to 36t HTD 5 mm belt (60T belt)
//! into the 15T spline shaft that drives both Thrifty cycloidals. Mechanism position in
//! end-effector rotations relative to the elevator (0 = CAD pose, rollers along the elevator;
//! positive turns the rollers up).
//!
//! Units: Phoenix mechanism rotations stay rotations (as in the C++).

use super::joint_spec::JointSpec;
use phoenix6::configs::{
    CurrentLimitsConfigs, FeedbackConfigs, MotionMagicConfigs, MotorOutputConfigs, Slot0Configs,
    SoftwareLimitSwitchConfigs, TalonFXConfiguration,
};
use phoenix6::signals::{InvertedValue, NeutralModeValue};
pub const MOTOR_ID: i32 = 26;

pub const BELT_RATIO: f64 = 36.0 / 12.0;
/// The Thrifty cycloidal's reduction: 23:1 (ThriftyBot's spec for the Thrifty Cycloidal Gearbox;
/// the Onshape export models it as an envelope, so the CAD does not show it).
pub const CYCLOIDAL_RATIO: f64 = 23.0;
pub const GEAR_RATIO: f64 = BELT_RATIO * CYCLOIDAL_RATIO;

/// Software travel limits [rotations]. From the CAD meshes, the end effector hits the carriage
/// and elevator between +64 and +160 deg (folded back over the carriage), so the wrist lives in
/// [-200, +62] deg and never sweeps through that band (the CAD has no wrist hardstops).
pub const MIN_ROTATIONS: f64 = -200.0 / 360.0;
pub const MAX_ROTATIONS: f64 = 62.0 / 360.0;
/// In position within this much [rotations] (2 deg).
pub const TOLERANCE_ROTATIONS: f64 = 2.0 / 360.0;
/// Kraken X44 trapezoidal: volts per N m of rotor torque (12 V / 4.11 N m stall).
pub const VOLTS_PER_ROTOR_NM: f64 = 12.0 / 4.11;

/// The Talon's configuration.
pub fn motor_configs() -> TalonFXConfiguration {
    TalonFXConfiguration::new()
        .with_slot0(
            Slot0Configs::new()
                .with_k_s(0.0)
                .with_k_v(6.4)
                .with_k_a(0.037)
                .with_k_p(170.0)
                .with_k_i(0.0)
                .with_k_d(2.0)
                .with_k_g(0.0), // gravity: FeedForward from the end effector's CoM
        )
        .with_motor_output(
            MotorOutputConfigs::new()
                .with_neutral_mode(NeutralModeValue::Brake)
                .with_inverted(InvertedValue::CounterClockwisePositive),
        )
        .with_motion_magic(
            MotionMagicConfigs::new()
                // Sim characterization: a wheel unloads at 14 rot/s^2; 10 was clean.
                .with_motion_magic_cruise_velocity(1.6)
                .with_motion_magic_acceleration(9.0),
        )
        .with_current_limits(
            CurrentLimitsConfigs::new()
                .with_stator_current_limit_enable(true)
                .with_stator_current_limit(60.0)
                .with_supply_current_limit_enable(true)
                .with_supply_current_limit(35.0)
                .with_supply_current_lower_limit(25.0)
                .with_supply_current_lower_time(1.0),
        )
        .with_software_limit_switch(
            SoftwareLimitSwitchConfigs::new()
                .with_forward_soft_limit_enable(true)
                .with_forward_soft_limit_threshold(MAX_ROTATIONS)
                .with_reverse_soft_limit_enable(true)
                .with_reverse_soft_limit_threshold(MIN_ROTATIONS),
        )
        .with_feedback(FeedbackConfigs::new().with_sensor_to_mechanism_ratio(GEAR_RATIO))
}

/// The wrist's hardware.
pub fn spec() -> JointSpec {
    JointSpec {
        name: "Wrist".to_string(),
        leader_id: MOTOR_ID,
        followers: vec![],
        config: motor_configs(),
        kraken_x44: true,
        foc: false,
        dynamic_profile_foc: true, // the rear barge shot's profile
        update_frequency: 100.0,
        tolerance: TOLERANCE_ROTATIONS,
        min_position: MIN_ROTATIONS,
        max_position: MAX_ROTATIONS,
    }
}

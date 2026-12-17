//! `subsystems/arm/PivotConstants.h` (namespace `pivot`): the pivot that tilts the whole
//! elevator: four Kraken X60s (two each side of the gearbox under the elevator), mechanism
//! position in rotations of the elevator (0 = stowed flat).
//!
//! Gearing from the CAD: each pair of 12t pinions drives a 64t gear on the 15.8 in cross shaft,
//! whose 16t gears drive 62t gears, whose 12t #35 sprockets chain to the 64t plate sprockets on
//! the pivot tube: 64/12 x 62/16 x 64/12 = 110.2 : 1.
//!
//! Units: Phoenix mechanism rotations stay rotations (as in the C++).

use super::joint_spec::{Follower, JointSpec};
use phoenix6::configs::{
    CurrentLimitsConfigs, FeedbackConfigs, MotionMagicConfigs, MotorOutputConfigs, Slot0Configs,
    SoftwareLimitSwitchConfigs, TalonFXConfiguration,
};
use phoenix6::signals::{InvertedValue, NeutralModeValue};
/// Right-side motors (CAD x +0.238) and left-side motors (the mirrored pair, CAD x -0.238).
pub const LEADER_MOTOR_ID: i32 = 20;
pub const FOLLOWER_MOTOR_IDS: [i32; 3] = [21, 22, 23];
/// Followers 22 and 23 are the mirrored left-side motors and spin the other way.
pub const FOLLOWER_OPPOSED: [bool; 3] = [false, true, true];

pub const GEAR_RATIO: f64 = (64.0 / 12.0) * (62.0 / 16.0) * (64.0 / 12.0);
pub const MOTOR_COUNT: i32 = 4;

/// Travel limits [mechanism rotations]: the stowed hardstop, and over the top to 145 deg for the
/// back-side reef levels (no rear hardstop in the CAD: check on the robot).
pub const MIN_ROTATIONS: f64 = -0.004;
pub const MAX_ROTATIONS: f64 = 145.0 / 360.0;
/// Motion profile (rot/s, rot/s^2). The acceleration is set per loop (Dynamic Motion Magic) from
/// the robot's balance at the arm's pose (anti_tip::MaxPivotAccel), between these two: swinging
/// the arm pushes back on the frame, and at some poses that alone would use up the robot's
/// margin.
pub const CRUISE_ROT_PER_S: f64 = 0.60;
pub const ACCEL_ROT_PER_S2: f64 = 2.4;
pub const MIN_ACCEL_ROT_PER_S2: f64 = 0.3;
/// In position within this much [rotations] (1.5 deg).
pub const TOLERANCE_ROTATIONS: f64 = 1.5 / 360.0;
/// Motor volts per N m of rotor torque (Kraken X60, trapezoidal commutation: 12 V / 7.09 N m
/// stall), for the gravity feedforward computed from the CAD mass model.
pub const VOLTS_PER_ROTOR_NM: f64 = 12.0 / 7.09;

/// The Talons' configuration.
pub fn motor_configs() -> TalonFXConfiguration {
    TalonFXConfiguration::new()
        .with_slot0(
            Slot0Configs::new()
                .with_k_s(0.0)
                .with_k_v(13.0)
                .with_k_a(0.19)
                .with_k_p(260.0)
                .with_k_i(0.0)
                .with_k_d(9.0)
                .with_k_g(0.0), // gravity: FeedForward from the mass model (ArmKinematics)
        )
        .with_motor_output(
            MotorOutputConfigs::new()
                .with_neutral_mode(NeutralModeValue::Brake)
                .with_inverted(InvertedValue::CounterClockwisePositive),
        )
        .with_motion_magic(
            MotionMagicConfigs::new()
                // Sim characterization (with the arm's reaction on the chassis): above 2.4
                // rot/s^2 the robot tilts 1.5-13 deg and lifts a wheel; at 0.8 rot/s a wheel
                // unloads. This is the tipping limit: don't raise it.
                .with_motion_magic_cruise_velocity(0.60)
                .with_motion_magic_acceleration(2.4),
        )
        .with_current_limits(
            CurrentLimitsConfigs::new()
                .with_stator_current_limit_enable(true)
                .with_stator_current_limit(80.0)
                .with_supply_current_limit_enable(true)
                .with_supply_current_limit(40.0)
                .with_supply_current_lower_limit(30.0)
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

/// The pivot's hardware.
pub fn spec() -> JointSpec {
    const _: () = assert!(FOLLOWER_MOTOR_IDS.len() == 3 && FOLLOWER_OPPOSED.len() == 3);
    JointSpec {
        name: "Pivot".to_string(),
        leader_id: LEADER_MOTOR_ID,
        followers: vec![
            Follower {
                id: FOLLOWER_MOTOR_IDS[0],
                opposed: FOLLOWER_OPPOSED[0],
            },
            Follower {
                id: FOLLOWER_MOTOR_IDS[1],
                opposed: FOLLOWER_OPPOSED[1],
            },
            Follower {
                id: FOLLOWER_MOTOR_IDS[2],
                opposed: FOLLOWER_OPPOSED[2],
            },
        ],
        config: motor_configs(),
        kraken_x44: false,
        foc: false,
        // The anti-tip acceleration is per request, so the pivot always runs this profile.
        dynamic_profile_foc: true,
        update_frequency: 100.0,
        tolerance: TOLERANCE_ROTATIONS,
        min_position: MIN_ROTATIONS,
        max_position: MAX_ROTATIONS,
    }
}

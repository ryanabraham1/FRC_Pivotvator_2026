//! `subsystems/arm/ElevatorConstants.h` (namespace `elevator`): the two-stage belt-in-tube
//! elevator on the pivot: two Kraken X60s at its base. Mechanism position is metres of carriage
//! travel (SensorToMechanismRatio is rotor rotations per metre).
//!
//! Gearing from the CAD: each X60's 12t pinion drives a 50t gear; the two 50t gears mesh with
//! each other (so the motors turn opposite ways) and each turns a 36t HTD 5 mm pulley (0.180 m of
//! belt per turn). Continuous rigging: the carriage moves with the belt.
//!
//! Units: metres (the mechanism position), as in the C++.
//!
//! TODO(phoenix6): `MotorConfigs()` (Slot0 kS 0, kV 2.75, kA 0.05, kP 55, kI 0, kD 0.8, kG 0;
//! brake, CCW+; Motion Magic 3.8 m/s, 16.0 m/s^2; stator 80 A, supply 50 A / lower 35 A after
//! 1 s; soft limits at MIN/MAX_METERS; SensorToMechanismRatio ROTATIONS_PER_METER) and `Spec()`
//! (X60, foc false, dynamicProfileFoc true, 100 Hz) need the phoenix6 crate.

use super::arm_kinematics;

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

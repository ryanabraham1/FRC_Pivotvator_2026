//! `subsystems/arm/WristConstants.h` (namespace `wrist`): the wrist at the end of the carriage:
//! one Kraken X44 (CAD x -0.036, on the carriage) through a 12t to 36t HTD 5 mm belt (60T belt)
//! into the 15T spline shaft that drives both Thrifty cycloidals. Mechanism position in
//! end-effector rotations relative to the elevator (0 = CAD pose, rollers along the elevator;
//! positive turns the rollers up).
//!
//! Units: Phoenix mechanism rotations stay rotations (as in the C++).
//!
//! TODO(phoenix6): `MotorConfigs()` (Slot0 kS 0, kV 6.4, kA 0.037, kP 170, kI 0, kD 2.0, kG 0;
//! brake, CCW+; Motion Magic 1.6 rot/s, 9.0 rot/s^2; stator 60 A, supply 35 A / lower 25 A after
//! 1 s; soft limits at MIN/MAX_ROTATIONS; SensorToMechanismRatio GEAR_RATIO) and `Spec()` (X44,
//! foc false, dynamicProfileFoc true, 100 Hz) need the phoenix6 crate.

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

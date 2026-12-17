//! `subsystems/arm/PivotConstants.h` (namespace `pivot`): the pivot that tilts the whole
//! elevator: four Kraken X60s (two each side of the gearbox under the elevator), mechanism
//! position in rotations of the elevator (0 = stowed flat).
//!
//! Gearing from the CAD: each pair of 12t pinions drives a 64t gear on the 15.8 in cross shaft,
//! whose 16t gears drive 62t gears, whose 12t #35 sprockets chain to the 64t plate sprockets on
//! the pivot tube: 64/12 x 62/16 x 64/12 = 110.2 : 1.
//!
//! Units: Phoenix mechanism rotations stay rotations (as in the C++).
//!
//! TODO(phoenix6): `MotorConfigs()` (Slot0 kS 0, kV 13.0, kA 0.19, kP 260, kI 0, kD 9.0, kG 0;
//! brake, CCW+; Motion Magic 0.60 rot/s, 2.4 rot/s^2; stator 80 A, supply 40 A / lower 30 A after
//! 1 s; soft limits at MIN/MAX_ROTATIONS; SensorToMechanismRatio GEAR_RATIO) and `Spec()` (a
//! `JointSpec`: X60, foc false, dynamicProfileFoc true, 100 Hz) need the phoenix6 crate.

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

//! `subsystems/swerve/SwerveConstants.h` (namespace `swerve_constants`): driver and auto-align
//! limits.
//!
//! Units: m/s, rad/s, m/s^2, metres (plain `double` in the C++; `kSpeedAt12Volts.value()` is
//! already metres per second).

/// TODO(integration): `TunerConstants::kSpeedAt12Volts` (`5.23_mps`, in
/// `subsystems/swerve/generated/TunerConstants.h`), copied until the generated Tuner constants are
/// ported; then use `tuner_constants::SPEED_AT_12_VOLTS`.
const TUNER_SPEED_AT_12_VOLTS: f64 = 5.23;

/// Top translation speed (m/s, the drive at 12 V) and turn rate (rad/s) for the driver.
pub const MAX_SPEED: f64 = TUNER_SPEED_AT_12_VOLTS;
pub const MAX_ANGULAR_RATE: f64 = 1.5 * std::f64::consts::PI;
/// Stick deadband, as a fraction of the top speed / turn rate.
pub const DEADBAND: f64 = 0.15;

/// Driving with the arm up: the top speed and acceleration fall as the arm rises, so the robot
/// does not tip (the CoM climbs from 0.14 m to ~0.45 m at L4). Full speed below
/// [`ARM_HEIGHT_FULL_SPEED`](arm_up::ARM_HEIGHT_FULL_SPEED),
/// [`ARM_UP_SPEED_FRACTION`](arm_up::ARM_UP_SPEED_FRACTION) of it at
/// [`ARM_HEIGHT_SLOW`](arm_up::ARM_HEIGHT_SLOW) and above.
pub mod arm_up {
    pub const ARM_HEIGHT_FULL_SPEED: f64 = 0.75;
    pub const ARM_HEIGHT_SLOW: f64 = 1.9;
    pub const ARM_UP_SPEED_FRACTION: f64 = 0.35;
    pub const ARM_UP_ACCEL_FRACTION: f64 = 0.35;
    /// Driver translation slew limit with the arm down (m/s^2).
    pub const MAX_DRIVER_ACCEL: f64 = 9.0;
}

/// Auto-align (right bumper): straight to the target pose (Drivetrain::DriveToPose).
pub mod align {
    pub const TRANSLATION_KP: f64 = 6.0;
    pub const ROTATION_KP: f64 = 5.0;
    pub const MAX_SPEED: f64 = 3.0;
    pub const MAX_OMEGA: f64 = 4.0;
    /// Braking used to plan the stop at the target (m/s^2): well inside the anti-tip limit (6+
    /// m/s^2 even with the arm at L2-L3) and the carpet's grip.
    pub const BRAKE_ACCEL: f64 = 5.0;
    /// Off the target's lane (sideways more than this, or past it), go to a point this far
    /// straight out from the target first.
    pub const LANE_HALF_WIDTH: f64 = 0.12;
    pub const APPROACH_DISTANCE: f64 = 0.6;
    /// Until the arm reaches its goal, the align waits this far back from the target (m).
    pub const ARM_WAIT_DISTANCE: f64 = 0.45;
    /// Within this of the target with the arm set, the align commits to it (m).
    pub const COMMIT_DISTANCE: f64 = 0.05;
}

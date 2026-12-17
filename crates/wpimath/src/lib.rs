//! WPILib's math (frc::Translation2d, Pose2d, ChassisSpeeds, SwerveDriveKinematics,
//! SwerveDrivePoseEstimator, ...) in Rust, with the same semantics as WPILib 2026 so the robot code
//! behaves the same as the C++ it was ported from. Units are SI as plain f64 (metres, radians,
//! seconds), as the C++ code's `.value()` calls already assumed.

pub mod filter;
pub mod geometry;
pub mod geometry3d;
pub mod kinematics;
pub mod math_util;
pub mod pose_estimator;

pub use filter::{DebounceType, Debouncer, SlewRateLimiter};
pub use geometry::{Pose2d, Rotation2d, Transform2d, Translation2d, Twist2d};
pub use geometry3d::{Pose3d, Quaternion, Rotation3d, Transform3d, Translation3d};
pub use kinematics::{
    ChassisSpeeds, SwerveDriveKinematics, SwerveModulePosition, SwerveModuleState,
};
pub use math_util::{angle_modulus, apply_deadband, input_modulus};
pub use pose_estimator::{SwerveDriveOdometry, SwerveDrivePoseEstimator};

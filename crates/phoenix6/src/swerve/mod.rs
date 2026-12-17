//! `ctre::phoenix6::swerve`: swerve requests, module and drivetrain constants, and the
//! `SwerveDrivetrain` handle.
//!
//! In simulation Phoenix's odometry thread and module math do not run (they follow the wall
//! clock): the drivetrain stores the request it was given and its state is written by the
//! simulator ([`SwerveDrivetrain::sim_set_state`], [`crate::sim::set_swerve_drive_state`]).
//! On the roboRIO the drivetrain is CTRE's, through the shim.

mod constants;
mod drivetrain;
mod phoenix_pid_controller;
pub mod requests;

pub use constants::{
    SwerveDrivetrainConstants, SwerveModuleConstants, SwerveModuleConstantsFactory,
};
pub use drivetrain::{
    OdometryThread, SwerveDriveState, SwerveDrivetrain, SwerveModule, SwerveSimEvent,
};
pub use phoenix_pid_controller::PhoenixPIDController;
pub use requests::SwerveRequest;

/// All possible control requests for the module steer motor (`swerve::impl::SteerRequestType`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SteerRequestType {
    /// Control the drive motor using a Motion Magic® Expo request. The control output type is
    /// determined by SwerveModuleConstants#SteerMotorClosedLoopOutput
    MotionMagicExpo = 0,
    /// Control the drive motor using an unprofiled position request. The control output type is
    /// determined by SwerveModuleConstants#SteerMotorClosedLoopOutput
    #[default]
    Position = 1,
}

/// All possible control requests for the module drive motor (`swerve::impl::DriveRequestType`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum DriveRequestType {
    /// Control the drive motor using an open-loop voltage request.
    #[default]
    OpenLoopVoltage = 0,
    /// Control the drive motor using a velocity closed-loop request. The control output type is
    /// determined by SwerveModuleConstants#DriveMotorClosedLoopOutput
    Velocity = 1,
}

/// Supported closed-loop output types.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ClosedLoopOutputType {
    #[default]
    Voltage = 0,
    /// Requires Pro
    TorqueCurrentFOC = 1,
}

/// Supported motor arrangements for the drive motors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum DriveMotorArrangement {
    /// Talon FX integrated brushless motor.
    #[default]
    TalonFXIntegrated = 0,
    /// Third party NEO brushless motor connected to a Talon FXS over JST.
    TalonFXSNEOJST = 1,
    /// Third party VORTEX brushless motor connected to a Talon FXS over JST.
    TalonFXSVORTEXJST = 2,
}

/// Supported motor arrangements for the steer motors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SteerMotorArrangement {
    /// Talon FX integrated brushless motor.
    #[default]
    TalonFXIntegrated = 0,
    /// CTR Electronics Minion® brushless motor connected to a Talon FXS over JST.
    TalonFXSMinionJST = 1,
    /// Third party NEO brushless motor connected to a Talon FXS over JST.
    TalonFXSNEOJST = 2,
    /// Third party VORTEX brushless motor connected to a Talon FXS over JST.
    TalonFXSVORTEXJST = 3,
    /// Third party NEO550 brushless motor connected to a Talon FXS over JST.
    TalonFXSNEO550JST = 4,
    /// Brushed motor connected to a Talon FXS on terminals A and B.
    TalonFXSBrushedAB = 5,
    /// Brushed motor connected to a Talon FXS on terminals A and C.
    TalonFXSBrushedAC = 6,
    /// Brushed motor connected to a Talon FXS on terminals B and C.
    TalonFXSBrushedBC = 7,
}

/// Supported feedback sensors for the steer motors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SteerFeedbackType {
    /// Requires Pro; Use signals#FeedbackSensorSourceValue#FusedCANcoder
    #[default]
    FusedCANcoder = 0,
    /// Requires Pro; Use signals#FeedbackSensorSourceValue#SyncCANcoder
    SyncCANcoder = 1,
    /// Use signals#FeedbackSensorSourceValue#RemoteCANcoder
    RemoteCANcoder = 2,
    /// Requires Pro; Use signals#FeedbackSensorSourceValue#FusedCANdiPWM1
    FusedCANdiPWM1 = 3,
    /// Requires Pro; Use signals#FeedbackSensorSourceValue#FusedCANdiPWM2
    FusedCANdiPWM2 = 4,
    /// Requires Pro; Use signals#FeedbackSensorSourceValue#SyncCANdiPWM1
    SyncCANdiPWM1 = 5,
    /// Requires Pro; Use signals#FeedbackSensorSourceValue#SyncCANdiPWM2
    SyncCANdiPWM2 = 6,
    /// Use signals#FeedbackSensorSourceValue#RemoteCANdiPWM1
    RemoteCANdiPWM1 = 7,
    /// Use signals#FeedbackSensorSourceValue#RemoteCANdiPWM2
    RemoteCANdiPWM2 = 8,
    /// Use signals#ExternalFeedbackSensorSourceValue#PulseWidth
    TalonFXSPulseWidth = 9,
}

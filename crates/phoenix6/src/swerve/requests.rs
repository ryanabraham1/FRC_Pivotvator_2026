//! `ctre::phoenix6::swerve::requests`: the swerve drive requests, with Phoenix's defaults.
//!
//! Each request is plain data with `with_*` builders. [`SwerveRequest`] holds any of them (the
//! C++ `SwerveRequest` base class). Units are SI: m/s, rad/s, volts, newtons.
//! The module math each request performs (C++ `Apply`) runs inside Phoenix on the robot and in
//! the simulator's swerve request emulator.

use wpimath::{ChassisSpeeds, Rotation2d, Translation2d};

use super::phoenix_pid_controller::PhoenixPIDController;
use super::{DriveRequestType, SteerRequestType};

/// In field-centric control, the direction of "forward" is sometimes different depending on
/// perspective. This addresses which forward to use.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ForwardPerspectiveValue {
    /// "Forward" (positive X) is determined from the operator's perspective. This is important
    /// for most teleop driven field-centric requests, where positive X means to drive away from
    /// the operator.
    ///
    /// Important: Users must specify the OperatorPerspective in the SwerveDrivetrain object
    #[default]
    OperatorPerspective = 0,
    /// "Forward" (positive X) is always from the perspective of the blue alliance (i.e. towards
    /// the red alliance). This is important in situations such as path following where positive
    /// X is always from the blue alliance perspective, regardless of where the operator is
    /// physically located.
    BlueAlliance = 1,
}

/// In field-centric control, the direction of "forward" for the target direction sometimes
/// differs from "forward" for translation. This addresses which forward to use.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TargetDirectionPerspectiveValue {
    /// Match the ForwardPerspective parameter for heading control.
    #[default]
    UseForwardPerspective = 0,
    /// "Forward" (0 deg) is always from the perspective of the blue alliance (i.e. towards the
    /// red alliance). This can be used to allow for the robot rotation to track vision targets
    /// while using operator-perspective joystick control for translation.
    BlueAlliance = 1,
}

macro_rules! builders {
    ($ty:ident { $($with:ident => $field:ident : $t:ty),* $(,)? }) => {
        impl $ty {
            $(
                #[doc = concat!("Modifies the `", stringify!($field), "` parameter and returns itself.")]
                pub fn $with(mut self, value: $t) -> Self {
                    self.$field = value;
                    self
                }
            )*
        }
    };
}

/// Does nothing to the swerve module state. This is the default state of a newly created swerve
/// drive mechanism.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Idle;

impl Idle {
    /// The request.
    pub const fn new() -> Self {
        Self
    }
}

/// Sets the swerve drive module states to point inward on the robot in an "X" fashion, creating
/// a natural brake which will oppose any motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwerveDriveBrake {
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
}

impl SwerveDriveBrake {
    /// The request with Phoenix's defaults.
    pub const fn new() -> Self {
        Self {
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
        }
    }
}

impl Default for SwerveDriveBrake {
    fn default() -> Self {
        Self::new()
    }
}

/// Drives the swerve drivetrain in a field-centric manner.
///
/// When users use this request, they specify the direction the robot should travel oriented
/// against the field, and the rate at which their robot should rotate about the center of the
/// robot.
///
/// An example scenario is that the robot is oriented to the east, the VelocityX is +5 m/s,
/// VelocityY is 0 m/s, and RotationRate is 0.5 rad/s. In this scenario, the robot would drive
/// northward at 5 m/s and turn counterclockwise at 0.5 rad/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldCentric {
    /// The velocity in the X direction (m/s). X is defined as forward according to WPILib
    /// convention, so this determines how fast to travel forward.
    pub velocity_x: f64,
    /// The velocity in the Y direction (m/s). Y is defined as to the left according to WPILib
    /// convention, so this determines how fast to travel to the left.
    pub velocity_y: f64,
    /// The angular rate to rotate at (rad/s). Angular rate is defined as counterclockwise
    /// positive, so this determines how fast to turn counterclockwise.
    pub rotational_rate: f64,
    /// The allowable deadband of the request (m/s).
    pub deadband: f64,
    /// The rotational deadband of the request (rad/s).
    pub rotational_deadband: f64,
    /// The center of rotation the robot should rotate around. This is (0,0) by default, which
    /// will rotate around the center of the robot.
    pub center_of_rotation: Translation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
    /// Whether to desaturate wheel speeds before applying.
    pub desaturate_wheel_speeds: bool,
    /// The perspective to use when determining which direction is forward.
    pub forward_perspective: ForwardPerspectiveValue,
}

impl FieldCentric {
    /// The request with Phoenix's defaults.
    pub const fn new() -> Self {
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            rotational_rate: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            center_of_rotation: Translation2d::new(0.0, 0.0),
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspectiveValue::OperatorPerspective,
        }
    }
}

impl Default for FieldCentric {
    fn default() -> Self {
        Self::new()
    }
}

/// Drives the swerve drivetrain in a robot-centric manner.
///
/// When users use this request, they specify the direction the robot should travel oriented
/// against the robot itself, and the rate at which their robot should rotate about the center
/// of the robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotCentric {
    /// The velocity in the X direction (m/s). X is defined as forward according to WPILib
    /// convention, so this determines how fast to travel forward.
    pub velocity_x: f64,
    /// The velocity in the Y direction (m/s). Y is defined as to the left according to WPILib
    /// convention, so this determines how fast to travel to the left.
    pub velocity_y: f64,
    /// The angular rate to rotate at (rad/s), counterclockwise positive.
    pub rotational_rate: f64,
    /// The allowable deadband of the request (m/s).
    pub deadband: f64,
    /// The rotational deadband of the request (rad/s).
    pub rotational_deadband: f64,
    /// The center of rotation the robot should rotate around.
    pub center_of_rotation: Translation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
    /// Whether to desaturate wheel speeds before applying.
    pub desaturate_wheel_speeds: bool,
}

impl RobotCentric {
    /// The request with Phoenix's defaults.
    pub const fn new() -> Self {
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            rotational_rate: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            center_of_rotation: Translation2d::new(0.0, 0.0),
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
        }
    }
}

impl Default for RobotCentric {
    fn default() -> Self {
        Self::new()
    }
}

/// Sets the swerve drive modules to point to a specified direction.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct PointWheelsAt {
    /// The direction to point the modules toward. This direction is still optimized to what the
    /// module was previously at.
    pub module_direction: Rotation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
}

impl PointWheelsAt {
    /// The request with Phoenix's defaults.
    pub fn new() -> Self {
        Self::default()
    }
}

/// Accepts a generic robot-centric ChassisSpeeds to apply to the drivetrain. This also supports
/// wheel force feedforwards (newtons, one per module, robot-relative).
#[derive(Clone, Debug, PartialEq)]
pub struct ApplyRobotSpeeds {
    /// The robot-centric chassis speeds to apply to the drivetrain.
    pub speeds: ChassisSpeeds,
    /// Robot-centric wheel force feedforwards to apply in the X direction (N, one per module in
    /// the drivetrain's module order). X is defined as forward according to WPILib convention.
    /// Leave empty for none.
    pub wheel_force_feedforwards_x: Vec<f64>,
    /// Robot-centric wheel force feedforwards to apply in the Y direction (N). Y is defined as
    /// to the left according to WPILib convention.
    pub wheel_force_feedforwards_y: Vec<f64>,
    /// The center of rotation to rotate around.
    pub center_of_rotation: Translation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
    /// Whether to desaturate wheel speeds before applying.
    pub desaturate_wheel_speeds: bool,
}

impl ApplyRobotSpeeds {
    /// The request with Phoenix's defaults.
    pub fn new() -> Self {
        Self {
            speeds: ChassisSpeeds::default(),
            wheel_force_feedforwards_x: Vec::new(),
            wheel_force_feedforwards_y: Vec::new(),
            center_of_rotation: Translation2d::default(),
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
        }
    }
}

impl Default for ApplyRobotSpeeds {
    fn default() -> Self {
        Self::new()
    }
}

/// Accepts a generic field-centric ChassisSpeeds to apply to the drivetrain. This also supports
/// wheel force feedforwards (newtons, one per module, field-relative).
#[derive(Clone, Debug, PartialEq)]
pub struct ApplyFieldSpeeds {
    /// The field-centric chassis speeds to apply to the drivetrain.
    pub speeds: ChassisSpeeds,
    /// Field-centric wheel force feedforwards to apply in the X direction (N, one per module in
    /// the drivetrain's module order). X is defined as forward according to WPILib convention.
    /// Leave empty for none.
    pub wheel_force_feedforwards_x: Vec<f64>,
    /// Field-centric wheel force feedforwards to apply in the Y direction (N).
    pub wheel_force_feedforwards_y: Vec<f64>,
    /// The center of rotation to rotate around.
    pub center_of_rotation: Translation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
    /// Whether to desaturate wheel speeds before applying.
    pub desaturate_wheel_speeds: bool,
    /// The perspective to use when determining which direction is forward.
    pub forward_perspective: ForwardPerspectiveValue,
}

impl ApplyFieldSpeeds {
    /// The request with Phoenix's defaults (forward perspective: BlueAlliance).
    pub fn new() -> Self {
        Self {
            speeds: ChassisSpeeds::default(),
            wheel_force_feedforwards_x: Vec::new(),
            wheel_force_feedforwards_y: Vec::new(),
            center_of_rotation: Translation2d::default(),
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspectiveValue::BlueAlliance,
        }
    }
}

impl Default for ApplyFieldSpeeds {
    fn default() -> Self {
        Self::new()
    }
}

/// Drives the swerve drivetrain in a field-centric manner, maintaining a specified heading
/// angle to ensure the robot is facing the desired direction.
///
/// This control request is especially useful for autonomous control, where the robot should be
/// facing a changing direction throughout the motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldCentricFacingAngle {
    /// The velocity in the X direction (m/s).
    pub velocity_x: f64,
    /// The velocity in the Y direction (m/s).
    pub velocity_y: f64,
    /// The desired direction to face. 0 Degrees is defined as in the direction of the X axis.
    /// As a result, a TargetDirection of 90 degrees will point along the Y axis, or to the left.
    pub target_direction: Rotation2d,
    /// The rotational rate feedforward to add to the output of the heading controller, in
    /// radians per second. When using a motion profile for the target direction, this can be
    /// set to the current velocity reference of the profile.
    pub target_rate_feedforward: f64,
    /// The allowable deadband of the request (m/s).
    pub deadband: f64,
    /// The rotational deadband of the request (rad/s).
    pub rotational_deadband: f64,
    /// The maximum absolute rotational rate to allow (rad/s). Setting this to 0 results in no
    /// cap to rotational rate.
    pub max_abs_rotational_rate: f64,
    /// The center of rotation the robot should rotate around.
    pub center_of_rotation: Translation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
    /// Whether to desaturate wheel speeds before applying.
    pub desaturate_wheel_speeds: bool,
    /// The perspective to use when determining which direction is forward.
    pub forward_perspective: ForwardPerspectiveValue,
    /// The perspective to use when determining which direction is forward for the
    /// target direction. This allows for the heading control to use a different perspective
    /// from the translation control.
    pub target_direction_perspective: TargetDirectionPerspectiveValue,
    /// The PID controller used to maintain the desired heading. Users can specify the PID gains
    /// to change how aggressively to maintain heading.
    ///
    /// This PID controller operates on heading radians and outputs a target rotational rate in
    /// radians per second. Note that continuous input should be enabled on the range [-pi, pi].
    pub heading_controller: PhoenixPIDController,
}

impl FieldCentricFacingAngle {
    /// The request with Phoenix's defaults (heading controller {0, 0, 0}, continuous on
    /// [-pi, pi]).
    pub fn new() -> Self {
        let mut heading_controller = PhoenixPIDController::new(0.0, 0.0, 0.0);
        heading_controller.enable_continuous_input(-std::f64::consts::PI, std::f64::consts::PI);
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            target_direction: Rotation2d::default(),
            target_rate_feedforward: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            max_abs_rotational_rate: 0.0,
            center_of_rotation: Translation2d::default(),
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspectiveValue::OperatorPerspective,
            target_direction_perspective: TargetDirectionPerspectiveValue::UseForwardPerspective,
            heading_controller,
        }
    }

    /// Modifies the PID gains of the HeadingController parameter and returns itself.
    pub fn with_heading_pid(mut self, kp: f64, ki: f64, kd: f64) -> Self {
        self.heading_controller.set_pid(kp, ki, kd);
        self
    }
}

impl Default for FieldCentricFacingAngle {
    fn default() -> Self {
        Self::new()
    }
}

/// Drives the swerve drivetrain in a robot-centric manner, maintaining a specified heading
/// angle to ensure the robot is facing the desired direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotCentricFacingAngle {
    /// The velocity in the X direction (m/s).
    pub velocity_x: f64,
    /// The velocity in the Y direction (m/s).
    pub velocity_y: f64,
    /// The desired direction to face (field-relative, as Phoenix).
    pub target_direction: Rotation2d,
    /// The rotational rate feedforward to add to the heading controller output (rad/s).
    pub target_rate_feedforward: f64,
    /// The allowable deadband of the request (m/s).
    pub deadband: f64,
    /// The rotational deadband of the request (rad/s).
    pub rotational_deadband: f64,
    /// The maximum absolute rotational rate to allow (rad/s); 0 for no cap.
    pub max_abs_rotational_rate: f64,
    /// The center of rotation the robot should rotate around.
    pub center_of_rotation: Translation2d,
    /// The type of control request to use for the drive motor.
    pub drive_request_type: DriveRequestType,
    /// The type of control request to use for the steer motor.
    pub steer_request_type: SteerRequestType,
    /// Whether to desaturate wheel speeds before applying.
    pub desaturate_wheel_speeds: bool,
    /// The perspective to use when determining which direction is forward for the target
    /// direction.
    pub forward_perspective: ForwardPerspectiveValue,
    /// The PID controller used to maintain the desired heading.
    pub heading_controller: PhoenixPIDController,
}

impl RobotCentricFacingAngle {
    /// The request with Phoenix's defaults.
    pub fn new() -> Self {
        let mut heading_controller = PhoenixPIDController::new(0.0, 0.0, 0.0);
        heading_controller.enable_continuous_input(-std::f64::consts::PI, std::f64::consts::PI);
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            target_direction: Rotation2d::default(),
            target_rate_feedforward: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            max_abs_rotational_rate: 0.0,
            center_of_rotation: Translation2d::default(),
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspectiveValue::OperatorPerspective,
            heading_controller,
        }
    }

    /// Modifies the PID gains of the HeadingController parameter and returns itself.
    pub fn with_heading_pid(mut self, kp: f64, ki: f64, kd: f64) -> Self {
        self.heading_controller.set_pid(kp, ki, kd);
        self
    }
}

impl Default for RobotCentricFacingAngle {
    fn default() -> Self {
        Self::new()
    }
}

/// SysId-specific SwerveRequest to characterize the translational characteristics of a swerve
/// drivetrain.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct SysIdSwerveTranslation {
    /// Voltage to apply to drive wheels.
    pub volts_to_apply: f64,
}

impl SysIdSwerveTranslation {
    /// Update the voltage to apply to the drive wheels.
    pub fn with_volts(mut self, volts: f64) -> Self {
        self.volts_to_apply = volts;
        self
    }
}

/// SysId-specific SwerveRequest to characterize the rotational characteristics of a swerve
/// drivetrain. This is useful to characterize the heading controller for FieldCentricFacingAngle.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct SysIdSwerveRotation {
    /// The angular rate to rotate at, in radians per second.
    pub rotational_rate: f64,
}

impl SysIdSwerveRotation {
    /// Update the angular rate to rotate at, in radians per second.
    pub fn with_rotational_rate(mut self, rotational_rate: f64) -> Self {
        self.rotational_rate = rotational_rate;
        self
    }
}

/// SysId-specific SwerveRequest to characterize the steer module characteristics of a swerve
/// drivetrain.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct SysIdSwerveSteerGains {
    /// Voltage to apply to the steer motors.
    pub volts_to_apply: f64,
}

impl SysIdSwerveSteerGains {
    /// Update the voltage to apply to the steer motors.
    pub fn with_volts(mut self, volts: f64) -> Self {
        self.volts_to_apply = volts;
        self
    }
}

builders!(SwerveDriveBrake {
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
});
builders!(FieldCentric {
    with_velocity_x => velocity_x: f64,
    with_velocity_y => velocity_y: f64,
    with_rotational_rate => rotational_rate: f64,
    with_deadband => deadband: f64,
    with_rotational_deadband => rotational_deadband: f64,
    with_center_of_rotation => center_of_rotation: Translation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
    with_desaturate_wheel_speeds => desaturate_wheel_speeds: bool,
    with_forward_perspective => forward_perspective: ForwardPerspectiveValue,
});
builders!(RobotCentric {
    with_velocity_x => velocity_x: f64,
    with_velocity_y => velocity_y: f64,
    with_rotational_rate => rotational_rate: f64,
    with_deadband => deadband: f64,
    with_rotational_deadband => rotational_deadband: f64,
    with_center_of_rotation => center_of_rotation: Translation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
    with_desaturate_wheel_speeds => desaturate_wheel_speeds: bool,
});
builders!(PointWheelsAt {
    with_module_direction => module_direction: Rotation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
});
builders!(ApplyRobotSpeeds {
    with_speeds => speeds: ChassisSpeeds,
    with_wheel_force_feedforwards_x => wheel_force_feedforwards_x: Vec<f64>,
    with_wheel_force_feedforwards_y => wheel_force_feedforwards_y: Vec<f64>,
    with_center_of_rotation => center_of_rotation: Translation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
    with_desaturate_wheel_speeds => desaturate_wheel_speeds: bool,
});
builders!(ApplyFieldSpeeds {
    with_speeds => speeds: ChassisSpeeds,
    with_wheel_force_feedforwards_x => wheel_force_feedforwards_x: Vec<f64>,
    with_wheel_force_feedforwards_y => wheel_force_feedforwards_y: Vec<f64>,
    with_center_of_rotation => center_of_rotation: Translation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
    with_desaturate_wheel_speeds => desaturate_wheel_speeds: bool,
    with_forward_perspective => forward_perspective: ForwardPerspectiveValue,
});
builders!(FieldCentricFacingAngle {
    with_velocity_x => velocity_x: f64,
    with_velocity_y => velocity_y: f64,
    with_target_direction => target_direction: Rotation2d,
    with_target_rate_feedforward => target_rate_feedforward: f64,
    with_deadband => deadband: f64,
    with_rotational_deadband => rotational_deadband: f64,
    with_max_abs_rotational_rate => max_abs_rotational_rate: f64,
    with_center_of_rotation => center_of_rotation: Translation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
    with_desaturate_wheel_speeds => desaturate_wheel_speeds: bool,
    with_forward_perspective => forward_perspective: ForwardPerspectiveValue,
    with_target_direction_perspective => target_direction_perspective: TargetDirectionPerspectiveValue,
});
builders!(RobotCentricFacingAngle {
    with_velocity_x => velocity_x: f64,
    with_velocity_y => velocity_y: f64,
    with_target_direction => target_direction: Rotation2d,
    with_target_rate_feedforward => target_rate_feedforward: f64,
    with_deadband => deadband: f64,
    with_rotational_deadband => rotational_deadband: f64,
    with_max_abs_rotational_rate => max_abs_rotational_rate: f64,
    with_center_of_rotation => center_of_rotation: Translation2d,
    with_drive_request_type => drive_request_type: DriveRequestType,
    with_steer_request_type => steer_request_type: SteerRequestType,
    with_desaturate_wheel_speeds => desaturate_wheel_speeds: bool,
    with_forward_perspective => forward_perspective: ForwardPerspectiveValue,
});

/// Any swerve request (the C++ `SwerveRequest` base class).
#[derive(Clone, Debug, PartialEq)]
pub enum SwerveRequest {
    Idle(Idle),
    SwerveDriveBrake(SwerveDriveBrake),
    FieldCentric(FieldCentric),
    RobotCentric(RobotCentric),
    PointWheelsAt(PointWheelsAt),
    ApplyRobotSpeeds(ApplyRobotSpeeds),
    ApplyFieldSpeeds(ApplyFieldSpeeds),
    FieldCentricFacingAngle(FieldCentricFacingAngle),
    RobotCentricFacingAngle(RobotCentricFacingAngle),
    SysIdSwerveTranslation(SysIdSwerveTranslation),
    SysIdSwerveRotation(SysIdSwerveRotation),
    SysIdSwerveSteerGains(SysIdSwerveSteerGains),
}

impl Default for SwerveRequest {
    fn default() -> Self {
        Self::Idle(Idle)
    }
}

impl SwerveRequest {
    /// The request's C++ class name.
    pub fn get_name(&self) -> &'static str {
        match self {
            Self::Idle(_) => "Idle",
            Self::SwerveDriveBrake(_) => "SwerveDriveBrake",
            Self::FieldCentric(_) => "FieldCentric",
            Self::RobotCentric(_) => "RobotCentric",
            Self::PointWheelsAt(_) => "PointWheelsAt",
            Self::ApplyRobotSpeeds(_) => "ApplyRobotSpeeds",
            Self::ApplyFieldSpeeds(_) => "ApplyFieldSpeeds",
            Self::FieldCentricFacingAngle(_) => "FieldCentricFacingAngle",
            Self::RobotCentricFacingAngle(_) => "RobotCentricFacingAngle",
            Self::SysIdSwerveTranslation(_) => "SysIdSwerveTranslation",
            Self::SysIdSwerveRotation(_) => "SysIdSwerveRotation",
            Self::SysIdSwerveSteerGains(_) => "SysIdSwerveSteerGains",
        }
    }
}

macro_rules! from_request {
    ($($ty:ident),*) => {
        $(
            impl From<$ty> for SwerveRequest {
                fn from(r: $ty) -> Self {
                    Self::$ty(r)
                }
            }
            impl From<&$ty> for SwerveRequest {
                fn from(r: &$ty) -> Self {
                    Self::$ty(r.clone())
                }
            }
        )*
    };
}

from_request!(
    Idle,
    SwerveDriveBrake,
    FieldCentric,
    RobotCentric,
    PointWheelsAt,
    ApplyRobotSpeeds,
    ApplyFieldSpeeds,
    FieldCentricFacingAngle,
    RobotCentricFacingAngle,
    SysIdSwerveTranslation,
    SysIdSwerveRotation,
    SysIdSwerveSteerGains
);

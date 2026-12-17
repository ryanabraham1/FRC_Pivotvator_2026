//! `ctre::phoenix6::swerve::SwerveModuleConstants`, `SwerveModuleConstantsFactory` and
//! `SwerveDrivetrainConstants`. The C++ templates are instantiated for TalonFX drive and steer
//! motors and a CANcoder (the only arrangement this robot uses).
//!
//! Units: metres, rotations (encoder offset), amps, m/s, kg m², volts.

use super::{
    ClosedLoopOutputType, DriveMotorArrangement, SteerFeedbackType, SteerMotorArrangement,
};
use crate::configs::{
    CANcoderConfiguration, Pigeon2Configuration, Slot0Configs, TalonFXConfiguration,
};

/// All constants for a swerve module.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwerveModuleConstants {
    /// CAN ID of the steer motor.
    pub steer_motor_id: i32,
    /// CAN ID of the drive motor.
    pub drive_motor_id: i32,
    /// CAN ID of the absolute encoder used for azimuth.
    pub encoder_id: i32,
    /// Offset of the azimuth encoder (rotations).
    pub encoder_offset: f64,
    /// The location of this module's wheels relative to the physical center of the robot in meters
    /// along the X axis of the robot.
    pub location_x: f64,
    /// The location of this module's wheels relative to the physical center of the robot in meters
    /// along the Y axis of the robot.
    pub location_y: f64,
    /// True if the drive motor is inverted.
    pub drive_motor_inverted: bool,
    /// True if the steer motor is inverted from the azimuth. The azimuth should rotate
    /// counter-clockwise (as seen from the top of the robot) for a positive motor output.
    pub steer_motor_inverted: bool,
    /// True if the azimuth encoder is inverted from the azimuth. The encoder should report a
    /// positive velocity when the azimuth rotates counter-clockwise (as seen from the top of the
    /// robot).
    pub encoder_inverted: bool,
    /// Gear ratio between the drive motor and the wheel.
    pub drive_motor_gear_ratio: f64,
    /// Gear ratio between the steer motor and the azimuth encoder. For example, the SDS Mk4 has a
    /// steering ratio of 12.8.
    pub steer_motor_gear_ratio: f64,
    /// Coupled gear ratio between the azimuth encoder and the drive motor.
    ///
    /// For a typical swerve module, the azimuth turn motor also drives the wheel a nontrivial
    /// amount, which affects the accuracy of odometry and control. This ratio represents the number
    /// of rotations of the drive motor caused by a rotation of the azimuth.
    pub coupling_gear_ratio: f64,
    /// Radius of the driving wheel in meters.
    pub wheel_radius: f64,
    /// The steer motor closed-loop gains.
    ///
    /// The steer motor uses the control output type specified by SteerMotorClosedLoopOutput and any
    /// SwerveModule::SteerRequestType. These gains operate on azimuth rotations (after the gear
    /// ratio).
    pub steer_motor_gains: Slot0Configs,
    /// The drive motor closed-loop gains.
    ///
    /// When using closed-loop control, the drive motor uses the control output type specified by
    /// DriveMotorClosedLoopOutput and any closed-loop SwerveModule::DriveRequestType. These gains
    /// operate on motor rotor rotations (before the gear ratio).
    pub drive_motor_gains: Slot0Configs,
    /// The closed-loop output type to use for the steer motors.
    pub steer_motor_closed_loop_output: ClosedLoopOutputType,
    /// The closed-loop output type to use for the drive motors.
    pub drive_motor_closed_loop_output: ClosedLoopOutputType,
    /// The maximum amount of stator current the drive motors can apply without slippage (A).
    pub slip_current: f64,
    /// When using open-loop drive control, this specifies the measured speed at which the robot
    /// travels when driven with 12 volts (m/s). This is used to approximate the output for a
    /// desired velocity; it cannot be used to change the desired max speed of the robot. If using
    /// closed loop control, this value is ignored.
    pub speed_at12_volts: f64,
    /// Choose the motor used for the drive motor.
    ///
    /// If using a Talon FX, this should be set to TalonFX_Integrated. If using a Talon FXS, this
    /// should be set to the motor attached to the Talon FXS.
    pub drive_motor_type: DriveMotorArrangement,
    /// Choose the motor used for the steer motor.
    ///
    /// If using a Talon FX, this should be set to TalonFX_Integrated. If using a Talon FXS, this
    /// should be set to the motor attached to the Talon FXS.
    pub steer_motor_type: SteerMotorArrangement,
    /// Choose how the feedback sensors should be configured.
    ///
    /// If the robot does not support Pro, then this should be set to RemoteCANcoder. Otherwise,
    /// users have the option to use either FusedCANcoder or SyncCANcoder depending on if there is a
    /// risk that the CANcoder can fail in a way to provide "good" data.
    ///
    /// If this is set to FusedCANcoder or SyncCANcoder when the steer motor is not Pro-licensed,
    /// the device will automatically fall back to RemoteCANcoder and report a
    /// UsingProFeatureOnUnlicensedDevice status code.
    pub feedback_source: SteerFeedbackType,
    /// The initial configs used to configure the drive motor of the swerve module. The default
    /// value is the factory-default.
    ///
    /// Users may change the initial configuration as they need. Any config that's not referenced in
    /// the SwerveModuleConstants class is available to be changed.
    ///
    /// The list of configs that will be overwritten is as follows: MotorOutputConfigs::NeutralMode
    /// (Brake mode, overwritten with SwerveDrivetrain::ConfigNeutralMode),
    /// MotorOutputConfigs::Inverted (SwerveModuleConstants::DriveMotorInverted), Slot0Configs
    /// (SwerveModuleConstants::DriveMotorGains), CurrentLimitsConfigs::StatorCurrentLimit /
    /// TorqueCurrentConfigs::PeakForwardTorqueCurrent /
    /// TorqueCurrentConfigs::PeakReverseTorqueCurrent (SwerveModuleConstants::SlipCurrent),
    /// CurrentLimitsConfigs::StatorCurrentLimitEnable (Enabled),
    /// FeedbackConfigs::RotorToSensorRatio / FeedbackConfigs::SensorToMechanismRatio (1.0).
    pub drive_motor_initial_configs: TalonFXConfiguration,
    /// The initial configs used to configure the steer motor of the swerve module. The default
    /// value is the factory-default.
    ///
    /// Users may change the initial configuration as they need. Any config that's not referenced in
    /// the SwerveModuleConstants class is available to be changed.
    ///
    /// The list of configs that will be overwritten is as follows: MotorOutputConfigs::NeutralMode
    /// (Brake mode), MotorOutputConfigs::Inverted (SwerveModuleConstants::SteerMotorInverted),
    /// Slot0Configs (SwerveModuleConstants::SteerMotorGains),
    /// FeedbackConfigs::FeedbackRemoteSensorID (SwerveModuleConstants::EncoderId),
    /// FeedbackConfigs::FeedbackSensorSource (SwerveModuleConstants::FeedbackSource),
    /// FeedbackConfigs::RotorToSensorRatio (SwerveModuleConstants::SteerMotorGearRatio),
    /// FeedbackConfigs::SensorToMechanismRatio (1.0), MotionMagicConfigs::MotionMagicExpo_kV /
    /// MotionMagicExpo_kA (calculated from gear ratios), ClosedLoopGeneralConfigs::ContinuousWrap
    /// (true).
    pub steer_motor_initial_configs: TalonFXConfiguration,
    /// The initial configs used to configure the azimuth encoder of the swerve module. The default
    /// value is the factory-default.
    ///
    /// Users may change the initial configuration as they need. Any config that's not referenced in
    /// the SwerveModuleConstants class is available to be changed.
    ///
    /// For CANcoder, the list of configs that will be overwritten is as follows:
    /// MagnetSensorConfigs::MagnetOffset (SwerveModuleConstants::EncoderOffset),
    /// MagnetSensorConfigs::SensorDirection (SwerveModuleConstants::EncoderInverted).
    pub encoder_initial_configs: CANcoderConfiguration,
    /// Simulated azimuthal inertia (kg m²).
    pub steer_inertia: f64,
    /// Simulated drive inertia (kg m²).
    pub drive_inertia: f64,
    /// Simulated steer voltage required to overcome friction (V).
    pub steer_friction_voltage: f64,
    /// Simulated drive voltage required to overcome friction (V).
    pub drive_friction_voltage: f64,
}

impl SwerveModuleConstants {
    /// Every field at Phoenix's default.
    pub const fn new() -> Self {
        Self {
            steer_motor_id: 0,
            drive_motor_id: 0,
            encoder_id: 0,
            encoder_offset: 0.0,
            location_x: 0.0,
            location_y: 0.0,
            drive_motor_inverted: false,
            steer_motor_inverted: false,
            encoder_inverted: false,
            drive_motor_gear_ratio: 0.0,
            steer_motor_gear_ratio: 0.0,
            coupling_gear_ratio: 0.0,
            wheel_radius: 0.0,
            steer_motor_gains: Slot0Configs::new(),
            drive_motor_gains: Slot0Configs::new(),
            steer_motor_closed_loop_output: ClosedLoopOutputType::Voltage,
            drive_motor_closed_loop_output: ClosedLoopOutputType::Voltage,
            slip_current: 120.0,
            speed_at12_volts: 0.0,
            drive_motor_type: DriveMotorArrangement::TalonFXIntegrated,
            steer_motor_type: SteerMotorArrangement::TalonFXIntegrated,
            feedback_source: SteerFeedbackType::FusedCANcoder,
            drive_motor_initial_configs: TalonFXConfiguration::new(),
            steer_motor_initial_configs: TalonFXConfiguration::new(),
            encoder_initial_configs: CANcoderConfiguration::new(),
            steer_inertia: 0.01,
            drive_inertia: 0.035,
            steer_friction_voltage: 0.2,
            drive_friction_voltage: 0.2,
        }
    }

    /// Modifies the `steer_motor_id` parameter and returns itself.
    pub const fn with_steer_motor_id(mut self, new_steer_motor_id: i32) -> Self {
        self.steer_motor_id = new_steer_motor_id;
        self
    }

    /// Modifies the `drive_motor_id` parameter and returns itself.
    pub const fn with_drive_motor_id(mut self, new_drive_motor_id: i32) -> Self {
        self.drive_motor_id = new_drive_motor_id;
        self
    }

    /// Modifies the `encoder_id` parameter and returns itself.
    pub const fn with_encoder_id(mut self, new_encoder_id: i32) -> Self {
        self.encoder_id = new_encoder_id;
        self
    }

    /// Modifies the `encoder_offset` parameter and returns itself.
    pub const fn with_encoder_offset(mut self, new_encoder_offset: f64) -> Self {
        self.encoder_offset = new_encoder_offset;
        self
    }

    /// Modifies the `location_x` parameter and returns itself.
    pub const fn with_location_x(mut self, new_location_x: f64) -> Self {
        self.location_x = new_location_x;
        self
    }

    /// Modifies the `location_y` parameter and returns itself.
    pub const fn with_location_y(mut self, new_location_y: f64) -> Self {
        self.location_y = new_location_y;
        self
    }

    /// Modifies the `drive_motor_inverted` parameter and returns itself.
    pub const fn with_drive_motor_inverted(mut self, new_drive_motor_inverted: bool) -> Self {
        self.drive_motor_inverted = new_drive_motor_inverted;
        self
    }

    /// Modifies the `steer_motor_inverted` parameter and returns itself.
    pub const fn with_steer_motor_inverted(mut self, new_steer_motor_inverted: bool) -> Self {
        self.steer_motor_inverted = new_steer_motor_inverted;
        self
    }

    /// Modifies the `encoder_inverted` parameter and returns itself.
    pub const fn with_encoder_inverted(mut self, new_encoder_inverted: bool) -> Self {
        self.encoder_inverted = new_encoder_inverted;
        self
    }

    /// Modifies the `drive_motor_gear_ratio` parameter and returns itself.
    pub const fn with_drive_motor_gear_ratio(mut self, new_drive_motor_gear_ratio: f64) -> Self {
        self.drive_motor_gear_ratio = new_drive_motor_gear_ratio;
        self
    }

    /// Modifies the `steer_motor_gear_ratio` parameter and returns itself.
    pub const fn with_steer_motor_gear_ratio(mut self, new_steer_motor_gear_ratio: f64) -> Self {
        self.steer_motor_gear_ratio = new_steer_motor_gear_ratio;
        self
    }

    /// Modifies the `coupling_gear_ratio` parameter and returns itself.
    pub const fn with_coupling_gear_ratio(mut self, new_coupling_gear_ratio: f64) -> Self {
        self.coupling_gear_ratio = new_coupling_gear_ratio;
        self
    }

    /// Modifies the `wheel_radius` parameter and returns itself.
    pub const fn with_wheel_radius(mut self, new_wheel_radius: f64) -> Self {
        self.wheel_radius = new_wheel_radius;
        self
    }

    /// Modifies the `steer_motor_gains` parameter and returns itself.
    pub const fn with_steer_motor_gains(mut self, new_steer_motor_gains: Slot0Configs) -> Self {
        self.steer_motor_gains = new_steer_motor_gains;
        self
    }

    /// Modifies the `drive_motor_gains` parameter and returns itself.
    pub const fn with_drive_motor_gains(mut self, new_drive_motor_gains: Slot0Configs) -> Self {
        self.drive_motor_gains = new_drive_motor_gains;
        self
    }

    /// Modifies the `steer_motor_closed_loop_output` parameter and returns itself.
    pub const fn with_steer_motor_closed_loop_output(
        mut self,
        new_steer_motor_closed_loop_output: ClosedLoopOutputType,
    ) -> Self {
        self.steer_motor_closed_loop_output = new_steer_motor_closed_loop_output;
        self
    }

    /// Modifies the `drive_motor_closed_loop_output` parameter and returns itself.
    pub const fn with_drive_motor_closed_loop_output(
        mut self,
        new_drive_motor_closed_loop_output: ClosedLoopOutputType,
    ) -> Self {
        self.drive_motor_closed_loop_output = new_drive_motor_closed_loop_output;
        self
    }

    /// Modifies the `slip_current` parameter and returns itself.
    pub const fn with_slip_current(mut self, new_slip_current: f64) -> Self {
        self.slip_current = new_slip_current;
        self
    }

    /// Modifies the `speed_at12_volts` parameter and returns itself.
    pub const fn with_speed_at12_volts(mut self, new_speed_at12_volts: f64) -> Self {
        self.speed_at12_volts = new_speed_at12_volts;
        self
    }

    /// Modifies the `drive_motor_type` parameter and returns itself.
    pub const fn with_drive_motor_type(
        mut self,
        new_drive_motor_type: DriveMotorArrangement,
    ) -> Self {
        self.drive_motor_type = new_drive_motor_type;
        self
    }

    /// Modifies the `steer_motor_type` parameter and returns itself.
    pub const fn with_steer_motor_type(
        mut self,
        new_steer_motor_type: SteerMotorArrangement,
    ) -> Self {
        self.steer_motor_type = new_steer_motor_type;
        self
    }

    /// Modifies the `feedback_source` parameter and returns itself.
    pub const fn with_feedback_source(mut self, new_feedback_source: SteerFeedbackType) -> Self {
        self.feedback_source = new_feedback_source;
        self
    }

    /// Modifies the `drive_motor_initial_configs` parameter and returns itself.
    pub const fn with_drive_motor_initial_configs(
        mut self,
        new_drive_motor_initial_configs: TalonFXConfiguration,
    ) -> Self {
        self.drive_motor_initial_configs = new_drive_motor_initial_configs;
        self
    }

    /// Modifies the `steer_motor_initial_configs` parameter and returns itself.
    pub const fn with_steer_motor_initial_configs(
        mut self,
        new_steer_motor_initial_configs: TalonFXConfiguration,
    ) -> Self {
        self.steer_motor_initial_configs = new_steer_motor_initial_configs;
        self
    }

    /// Modifies the `encoder_initial_configs` parameter and returns itself.
    pub const fn with_encoder_initial_configs(
        mut self,
        new_encoder_initial_configs: CANcoderConfiguration,
    ) -> Self {
        self.encoder_initial_configs = new_encoder_initial_configs;
        self
    }

    /// Modifies the `steer_inertia` parameter and returns itself.
    pub const fn with_steer_inertia(mut self, new_steer_inertia: f64) -> Self {
        self.steer_inertia = new_steer_inertia;
        self
    }

    /// Modifies the `drive_inertia` parameter and returns itself.
    pub const fn with_drive_inertia(mut self, new_drive_inertia: f64) -> Self {
        self.drive_inertia = new_drive_inertia;
        self
    }

    /// Modifies the `steer_friction_voltage` parameter and returns itself.
    pub const fn with_steer_friction_voltage(mut self, new_steer_friction_voltage: f64) -> Self {
        self.steer_friction_voltage = new_steer_friction_voltage;
        self
    }

    /// Modifies the `drive_friction_voltage` parameter and returns itself.
    pub const fn with_drive_friction_voltage(mut self, new_drive_friction_voltage: f64) -> Self {
        self.drive_friction_voltage = new_drive_friction_voltage;
        self
    }
}

impl Default for SwerveModuleConstants {
    fn default() -> Self {
        Self::new()
    }
}

/// Constants that are common across the swerve modules, used for creating instances of
/// module-specific SwerveModuleConstants.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwerveModuleConstantsFactory {
    /// Gear ratio between the drive motor and the wheel.
    pub drive_motor_gear_ratio: f64,
    /// Gear ratio between the steer motor and the azimuth encoder. For example, the SDS Mk4 has a
    /// steering ratio of 12.8.
    pub steer_motor_gear_ratio: f64,
    /// Coupled gear ratio between the azimuth encoder and the drive motor.
    ///
    /// For a typical swerve module, the azimuth turn motor also drives the wheel a nontrivial
    /// amount, which affects the accuracy of odometry and control. This ratio represents the number
    /// of rotations of the drive motor caused by a rotation of the azimuth.
    pub coupling_gear_ratio: f64,
    /// Radius of the driving wheel in meters.
    pub wheel_radius: f64,
    /// The steer motor closed-loop gains.
    ///
    /// The steer motor uses the control output type specified by SteerMotorClosedLoopOutput and any
    /// SwerveModule::SteerRequestType. These gains operate on azimuth rotations (after the gear
    /// ratio).
    pub steer_motor_gains: Slot0Configs,
    /// The drive motor closed-loop gains.
    ///
    /// When using closed-loop control, the drive motor uses the control output type specified by
    /// DriveMotorClosedLoopOutput and any closed-loop SwerveModule::DriveRequestType. These gains
    /// operate on motor rotor rotations (before the gear ratio).
    pub drive_motor_gains: Slot0Configs,
    /// The closed-loop output type to use for the steer motors.
    pub steer_motor_closed_loop_output: ClosedLoopOutputType,
    /// The closed-loop output type to use for the drive motors.
    pub drive_motor_closed_loop_output: ClosedLoopOutputType,
    /// The maximum amount of stator current the drive motors can apply without slippage (A).
    pub slip_current: f64,
    /// When using open-loop drive control, this specifies the measured speed at which the robot
    /// travels when driven with 12 volts (m/s). This is used to approximate the output for a
    /// desired velocity; it cannot be used to change the desired max speed of the robot. If using
    /// closed loop control, this value is ignored.
    pub speed_at12_volts: f64,
    /// Choose the motor used for the drive motor.
    ///
    /// If using a Talon FX, this should be set to TalonFX_Integrated. If using a Talon FXS, this
    /// should be set to the motor attached to the Talon FXS.
    pub drive_motor_type: DriveMotorArrangement,
    /// Choose the motor used for the steer motor.
    ///
    /// If using a Talon FX, this should be set to TalonFX_Integrated. If using a Talon FXS, this
    /// should be set to the motor attached to the Talon FXS.
    pub steer_motor_type: SteerMotorArrangement,
    /// Choose how the feedback sensors should be configured.
    ///
    /// If the robot does not support Pro, then this should be set to RemoteCANcoder. Otherwise,
    /// users have the option to use either FusedCANcoder or SyncCANcoder depending on if there is a
    /// risk that the CANcoder can fail in a way to provide "good" data.
    ///
    /// If this is set to FusedCANcoder or SyncCANcoder when the steer motor is not Pro-licensed,
    /// the device will automatically fall back to RemoteCANcoder and report a
    /// UsingProFeatureOnUnlicensedDevice status code.
    pub feedback_source: SteerFeedbackType,
    /// The initial configs used to configure the drive motor of the swerve module. The default
    /// value is the factory-default.
    ///
    /// Users may change the initial configuration as they need. Any config that's not referenced in
    /// the SwerveModuleConstants class is available to be changed.
    ///
    /// The list of configs that will be overwritten is as follows: MotorOutputConfigs::NeutralMode
    /// (Brake mode, overwritten with SwerveDrivetrain::ConfigNeutralMode),
    /// MotorOutputConfigs::Inverted (SwerveModuleConstants::DriveMotorInverted), Slot0Configs
    /// (SwerveModuleConstants::DriveMotorGains), CurrentLimitsConfigs::StatorCurrentLimit /
    /// TorqueCurrentConfigs::PeakForwardTorqueCurrent /
    /// TorqueCurrentConfigs::PeakReverseTorqueCurrent (SwerveModuleConstants::SlipCurrent),
    /// CurrentLimitsConfigs::StatorCurrentLimitEnable (Enabled),
    /// FeedbackConfigs::RotorToSensorRatio / FeedbackConfigs::SensorToMechanismRatio (1.0).
    pub drive_motor_initial_configs: TalonFXConfiguration,
    /// The initial configs used to configure the steer motor of the swerve module. The default
    /// value is the factory-default.
    ///
    /// Users may change the initial configuration as they need. Any config that's not referenced in
    /// the SwerveModuleConstants class is available to be changed.
    ///
    /// The list of configs that will be overwritten is as follows: MotorOutputConfigs::NeutralMode
    /// (Brake mode), MotorOutputConfigs::Inverted (SwerveModuleConstants::SteerMotorInverted),
    /// Slot0Configs (SwerveModuleConstants::SteerMotorGains),
    /// FeedbackConfigs::FeedbackRemoteSensorID (SwerveModuleConstants::EncoderId),
    /// FeedbackConfigs::FeedbackSensorSource (SwerveModuleConstants::FeedbackSource),
    /// FeedbackConfigs::RotorToSensorRatio (SwerveModuleConstants::SteerMotorGearRatio),
    /// FeedbackConfigs::SensorToMechanismRatio (1.0), MotionMagicConfigs::MotionMagicExpo_kV /
    /// MotionMagicExpo_kA (calculated from gear ratios), ClosedLoopGeneralConfigs::ContinuousWrap
    /// (true).
    pub steer_motor_initial_configs: TalonFXConfiguration,
    /// The initial configs used to configure the azimuth encoder of the swerve module. The default
    /// value is the factory-default.
    ///
    /// Users may change the initial configuration as they need. Any config that's not referenced in
    /// the SwerveModuleConstants class is available to be changed.
    ///
    /// For CANcoder, the list of configs that will be overwritten is as follows:
    /// MagnetSensorConfigs::MagnetOffset (SwerveModuleConstants::EncoderOffset),
    /// MagnetSensorConfigs::SensorDirection (SwerveModuleConstants::EncoderInverted).
    pub encoder_initial_configs: CANcoderConfiguration,
    /// Simulated azimuthal inertia (kg m²).
    pub steer_inertia: f64,
    /// Simulated drive inertia (kg m²).
    pub drive_inertia: f64,
    /// Simulated steer voltage required to overcome friction (V).
    pub steer_friction_voltage: f64,
    /// Simulated drive voltage required to overcome friction (V).
    pub drive_friction_voltage: f64,
}

impl SwerveModuleConstantsFactory {
    /// Every field at Phoenix's default.
    pub const fn new() -> Self {
        Self {
            drive_motor_gear_ratio: 0.0,
            steer_motor_gear_ratio: 0.0,
            coupling_gear_ratio: 0.0,
            wheel_radius: 0.0,
            steer_motor_gains: Slot0Configs::new(),
            drive_motor_gains: Slot0Configs::new(),
            steer_motor_closed_loop_output: ClosedLoopOutputType::Voltage,
            drive_motor_closed_loop_output: ClosedLoopOutputType::Voltage,
            slip_current: 120.0,
            speed_at12_volts: 0.0,
            drive_motor_type: DriveMotorArrangement::TalonFXIntegrated,
            steer_motor_type: SteerMotorArrangement::TalonFXIntegrated,
            feedback_source: SteerFeedbackType::FusedCANcoder,
            drive_motor_initial_configs: TalonFXConfiguration::new(),
            steer_motor_initial_configs: TalonFXConfiguration::new(),
            encoder_initial_configs: CANcoderConfiguration::new(),
            steer_inertia: 0.01,
            drive_inertia: 0.035,
            steer_friction_voltage: 0.2,
            drive_friction_voltage: 0.2,
        }
    }

    /// Modifies the `drive_motor_gear_ratio` parameter and returns itself.
    pub const fn with_drive_motor_gear_ratio(mut self, new_drive_motor_gear_ratio: f64) -> Self {
        self.drive_motor_gear_ratio = new_drive_motor_gear_ratio;
        self
    }

    /// Modifies the `steer_motor_gear_ratio` parameter and returns itself.
    pub const fn with_steer_motor_gear_ratio(mut self, new_steer_motor_gear_ratio: f64) -> Self {
        self.steer_motor_gear_ratio = new_steer_motor_gear_ratio;
        self
    }

    /// Modifies the `coupling_gear_ratio` parameter and returns itself.
    pub const fn with_coupling_gear_ratio(mut self, new_coupling_gear_ratio: f64) -> Self {
        self.coupling_gear_ratio = new_coupling_gear_ratio;
        self
    }

    /// Modifies the `wheel_radius` parameter and returns itself.
    pub const fn with_wheel_radius(mut self, new_wheel_radius: f64) -> Self {
        self.wheel_radius = new_wheel_radius;
        self
    }

    /// Modifies the `steer_motor_gains` parameter and returns itself.
    pub const fn with_steer_motor_gains(mut self, new_steer_motor_gains: Slot0Configs) -> Self {
        self.steer_motor_gains = new_steer_motor_gains;
        self
    }

    /// Modifies the `drive_motor_gains` parameter and returns itself.
    pub const fn with_drive_motor_gains(mut self, new_drive_motor_gains: Slot0Configs) -> Self {
        self.drive_motor_gains = new_drive_motor_gains;
        self
    }

    /// Modifies the `steer_motor_closed_loop_output` parameter and returns itself.
    pub const fn with_steer_motor_closed_loop_output(
        mut self,
        new_steer_motor_closed_loop_output: ClosedLoopOutputType,
    ) -> Self {
        self.steer_motor_closed_loop_output = new_steer_motor_closed_loop_output;
        self
    }

    /// Modifies the `drive_motor_closed_loop_output` parameter and returns itself.
    pub const fn with_drive_motor_closed_loop_output(
        mut self,
        new_drive_motor_closed_loop_output: ClosedLoopOutputType,
    ) -> Self {
        self.drive_motor_closed_loop_output = new_drive_motor_closed_loop_output;
        self
    }

    /// Modifies the `slip_current` parameter and returns itself.
    pub const fn with_slip_current(mut self, new_slip_current: f64) -> Self {
        self.slip_current = new_slip_current;
        self
    }

    /// Modifies the `speed_at12_volts` parameter and returns itself.
    pub const fn with_speed_at12_volts(mut self, new_speed_at12_volts: f64) -> Self {
        self.speed_at12_volts = new_speed_at12_volts;
        self
    }

    /// Modifies the `drive_motor_type` parameter and returns itself.
    pub const fn with_drive_motor_type(
        mut self,
        new_drive_motor_type: DriveMotorArrangement,
    ) -> Self {
        self.drive_motor_type = new_drive_motor_type;
        self
    }

    /// Modifies the `steer_motor_type` parameter and returns itself.
    pub const fn with_steer_motor_type(
        mut self,
        new_steer_motor_type: SteerMotorArrangement,
    ) -> Self {
        self.steer_motor_type = new_steer_motor_type;
        self
    }

    /// Modifies the `feedback_source` parameter and returns itself.
    pub const fn with_feedback_source(mut self, new_feedback_source: SteerFeedbackType) -> Self {
        self.feedback_source = new_feedback_source;
        self
    }

    /// Modifies the `drive_motor_initial_configs` parameter and returns itself.
    pub const fn with_drive_motor_initial_configs(
        mut self,
        new_drive_motor_initial_configs: TalonFXConfiguration,
    ) -> Self {
        self.drive_motor_initial_configs = new_drive_motor_initial_configs;
        self
    }

    /// Modifies the `steer_motor_initial_configs` parameter and returns itself.
    pub const fn with_steer_motor_initial_configs(
        mut self,
        new_steer_motor_initial_configs: TalonFXConfiguration,
    ) -> Self {
        self.steer_motor_initial_configs = new_steer_motor_initial_configs;
        self
    }

    /// Modifies the `encoder_initial_configs` parameter and returns itself.
    pub const fn with_encoder_initial_configs(
        mut self,
        new_encoder_initial_configs: CANcoderConfiguration,
    ) -> Self {
        self.encoder_initial_configs = new_encoder_initial_configs;
        self
    }

    /// Modifies the `steer_inertia` parameter and returns itself.
    pub const fn with_steer_inertia(mut self, new_steer_inertia: f64) -> Self {
        self.steer_inertia = new_steer_inertia;
        self
    }

    /// Modifies the `drive_inertia` parameter and returns itself.
    pub const fn with_drive_inertia(mut self, new_drive_inertia: f64) -> Self {
        self.drive_inertia = new_drive_inertia;
        self
    }

    /// Modifies the `steer_friction_voltage` parameter and returns itself.
    pub const fn with_steer_friction_voltage(mut self, new_steer_friction_voltage: f64) -> Self {
        self.steer_friction_voltage = new_steer_friction_voltage;
        self
    }

    /// Modifies the `drive_friction_voltage` parameter and returns itself.
    pub const fn with_drive_friction_voltage(mut self, new_drive_friction_voltage: f64) -> Self {
        self.drive_friction_voltage = new_drive_friction_voltage;
        self
    }

    /// Creates the constants for a swerve module with the given properties.
    ///
    /// - `steer_motor_id`: CAN ID of the steer motor.
    /// - `drive_motor_id`: CAN ID of the drive motor.
    /// - `encoder_id`: CAN ID of the absolute encoder used for azimuth.
    /// - `encoder_offset`: Offset of the azimuth encoder (rotations).
    /// - `location_x` / `location_y`: The location of this module's wheels relative to the
    ///   physical center of the robot in meters along the X / Y axis of the robot.
    /// - `drive_motor_inverted`: True if the drive motor is inverted.
    /// - `steer_motor_inverted`: True if the steer motor is inverted from the azimuth. The
    ///   azimuth should rotate counter-clockwise (as seen from the top of the robot) for a
    ///   positive motor output.
    /// - `encoder_inverted`: True if the azimuth encoder is inverted from the azimuth. The
    ///   encoder should report a positive velocity when the azimuth rotates counter-clockwise
    ///   (as seen from the top of the robot).
    #[allow(clippy::too_many_arguments)]
    pub const fn create_module_constants(
        &self,
        steer_motor_id: i32,
        drive_motor_id: i32,
        encoder_id: i32,
        encoder_offset: f64,
        location_x: f64,
        location_y: f64,
        drive_motor_inverted: bool,
        steer_motor_inverted: bool,
        encoder_inverted: bool,
    ) -> SwerveModuleConstants {
        SwerveModuleConstants::new()
            .with_steer_motor_id(steer_motor_id)
            .with_drive_motor_id(drive_motor_id)
            .with_encoder_id(encoder_id)
            .with_encoder_offset(encoder_offset)
            .with_location_x(location_x)
            .with_location_y(location_y)
            .with_drive_motor_inverted(drive_motor_inverted)
            .with_steer_motor_inverted(steer_motor_inverted)
            .with_encoder_inverted(encoder_inverted)
            .with_drive_motor_gear_ratio(self.drive_motor_gear_ratio)
            .with_steer_motor_gear_ratio(self.steer_motor_gear_ratio)
            .with_coupling_gear_ratio(self.coupling_gear_ratio)
            .with_wheel_radius(self.wheel_radius)
            .with_steer_motor_gains(self.steer_motor_gains)
            .with_drive_motor_gains(self.drive_motor_gains)
            .with_steer_motor_closed_loop_output(self.steer_motor_closed_loop_output)
            .with_drive_motor_closed_loop_output(self.drive_motor_closed_loop_output)
            .with_slip_current(self.slip_current)
            .with_speed_at12_volts(self.speed_at12_volts)
            .with_drive_motor_type(self.drive_motor_type)
            .with_steer_motor_type(self.steer_motor_type)
            .with_feedback_source(self.feedback_source)
            .with_drive_motor_initial_configs(self.drive_motor_initial_configs)
            .with_steer_motor_initial_configs(self.steer_motor_initial_configs)
            .with_encoder_initial_configs(self.encoder_initial_configs)
            .with_steer_inertia(self.steer_inertia)
            .with_drive_inertia(self.drive_inertia)
            .with_steer_friction_voltage(self.steer_friction_voltage)
            .with_drive_friction_voltage(self.drive_friction_voltage)
    }
}

impl Default for SwerveModuleConstantsFactory {
    fn default() -> Self {
        Self::new()
    }
}

/// Common constants for a swerve drivetrain.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SwerveDrivetrainConstants {
    /// Name of the CAN bus the swerve drive is on. Possible CAN bus strings are:
    ///
    /// - "rio" for the native roboRIO CAN bus
    /// - CANivore name or serial number
    /// - SocketCAN interface (non-FRC Linux only)
    /// - "*" for any CANivore seen by the program
    /// - empty string (default) to select the default for the system ("rio" on roboRIO)
    ///
    /// Note that all devices must be on the same CAN bus.
    pub can_bus_name: String,
    /// CAN ID of the Pigeon2 on the drivetrain.
    pub pigeon2_id: i32,
    /// The configuration object to apply to the Pigeon2. This defaults to null. If this
    /// remains null, then the Pigeon2 will not be configured (and whatever configs are on it
    /// remain on it). If this is not null, the Pigeon2 will be overwritten with these configs.
    pub pigeon2_configs: Option<Pigeon2Configuration>,
}

impl SwerveDrivetrainConstants {
    /// Every field at Phoenix's default.
    pub fn new() -> Self {
        Self::default()
    }

    /// Modifies the CANBusName parameter and returns itself.
    pub fn with_can_bus_name(mut self, new_can_bus_name: &str) -> Self {
        self.can_bus_name = new_can_bus_name.to_string();
        self
    }

    /// Modifies the Pigeon2Id parameter and returns itself.
    pub fn with_pigeon2_id(mut self, new_pigeon2_id: i32) -> Self {
        self.pigeon2_id = new_pigeon2_id;
        self
    }

    /// Modifies the Pigeon2Configs parameter and returns itself.
    pub fn with_pigeon2_configs(
        mut self,
        new_pigeon2_configs: Option<Pigeon2Configuration>,
    ) -> Self {
        self.pigeon2_configs = new_pigeon2_configs;
        self
    }
}

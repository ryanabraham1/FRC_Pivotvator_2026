// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (ctre/phoenix6 configs and controls (roborio FFI mirrors)). Do not edit by hand.
//! `#[repr(C)]` mirrors of `src/shim/phoenix_shim_types.h` and the conversions into them.

#![allow(non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::configs;
use crate::controls;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_AudioConfigs {
    pub BeepOnBoot: i32,
    pub BeepOnConfig: i32,
    pub AllowMusicDurDisable: i32,
}

impl From<&configs::AudioConfigs> for phx_AudioConfigs {
    fn from(c: &configs::AudioConfigs) -> Self {
        Self {
            BeepOnBoot: c.beep_on_boot as i32,
            BeepOnConfig: c.beep_on_config as i32,
            AllowMusicDurDisable: c.allow_music_dur_disable as i32,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_ClosedLoopGeneralConfigs {
    pub ContinuousWrap: i32,
    pub DifferentialContinuousWrap: i32,
    pub GainSchedErrorThreshold: f64,
    pub GainSchedKpBehavior: i32,
}

impl From<&configs::ClosedLoopGeneralConfigs> for phx_ClosedLoopGeneralConfigs {
    fn from(c: &configs::ClosedLoopGeneralConfigs) -> Self {
        Self {
            ContinuousWrap: c.continuous_wrap as i32,
            DifferentialContinuousWrap: c.differential_continuous_wrap as i32,
            GainSchedErrorThreshold: c.gain_sched_error_threshold,
            GainSchedKpBehavior: c.gain_sched_kp_behavior.value(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_ClosedLoopRampsConfigs {
    pub DutyCycleClosedLoopRampPeriod: f64,
    pub VoltageClosedLoopRampPeriod: f64,
    pub TorqueClosedLoopRampPeriod: f64,
}

impl From<&configs::ClosedLoopRampsConfigs> for phx_ClosedLoopRampsConfigs {
    fn from(c: &configs::ClosedLoopRampsConfigs) -> Self {
        Self {
            DutyCycleClosedLoopRampPeriod: c.duty_cycle_closed_loop_ramp_period,
            VoltageClosedLoopRampPeriod: c.voltage_closed_loop_ramp_period,
            TorqueClosedLoopRampPeriod: c.torque_closed_loop_ramp_period,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_CurrentLimitsConfigs {
    pub StatorCurrentLimit: f64,
    pub StatorCurrentLimitEnable: i32,
    pub SupplyCurrentLimit: f64,
    pub SupplyCurrentLimitEnable: i32,
    pub SupplyCurrentLowerLimit: f64,
    pub SupplyCurrentLowerTime: f64,
}

impl From<&configs::CurrentLimitsConfigs> for phx_CurrentLimitsConfigs {
    fn from(c: &configs::CurrentLimitsConfigs) -> Self {
        Self {
            StatorCurrentLimit: c.stator_current_limit,
            StatorCurrentLimitEnable: c.stator_current_limit_enable as i32,
            SupplyCurrentLimit: c.supply_current_limit,
            SupplyCurrentLimitEnable: c.supply_current_limit_enable as i32,
            SupplyCurrentLowerLimit: c.supply_current_lower_limit,
            SupplyCurrentLowerTime: c.supply_current_lower_time,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_CustomParamsConfigs {
    pub CustomParam0: i32,
    pub CustomParam1: i32,
}

impl From<&configs::CustomParamsConfigs> for phx_CustomParamsConfigs {
    fn from(c: &configs::CustomParamsConfigs) -> Self {
        Self {
            CustomParam0: c.custom_param0,
            CustomParam1: c.custom_param1,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialConstantsConfigs {
    pub PeakDifferentialDutyCycle: f64,
    pub PeakDifferentialVoltage: f64,
    pub PeakDifferentialTorqueCurrent: f64,
}

impl From<&configs::DifferentialConstantsConfigs> for phx_DifferentialConstantsConfigs {
    fn from(c: &configs::DifferentialConstantsConfigs) -> Self {
        Self {
            PeakDifferentialDutyCycle: c.peak_differential_duty_cycle,
            PeakDifferentialVoltage: c.peak_differential_voltage,
            PeakDifferentialTorqueCurrent: c.peak_differential_torque_current,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialSensorsConfigs {
    pub DifferentialSensorSource: i32,
    pub DifferentialTalonFXSensorID: i32,
    pub DifferentialRemoteSensorID: i32,
    pub SensorToDifferentialRatio: f64,
}

impl From<&configs::DifferentialSensorsConfigs> for phx_DifferentialSensorsConfigs {
    fn from(c: &configs::DifferentialSensorsConfigs) -> Self {
        Self {
            DifferentialSensorSource: c.differential_sensor_source.value(),
            DifferentialTalonFXSensorID: c.differential_talonfx_sensor_id,
            DifferentialRemoteSensorID: c.differential_remote_sensor_id,
            SensorToDifferentialRatio: c.sensor_to_differential_ratio,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_FeedbackConfigs {
    pub FeedbackRotorOffset: f64,
    pub SensorToMechanismRatio: f64,
    pub RotorToSensorRatio: f64,
    pub FeedbackSensorSource: i32,
    pub FeedbackRemoteSensorID: i32,
    pub VelocityFilterTimeConstant: f64,
}

impl From<&configs::FeedbackConfigs> for phx_FeedbackConfigs {
    fn from(c: &configs::FeedbackConfigs) -> Self {
        Self {
            FeedbackRotorOffset: c.feedback_rotor_offset,
            SensorToMechanismRatio: c.sensor_to_mechanism_ratio,
            RotorToSensorRatio: c.rotor_to_sensor_ratio,
            FeedbackSensorSource: c.feedback_sensor_source.value(),
            FeedbackRemoteSensorID: c.feedback_remote_sensor_id,
            VelocityFilterTimeConstant: c.velocity_filter_time_constant,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_FovParamsConfigs {
    pub FOVCenterX: f64,
    pub FOVCenterY: f64,
    pub FOVRangeX: f64,
    pub FOVRangeY: f64,
}

impl From<&configs::FovParamsConfigs> for phx_FovParamsConfigs {
    fn from(c: &configs::FovParamsConfigs) -> Self {
        Self {
            FOVCenterX: c.fov_center_x,
            FOVCenterY: c.fov_center_y,
            FOVRangeX: c.fov_range_x,
            FOVRangeY: c.fov_range_y,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_GyroTrimConfigs {
    pub GyroScalarX: f64,
    pub GyroScalarY: f64,
    pub GyroScalarZ: f64,
}

impl From<&configs::GyroTrimConfigs> for phx_GyroTrimConfigs {
    fn from(c: &configs::GyroTrimConfigs) -> Self {
        Self {
            GyroScalarX: c.gyro_scalar_x,
            GyroScalarY: c.gyro_scalar_y,
            GyroScalarZ: c.gyro_scalar_z,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_HardwareLimitSwitchConfigs {
    pub ForwardLimitType: i32,
    pub ForwardLimitAutosetPositionEnable: i32,
    pub ForwardLimitAutosetPositionValue: f64,
    pub ForwardLimitEnable: i32,
    pub ForwardLimitSource: i32,
    pub ForwardLimitRemoteSensorID: i32,
    pub ReverseLimitType: i32,
    pub ReverseLimitAutosetPositionEnable: i32,
    pub ReverseLimitAutosetPositionValue: f64,
    pub ReverseLimitEnable: i32,
    pub ReverseLimitSource: i32,
    pub ReverseLimitRemoteSensorID: i32,
}

impl From<&configs::HardwareLimitSwitchConfigs> for phx_HardwareLimitSwitchConfigs {
    fn from(c: &configs::HardwareLimitSwitchConfigs) -> Self {
        Self {
            ForwardLimitType: c.forward_limit_type.value(),
            ForwardLimitAutosetPositionEnable: c.forward_limit_autoset_position_enable as i32,
            ForwardLimitAutosetPositionValue: c.forward_limit_autoset_position_value,
            ForwardLimitEnable: c.forward_limit_enable as i32,
            ForwardLimitSource: c.forward_limit_source.value(),
            ForwardLimitRemoteSensorID: c.forward_limit_remote_sensor_id,
            ReverseLimitType: c.reverse_limit_type.value(),
            ReverseLimitAutosetPositionEnable: c.reverse_limit_autoset_position_enable as i32,
            ReverseLimitAutosetPositionValue: c.reverse_limit_autoset_position_value,
            ReverseLimitEnable: c.reverse_limit_enable as i32,
            ReverseLimitSource: c.reverse_limit_source.value(),
            ReverseLimitRemoteSensorID: c.reverse_limit_remote_sensor_id,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MagnetSensorConfigs {
    pub SensorDirection: i32,
    pub MagnetOffset: f64,
    pub AbsoluteSensorDiscontinuityPoint: f64,
}

impl From<&configs::MagnetSensorConfigs> for phx_MagnetSensorConfigs {
    fn from(c: &configs::MagnetSensorConfigs) -> Self {
        Self {
            SensorDirection: c.sensor_direction.value(),
            MagnetOffset: c.magnet_offset,
            AbsoluteSensorDiscontinuityPoint: c.absolute_sensor_discontinuity_point,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicConfigs {
    pub MotionMagicCruiseVelocity: f64,
    pub MotionMagicAcceleration: f64,
    pub MotionMagicJerk: f64,
    pub MotionMagicExpo_kV: f64,
    pub MotionMagicExpo_kA: f64,
}

impl From<&configs::MotionMagicConfigs> for phx_MotionMagicConfigs {
    fn from(c: &configs::MotionMagicConfigs) -> Self {
        Self {
            MotionMagicCruiseVelocity: c.motion_magic_cruise_velocity,
            MotionMagicAcceleration: c.motion_magic_acceleration,
            MotionMagicJerk: c.motion_magic_jerk,
            MotionMagicExpo_kV: c.motion_magic_expo_k_v,
            MotionMagicExpo_kA: c.motion_magic_expo_k_a,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotorOutputConfigs {
    pub Inverted: i32,
    pub NeutralMode: i32,
    pub DutyCycleNeutralDeadband: f64,
    pub PeakForwardDutyCycle: f64,
    pub PeakReverseDutyCycle: f64,
    pub ControlTimesyncFreqHz: f64,
}

impl From<&configs::MotorOutputConfigs> for phx_MotorOutputConfigs {
    fn from(c: &configs::MotorOutputConfigs) -> Self {
        Self {
            Inverted: c.inverted.value(),
            NeutralMode: c.neutral_mode.value(),
            DutyCycleNeutralDeadband: c.duty_cycle_neutral_deadband,
            PeakForwardDutyCycle: c.peak_forward_duty_cycle,
            PeakReverseDutyCycle: c.peak_reverse_duty_cycle,
            ControlTimesyncFreqHz: c.control_timesync_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MountPoseConfigs {
    pub MountPoseYaw: f64,
    pub MountPosePitch: f64,
    pub MountPoseRoll: f64,
}

impl From<&configs::MountPoseConfigs> for phx_MountPoseConfigs {
    fn from(c: &configs::MountPoseConfigs) -> Self {
        Self {
            MountPoseYaw: c.mount_pose_yaw,
            MountPosePitch: c.mount_pose_pitch,
            MountPoseRoll: c.mount_pose_roll,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_OpenLoopRampsConfigs {
    pub DutyCycleOpenLoopRampPeriod: f64,
    pub VoltageOpenLoopRampPeriod: f64,
    pub TorqueOpenLoopRampPeriod: f64,
}

impl From<&configs::OpenLoopRampsConfigs> for phx_OpenLoopRampsConfigs {
    fn from(c: &configs::OpenLoopRampsConfigs) -> Self {
        Self {
            DutyCycleOpenLoopRampPeriod: c.duty_cycle_open_loop_ramp_period,
            VoltageOpenLoopRampPeriod: c.voltage_open_loop_ramp_period,
            TorqueOpenLoopRampPeriod: c.torque_open_loop_ramp_period,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_Pigeon2FeaturesConfigs {
    pub EnableCompass: i32,
    pub DisableTemperatureCompensation: i32,
    pub DisableNoMotionCalibration: i32,
}

impl From<&configs::Pigeon2FeaturesConfigs> for phx_Pigeon2FeaturesConfigs {
    fn from(c: &configs::Pigeon2FeaturesConfigs) -> Self {
        Self {
            EnableCompass: c.enable_compass as i32,
            DisableTemperatureCompensation: c.disable_temperature_compensation as i32,
            DisableNoMotionCalibration: c.disable_no_motion_calibration as i32,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_ProximityParamsConfigs {
    pub ProximityThreshold: f64,
    pub ProximityHysteresis: f64,
    pub MinSignalStrengthForValidMeasurement: f64,
}

impl From<&configs::ProximityParamsConfigs> for phx_ProximityParamsConfigs {
    fn from(c: &configs::ProximityParamsConfigs) -> Self {
        Self {
            ProximityThreshold: c.proximity_threshold,
            ProximityHysteresis: c.proximity_hysteresis,
            MinSignalStrengthForValidMeasurement: c.min_signal_strength_for_valid_measurement,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_Slot0Configs {
    pub kP: f64,
    pub kI: f64,
    pub kD: f64,
    pub kS: f64,
    pub kV: f64,
    pub kA: f64,
    pub kG: f64,
    pub GravityType: i32,
    pub StaticFeedforwardSign: i32,
    pub GravityArmPositionOffset: f64,
    pub GainSchedBehavior: i32,
}

impl From<&configs::Slot0Configs> for phx_Slot0Configs {
    fn from(c: &configs::Slot0Configs) -> Self {
        Self {
            kP: c.k_p,
            kI: c.k_i,
            kD: c.k_d,
            kS: c.k_s,
            kV: c.k_v,
            kA: c.k_a,
            kG: c.k_g,
            GravityType: c.gravity_type.value(),
            StaticFeedforwardSign: c.static_feedforward_sign.value(),
            GravityArmPositionOffset: c.gravity_arm_position_offset,
            GainSchedBehavior: c.gain_sched_behavior.value(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_Slot1Configs {
    pub kP: f64,
    pub kI: f64,
    pub kD: f64,
    pub kS: f64,
    pub kV: f64,
    pub kA: f64,
    pub kG: f64,
    pub GravityType: i32,
    pub StaticFeedforwardSign: i32,
    pub GravityArmPositionOffset: f64,
    pub GainSchedBehavior: i32,
}

impl From<&configs::Slot1Configs> for phx_Slot1Configs {
    fn from(c: &configs::Slot1Configs) -> Self {
        Self {
            kP: c.k_p,
            kI: c.k_i,
            kD: c.k_d,
            kS: c.k_s,
            kV: c.k_v,
            kA: c.k_a,
            kG: c.k_g,
            GravityType: c.gravity_type.value(),
            StaticFeedforwardSign: c.static_feedforward_sign.value(),
            GravityArmPositionOffset: c.gravity_arm_position_offset,
            GainSchedBehavior: c.gain_sched_behavior.value(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_Slot2Configs {
    pub kP: f64,
    pub kI: f64,
    pub kD: f64,
    pub kS: f64,
    pub kV: f64,
    pub kA: f64,
    pub kG: f64,
    pub GravityType: i32,
    pub StaticFeedforwardSign: i32,
    pub GravityArmPositionOffset: f64,
    pub GainSchedBehavior: i32,
}

impl From<&configs::Slot2Configs> for phx_Slot2Configs {
    fn from(c: &configs::Slot2Configs) -> Self {
        Self {
            kP: c.k_p,
            kI: c.k_i,
            kD: c.k_d,
            kS: c.k_s,
            kV: c.k_v,
            kA: c.k_a,
            kG: c.k_g,
            GravityType: c.gravity_type.value(),
            StaticFeedforwardSign: c.static_feedforward_sign.value(),
            GravityArmPositionOffset: c.gravity_arm_position_offset,
            GainSchedBehavior: c.gain_sched_behavior.value(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_SoftwareLimitSwitchConfigs {
    pub ForwardSoftLimitEnable: i32,
    pub ReverseSoftLimitEnable: i32,
    pub ForwardSoftLimitThreshold: f64,
    pub ReverseSoftLimitThreshold: f64,
}

impl From<&configs::SoftwareLimitSwitchConfigs> for phx_SoftwareLimitSwitchConfigs {
    fn from(c: &configs::SoftwareLimitSwitchConfigs) -> Self {
        Self {
            ForwardSoftLimitEnable: c.forward_soft_limit_enable as i32,
            ReverseSoftLimitEnable: c.reverse_soft_limit_enable as i32,
            ForwardSoftLimitThreshold: c.forward_soft_limit_threshold,
            ReverseSoftLimitThreshold: c.reverse_soft_limit_threshold,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_ToFParamsConfigs {
    pub UpdateMode: i32,
    pub UpdateFrequency: f64,
}

impl From<&configs::ToFParamsConfigs> for phx_ToFParamsConfigs {
    fn from(c: &configs::ToFParamsConfigs) -> Self {
        Self {
            UpdateMode: c.update_mode.value(),
            UpdateFrequency: c.update_frequency,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_TorqueCurrentConfigs {
    pub PeakForwardTorqueCurrent: f64,
    pub PeakReverseTorqueCurrent: f64,
    pub TorqueNeutralDeadband: f64,
}

impl From<&configs::TorqueCurrentConfigs> for phx_TorqueCurrentConfigs {
    fn from(c: &configs::TorqueCurrentConfigs) -> Self {
        Self {
            PeakForwardTorqueCurrent: c.peak_forward_torque_current,
            PeakReverseTorqueCurrent: c.peak_reverse_torque_current,
            TorqueNeutralDeadband: c.torque_neutral_deadband,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_VoltageConfigs {
    pub SupplyVoltageTimeConstant: f64,
    pub PeakForwardVoltage: f64,
    pub PeakReverseVoltage: f64,
}

impl From<&configs::VoltageConfigs> for phx_VoltageConfigs {
    fn from(c: &configs::VoltageConfigs) -> Self {
        Self {
            SupplyVoltageTimeConstant: c.supply_voltage_time_constant,
            PeakForwardVoltage: c.peak_forward_voltage,
            PeakReverseVoltage: c.peak_reverse_voltage,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_TalonFXConfiguration {
    pub FutureProofConfigs: i32,
    pub MotorOutput: phx_MotorOutputConfigs,
    pub CurrentLimits: phx_CurrentLimitsConfigs,
    pub Voltage: phx_VoltageConfigs,
    pub TorqueCurrent: phx_TorqueCurrentConfigs,
    pub Feedback: phx_FeedbackConfigs,
    pub DifferentialSensors: phx_DifferentialSensorsConfigs,
    pub DifferentialConstants: phx_DifferentialConstantsConfigs,
    pub OpenLoopRamps: phx_OpenLoopRampsConfigs,
    pub ClosedLoopRamps: phx_ClosedLoopRampsConfigs,
    pub HardwareLimitSwitch: phx_HardwareLimitSwitchConfigs,
    pub Audio: phx_AudioConfigs,
    pub SoftwareLimitSwitch: phx_SoftwareLimitSwitchConfigs,
    pub MotionMagic: phx_MotionMagicConfigs,
    pub CustomParams: phx_CustomParamsConfigs,
    pub ClosedLoopGeneral: phx_ClosedLoopGeneralConfigs,
    pub Slot0: phx_Slot0Configs,
    pub Slot1: phx_Slot1Configs,
    pub Slot2: phx_Slot2Configs,
}

impl From<&configs::TalonFXConfiguration> for phx_TalonFXConfiguration {
    fn from(c: &configs::TalonFXConfiguration) -> Self {
        Self {
            FutureProofConfigs: c.future_proof_configs as i32,
            MotorOutput: (&c.motor_output).into(),
            CurrentLimits: (&c.current_limits).into(),
            Voltage: (&c.voltage).into(),
            TorqueCurrent: (&c.torque_current).into(),
            Feedback: (&c.feedback).into(),
            DifferentialSensors: (&c.differential_sensors).into(),
            DifferentialConstants: (&c.differential_constants).into(),
            OpenLoopRamps: (&c.open_loop_ramps).into(),
            ClosedLoopRamps: (&c.closed_loop_ramps).into(),
            HardwareLimitSwitch: (&c.hardware_limit_switch).into(),
            Audio: (&c.audio).into(),
            SoftwareLimitSwitch: (&c.software_limit_switch).into(),
            MotionMagic: (&c.motion_magic).into(),
            CustomParams: (&c.custom_params).into(),
            ClosedLoopGeneral: (&c.closed_loop_general).into(),
            Slot0: (&c.slot0).into(),
            Slot1: (&c.slot1).into(),
            Slot2: (&c.slot2).into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_CANcoderConfiguration {
    pub FutureProofConfigs: i32,
    pub MagnetSensor: phx_MagnetSensorConfigs,
    pub CustomParams: phx_CustomParamsConfigs,
}

impl From<&configs::CANcoderConfiguration> for phx_CANcoderConfiguration {
    fn from(c: &configs::CANcoderConfiguration) -> Self {
        Self {
            FutureProofConfigs: c.future_proof_configs as i32,
            MagnetSensor: (&c.magnet_sensor).into(),
            CustomParams: (&c.custom_params).into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_CANrangeConfiguration {
    pub FutureProofConfigs: i32,
    pub CustomParams: phx_CustomParamsConfigs,
    pub ToFParams: phx_ToFParamsConfigs,
    pub ProximityParams: phx_ProximityParamsConfigs,
    pub FovParams: phx_FovParamsConfigs,
}

impl From<&configs::CANrangeConfiguration> for phx_CANrangeConfiguration {
    fn from(c: &configs::CANrangeConfiguration) -> Self {
        Self {
            FutureProofConfigs: c.future_proof_configs as i32,
            CustomParams: (&c.custom_params).into(),
            ToFParams: (&c.tof_params).into(),
            ProximityParams: (&c.proximity_params).into(),
            FovParams: (&c.fov_params).into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_Pigeon2Configuration {
    pub FutureProofConfigs: i32,
    pub MountPose: phx_MountPoseConfigs,
    pub GyroTrim: phx_GyroTrimConfigs,
    pub Pigeon2Features: phx_Pigeon2FeaturesConfigs,
    pub CustomParams: phx_CustomParamsConfigs,
}

impl From<&configs::Pigeon2Configuration> for phx_Pigeon2Configuration {
    fn from(c: &configs::Pigeon2Configuration) -> Self {
        Self {
            FutureProofConfigs: c.future_proof_configs as i32,
            MountPose: (&c.mount_pose).into(),
            GyroTrim: (&c.gyro_trim).into(),
            Pigeon2Features: (&c.pigeon2_features).into(),
            CustomParams: (&c.custom_params).into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_CoastOut {
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::CoastOut> for phx_CoastOut {
    fn from(_c: &controls::CoastOut) -> Self {
        Self {
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialDutyCycle {
    pub AverageOutput: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialDutyCycle> for phx_DifferentialDutyCycle {
    fn from(_c: &controls::DifferentialDutyCycle) -> Self {
        Self {
            AverageOutput: _c.average_output,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialFollower {
    pub LeaderID: i32,
    pub MotorAlignment: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialFollower> for phx_DifferentialFollower {
    fn from(_c: &controls::DifferentialFollower) -> Self {
        Self {
            LeaderID: _c.leader_id,
            MotorAlignment: _c.motor_alignment.value(),
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialMotionMagicDutyCycle {
    pub AveragePosition: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialMotionMagicDutyCycle> for phx_DifferentialMotionMagicDutyCycle {
    fn from(_c: &controls::DifferentialMotionMagicDutyCycle) -> Self {
        Self {
            AveragePosition: _c.average_position,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialMotionMagicExpoDutyCycle {
    pub AveragePosition: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialMotionMagicExpoDutyCycle>
    for phx_DifferentialMotionMagicExpoDutyCycle
{
    fn from(_c: &controls::DifferentialMotionMagicExpoDutyCycle) -> Self {
        Self {
            AveragePosition: _c.average_position,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialMotionMagicExpoVoltage {
    pub AveragePosition: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialMotionMagicExpoVoltage>
    for phx_DifferentialMotionMagicExpoVoltage
{
    fn from(_c: &controls::DifferentialMotionMagicExpoVoltage) -> Self {
        Self {
            AveragePosition: _c.average_position,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PhoenixDifferentialMotionMagicVelocityDutyCycle {
    pub AverageVelocity: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialMotionMagicVelocityDutyCycle>
    for PhoenixDifferentialMotionMagicVelocityDutyCycle
{
    fn from(_c: &controls::DifferentialMotionMagicVelocityDutyCycle) -> Self {
        Self {
            AverageVelocity: _c.average_velocity,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialMotionMagicVelocityVoltage {
    pub AverageVelocity: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialMotionMagicVelocityVoltage>
    for phx_DifferentialMotionMagicVelocityVoltage
{
    fn from(_c: &controls::DifferentialMotionMagicVelocityVoltage) -> Self {
        Self {
            AverageVelocity: _c.average_velocity,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialMotionMagicVoltage {
    pub AveragePosition: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialMotionMagicVoltage> for phx_DifferentialMotionMagicVoltage {
    fn from(_c: &controls::DifferentialMotionMagicVoltage) -> Self {
        Self {
            AveragePosition: _c.average_position,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialPositionDutyCycle {
    pub AveragePosition: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialPositionDutyCycle> for phx_DifferentialPositionDutyCycle {
    fn from(_c: &controls::DifferentialPositionDutyCycle) -> Self {
        Self {
            AveragePosition: _c.average_position,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialPositionVoltage {
    pub AveragePosition: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialPositionVoltage> for phx_DifferentialPositionVoltage {
    fn from(_c: &controls::DifferentialPositionVoltage) -> Self {
        Self {
            AveragePosition: _c.average_position,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialStrictFollower {
    pub LeaderID: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialStrictFollower> for phx_DifferentialStrictFollower {
    fn from(_c: &controls::DifferentialStrictFollower) -> Self {
        Self {
            LeaderID: _c.leader_id,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialVelocityDutyCycle {
    pub AverageVelocity: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialVelocityDutyCycle> for phx_DifferentialVelocityDutyCycle {
    fn from(_c: &controls::DifferentialVelocityDutyCycle) -> Self {
        Self {
            AverageVelocity: _c.average_velocity,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialVelocityVoltage {
    pub AverageVelocity: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub AverageSlot: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialVelocityVoltage> for phx_DifferentialVelocityVoltage {
    fn from(_c: &controls::DifferentialVelocityVoltage) -> Self {
        Self {
            AverageVelocity: _c.average_velocity,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            AverageSlot: _c.average_slot,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DifferentialVoltage {
    pub AverageOutput: f64,
    pub DifferentialPosition: f64,
    pub EnableFOC: i32,
    pub DifferentialSlot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DifferentialVoltage> for phx_DifferentialVoltage {
    fn from(_c: &controls::DifferentialVoltage) -> Self {
        Self {
            AverageOutput: _c.average_output,
            DifferentialPosition: _c.differential_position,
            EnableFOC: _c.enable_foc as i32,
            DifferentialSlot: _c.differential_slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DutyCycleOut {
    pub Output: f64,
    pub EnableFOC: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DutyCycleOut> for phx_DutyCycleOut {
    fn from(_c: &controls::DutyCycleOut) -> Self {
        Self {
            Output: _c.output,
            EnableFOC: _c.enable_foc as i32,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DynamicMotionMagicDutyCycle {
    pub Position: f64,
    pub Velocity: f64,
    pub Acceleration: f64,
    pub Jerk: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DynamicMotionMagicDutyCycle> for phx_DynamicMotionMagicDutyCycle {
    fn from(_c: &controls::DynamicMotionMagicDutyCycle) -> Self {
        Self {
            Position: _c.position,
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            Jerk: _c.jerk,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DynamicMotionMagicExpoDutyCycle {
    pub Position: f64,
    pub kV: f64,
    pub kA: f64,
    pub Velocity: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DynamicMotionMagicExpoDutyCycle> for phx_DynamicMotionMagicExpoDutyCycle {
    fn from(_c: &controls::DynamicMotionMagicExpoDutyCycle) -> Self {
        Self {
            Position: _c.position,
            kV: _c.k_v,
            kA: _c.k_a,
            Velocity: _c.velocity,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DynamicMotionMagicExpoTorqueCurrentFOC {
    pub Position: f64,
    pub kV: f64,
    pub kA: f64,
    pub Velocity: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DynamicMotionMagicExpoTorqueCurrentFOC>
    for phx_DynamicMotionMagicExpoTorqueCurrentFOC
{
    fn from(_c: &controls::DynamicMotionMagicExpoTorqueCurrentFOC) -> Self {
        Self {
            Position: _c.position,
            kV: _c.k_v,
            kA: _c.k_a,
            Velocity: _c.velocity,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DynamicMotionMagicExpoVoltage {
    pub Position: f64,
    pub kV: f64,
    pub kA: f64,
    pub Velocity: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DynamicMotionMagicExpoVoltage> for phx_DynamicMotionMagicExpoVoltage {
    fn from(_c: &controls::DynamicMotionMagicExpoVoltage) -> Self {
        Self {
            Position: _c.position,
            kV: _c.k_v,
            kA: _c.k_a,
            Velocity: _c.velocity,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DynamicMotionMagicTorqueCurrentFOC {
    pub Position: f64,
    pub Velocity: f64,
    pub Acceleration: f64,
    pub Jerk: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DynamicMotionMagicTorqueCurrentFOC>
    for phx_DynamicMotionMagicTorqueCurrentFOC
{
    fn from(_c: &controls::DynamicMotionMagicTorqueCurrentFOC) -> Self {
        Self {
            Position: _c.position,
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            Jerk: _c.jerk,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_DynamicMotionMagicVoltage {
    pub Position: f64,
    pub Velocity: f64,
    pub Acceleration: f64,
    pub Jerk: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::DynamicMotionMagicVoltage> for phx_DynamicMotionMagicVoltage {
    fn from(_c: &controls::DynamicMotionMagicVoltage) -> Self {
        Self {
            Position: _c.position,
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            Jerk: _c.jerk,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_Follower {
    pub LeaderID: i32,
    pub MotorAlignment: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::Follower> for phx_Follower {
    fn from(_c: &controls::Follower) -> Self {
        Self {
            LeaderID: _c.leader_id,
            MotorAlignment: _c.motor_alignment.value(),
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicDutyCycle {
    pub Position: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicDutyCycle> for phx_MotionMagicDutyCycle {
    fn from(_c: &controls::MotionMagicDutyCycle) -> Self {
        Self {
            Position: _c.position,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicExpoDutyCycle {
    pub Position: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicExpoDutyCycle> for phx_MotionMagicExpoDutyCycle {
    fn from(_c: &controls::MotionMagicExpoDutyCycle) -> Self {
        Self {
            Position: _c.position,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicExpoTorqueCurrentFOC {
    pub Position: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicExpoTorqueCurrentFOC> for phx_MotionMagicExpoTorqueCurrentFOC {
    fn from(_c: &controls::MotionMagicExpoTorqueCurrentFOC) -> Self {
        Self {
            Position: _c.position,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicExpoVoltage {
    pub Position: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicExpoVoltage> for phx_MotionMagicExpoVoltage {
    fn from(_c: &controls::MotionMagicExpoVoltage) -> Self {
        Self {
            Position: _c.position,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicTorqueCurrentFOC {
    pub Position: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicTorqueCurrentFOC> for phx_MotionMagicTorqueCurrentFOC {
    fn from(_c: &controls::MotionMagicTorqueCurrentFOC) -> Self {
        Self {
            Position: _c.position,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicVelocityDutyCycle {
    pub Velocity: f64,
    pub Acceleration: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicVelocityDutyCycle> for phx_MotionMagicVelocityDutyCycle {
    fn from(_c: &controls::MotionMagicVelocityDutyCycle) -> Self {
        Self {
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicVelocityTorqueCurrentFOC {
    pub Velocity: f64,
    pub Acceleration: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicVelocityTorqueCurrentFOC>
    for phx_MotionMagicVelocityTorqueCurrentFOC
{
    fn from(_c: &controls::MotionMagicVelocityTorqueCurrentFOC) -> Self {
        Self {
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicVelocityVoltage {
    pub Velocity: f64,
    pub Acceleration: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicVelocityVoltage> for phx_MotionMagicVelocityVoltage {
    fn from(_c: &controls::MotionMagicVelocityVoltage) -> Self {
        Self {
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MotionMagicVoltage {
    pub Position: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MotionMagicVoltage> for phx_MotionMagicVoltage {
    fn from(_c: &controls::MotionMagicVoltage) -> Self {
        Self {
            Position: _c.position,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_MusicTone {
    pub AudioFrequency: f64,
    pub UpdateFreqHz: f64,
}

impl From<&controls::MusicTone> for phx_MusicTone {
    fn from(_c: &controls::MusicTone) -> Self {
        Self {
            AudioFrequency: _c.audio_frequency,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_NeutralOut {
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::NeutralOut> for phx_NeutralOut {
    fn from(_c: &controls::NeutralOut) -> Self {
        Self {
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_PositionDutyCycle {
    pub Position: f64,
    pub Velocity: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::PositionDutyCycle> for phx_PositionDutyCycle {
    fn from(_c: &controls::PositionDutyCycle) -> Self {
        Self {
            Position: _c.position,
            Velocity: _c.velocity,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_PositionTorqueCurrentFOC {
    pub Position: f64,
    pub Velocity: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::PositionTorqueCurrentFOC> for phx_PositionTorqueCurrentFOC {
    fn from(_c: &controls::PositionTorqueCurrentFOC) -> Self {
        Self {
            Position: _c.position,
            Velocity: _c.velocity,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_PositionVoltage {
    pub Position: f64,
    pub Velocity: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::PositionVoltage> for phx_PositionVoltage {
    fn from(_c: &controls::PositionVoltage) -> Self {
        Self {
            Position: _c.position,
            Velocity: _c.velocity,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_StaticBrake {
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::StaticBrake> for phx_StaticBrake {
    fn from(_c: &controls::StaticBrake) -> Self {
        Self {
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_StrictFollower {
    pub LeaderID: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::StrictFollower> for phx_StrictFollower {
    fn from(_c: &controls::StrictFollower) -> Self {
        Self {
            LeaderID: _c.leader_id,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_TorqueCurrentFOC {
    pub Output: f64,
    pub MaxAbsDutyCycle: f64,
    pub Deadband: f64,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::TorqueCurrentFOC> for phx_TorqueCurrentFOC {
    fn from(_c: &controls::TorqueCurrentFOC) -> Self {
        Self {
            Output: _c.output,
            MaxAbsDutyCycle: _c.max_abs_duty_cycle,
            Deadband: _c.deadband,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_VelocityDutyCycle {
    pub Velocity: f64,
    pub Acceleration: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::VelocityDutyCycle> for phx_VelocityDutyCycle {
    fn from(_c: &controls::VelocityDutyCycle) -> Self {
        Self {
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_VelocityTorqueCurrentFOC {
    pub Velocity: f64,
    pub Acceleration: f64,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideCoastDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::VelocityTorqueCurrentFOC> for phx_VelocityTorqueCurrentFOC {
    fn from(_c: &controls::VelocityTorqueCurrentFOC) -> Self {
        Self {
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideCoastDurNeutral: _c.override_coast_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_VelocityVoltage {
    pub Velocity: f64,
    pub Acceleration: f64,
    pub EnableFOC: i32,
    pub FeedForward: f64,
    pub Slot: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::VelocityVoltage> for phx_VelocityVoltage {
    fn from(_c: &controls::VelocityVoltage) -> Self {
        Self {
            Velocity: _c.velocity,
            Acceleration: _c.acceleration,
            EnableFOC: _c.enable_foc as i32,
            FeedForward: _c.feed_forward,
            Slot: _c.slot,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct phx_VoltageOut {
    pub Output: f64,
    pub EnableFOC: i32,
    pub OverrideBrakeDurNeutral: i32,
    pub LimitForwardMotion: i32,
    pub LimitReverseMotion: i32,
    pub IgnoreHardwareLimits: i32,
    pub IgnoreSoftwareLimits: i32,
    pub UseTimesync: i32,
    pub UpdateFreqHz: f64,
}

impl From<&controls::VoltageOut> for phx_VoltageOut {
    fn from(_c: &controls::VoltageOut) -> Self {
        Self {
            Output: _c.output,
            EnableFOC: _c.enable_foc as i32,
            OverrideBrakeDurNeutral: _c.override_brake_dur_neutral as i32,
            LimitForwardMotion: _c.limit_forward_motion as i32,
            LimitReverseMotion: _c.limit_reverse_motion as i32,
            IgnoreHardwareLimits: _c.ignore_hardware_limits as i32,
            IgnoreSoftwareLimits: _c.ignore_software_limits as i32,
            UseTimesync: _c.use_timesync as i32,
            UpdateFreqHz: _c.update_freq_hz,
        }
    }
}

/// Converts a request into its tag and boxed C payload for `phx_talonfx_set_control`.
pub fn control_payload(
    req: &controls::ControlRequest,
) -> (i32, Box<dyn std::any::Any>, *const std::ffi::c_void) {
    match req {
        controls::ControlRequest::EmptyControl => (0, Box::new(()), std::ptr::null()),
        controls::ControlRequest::CoastOut(x) => {
            let b = Box::new(phx_CoastOut::from(x));
            let p = &*b as *const phx_CoastOut as *const std::ffi::c_void;
            (1, b, p)
        }
        controls::ControlRequest::DifferentialDutyCycle(x) => {
            let b = Box::new(phx_DifferentialDutyCycle::from(x));
            let p = &*b as *const phx_DifferentialDutyCycle as *const std::ffi::c_void;
            (2, b, p)
        }
        controls::ControlRequest::DifferentialFollower(x) => {
            let b = Box::new(phx_DifferentialFollower::from(x));
            let p = &*b as *const phx_DifferentialFollower as *const std::ffi::c_void;
            (3, b, p)
        }
        controls::ControlRequest::DifferentialMotionMagicDutyCycle(x) => {
            let b = Box::new(phx_DifferentialMotionMagicDutyCycle::from(x));
            let p = &*b as *const phx_DifferentialMotionMagicDutyCycle as *const std::ffi::c_void;
            (4, b, p)
        }
        controls::ControlRequest::DifferentialMotionMagicExpoDutyCycle(x) => {
            let b = Box::new(phx_DifferentialMotionMagicExpoDutyCycle::from(x));
            let p =
                &*b as *const phx_DifferentialMotionMagicExpoDutyCycle as *const std::ffi::c_void;
            (5, b, p)
        }
        controls::ControlRequest::DifferentialMotionMagicExpoVoltage(x) => {
            let b = Box::new(phx_DifferentialMotionMagicExpoVoltage::from(x));
            let p = &*b as *const phx_DifferentialMotionMagicExpoVoltage as *const std::ffi::c_void;
            (6, b, p)
        }
        controls::ControlRequest::DifferentialMotionMagicVelocityDutyCycle(x) => {
            let b = Box::new(PhoenixDifferentialMotionMagicVelocityDutyCycle::from(x));
            let p = &*b as *const PhoenixDifferentialMotionMagicVelocityDutyCycle
                as *const std::ffi::c_void;
            (7, b, p)
        }
        controls::ControlRequest::DifferentialMotionMagicVelocityVoltage(x) => {
            let b = Box::new(phx_DifferentialMotionMagicVelocityVoltage::from(x));
            let p =
                &*b as *const phx_DifferentialMotionMagicVelocityVoltage as *const std::ffi::c_void;
            (8, b, p)
        }
        controls::ControlRequest::DifferentialMotionMagicVoltage(x) => {
            let b = Box::new(phx_DifferentialMotionMagicVoltage::from(x));
            let p = &*b as *const phx_DifferentialMotionMagicVoltage as *const std::ffi::c_void;
            (9, b, p)
        }
        controls::ControlRequest::DifferentialPositionDutyCycle(x) => {
            let b = Box::new(phx_DifferentialPositionDutyCycle::from(x));
            let p = &*b as *const phx_DifferentialPositionDutyCycle as *const std::ffi::c_void;
            (10, b, p)
        }
        controls::ControlRequest::DifferentialPositionVoltage(x) => {
            let b = Box::new(phx_DifferentialPositionVoltage::from(x));
            let p = &*b as *const phx_DifferentialPositionVoltage as *const std::ffi::c_void;
            (11, b, p)
        }
        controls::ControlRequest::DifferentialStrictFollower(x) => {
            let b = Box::new(phx_DifferentialStrictFollower::from(x));
            let p = &*b as *const phx_DifferentialStrictFollower as *const std::ffi::c_void;
            (12, b, p)
        }
        controls::ControlRequest::DifferentialVelocityDutyCycle(x) => {
            let b = Box::new(phx_DifferentialVelocityDutyCycle::from(x));
            let p = &*b as *const phx_DifferentialVelocityDutyCycle as *const std::ffi::c_void;
            (13, b, p)
        }
        controls::ControlRequest::DifferentialVelocityVoltage(x) => {
            let b = Box::new(phx_DifferentialVelocityVoltage::from(x));
            let p = &*b as *const phx_DifferentialVelocityVoltage as *const std::ffi::c_void;
            (14, b, p)
        }
        controls::ControlRequest::DifferentialVoltage(x) => {
            let b = Box::new(phx_DifferentialVoltage::from(x));
            let p = &*b as *const phx_DifferentialVoltage as *const std::ffi::c_void;
            (15, b, p)
        }
        controls::ControlRequest::DutyCycleOut(x) => {
            let b = Box::new(phx_DutyCycleOut::from(x));
            let p = &*b as *const phx_DutyCycleOut as *const std::ffi::c_void;
            (16, b, p)
        }
        controls::ControlRequest::DynamicMotionMagicDutyCycle(x) => {
            let b = Box::new(phx_DynamicMotionMagicDutyCycle::from(x));
            let p = &*b as *const phx_DynamicMotionMagicDutyCycle as *const std::ffi::c_void;
            (17, b, p)
        }
        controls::ControlRequest::DynamicMotionMagicExpoDutyCycle(x) => {
            let b = Box::new(phx_DynamicMotionMagicExpoDutyCycle::from(x));
            let p = &*b as *const phx_DynamicMotionMagicExpoDutyCycle as *const std::ffi::c_void;
            (18, b, p)
        }
        controls::ControlRequest::DynamicMotionMagicExpoTorqueCurrentFOC(x) => {
            let b = Box::new(phx_DynamicMotionMagicExpoTorqueCurrentFOC::from(x));
            let p =
                &*b as *const phx_DynamicMotionMagicExpoTorqueCurrentFOC as *const std::ffi::c_void;
            (19, b, p)
        }
        controls::ControlRequest::DynamicMotionMagicExpoVoltage(x) => {
            let b = Box::new(phx_DynamicMotionMagicExpoVoltage::from(x));
            let p = &*b as *const phx_DynamicMotionMagicExpoVoltage as *const std::ffi::c_void;
            (20, b, p)
        }
        controls::ControlRequest::DynamicMotionMagicTorqueCurrentFOC(x) => {
            let b = Box::new(phx_DynamicMotionMagicTorqueCurrentFOC::from(x));
            let p = &*b as *const phx_DynamicMotionMagicTorqueCurrentFOC as *const std::ffi::c_void;
            (21, b, p)
        }
        controls::ControlRequest::DynamicMotionMagicVoltage(x) => {
            let b = Box::new(phx_DynamicMotionMagicVoltage::from(x));
            let p = &*b as *const phx_DynamicMotionMagicVoltage as *const std::ffi::c_void;
            (22, b, p)
        }
        controls::ControlRequest::Follower(x) => {
            let b = Box::new(phx_Follower::from(x));
            let p = &*b as *const phx_Follower as *const std::ffi::c_void;
            (23, b, p)
        }
        controls::ControlRequest::MotionMagicDutyCycle(x) => {
            let b = Box::new(phx_MotionMagicDutyCycle::from(x));
            let p = &*b as *const phx_MotionMagicDutyCycle as *const std::ffi::c_void;
            (24, b, p)
        }
        controls::ControlRequest::MotionMagicExpoDutyCycle(x) => {
            let b = Box::new(phx_MotionMagicExpoDutyCycle::from(x));
            let p = &*b as *const phx_MotionMagicExpoDutyCycle as *const std::ffi::c_void;
            (25, b, p)
        }
        controls::ControlRequest::MotionMagicExpoTorqueCurrentFOC(x) => {
            let b = Box::new(phx_MotionMagicExpoTorqueCurrentFOC::from(x));
            let p = &*b as *const phx_MotionMagicExpoTorqueCurrentFOC as *const std::ffi::c_void;
            (26, b, p)
        }
        controls::ControlRequest::MotionMagicExpoVoltage(x) => {
            let b = Box::new(phx_MotionMagicExpoVoltage::from(x));
            let p = &*b as *const phx_MotionMagicExpoVoltage as *const std::ffi::c_void;
            (27, b, p)
        }
        controls::ControlRequest::MotionMagicTorqueCurrentFOC(x) => {
            let b = Box::new(phx_MotionMagicTorqueCurrentFOC::from(x));
            let p = &*b as *const phx_MotionMagicTorqueCurrentFOC as *const std::ffi::c_void;
            (28, b, p)
        }
        controls::ControlRequest::MotionMagicVelocityDutyCycle(x) => {
            let b = Box::new(phx_MotionMagicVelocityDutyCycle::from(x));
            let p = &*b as *const phx_MotionMagicVelocityDutyCycle as *const std::ffi::c_void;
            (29, b, p)
        }
        controls::ControlRequest::MotionMagicVelocityTorqueCurrentFOC(x) => {
            let b = Box::new(phx_MotionMagicVelocityTorqueCurrentFOC::from(x));
            let p =
                &*b as *const phx_MotionMagicVelocityTorqueCurrentFOC as *const std::ffi::c_void;
            (30, b, p)
        }
        controls::ControlRequest::MotionMagicVelocityVoltage(x) => {
            let b = Box::new(phx_MotionMagicVelocityVoltage::from(x));
            let p = &*b as *const phx_MotionMagicVelocityVoltage as *const std::ffi::c_void;
            (31, b, p)
        }
        controls::ControlRequest::MotionMagicVoltage(x) => {
            let b = Box::new(phx_MotionMagicVoltage::from(x));
            let p = &*b as *const phx_MotionMagicVoltage as *const std::ffi::c_void;
            (32, b, p)
        }
        controls::ControlRequest::MusicTone(x) => {
            let b = Box::new(phx_MusicTone::from(x));
            let p = &*b as *const phx_MusicTone as *const std::ffi::c_void;
            (33, b, p)
        }
        controls::ControlRequest::NeutralOut(x) => {
            let b = Box::new(phx_NeutralOut::from(x));
            let p = &*b as *const phx_NeutralOut as *const std::ffi::c_void;
            (34, b, p)
        }
        controls::ControlRequest::PositionDutyCycle(x) => {
            let b = Box::new(phx_PositionDutyCycle::from(x));
            let p = &*b as *const phx_PositionDutyCycle as *const std::ffi::c_void;
            (35, b, p)
        }
        controls::ControlRequest::PositionTorqueCurrentFOC(x) => {
            let b = Box::new(phx_PositionTorqueCurrentFOC::from(x));
            let p = &*b as *const phx_PositionTorqueCurrentFOC as *const std::ffi::c_void;
            (36, b, p)
        }
        controls::ControlRequest::PositionVoltage(x) => {
            let b = Box::new(phx_PositionVoltage::from(x));
            let p = &*b as *const phx_PositionVoltage as *const std::ffi::c_void;
            (37, b, p)
        }
        controls::ControlRequest::StaticBrake(x) => {
            let b = Box::new(phx_StaticBrake::from(x));
            let p = &*b as *const phx_StaticBrake as *const std::ffi::c_void;
            (38, b, p)
        }
        controls::ControlRequest::StrictFollower(x) => {
            let b = Box::new(phx_StrictFollower::from(x));
            let p = &*b as *const phx_StrictFollower as *const std::ffi::c_void;
            (39, b, p)
        }
        controls::ControlRequest::TorqueCurrentFOC(x) => {
            let b = Box::new(phx_TorqueCurrentFOC::from(x));
            let p = &*b as *const phx_TorqueCurrentFOC as *const std::ffi::c_void;
            (40, b, p)
        }
        controls::ControlRequest::VelocityDutyCycle(x) => {
            let b = Box::new(phx_VelocityDutyCycle::from(x));
            let p = &*b as *const phx_VelocityDutyCycle as *const std::ffi::c_void;
            (41, b, p)
        }
        controls::ControlRequest::VelocityTorqueCurrentFOC(x) => {
            let b = Box::new(phx_VelocityTorqueCurrentFOC::from(x));
            let p = &*b as *const phx_VelocityTorqueCurrentFOC as *const std::ffi::c_void;
            (42, b, p)
        }
        controls::ControlRequest::VelocityVoltage(x) => {
            let b = Box::new(phx_VelocityVoltage::from(x));
            let p = &*b as *const phx_VelocityVoltage as *const std::ffi::c_void;
            (43, b, p)
        }
        controls::ControlRequest::VoltageOut(x) => {
            let b = Box::new(phx_VoltageOut::from(x));
            let p = &*b as *const phx_VoltageOut as *const std::ffi::c_void;
            (44, b, p)
        }
    }
}

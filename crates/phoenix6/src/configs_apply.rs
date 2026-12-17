// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (configs and the Core<Device> configurators). Do not edit by hand.
//! Which device each config group applies to (the C++ `<Device>Configurator::Apply` overloads).

use crate::configs::*;
use crate::hardware::DeviceConfigs;

/// A config group or a whole device configuration that a configurator can apply.
pub trait Configuration: Copy + std::fmt::Debug + 'static {
    /// Index of this config type (the shim's `phx_ConfigKind`).
    const KIND: i32;
    /// Writes these configs into a device's stored configuration; false if the device has no such configs.
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool;
    /// Reads these configs back from a device's stored configuration (the C++ `Refresh`).
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool;
    /// The flattened C payload for the shim.
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any>;
}

impl Configuration for AudioConfigs {
    const KIND: i32 = 0;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.audio = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.audio;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_AudioConfigs::from(self))
    }
}

impl Configuration for ClosedLoopGeneralConfigs {
    const KIND: i32 = 1;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.closed_loop_general = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.closed_loop_general;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_ClosedLoopGeneralConfigs::from(self))
    }
}

impl Configuration for ClosedLoopRampsConfigs {
    const KIND: i32 = 2;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.closed_loop_ramps = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.closed_loop_ramps;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_ClosedLoopRampsConfigs::from(self))
    }
}

impl Configuration for CurrentLimitsConfigs {
    const KIND: i32 = 3;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.current_limits = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.current_limits;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_CurrentLimitsConfigs::from(self))
    }
}

impl Configuration for CustomParamsConfigs {
    const KIND: i32 = 4;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.custom_params = *self;
                true
            }
            DeviceConfigs::CANcoder(c) => {
                c.custom_params = *self;
                true
            }
            DeviceConfigs::CANrange(c) => {
                c.custom_params = *self;
                true
            }
            DeviceConfigs::Pigeon2(c) => {
                c.custom_params = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.custom_params;
                true
            }
            DeviceConfigs::CANcoder(c) => {
                *self = c.custom_params;
                true
            }
            DeviceConfigs::CANrange(c) => {
                *self = c.custom_params;
                true
            }
            DeviceConfigs::Pigeon2(c) => {
                *self = c.custom_params;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_CustomParamsConfigs::from(self))
    }
}

impl Configuration for DifferentialConstantsConfigs {
    const KIND: i32 = 5;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.differential_constants = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.differential_constants;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_DifferentialConstantsConfigs::from(
            self,
        ))
    }
}

impl Configuration for DifferentialSensorsConfigs {
    const KIND: i32 = 6;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.differential_sensors = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.differential_sensors;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_DifferentialSensorsConfigs::from(self))
    }
}

impl Configuration for FeedbackConfigs {
    const KIND: i32 = 7;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.feedback = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.feedback;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_FeedbackConfigs::from(self))
    }
}

impl Configuration for FovParamsConfigs {
    const KIND: i32 = 8;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                c.fov_params = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                *self = c.fov_params;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_FovParamsConfigs::from(self))
    }
}

impl Configuration for GyroTrimConfigs {
    const KIND: i32 = 9;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                c.gyro_trim = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                *self = c.gyro_trim;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_GyroTrimConfigs::from(self))
    }
}

impl Configuration for HardwareLimitSwitchConfigs {
    const KIND: i32 = 10;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.hardware_limit_switch = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.hardware_limit_switch;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_HardwareLimitSwitchConfigs::from(self))
    }
}

impl Configuration for MagnetSensorConfigs {
    const KIND: i32 = 11;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANcoder(c) => {
                c.magnet_sensor = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANcoder(c) => {
                *self = c.magnet_sensor;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_MagnetSensorConfigs::from(self))
    }
}

impl Configuration for MotionMagicConfigs {
    const KIND: i32 = 12;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.motion_magic = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.motion_magic;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_MotionMagicConfigs::from(self))
    }
}

impl Configuration for MotorOutputConfigs {
    const KIND: i32 = 13;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.motor_output = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.motor_output;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_MotorOutputConfigs::from(self))
    }
}

impl Configuration for MountPoseConfigs {
    const KIND: i32 = 14;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                c.mount_pose = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                *self = c.mount_pose;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_MountPoseConfigs::from(self))
    }
}

impl Configuration for OpenLoopRampsConfigs {
    const KIND: i32 = 15;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.open_loop_ramps = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.open_loop_ramps;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_OpenLoopRampsConfigs::from(self))
    }
}

impl Configuration for Pigeon2FeaturesConfigs {
    const KIND: i32 = 16;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                c.pigeon2_features = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                *self = c.pigeon2_features;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_Pigeon2FeaturesConfigs::from(self))
    }
}

impl Configuration for ProximityParamsConfigs {
    const KIND: i32 = 17;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                c.proximity_params = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                *self = c.proximity_params;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_ProximityParamsConfigs::from(self))
    }
}

impl Configuration for Slot0Configs {
    const KIND: i32 = 18;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.slot0 = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.slot0;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_Slot0Configs::from(self))
    }
}

impl Configuration for Slot1Configs {
    const KIND: i32 = 19;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.slot1 = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.slot1;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_Slot1Configs::from(self))
    }
}

impl Configuration for Slot2Configs {
    const KIND: i32 = 20;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.slot2 = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.slot2;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_Slot2Configs::from(self))
    }
}

impl Configuration for SoftwareLimitSwitchConfigs {
    const KIND: i32 = 21;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.software_limit_switch = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.software_limit_switch;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_SoftwareLimitSwitchConfigs::from(self))
    }
}

impl Configuration for ToFParamsConfigs {
    const KIND: i32 = 22;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                c.tof_params = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                *self = c.tof_params;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_ToFParamsConfigs::from(self))
    }
}

impl Configuration for TorqueCurrentConfigs {
    const KIND: i32 = 23;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.torque_current = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.torque_current;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_TorqueCurrentConfigs::from(self))
    }
}

impl Configuration for VoltageConfigs {
    const KIND: i32 = 24;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                c.voltage = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = c.voltage;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_VoltageConfigs::from(self))
    }
}

impl Configuration for TalonFXConfiguration {
    const KIND: i32 = 25;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *c = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::TalonFX(c) => {
                *self = *c;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_TalonFXConfiguration::from(self))
    }
}

impl Configuration for CANcoderConfiguration {
    const KIND: i32 = 26;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANcoder(c) => {
                *c = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANcoder(c) => {
                *self = *c;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_CANcoderConfiguration::from(self))
    }
}

impl Configuration for CANrangeConfiguration {
    const KIND: i32 = 27;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                *c = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::CANrange(c) => {
                *self = *c;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_CANrangeConfiguration::from(self))
    }
}

impl Configuration for Pigeon2Configuration {
    const KIND: i32 = 28;
    fn apply_to(&self, device: &mut DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                *c = *self;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    fn refresh_from(&mut self, device: &DeviceConfigs) -> bool {
        match device {
            DeviceConfigs::Pigeon2(c) => {
                *self = *c;
                true
            }
            #[allow(unreachable_patterns)]
            _ => false,
        }
    }
    #[cfg(feature = "roborio")]
    fn to_ffi(&self) -> Box<dyn std::any::Any> {
        Box::new(crate::ffi_types::phx_Pigeon2Configuration::from(self))
    }
}

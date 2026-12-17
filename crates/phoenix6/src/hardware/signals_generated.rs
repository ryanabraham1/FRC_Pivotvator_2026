// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (ctre/phoenix6/core/Core*.hpp). Do not edit by hand.
//! The status signal getters of each device (`Get<Signal>(bool refresh = true)`).

#![allow(clippy::doc_lazy_continuation, clippy::doc_overindented_list_items)]

use super::{CANcoder, CANrange, Pigeon2, TalonFX};
use crate::signals::*;
use crate::status_signal::StatusSignal;

/// Signal indices of the TalonFX (the order of the C++ getters; the shim uses the same).
pub mod talonfx_signal {
    /// GetVersionMajor
    pub const VERSION_MAJOR: i32 = 0;
    /// GetVersionMinor
    pub const VERSION_MINOR: i32 = 1;
    /// GetVersionBugfix
    pub const VERSION_BUGFIX: i32 = 2;
    /// GetVersionBuild
    pub const VERSION_BUILD: i32 = 3;
    /// GetVersion
    pub const VERSION: i32 = 4;
    /// GetFaultField
    pub const FAULT_FIELD: i32 = 5;
    /// GetStickyFaultField
    pub const STICKY_FAULT_FIELD: i32 = 6;
    /// GetMotorVoltage
    pub const MOTOR_VOLTAGE: i32 = 7;
    /// GetForwardLimit
    pub const FORWARD_LIMIT: i32 = 8;
    /// GetReverseLimit
    pub const REVERSE_LIMIT: i32 = 9;
    /// GetAppliedRotorPolarity
    pub const APPLIED_ROTOR_POLARITY: i32 = 10;
    /// GetDutyCycle
    pub const DUTY_CYCLE: i32 = 11;
    /// GetTorqueCurrent
    pub const TORQUE_CURRENT: i32 = 12;
    /// GetStatorCurrent
    pub const STATOR_CURRENT: i32 = 13;
    /// GetSupplyCurrent
    pub const SUPPLY_CURRENT: i32 = 14;
    /// GetSupplyVoltage
    pub const SUPPLY_VOLTAGE: i32 = 15;
    /// GetDeviceTemp
    pub const DEVICE_TEMP: i32 = 16;
    /// GetProcessorTemp
    pub const PROCESSOR_TEMP: i32 = 17;
    /// GetRotorVelocity
    pub const ROTOR_VELOCITY: i32 = 18;
    /// GetRotorPosition
    pub const ROTOR_POSITION: i32 = 19;
    /// GetVelocity
    pub const VELOCITY: i32 = 20;
    /// GetPosition
    pub const POSITION: i32 = 21;
    /// GetAcceleration
    pub const ACCELERATION: i32 = 22;
    /// GetControlMode
    pub const CONTROL_MODE: i32 = 23;
    /// GetMotionMagicAtTarget
    pub const MOTION_MAGIC_AT_TARGET: i32 = 24;
    /// GetMotionMagicIsRunning
    pub const MOTION_MAGIC_IS_RUNNING: i32 = 25;
    /// GetRobotEnable
    pub const ROBOT_ENABLE: i32 = 26;
    /// GetDeviceEnable
    pub const DEVICE_ENABLE: i32 = 27;
    /// GetClosedLoopSlot
    pub const CLOSED_LOOP_SLOT: i32 = 28;
    /// GetMotorOutputStatus
    pub const MOTOR_OUTPUT_STATUS: i32 = 29;
    /// GetDifferentialControlMode
    pub const DIFFERENTIAL_CONTROL_MODE: i32 = 30;
    /// GetDifferentialAverageVelocity
    pub const DIFFERENTIAL_AVERAGE_VELOCITY: i32 = 31;
    /// GetDifferentialAveragePosition
    pub const DIFFERENTIAL_AVERAGE_POSITION: i32 = 32;
    /// GetDifferentialDifferenceVelocity
    pub const DIFFERENTIAL_DIFFERENCE_VELOCITY: i32 = 33;
    /// GetDifferentialDifferencePosition
    pub const DIFFERENTIAL_DIFFERENCE_POSITION: i32 = 34;
    /// GetDifferentialClosedLoopSlot
    pub const DIFFERENTIAL_CLOSED_LOOP_SLOT: i32 = 35;
    /// GetMotorKT
    pub const MOTOR_KT: i32 = 36;
    /// GetMotorKV
    pub const MOTOR_KV: i32 = 37;
    /// GetMotorStallCurrent
    pub const MOTOR_STALL_CURRENT: i32 = 38;
    /// GetBridgeOutput
    pub const BRIDGE_OUTPUT: i32 = 39;
    /// GetIsProLicensed
    pub const IS_PRO_LICENSED: i32 = 40;
    /// GetAncillaryDeviceTemp
    pub const ANCILLARY_DEVICE_TEMP: i32 = 41;
    /// GetConnectedMotor
    pub const CONNECTED_MOTOR: i32 = 42;
    /// GetFault_Hardware
    pub const FAULT_HARDWARE: i32 = 43;
    /// GetStickyFault_Hardware
    pub const STICKY_FAULT_HARDWARE: i32 = 44;
    /// GetFault_ProcTemp
    pub const FAULT_PROC_TEMP: i32 = 45;
    /// GetStickyFault_ProcTemp
    pub const STICKY_FAULT_PROC_TEMP: i32 = 46;
    /// GetFault_DeviceTemp
    pub const FAULT_DEVICE_TEMP: i32 = 47;
    /// GetStickyFault_DeviceTemp
    pub const STICKY_FAULT_DEVICE_TEMP: i32 = 48;
    /// GetFault_Undervoltage
    pub const FAULT_UNDERVOLTAGE: i32 = 49;
    /// GetStickyFault_Undervoltage
    pub const STICKY_FAULT_UNDERVOLTAGE: i32 = 50;
    /// GetFault_BootDuringEnable
    pub const FAULT_BOOT_DURING_ENABLE: i32 = 51;
    /// GetStickyFault_BootDuringEnable
    pub const STICKY_FAULT_BOOT_DURING_ENABLE: i32 = 52;
    /// GetFault_UnlicensedFeatureInUse
    pub const FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 53;
    /// GetStickyFault_UnlicensedFeatureInUse
    pub const STICKY_FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 54;
    /// GetFault_BridgeBrownout
    pub const FAULT_BRIDGE_BROWNOUT: i32 = 55;
    /// GetStickyFault_BridgeBrownout
    pub const STICKY_FAULT_BRIDGE_BROWNOUT: i32 = 56;
    /// GetFault_RemoteSensorReset
    pub const FAULT_REMOTE_SENSOR_RESET: i32 = 57;
    /// GetStickyFault_RemoteSensorReset
    pub const STICKY_FAULT_REMOTE_SENSOR_RESET: i32 = 58;
    /// GetFault_MissingDifferentialFX
    pub const FAULT_MISSING_DIFFERENTIAL_FX: i32 = 59;
    /// GetStickyFault_MissingDifferentialFX
    pub const STICKY_FAULT_MISSING_DIFFERENTIAL_FX: i32 = 60;
    /// GetFault_RemoteSensorPosOverflow
    pub const FAULT_REMOTE_SENSOR_POS_OVERFLOW: i32 = 61;
    /// GetStickyFault_RemoteSensorPosOverflow
    pub const STICKY_FAULT_REMOTE_SENSOR_POS_OVERFLOW: i32 = 62;
    /// GetFault_OverSupplyV
    pub const FAULT_OVER_SUPPLY_V: i32 = 63;
    /// GetStickyFault_OverSupplyV
    pub const STICKY_FAULT_OVER_SUPPLY_V: i32 = 64;
    /// GetFault_UnstableSupplyV
    pub const FAULT_UNSTABLE_SUPPLY_V: i32 = 65;
    /// GetStickyFault_UnstableSupplyV
    pub const STICKY_FAULT_UNSTABLE_SUPPLY_V: i32 = 66;
    /// GetFault_ReverseHardLimit
    pub const FAULT_REVERSE_HARD_LIMIT: i32 = 67;
    /// GetStickyFault_ReverseHardLimit
    pub const STICKY_FAULT_REVERSE_HARD_LIMIT: i32 = 68;
    /// GetFault_ForwardHardLimit
    pub const FAULT_FORWARD_HARD_LIMIT: i32 = 69;
    /// GetStickyFault_ForwardHardLimit
    pub const STICKY_FAULT_FORWARD_HARD_LIMIT: i32 = 70;
    /// GetFault_ReverseSoftLimit
    pub const FAULT_REVERSE_SOFT_LIMIT: i32 = 71;
    /// GetStickyFault_ReverseSoftLimit
    pub const STICKY_FAULT_REVERSE_SOFT_LIMIT: i32 = 72;
    /// GetFault_ForwardSoftLimit
    pub const FAULT_FORWARD_SOFT_LIMIT: i32 = 73;
    /// GetStickyFault_ForwardSoftLimit
    pub const STICKY_FAULT_FORWARD_SOFT_LIMIT: i32 = 74;
    /// GetFault_MissingSoftLimitRemote
    pub const FAULT_MISSING_SOFT_LIMIT_REMOTE: i32 = 75;
    /// GetStickyFault_MissingSoftLimitRemote
    pub const STICKY_FAULT_MISSING_SOFT_LIMIT_REMOTE: i32 = 76;
    /// GetFault_MissingHardLimitRemote
    pub const FAULT_MISSING_HARD_LIMIT_REMOTE: i32 = 77;
    /// GetStickyFault_MissingHardLimitRemote
    pub const STICKY_FAULT_MISSING_HARD_LIMIT_REMOTE: i32 = 78;
    /// GetFault_RemoteSensorDataInvalid
    pub const FAULT_REMOTE_SENSOR_DATA_INVALID: i32 = 79;
    /// GetStickyFault_RemoteSensorDataInvalid
    pub const STICKY_FAULT_REMOTE_SENSOR_DATA_INVALID: i32 = 80;
    /// GetFault_FusedSensorOutOfSync
    pub const FAULT_FUSED_SENSOR_OUT_OF_SYNC: i32 = 81;
    /// GetStickyFault_FusedSensorOutOfSync
    pub const STICKY_FAULT_FUSED_SENSOR_OUT_OF_SYNC: i32 = 82;
    /// GetFault_StatorCurrLimit
    pub const FAULT_STATOR_CURR_LIMIT: i32 = 83;
    /// GetStickyFault_StatorCurrLimit
    pub const STICKY_FAULT_STATOR_CURR_LIMIT: i32 = 84;
    /// GetFault_SupplyCurrLimit
    pub const FAULT_SUPPLY_CURR_LIMIT: i32 = 85;
    /// GetStickyFault_SupplyCurrLimit
    pub const STICKY_FAULT_SUPPLY_CURR_LIMIT: i32 = 86;
    /// GetFault_UsingFusedCANcoderWhileUnlicensed
    pub const FAULT_USING_FUSED_CANCODER_WHILE_UNLICENSED: i32 = 87;
    /// GetStickyFault_UsingFusedCANcoderWhileUnlicensed
    pub const STICKY_FAULT_USING_FUSED_CANCODER_WHILE_UNLICENSED: i32 = 88;
    /// GetFault_StaticBrakeDisabled
    pub const FAULT_STATIC_BRAKE_DISABLED: i32 = 89;
    /// GetStickyFault_StaticBrakeDisabled
    pub const STICKY_FAULT_STATIC_BRAKE_DISABLED: i32 = 90;
    /// GetFault_RotorFault1
    pub const FAULT_ROTOR_FAULT1: i32 = 91;
    /// GetStickyFault_RotorFault1
    pub const STICKY_FAULT_ROTOR_FAULT1: i32 = 92;
    /// GetFault_RotorFault2
    pub const FAULT_ROTOR_FAULT2: i32 = 93;
    /// GetStickyFault_RotorFault2
    pub const STICKY_FAULT_ROTOR_FAULT2: i32 = 94;
    /// GetClosedLoopProportionalOutput
    pub const CLOSED_LOOP_PROPORTIONAL_OUTPUT: i32 = 95;
    /// GetClosedLoopIntegratedOutput
    pub const CLOSED_LOOP_INTEGRATED_OUTPUT: i32 = 96;
    /// GetClosedLoopFeedForward
    pub const CLOSED_LOOP_FEED_FORWARD: i32 = 97;
    /// GetClosedLoopDerivativeOutput
    pub const CLOSED_LOOP_DERIVATIVE_OUTPUT: i32 = 98;
    /// GetClosedLoopOutput
    pub const CLOSED_LOOP_OUTPUT: i32 = 99;
    /// GetClosedLoopReference
    pub const CLOSED_LOOP_REFERENCE: i32 = 100;
    /// GetClosedLoopReferenceSlope
    pub const CLOSED_LOOP_REFERENCE_SLOPE: i32 = 101;
    /// GetClosedLoopError
    pub const CLOSED_LOOP_ERROR: i32 = 102;
    /// GetDifferentialOutput
    pub const DIFFERENTIAL_OUTPUT: i32 = 103;
    /// GetDifferentialClosedLoopProportionalOutput
    pub const DIFFERENTIAL_CLOSED_LOOP_PROPORTIONAL_OUTPUT: i32 = 104;
    /// GetDifferentialClosedLoopIntegratedOutput
    pub const DIFFERENTIAL_CLOSED_LOOP_INTEGRATED_OUTPUT: i32 = 105;
    /// GetDifferentialClosedLoopFeedForward
    pub const DIFFERENTIAL_CLOSED_LOOP_FEED_FORWARD: i32 = 106;
    /// GetDifferentialClosedLoopDerivativeOutput
    pub const DIFFERENTIAL_CLOSED_LOOP_DERIVATIVE_OUTPUT: i32 = 107;
    /// GetDifferentialClosedLoopOutput
    pub const DIFFERENTIAL_CLOSED_LOOP_OUTPUT: i32 = 108;
    /// GetDifferentialClosedLoopReference
    pub const DIFFERENTIAL_CLOSED_LOOP_REFERENCE: i32 = 109;
    /// GetDifferentialClosedLoopReferenceSlope
    pub const DIFFERENTIAL_CLOSED_LOOP_REFERENCE_SLOPE: i32 = 110;
    /// GetDifferentialClosedLoopError
    pub const DIFFERENTIAL_CLOSED_LOOP_ERROR: i32 = 111;
}

impl TalonFX {
    /// App Major Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMajor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_major(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(0, "VersionMajor", "", 4.0, refresh)
    }

    /// App Minor Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMinor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_minor(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(1, "VersionMinor", "", 4.0, refresh)
    }

    /// App Bugfix Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBugfix Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_bugfix(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(2, "VersionBugfix", "", 4.0, refresh)
    }

    /// App Build Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBuild Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_build(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(3, "VersionBuild", "", 4.0, refresh)
    }

    /// Full Version of firmware in device.  The format is a four
    /// byte value.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Version Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(4, "Version", "", 4.0, refresh)
    }

    /// Integer representing all fault flags reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetFault_*() methods
    /// instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns FaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(5, "FaultField", "", 4.0, refresh)
    }

    /// Integer representing all (persistent) sticky fault flags
    /// reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetStickyFault_*()
    /// methods instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(6, "StickyFaultField", "", 4.0, refresh)
    }

    /// The applied (output) motor voltage.
    ///
    /// - Minimum Value: -40.96
    /// - Maximum Value: 40.95
    /// - Default Value: 0
    /// - Units: V
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotorVoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motor_voltage(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(7, "MotorVoltage", "V", 100.0, refresh)
    }

    /// Forward Limit Pin.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ForwardLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_forward_limit(&self, refresh: bool) -> StatusSignal<ForwardLimitValue> {
        self.signal(8, "ForwardLimit", "", 100.0, refresh)
    }

    /// Reverse Limit Pin.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ReverseLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_reverse_limit(&self, refresh: bool) -> StatusSignal<ReverseLimitValue> {
        self.signal(9, "ReverseLimit", "", 100.0, refresh)
    }

    /// The applied rotor polarity as seen from the front of the
    /// motor.  This typically is determined by the Inverted config, but
    /// can be overridden if using Follower features.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AppliedRotorPolarity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_applied_rotor_polarity(
        &self,
        refresh: bool,
    ) -> StatusSignal<AppliedRotorPolarityValue> {
        self.signal(10, "AppliedRotorPolarity", "", 100.0, refresh)
    }

    /// The applied motor duty cycle.
    ///
    /// - Minimum Value: -2.0
    /// - Maximum Value: 1.9990234375
    /// - Default Value: 0
    /// - Units: fractional
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DutyCycle Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_duty_cycle(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(11, "DutyCycle", "fractional", 100.0, refresh)
    }

    /// Current corresponding to the torque output by the motor.
    /// Similar to StatorCurrent. Users will likely prefer this current to
    /// calculate the applied torque to the rotor.
    ///
    /// Stator current where positive current means torque is
    /// applied in the forward direction as determined by the Inverted
    /// setting.
    ///
    /// - Minimum Value: -327.68
    /// - Maximum Value: 327.67
    /// - Default Value: 0
    /// - Units: A
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns TorqueCurrent Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_torque_current(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(12, "TorqueCurrent", "A", 100.0, refresh)
    }

    /// Current corresponding to the stator windings. Similar to
    /// TorqueCurrent. Users will likely prefer TorqueCurrent over
    /// StatorCurrent.
    ///
    /// Stator current where Positive current indicates motoring
    /// regardless of direction. Negative current indicates regenerative
    /// braking regardless of direction.
    ///
    /// - Minimum Value: -327.68
    /// - Maximum Value: 327.66
    /// - Default Value: 0
    /// - Units: A
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StatorCurrent Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_stator_current(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(13, "StatorCurrent", "A", 4.0, refresh)
    }

    /// Measured supply side current.
    ///
    /// - Minimum Value: -327.68
    /// - Maximum Value: 327.66
    /// - Default Value: 0
    /// - Units: A
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns SupplyCurrent Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_supply_current(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(14, "SupplyCurrent", "A", 4.0, refresh)
    }

    /// Measured supply voltage to the device.
    ///
    /// - Minimum Value: 4
    /// - Maximum Value: 29.575
    /// - Default Value: 4
    /// - Units: V
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns SupplyVoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_supply_voltage(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(15, "SupplyVoltage", "V", 4.0, refresh)
    }

    /// Temperature of device.
    ///
    /// This is the temperature that the device measures itself to
    /// be at. Similar to Processor Temperature.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 255.0
    /// - Default Value: 0
    /// - Units: ℃
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DeviceTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_device_temp(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(16, "DeviceTemp", "℃", 4.0, refresh)
    }

    /// Temperature of the processor.
    ///
    /// This is the temperature that the processor measures itself
    /// to be at. Similar to Device Temperature.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 255.0
    /// - Default Value: 0
    /// - Units: ℃
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ProcessorTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_processor_temp(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(17, "ProcessorTemp", "℃", 4.0, refresh)
    }

    /// Velocity of the motor rotor. This velocity is not affected
    /// by any feedback configs.
    ///
    /// - Minimum Value: -512.0
    /// - Maximum Value: 511.998046875
    /// - Default Value: 0
    /// - Units: rotations per second
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RotorVelocity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_rotor_velocity(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(18, "RotorVelocity", "rotations per second", 4.0, refresh)
    }

    /// Position of the motor rotor. This position is only affected
    /// by the RotorOffset config and calls to setPosition.
    ///
    /// - Minimum Value: -16384.0
    /// - Maximum Value: 16383.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RotorPosition Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_rotor_position(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(19, "RotorPosition", "rotations", 4.0, refresh)
    }

    /// Velocity of the device in mechanism rotations per second.
    /// This can be the velocity of a remote sensor and is affected by the
    /// RotorToSensorRatio and SensorToMechanismRatio configs.
    ///
    /// - Minimum Value: -512.0
    /// - Maximum Value: 511.998046875
    /// - Default Value: 0
    /// - Units: rotations per second
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Velocity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_velocity(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(20, "Velocity", "rotations per second", 50.0, refresh)
    }

    /// Position of the device in mechanism rotations. This can be
    /// the position of a remote sensor and is affected by the
    /// RotorToSensorRatio and SensorToMechanismRatio configs, as well as
    /// calls to setPosition.
    ///
    /// - Minimum Value: -16384.0
    /// - Maximum Value: 16383.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Position Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_position(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(21, "Position", "rotations", 50.0, refresh)
    }

    /// Acceleration of the device in mechanism rotations per
    /// second². This can be the acceleration of a remote sensor and is
    /// affected by the RotorToSensorRatio and SensorToMechanismRatio
    /// configs.
    ///
    /// - Minimum Value: -2048.0
    /// - Maximum Value: 2047.75
    /// - Default Value: 0
    /// - Units: rotations per second²
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Acceleration Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_acceleration(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(22, "Acceleration", "rotations per second²", 50.0, refresh)
    }

    /// The active control mode of the motor controller.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ControlMode Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_control_mode(&self, refresh: bool) -> StatusSignal<ControlModeValue> {
        self.signal(23, "ControlMode", "", 4.0, refresh)
    }

    /// Check if the Motion Magic® profile has reached the target.
    /// This is equivalent to checking that MotionMagicIsRunning, the
    /// ClosedLoopReference is the target, and the ClosedLoopReferenceSlope
    /// is 0.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotionMagicAtTarget Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motion_magic_at_target(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(24, "MotionMagicAtTarget", "", 4.0, refresh)
    }

    /// Check if Motion Magic® is running.  This is equivalent to
    /// checking that the reported control mode is a Motion Magic® based
    /// mode.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotionMagicIsRunning Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motion_magic_is_running(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(25, "MotionMagicIsRunning", "", 4.0, refresh)
    }

    /// Indicates if the robot is enabled.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RobotEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_robot_enable(&self, refresh: bool) -> StatusSignal<RobotEnableValue> {
        self.signal(26, "RobotEnable", "", 4.0, refresh)
    }

    /// Indicates if device is actuator enabled.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DeviceEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_device_enable(&self, refresh: bool) -> StatusSignal<DeviceEnableValue> {
        self.signal(27, "DeviceEnable", "", 4.0, refresh)
    }

    /// The slot that the closed-loop PID is using.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 2
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopSlot Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_slot(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(28, "ClosedLoopSlot", "", 4.0, refresh)
    }

    /// Assess the status of the motor output with respect to load
    /// and supply.
    ///
    /// This routine can be used to determine the general status
    /// of motor commutation.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotorOutputStatus Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motor_output_status(&self, refresh: bool) -> StatusSignal<MotorOutputStatusValue> {
        self.signal(29, "MotorOutputStatus", "", 4.0, refresh)
    }

    /// The active control mode of the differential controller.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialControlMode Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_control_mode(
        &self,
        refresh: bool,
    ) -> StatusSignal<DifferentialControlModeValue> {
        self.signal(30, "DifferentialControlMode", "", 100.0, refresh)
    }

    /// Average component of the differential velocity of device.
    ///
    /// - Minimum Value: -512.0
    /// - Maximum Value: 511.998046875
    /// - Default Value: 0
    /// - Units: rotations per second
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialAverageVelocity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_average_velocity(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(
            31,
            "DifferentialAverageVelocity",
            "rotations per second",
            4.0,
            refresh,
        )
    }

    /// Average component of the differential position of device.
    ///
    /// - Minimum Value: -16384.0
    /// - Maximum Value: 16383.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialAveragePosition Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_average_position(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(32, "DifferentialAveragePosition", "rotations", 4.0, refresh)
    }

    /// Difference component of the differential velocity of device.
    ///
    /// - Minimum Value: -512.0
    /// - Maximum Value: 511.998046875
    /// - Default Value: 0
    /// - Units: rotations per second
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialDifferenceVelocity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_difference_velocity(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(
            33,
            "DifferentialDifferenceVelocity",
            "rotations per second",
            4.0,
            refresh,
        )
    }

    /// Difference component of the differential position of device.
    ///
    /// - Minimum Value: -16384.0
    /// - Maximum Value: 16383.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialDifferencePosition Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_difference_position(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(
            34,
            "DifferentialDifferencePosition",
            "rotations",
            4.0,
            refresh,
        )
    }

    /// The slot that the closed-loop differential PID is using.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 2
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopSlot Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_slot(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(35, "DifferentialClosedLoopSlot", "", 4.0, refresh)
    }

    /// The torque constant (K_T) of the motor.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 0.025500000000000002
    /// - Default Value: 0
    /// - Units: Nm/A
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotorKT Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motor_kt(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(36, "MotorKT", "Nm/A", 4.0, refresh)
    }

    /// The velocity constant (K_V) of the motor.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 2047.0
    /// - Default Value: 0
    /// - Units: RPM/V
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotorKV Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motor_kv(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(37, "MotorKV", "RPM/V", 4.0, refresh)
    }

    /// The stall current of the motor at 12 V output.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 1023.0
    /// - Default Value: 0
    /// - Units: A
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MotorStallCurrent Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_motor_stall_current(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(38, "MotorStallCurrent", "A", 4.0, refresh)
    }

    /// The applied output of the bridge.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns BridgeOutput Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_bridge_output(&self, refresh: bool) -> StatusSignal<BridgeOutputValue> {
        self.signal(39, "BridgeOutput", "", 100.0, refresh)
    }

    /// Whether the device is Phoenix Pro licensed.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns IsProLicensed Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_is_pro_licensed(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(40, "IsProLicensed", "", 4.0, refresh)
    }

    /// Temperature of device from second sensor.
    ///
    /// Newer versions of Talon have multiple temperature
    /// measurement methods.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 255.0
    /// - Default Value: 0
    /// - Units: ℃
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AncillaryDeviceTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_ancillary_device_temp(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(41, "AncillaryDeviceTemp", "℃", 4.0, refresh)
    }

    /// The type of motor attached to the Talon.
    ///
    /// This can be used to determine what motor is attached to
    /// the Talon FX.  Return will be "Unknown" if firmware is too old or
    /// device is not present.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ConnectedMotor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_connected_motor(&self, refresh: bool) -> StatusSignal<ConnectedMotorValue> {
        self.signal(42, "ConnectedMotor", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(43, "Fault_Hardware", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(44, "StickyFault_Hardware", "", 4.0, refresh)
    }

    /// Processor temperature exceeded limit
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_ProcTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_proc_temp(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(45, "Fault_ProcTemp", "", 4.0, refresh)
    }

    /// Processor temperature exceeded limit
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_ProcTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_proc_temp(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(46, "StickyFault_ProcTemp", "", 4.0, refresh)
    }

    /// Device temperature exceeded limit
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_DeviceTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_device_temp(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(47, "Fault_DeviceTemp", "", 4.0, refresh)
    }

    /// Device temperature exceeded limit
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_DeviceTemp Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_device_temp(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(48, "StickyFault_DeviceTemp", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(49, "Fault_Undervoltage", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(50, "StickyFault_Undervoltage", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(51, "Fault_BootDuringEnable", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(52, "StickyFault_BootDuringEnable", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(53, "Fault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(54, "StickyFault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// Bridge was disabled most likely due to supply voltage
    /// dropping too low.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BridgeBrownout Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_bridge_brownout(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(55, "Fault_BridgeBrownout", "", 4.0, refresh)
    }

    /// Bridge was disabled most likely due to supply voltage
    /// dropping too low.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BridgeBrownout Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_bridge_brownout(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(56, "StickyFault_BridgeBrownout", "", 4.0, refresh)
    }

    /// The remote sensor has reset.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_RemoteSensorReset Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_remote_sensor_reset(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(57, "Fault_RemoteSensorReset", "", 4.0, refresh)
    }

    /// The remote sensor has reset.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_RemoteSensorReset Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_remote_sensor_reset(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(58, "StickyFault_RemoteSensorReset", "", 4.0, refresh)
    }

    /// The remote Talon used for differential control is not
    /// present on CAN Bus.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_MissingDifferentialFX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_missing_differential_fx(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(59, "Fault_MissingDifferentialFX", "", 4.0, refresh)
    }

    /// The remote Talon used for differential control is not
    /// present on CAN Bus.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_MissingDifferentialFX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_missing_differential_fx(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(60, "StickyFault_MissingDifferentialFX", "", 4.0, refresh)
    }

    /// The remote sensor position has overflowed. Because of the
    /// nature of remote sensors, it is possible for the remote sensor
    /// position to overflow beyond what is supported by the status signal
    /// frame. However, this is rare and cannot occur over the course of an
    /// FRC match under normal use.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_RemoteSensorPosOverflow Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_remote_sensor_pos_overflow(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(61, "Fault_RemoteSensorPosOverflow", "", 4.0, refresh)
    }

    /// The remote sensor position has overflowed. Because of the
    /// nature of remote sensors, it is possible for the remote sensor
    /// position to overflow beyond what is supported by the status signal
    /// frame. However, this is rare and cannot occur over the course of an
    /// FRC match under normal use.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_RemoteSensorPosOverflow Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_remote_sensor_pos_overflow(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(62, "StickyFault_RemoteSensorPosOverflow", "", 4.0, refresh)
    }

    /// Supply Voltage has exceeded the maximum voltage rating of
    /// device.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_OverSupplyV Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_over_supply_v(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(63, "Fault_OverSupplyV", "", 4.0, refresh)
    }

    /// Supply Voltage has exceeded the maximum voltage rating of
    /// device.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_OverSupplyV Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_over_supply_v(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(64, "StickyFault_OverSupplyV", "", 4.0, refresh)
    }

    /// Supply Voltage is unstable.  Ensure you are using a battery
    /// and current limited power supply.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_UnstableSupplyV Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_unstable_supply_v(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(65, "Fault_UnstableSupplyV", "", 4.0, refresh)
    }

    /// Supply Voltage is unstable.  Ensure you are using a battery
    /// and current limited power supply.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_UnstableSupplyV Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_unstable_supply_v(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(66, "StickyFault_UnstableSupplyV", "", 4.0, refresh)
    }

    /// Reverse limit switch has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_ReverseHardLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_reverse_hard_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(67, "Fault_ReverseHardLimit", "", 4.0, refresh)
    }

    /// Reverse limit switch has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_ReverseHardLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_reverse_hard_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(68, "StickyFault_ReverseHardLimit", "", 4.0, refresh)
    }

    /// Forward limit switch has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_ForwardHardLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_forward_hard_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(69, "Fault_ForwardHardLimit", "", 4.0, refresh)
    }

    /// Forward limit switch has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_ForwardHardLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_forward_hard_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(70, "StickyFault_ForwardHardLimit", "", 4.0, refresh)
    }

    /// Reverse soft limit has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_ReverseSoftLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_reverse_soft_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(71, "Fault_ReverseSoftLimit", "", 4.0, refresh)
    }

    /// Reverse soft limit has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_ReverseSoftLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_reverse_soft_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(72, "StickyFault_ReverseSoftLimit", "", 4.0, refresh)
    }

    /// Forward soft limit has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_ForwardSoftLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_forward_soft_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(73, "Fault_ForwardSoftLimit", "", 4.0, refresh)
    }

    /// Forward soft limit has been asserted.  Output is set to
    /// neutral.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_ForwardSoftLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_forward_soft_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(74, "StickyFault_ForwardSoftLimit", "", 4.0, refresh)
    }

    /// The remote soft limit device is not present on CAN Bus.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_MissingSoftLimitRemote Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_missing_soft_limit_remote(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(75, "Fault_MissingSoftLimitRemote", "", 4.0, refresh)
    }

    /// The remote soft limit device is not present on CAN Bus.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_MissingSoftLimitRemote Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_missing_soft_limit_remote(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(76, "StickyFault_MissingSoftLimitRemote", "", 4.0, refresh)
    }

    /// The remote limit switch device is not present on CAN Bus.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_MissingHardLimitRemote Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_missing_hard_limit_remote(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(77, "Fault_MissingHardLimitRemote", "", 4.0, refresh)
    }

    /// The remote limit switch device is not present on CAN Bus.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_MissingHardLimitRemote Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_missing_hard_limit_remote(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(78, "StickyFault_MissingHardLimitRemote", "", 4.0, refresh)
    }

    /// The remote sensor's data is no longer trusted. This can
    /// happen if the remote sensor disappears from the CAN bus or if the
    /// remote sensor indicates its data is no longer valid, such as when a
    /// CANcoder's magnet strength falls into the "red" range.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_RemoteSensorDataInvalid Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_remote_sensor_data_invalid(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(79, "Fault_RemoteSensorDataInvalid", "", 4.0, refresh)
    }

    /// The remote sensor's data is no longer trusted. This can
    /// happen if the remote sensor disappears from the CAN bus or if the
    /// remote sensor indicates its data is no longer valid, such as when a
    /// CANcoder's magnet strength falls into the "red" range.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_RemoteSensorDataInvalid Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_remote_sensor_data_invalid(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(80, "StickyFault_RemoteSensorDataInvalid", "", 4.0, refresh)
    }

    /// The remote sensor used for fusion has fallen out of sync to
    /// the local sensor. A re-synchronization has occurred, which may
    /// cause a discontinuity. This typically happens if there is
    /// significant slop in the mechanism, or if the RotorToSensorRatio
    /// configuration parameter is incorrect.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_FusedSensorOutOfSync Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_fused_sensor_out_of_sync(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(81, "Fault_FusedSensorOutOfSync", "", 4.0, refresh)
    }

    /// The remote sensor used for fusion has fallen out of sync to
    /// the local sensor. A re-synchronization has occurred, which may
    /// cause a discontinuity. This typically happens if there is
    /// significant slop in the mechanism, or if the RotorToSensorRatio
    /// configuration parameter is incorrect.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_FusedSensorOutOfSync Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_fused_sensor_out_of_sync(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(82, "StickyFault_FusedSensorOutOfSync", "", 4.0, refresh)
    }

    /// Stator current limit occured.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_StatorCurrLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_stator_curr_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(83, "Fault_StatorCurrLimit", "", 4.0, refresh)
    }

    /// Stator current limit occured.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_StatorCurrLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_stator_curr_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(84, "StickyFault_StatorCurrLimit", "", 4.0, refresh)
    }

    /// Supply current limit occured.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_SupplyCurrLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_supply_curr_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(85, "Fault_SupplyCurrLimit", "", 4.0, refresh)
    }

    /// Supply current limit occured.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_SupplyCurrLimit Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_supply_curr_limit(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(86, "StickyFault_SupplyCurrLimit", "", 4.0, refresh)
    }

    /// Using Fused CANcoder feature while unlicensed. Device has
    /// fallen back to remote CANcoder.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_UsingFusedCANcoderWhileUnlicensed Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_using_fused_cancoder_while_unlicensed(
        &self,
        refresh: bool,
    ) -> StatusSignal<bool> {
        self.signal(
            87,
            "Fault_UsingFusedCANcoderWhileUnlicensed",
            "",
            4.0,
            refresh,
        )
    }

    /// Using Fused CANcoder feature while unlicensed. Device has
    /// fallen back to remote CANcoder.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_UsingFusedCANcoderWhileUnlicensed Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_using_fused_cancoder_while_unlicensed(
        &self,
        refresh: bool,
    ) -> StatusSignal<bool> {
        self.signal(
            88,
            "StickyFault_UsingFusedCANcoderWhileUnlicensed",
            "",
            4.0,
            refresh,
        )
    }

    /// Static brake was momentarily disabled due to excessive
    /// braking current while disabled.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_StaticBrakeDisabled Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_static_brake_disabled(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(89, "Fault_StaticBrakeDisabled", "", 4.0, refresh)
    }

    /// Static brake was momentarily disabled due to excessive
    /// braking current while disabled.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_StaticBrakeDisabled Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_static_brake_disabled(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(90, "StickyFault_StaticBrakeDisabled", "", 4.0, refresh)
    }

    /// Trips if a major mechanical or ESD event caused a brief loss
    /// of position data triggering a recovery while not in motion. If the
    /// event occurs often, inspect for excess axial force or sources of
    /// ESD at the rotor.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_RotorFault1 Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_rotor_fault1(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(91, "Fault_RotorFault1", "", 4.0, refresh)
    }

    /// Trips if a major mechanical or ESD event caused a brief loss
    /// of position data triggering a recovery while not in motion. If the
    /// event occurs often, inspect for excess axial force or sources of
    /// ESD at the rotor.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_RotorFault1 Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_rotor_fault1(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(92, "StickyFault_RotorFault1", "", 4.0, refresh)
    }

    /// Trips if a major mechanical or ESD event caused a brief loss
    /// of position data triggering a recovery while in motion. If the
    /// event occurs often, inspect for excess axial force or sources of
    /// ESD at the rotor.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_RotorFault2 Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_rotor_fault2(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(93, "Fault_RotorFault2", "", 4.0, refresh)
    }

    /// Trips if a major mechanical or ESD event caused a brief loss
    /// of position data triggering a recovery while in motion. If the
    /// event occurs often, inspect for excess axial force or sources of
    /// ESD at the rotor.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_RotorFault2 Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_rotor_fault2(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(94, "StickyFault_RotorFault2", "", 4.0, refresh)
    }

    /// Closed loop proportional component.
    ///
    /// The portion of the closed loop output that is proportional
    /// to the error. Alternatively, the kP contribution of the closed loop
    /// output.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopProportionalOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_proportional_output(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(95, "ClosedLoopProportionalOutput", "", 4.0, refresh)
    }

    /// Closed loop integrated component.
    ///
    /// The portion of the closed loop output that is proportional
    /// to the integrated error. Alternatively, the kI contribution of the
    /// closed loop output.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopIntegratedOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_integrated_output(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(96, "ClosedLoopIntegratedOutput", "", 4.0, refresh)
    }

    /// Feedforward passed by the user.
    ///
    /// This is the general feedforward that the user provides for
    /// the closed loop.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopFeedForward Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_feed_forward(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(97, "ClosedLoopFeedForward", "", 4.0, refresh)
    }

    /// Closed loop derivative component.
    ///
    /// The portion of the closed loop output that is proportional
    /// to the deriviative of error. Alternatively, the kD contribution of
    /// the closed loop output.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopDerivativeOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_derivative_output(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(98, "ClosedLoopDerivativeOutput", "", 4.0, refresh)
    }

    /// Closed loop total output.
    ///
    /// The total output of the closed loop output.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_output(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(99, "ClosedLoopOutput", "", 4.0, refresh)
    }

    /// Value that the closed loop is targeting.
    ///
    /// This is the value that the closed loop PID controller
    /// targets.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopReference Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_reference(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(100, "ClosedLoopReference", "", 4.0, refresh)
    }

    /// Derivative of the target that the closed loop is targeting.
    ///
    /// This is the change in the closed loop reference. This may
    /// be used in the feed-forward calculation, the derivative-error, or
    /// in application of the signage for kS. Typically, this represents
    /// the target velocity during Motion Magic®.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopReferenceSlope Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_reference_slope(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(101, "ClosedLoopReferenceSlope", "", 4.0, refresh)
    }

    /// The difference between target reference and current
    /// measurement.
    ///
    /// This is the value that is treated as the error in the PID
    /// loop.
    ///
    /// When using differential control, this applies to the average axis.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns ClosedLoopError Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_closed_loop_error(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(102, "ClosedLoopError", "", 4.0, refresh)
    }

    /// The calculated motor output for differential followers.
    ///
    /// This is a torque request when using the TorqueCurrentFOC
    /// control output type, a voltage request when using the Voltage
    /// control output type, and a duty cycle when using the DutyCycle
    /// control output type.
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_output(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(103, "DifferentialOutput", "", 100.0, refresh)
    }

    /// Differential closed loop proportional component.
    ///
    /// The portion of the differential closed loop output (on the
    /// difference axis) that is proportional to the error. Alternatively,
    /// the kP contribution of the closed loop output.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopProportionalOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_proportional_output(
        &self,
        refresh: bool,
    ) -> StatusSignal<f64> {
        self.signal(
            104,
            "DifferentialClosedLoopProportionalOutput",
            "",
            4.0,
            refresh,
        )
    }

    /// Differential closed loop integrated component.
    ///
    /// The portion of the differential closed loop output (on the
    /// difference axis) that is proportional to the integrated error.
    /// Alternatively, the kI contribution of the closed loop output.
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopIntegratedOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_integrated_output(
        &self,
        refresh: bool,
    ) -> StatusSignal<f64> {
        self.signal(
            105,
            "DifferentialClosedLoopIntegratedOutput",
            "",
            100.0,
            refresh,
        )
    }

    /// Differential Feedforward passed by the user.
    ///
    /// This is the general feedforward that the user provides for
    /// the differential closed loop (on the difference axis).
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopFeedForward Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_feed_forward(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(106, "DifferentialClosedLoopFeedForward", "", 100.0, refresh)
    }

    /// Differential closed loop derivative component.
    ///
    /// The portion of the differential closed loop output (on the
    /// difference axis) that is proportional to the deriviative of error.
    /// Alternatively, the kD contribution of the closed loop output.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopDerivativeOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_derivative_output(
        &self,
        refresh: bool,
    ) -> StatusSignal<f64> {
        self.signal(
            107,
            "DifferentialClosedLoopDerivativeOutput",
            "",
            4.0,
            refresh,
        )
    }

    /// Differential closed loop total output.
    ///
    /// The total output of the differential closed loop output
    /// (on the difference axis).
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopOutput Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_output(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(108, "DifferentialClosedLoopOutput", "", 4.0, refresh)
    }

    /// Value that the differential closed loop is targeting.
    ///
    /// This is the value that the differential closed loop PID
    /// controller targets (on the difference axis).
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopReference Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_reference(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(109, "DifferentialClosedLoopReference", "", 4.0, refresh)
    }

    /// Derivative of the target that the differential closed loop
    /// is targeting.
    ///
    /// This is the change in the closed loop reference (on the
    /// difference axis). This may be used in the feed-forward calculation,
    /// the derivative-error, or in application of the signage for kS.
    /// Typically, this represents the target velocity during Motion
    /// Magic®.
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopReferenceSlope Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_reference_slope(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(
            110,
            "DifferentialClosedLoopReferenceSlope",
            "",
            4.0,
            refresh,
        )
    }

    /// The difference between target differential reference and
    /// current measurement.
    ///
    /// This is the value that is treated as the error in the
    /// differential PID loop (on the difference axis).
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DifferentialClosedLoopError Status Signal object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_differential_closed_loop_error(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(111, "DifferentialClosedLoopError", "", 4.0, refresh)
    }
}

/// Signal indices of the CANcoder (the order of the C++ getters; the shim uses the same).
pub mod cancoder_signal {
    /// GetVersionMajor
    pub const VERSION_MAJOR: i32 = 0;
    /// GetVersionMinor
    pub const VERSION_MINOR: i32 = 1;
    /// GetVersionBugfix
    pub const VERSION_BUGFIX: i32 = 2;
    /// GetVersionBuild
    pub const VERSION_BUILD: i32 = 3;
    /// GetVersion
    pub const VERSION: i32 = 4;
    /// GetFaultField
    pub const FAULT_FIELD: i32 = 5;
    /// GetStickyFaultField
    pub const STICKY_FAULT_FIELD: i32 = 6;
    /// GetVelocity
    pub const VELOCITY: i32 = 7;
    /// GetPosition
    pub const POSITION: i32 = 8;
    /// GetAbsolutePosition
    pub const ABSOLUTE_POSITION: i32 = 9;
    /// GetUnfilteredVelocity
    pub const UNFILTERED_VELOCITY: i32 = 10;
    /// GetPositionSinceBoot
    pub const POSITION_SINCE_BOOT: i32 = 11;
    /// GetSupplyVoltage
    pub const SUPPLY_VOLTAGE: i32 = 12;
    /// GetMagnetHealth
    pub const MAGNET_HEALTH: i32 = 13;
    /// GetIsProLicensed
    pub const IS_PRO_LICENSED: i32 = 14;
    /// GetFault_Hardware
    pub const FAULT_HARDWARE: i32 = 15;
    /// GetStickyFault_Hardware
    pub const STICKY_FAULT_HARDWARE: i32 = 16;
    /// GetFault_Undervoltage
    pub const FAULT_UNDERVOLTAGE: i32 = 17;
    /// GetStickyFault_Undervoltage
    pub const STICKY_FAULT_UNDERVOLTAGE: i32 = 18;
    /// GetFault_BootDuringEnable
    pub const FAULT_BOOT_DURING_ENABLE: i32 = 19;
    /// GetStickyFault_BootDuringEnable
    pub const STICKY_FAULT_BOOT_DURING_ENABLE: i32 = 20;
    /// GetFault_UnlicensedFeatureInUse
    pub const FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 21;
    /// GetStickyFault_UnlicensedFeatureInUse
    pub const STICKY_FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 22;
    /// GetFault_BadMagnet
    pub const FAULT_BAD_MAGNET: i32 = 23;
    /// GetStickyFault_BadMagnet
    pub const STICKY_FAULT_BAD_MAGNET: i32 = 24;
}

impl CANcoder {
    /// App Major Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMajor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_major(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(0, "VersionMajor", "", 4.0, refresh)
    }

    /// App Minor Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMinor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_minor(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(1, "VersionMinor", "", 4.0, refresh)
    }

    /// App Bugfix Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBugfix Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_bugfix(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(2, "VersionBugfix", "", 4.0, refresh)
    }

    /// App Build Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBuild Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_build(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(3, "VersionBuild", "", 4.0, refresh)
    }

    /// Full Version of firmware in device.  The format is a four
    /// byte value.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Version Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(4, "Version", "", 4.0, refresh)
    }

    /// Integer representing all fault flags reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetFault_*() methods
    /// instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns FaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(5, "FaultField", "", 4.0, refresh)
    }

    /// Integer representing all (persistent) sticky fault flags
    /// reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetStickyFault_*()
    /// methods instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(6, "StickyFaultField", "", 4.0, refresh)
    }

    /// Velocity of the device.
    ///
    /// - Minimum Value: -512.0
    /// - Maximum Value: 511.998046875
    /// - Default Value: 0
    /// - Units: rotations per second
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Velocity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_velocity(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(7, "Velocity", "rotations per second", 100.0, refresh)
    }

    /// Position of the device. This is initialized to the absolute
    /// position on boot.
    ///
    /// - Minimum Value: -16384.0
    /// - Maximum Value: 16383.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Position Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_position(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(8, "Position", "rotations", 100.0, refresh)
    }

    /// Absolute Position of the device. The possible range is
    /// documented below; however, the exact expected range is determined
    /// by the AbsoluteSensorDiscontinuityPoint. This position is affected
    /// by the MagnetSensor configs and the user-set position via
    /// setPosition().
    ///
    /// - Minimum Value: -1.0
    /// - Maximum Value: 0.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AbsolutePosition Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_absolute_position(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(9, "AbsolutePosition", "rotations", 100.0, refresh)
    }

    /// The unfiltered velocity reported by CANcoder.
    ///
    /// This is the unfiltered velocity reported by CANcoder. This
    /// signal does not use the fusing algorithm.
    ///
    /// - Minimum Value: -8000.0
    /// - Maximum Value: 7999.755859375
    /// - Default Value: 0
    /// - Units: rotations per second
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns UnfilteredVelocity Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_unfiltered_velocity(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(
            10,
            "UnfilteredVelocity",
            "rotations per second",
            4.0,
            refresh,
        )
    }

    /// The relative position reported by the CANcoder since boot.
    ///
    /// This is the total displacement reported by CANcoder since
    /// power up. This signal is relative and is not influenced by the
    /// fusing algorithm.
    ///
    /// - Minimum Value: -16384.0
    /// - Maximum Value: 16383.999755859375
    /// - Default Value: 0
    /// - Units: rotations
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns PositionSinceBoot Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_position_since_boot(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(11, "PositionSinceBoot", "rotations", 4.0, refresh)
    }

    /// Measured supply voltage to the CANcoder.
    ///
    /// - Minimum Value: 4
    /// - Maximum Value: 16.75
    /// - Default Value: 4
    /// - Units: V
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns SupplyVoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_supply_voltage(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(12, "SupplyVoltage", "V", 4.0, refresh)
    }

    /// Magnet health as measured by CANcoder.
    ///
    /// Red indicates too close or too far, Orange is adequate but with
    /// reduced accuracy, green is ideal. Invalid means the accuracy cannot
    /// be determined.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MagnetHealth Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_magnet_health(&self, refresh: bool) -> StatusSignal<MagnetHealthValue> {
        self.signal(13, "MagnetHealth", "", 4.0, refresh)
    }

    /// Whether the device is Phoenix Pro licensed.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns IsProLicensed Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_is_pro_licensed(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(14, "IsProLicensed", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(15, "Fault_Hardware", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(16, "StickyFault_Hardware", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(17, "Fault_Undervoltage", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(18, "StickyFault_Undervoltage", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(19, "Fault_BootDuringEnable", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(20, "StickyFault_BootDuringEnable", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(21, "Fault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(22, "StickyFault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// The magnet distance is not correct or magnet is missing
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BadMagnet Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_bad_magnet(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(23, "Fault_BadMagnet", "", 4.0, refresh)
    }

    /// The magnet distance is not correct or magnet is missing
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BadMagnet Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_bad_magnet(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(24, "StickyFault_BadMagnet", "", 4.0, refresh)
    }
}

/// Signal indices of the CANrange (the order of the C++ getters; the shim uses the same).
pub mod canrange_signal {
    /// GetVersionMajor
    pub const VERSION_MAJOR: i32 = 0;
    /// GetVersionMinor
    pub const VERSION_MINOR: i32 = 1;
    /// GetVersionBugfix
    pub const VERSION_BUGFIX: i32 = 2;
    /// GetVersionBuild
    pub const VERSION_BUILD: i32 = 3;
    /// GetVersion
    pub const VERSION: i32 = 4;
    /// GetFaultField
    pub const FAULT_FIELD: i32 = 5;
    /// GetStickyFaultField
    pub const STICKY_FAULT_FIELD: i32 = 6;
    /// GetIsProLicensed
    pub const IS_PRO_LICENSED: i32 = 7;
    /// GetSupplyVoltage
    pub const SUPPLY_VOLTAGE: i32 = 8;
    /// GetDistance
    pub const DISTANCE: i32 = 9;
    /// GetMeasurementTime
    pub const MEASUREMENT_TIME: i32 = 10;
    /// GetSignalStrength
    pub const SIGNAL_STRENGTH: i32 = 11;
    /// GetIsDetected
    pub const IS_DETECTED: i32 = 12;
    /// GetMeasurementHealth
    pub const MEASUREMENT_HEALTH: i32 = 13;
    /// GetAmbientSignal
    pub const AMBIENT_SIGNAL: i32 = 14;
    /// GetDistanceStdDev
    pub const DISTANCE_STD_DEV: i32 = 15;
    /// GetRealFOVCenterX
    pub const REAL_FOV_CENTER_X: i32 = 16;
    /// GetRealFOVCenterY
    pub const REAL_FOV_CENTER_Y: i32 = 17;
    /// GetRealFOVRangeX
    pub const REAL_FOV_RANGE_X: i32 = 18;
    /// GetRealFOVRangeY
    pub const REAL_FOV_RANGE_Y: i32 = 19;
    /// GetFault_Hardware
    pub const FAULT_HARDWARE: i32 = 20;
    /// GetStickyFault_Hardware
    pub const STICKY_FAULT_HARDWARE: i32 = 21;
    /// GetFault_Undervoltage
    pub const FAULT_UNDERVOLTAGE: i32 = 22;
    /// GetStickyFault_Undervoltage
    pub const STICKY_FAULT_UNDERVOLTAGE: i32 = 23;
    /// GetFault_BootDuringEnable
    pub const FAULT_BOOT_DURING_ENABLE: i32 = 24;
    /// GetStickyFault_BootDuringEnable
    pub const STICKY_FAULT_BOOT_DURING_ENABLE: i32 = 25;
    /// GetFault_UnlicensedFeatureInUse
    pub const FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 26;
    /// GetStickyFault_UnlicensedFeatureInUse
    pub const STICKY_FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 27;
}

impl CANrange {
    /// App Major Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMajor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_major(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(0, "VersionMajor", "", 4.0, refresh)
    }

    /// App Minor Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMinor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_minor(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(1, "VersionMinor", "", 4.0, refresh)
    }

    /// App Bugfix Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBugfix Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_bugfix(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(2, "VersionBugfix", "", 4.0, refresh)
    }

    /// App Build Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBuild Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_build(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(3, "VersionBuild", "", 4.0, refresh)
    }

    /// Full Version of firmware in device.  The format is a four
    /// byte value.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Version Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(4, "Version", "", 4.0, refresh)
    }

    /// Integer representing all fault flags reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetFault_*() methods
    /// instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns FaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(5, "FaultField", "", 4.0, refresh)
    }

    /// Integer representing all (persistent) sticky fault flags
    /// reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetStickyFault_*()
    /// methods instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(6, "StickyFaultField", "", 4.0, refresh)
    }

    /// Whether the device is Phoenix Pro licensed.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns IsProLicensed Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_is_pro_licensed(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(7, "IsProLicensed", "", 4.0, refresh)
    }

    /// Measured supply voltage to the CANrange.
    ///
    /// - Minimum Value: 4
    /// - Maximum Value: 16.75
    /// - Default Value: 4
    /// - Units: V
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns SupplyVoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_supply_voltage(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(8, "SupplyVoltage", "V", 100.0, refresh)
    }

    /// Distance to the nearest object in the configured field of
    /// view of the CANrange.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 65.535
    /// - Default Value: 0
    /// - Units: m
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Distance Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_distance(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(9, "Distance", "m", 100.0, refresh)
    }

    /// Timestamp of the most recent measurements. This is not
    /// synchronized to any other clock source.
    ///
    /// Users can use this to check when the measurements are updated.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 65.535
    /// - Default Value: 0
    /// - Units: s
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MeasurementTime Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_measurement_time(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(10, "MeasurementTime", "s", 100.0, refresh)
    }

    /// Approximate signal strength of the measurement. A higher
    /// value indicates a higher strength of signal.
    ///
    /// A value of ~2500 is typical when detecting an object under
    /// short-range conditions.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 65535
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns SignalStrength Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_signal_strength(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(11, "SignalStrength", "fractional", 100.0, refresh)
    }

    /// Whether the CANrange detects an object using the configured
    /// proximity parameters.
    ///
    /// - Default Value: 0
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns IsDetected Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_is_detected(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(12, "IsDetected", "", 100.0, refresh)
    }

    /// Health of the distance measurement.
    ///
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MeasurementHealth Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_measurement_health(&self, refresh: bool) -> StatusSignal<MeasurementHealthValue> {
        self.signal(13, "MeasurementHealth", "", 100.0, refresh)
    }

    /// The amount of ambient infrared light that the sensor is
    /// detecting. For ideal operation, this should be as low as possible.
    ///
    /// Short-range mode reduces the influence of ambient infrared
    /// light.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 65535
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 20.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AmbientSignal Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_ambient_signal(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(14, "AmbientSignal", "fractional", 20.0, refresh)
    }

    /// Standard Deviation of the distance measurement.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 1.3107000000000002
    /// - Default Value: 0
    /// - Units: m
    ///
    /// Default Rates:
    /// - CAN 2.0: 20.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns DistanceStdDev Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_distance_std_dev(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(15, "DistanceStdDev", "m", 20.0, refresh)
    }

    /// The actual center of the FOV in the X direction. This takes
    /// into account the user-configured FOVCenterX and FOVRangeX.
    ///
    /// - Minimum Value: -16.0
    /// - Maximum Value: 15.875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RealFOVCenterX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_real_fov_center_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(16, "RealFOVCenterX", "deg", 4.0, refresh)
    }

    /// The actual center of the FOV in the Y direction. This takes
    /// into account the user-configured FOVCenterY and FOVRangeY.
    ///
    /// - Minimum Value: -16.0
    /// - Maximum Value: 15.875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RealFOVCenterY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_real_fov_center_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(17, "RealFOVCenterY", "deg", 4.0, refresh)
    }

    /// The actual range of the FOV in the X direction. This takes
    /// into account the user-configured FOVRangeX.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 31.875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RealFOVRangeX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_real_fov_range_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(18, "RealFOVRangeX", "deg", 4.0, refresh)
    }

    /// The actual range of the FOV in the Y direction. This takes
    /// into account the user-configured FOVRangeY.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 31.875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RealFOVRangeY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_real_fov_range_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(19, "RealFOVRangeY", "deg", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(20, "Fault_Hardware", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(21, "StickyFault_Hardware", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(22, "Fault_Undervoltage", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(23, "StickyFault_Undervoltage", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(24, "Fault_BootDuringEnable", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(25, "StickyFault_BootDuringEnable", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(26, "Fault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(27, "StickyFault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }
}

/// Signal indices of the Pigeon2 (the order of the C++ getters; the shim uses the same).
pub mod pigeon2_signal {
    /// GetVersionMajor
    pub const VERSION_MAJOR: i32 = 0;
    /// GetVersionMinor
    pub const VERSION_MINOR: i32 = 1;
    /// GetVersionBugfix
    pub const VERSION_BUGFIX: i32 = 2;
    /// GetVersionBuild
    pub const VERSION_BUILD: i32 = 3;
    /// GetVersion
    pub const VERSION: i32 = 4;
    /// GetFaultField
    pub const FAULT_FIELD: i32 = 5;
    /// GetStickyFaultField
    pub const STICKY_FAULT_FIELD: i32 = 6;
    /// GetYaw
    pub const YAW: i32 = 7;
    /// GetPitch
    pub const PITCH: i32 = 8;
    /// GetRoll
    pub const ROLL: i32 = 9;
    /// GetQuatW
    pub const QUAT_W: i32 = 10;
    /// GetQuatX
    pub const QUAT_X: i32 = 11;
    /// GetQuatY
    pub const QUAT_Y: i32 = 12;
    /// GetQuatZ
    pub const QUAT_Z: i32 = 13;
    /// GetGravityVectorX
    pub const GRAVITY_VECTOR_X: i32 = 14;
    /// GetGravityVectorY
    pub const GRAVITY_VECTOR_Y: i32 = 15;
    /// GetGravityVectorZ
    pub const GRAVITY_VECTOR_Z: i32 = 16;
    /// GetTemperature
    pub const TEMPERATURE: i32 = 17;
    /// GetNoMotionEnabled
    pub const NO_MOTION_ENABLED: i32 = 18;
    /// GetNoMotionCount
    pub const NO_MOTION_COUNT: i32 = 19;
    /// GetTemperatureCompensationDisabled
    pub const TEMPERATURE_COMPENSATION_DISABLED: i32 = 20;
    /// GetUpTime
    pub const UP_TIME: i32 = 21;
    /// GetAccumGyroX
    pub const ACCUM_GYRO_X: i32 = 22;
    /// GetAccumGyroY
    pub const ACCUM_GYRO_Y: i32 = 23;
    /// GetAccumGyroZ
    pub const ACCUM_GYRO_Z: i32 = 24;
    /// GetAngularVelocityXWorld
    pub const ANGULAR_VELOCITY_X_WORLD: i32 = 25;
    /// GetAngularVelocityYWorld
    pub const ANGULAR_VELOCITY_Y_WORLD: i32 = 26;
    /// GetAngularVelocityZWorld
    pub const ANGULAR_VELOCITY_Z_WORLD: i32 = 27;
    /// GetAccelerationX
    pub const ACCELERATION_X: i32 = 28;
    /// GetAccelerationY
    pub const ACCELERATION_Y: i32 = 29;
    /// GetAccelerationZ
    pub const ACCELERATION_Z: i32 = 30;
    /// GetSupplyVoltage
    pub const SUPPLY_VOLTAGE: i32 = 31;
    /// GetAngularVelocityXDevice
    pub const ANGULAR_VELOCITY_X_DEVICE: i32 = 32;
    /// GetAngularVelocityYDevice
    pub const ANGULAR_VELOCITY_Y_DEVICE: i32 = 33;
    /// GetAngularVelocityZDevice
    pub const ANGULAR_VELOCITY_Z_DEVICE: i32 = 34;
    /// GetMagneticFieldX
    pub const MAGNETIC_FIELD_X: i32 = 35;
    /// GetMagneticFieldY
    pub const MAGNETIC_FIELD_Y: i32 = 36;
    /// GetMagneticFieldZ
    pub const MAGNETIC_FIELD_Z: i32 = 37;
    /// GetRawMagneticFieldX
    pub const RAW_MAGNETIC_FIELD_X: i32 = 38;
    /// GetRawMagneticFieldY
    pub const RAW_MAGNETIC_FIELD_Y: i32 = 39;
    /// GetRawMagneticFieldZ
    pub const RAW_MAGNETIC_FIELD_Z: i32 = 40;
    /// GetIsProLicensed
    pub const IS_PRO_LICENSED: i32 = 41;
    /// GetFault_Hardware
    pub const FAULT_HARDWARE: i32 = 42;
    /// GetStickyFault_Hardware
    pub const STICKY_FAULT_HARDWARE: i32 = 43;
    /// GetFault_Undervoltage
    pub const FAULT_UNDERVOLTAGE: i32 = 44;
    /// GetStickyFault_Undervoltage
    pub const STICKY_FAULT_UNDERVOLTAGE: i32 = 45;
    /// GetFault_BootDuringEnable
    pub const FAULT_BOOT_DURING_ENABLE: i32 = 46;
    /// GetStickyFault_BootDuringEnable
    pub const STICKY_FAULT_BOOT_DURING_ENABLE: i32 = 47;
    /// GetFault_UnlicensedFeatureInUse
    pub const FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 48;
    /// GetStickyFault_UnlicensedFeatureInUse
    pub const STICKY_FAULT_UNLICENSED_FEATURE_IN_USE: i32 = 49;
    /// GetFault_BootupAccelerometer
    pub const FAULT_BOOTUP_ACCELEROMETER: i32 = 50;
    /// GetStickyFault_BootupAccelerometer
    pub const STICKY_FAULT_BOOTUP_ACCELEROMETER: i32 = 51;
    /// GetFault_BootupGyroscope
    pub const FAULT_BOOTUP_GYROSCOPE: i32 = 52;
    /// GetStickyFault_BootupGyroscope
    pub const STICKY_FAULT_BOOTUP_GYROSCOPE: i32 = 53;
    /// GetFault_BootupMagnetometer
    pub const FAULT_BOOTUP_MAGNETOMETER: i32 = 54;
    /// GetStickyFault_BootupMagnetometer
    pub const STICKY_FAULT_BOOTUP_MAGNETOMETER: i32 = 55;
    /// GetFault_BootIntoMotion
    pub const FAULT_BOOT_INTO_MOTION: i32 = 56;
    /// GetStickyFault_BootIntoMotion
    pub const STICKY_FAULT_BOOT_INTO_MOTION: i32 = 57;
    /// GetFault_DataAcquiredLate
    pub const FAULT_DATA_ACQUIRED_LATE: i32 = 58;
    /// GetStickyFault_DataAcquiredLate
    pub const STICKY_FAULT_DATA_ACQUIRED_LATE: i32 = 59;
    /// GetFault_LoopTimeSlow
    pub const FAULT_LOOP_TIME_SLOW: i32 = 60;
    /// GetStickyFault_LoopTimeSlow
    pub const STICKY_FAULT_LOOP_TIME_SLOW: i32 = 61;
    /// GetFault_SaturatedMagnetometer
    pub const FAULT_SATURATED_MAGNETOMETER: i32 = 62;
    /// GetStickyFault_SaturatedMagnetometer
    pub const STICKY_FAULT_SATURATED_MAGNETOMETER: i32 = 63;
    /// GetFault_SaturatedAccelerometer
    pub const FAULT_SATURATED_ACCELEROMETER: i32 = 64;
    /// GetStickyFault_SaturatedAccelerometer
    pub const STICKY_FAULT_SATURATED_ACCELEROMETER: i32 = 65;
    /// GetFault_SaturatedGyroscope
    pub const FAULT_SATURATED_GYROSCOPE: i32 = 66;
    /// GetStickyFault_SaturatedGyroscope
    pub const STICKY_FAULT_SATURATED_GYROSCOPE: i32 = 67;
}

impl Pigeon2 {
    /// App Major Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMajor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_major(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(0, "VersionMajor", "", 4.0, refresh)
    }

    /// App Minor Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionMinor Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_minor(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(1, "VersionMinor", "", 4.0, refresh)
    }

    /// App Bugfix Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBugfix Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_bugfix(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(2, "VersionBugfix", "", 4.0, refresh)
    }

    /// App Build Version number.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns VersionBuild Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version_build(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(3, "VersionBuild", "", 4.0, refresh)
    }

    /// Full Version of firmware in device.  The format is a four
    /// byte value.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Version Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_version(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(4, "Version", "", 4.0, refresh)
    }

    /// Integer representing all fault flags reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetFault_*() methods
    /// instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns FaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(5, "FaultField", "", 4.0, refresh)
    }

    /// Integer representing all (persistent) sticky fault flags
    /// reported by the device.
    ///
    /// These are device specific and are not used directly in
    /// typical applications. Use the signal specific GetStickyFault_*()
    /// methods instead.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4294967295
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFaultField Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_field(&self, refresh: bool) -> StatusSignal<i32> {
        self.signal(6, "StickyFaultField", "", 4.0, refresh)
    }

    /// Current reported yaw of the Pigeon2.
    ///
    /// - Minimum Value: -368640.0
    /// - Maximum Value: 368639.99725341797
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Yaw Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_yaw(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(7, "Yaw", "deg", 100.0, refresh)
    }

    /// Current reported pitch of the Pigeon2.
    ///
    /// - Minimum Value: -90.0
    /// - Maximum Value: 89.9560546875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Pitch Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_pitch(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(8, "Pitch", "deg", 100.0, refresh)
    }

    /// Current reported roll of the Pigeon2.
    ///
    /// - Minimum Value: -180.0
    /// - Maximum Value: 179.9560546875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 100.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Roll Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_roll(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(9, "Roll", "deg", 100.0, refresh)
    }

    /// The W component of the reported Quaternion.
    ///
    /// - Minimum Value: -1.0001220852154804
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns QuatW Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_quat_w(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(10, "QuatW", "fractional", 50.0, refresh)
    }

    /// The X component of the reported Quaternion.
    ///
    /// - Minimum Value: -1.0001220852154804
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns QuatX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_quat_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(11, "QuatX", "fractional", 50.0, refresh)
    }

    /// The Y component of the reported Quaternion.
    ///
    /// - Minimum Value: -1.0001220852154804
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns QuatY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_quat_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(12, "QuatY", "fractional", 50.0, refresh)
    }

    /// The Z component of the reported Quaternion.
    ///
    /// - Minimum Value: -1.0001220852154804
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 50.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns QuatZ Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_quat_z(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(13, "QuatZ", "fractional", 50.0, refresh)
    }

    /// The X component of the gravity vector.
    ///
    /// This is the X component of the reported gravity-vector.
    /// The gravity vector is not the acceleration experienced by the
    /// Pigeon2, rather it is where the Pigeon2 believes "Down" is. This
    /// can be used for mechanisms that are linearly related to gravity,
    /// such as an arm pivoting about a point, as the contribution of
    /// gravity to the arm is directly proportional to the contribution of
    /// gravity about one of these primary axis.
    ///
    /// - Minimum Value: -1.000030518509476
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns GravityVectorX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_gravity_vector_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(14, "GravityVectorX", "fractional", 10.0, refresh)
    }

    /// The Y component of the gravity vector.
    ///
    /// This is the X component of the reported gravity-vector.
    /// The gravity vector is not the acceleration experienced by the
    /// Pigeon2, rather it is where the Pigeon2 believes "Down" is. This
    /// can be used for mechanisms that are linearly related to gravity,
    /// such as an arm pivoting about a point, as the contribution of
    /// gravity to the arm is directly proportional to the contribution of
    /// gravity about one of these primary axis.
    ///
    /// - Minimum Value: -1.000030518509476
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns GravityVectorY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_gravity_vector_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(15, "GravityVectorY", "fractional", 10.0, refresh)
    }

    /// The Z component of the gravity vector.
    ///
    /// This is the Z component of the reported gravity-vector.
    /// The gravity vector is not the acceleration experienced by the
    /// Pigeon2, rather it is where the Pigeon2 believes "Down" is. This
    /// can be used for mechanisms that are linearly related to gravity,
    /// such as an arm pivoting about a point, as the contribution of
    /// gravity to the arm is directly proportional to the contribution of
    /// gravity about one of these primary axis.
    ///
    /// - Minimum Value: -1.000030518509476
    /// - Maximum Value: 1.0
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns GravityVectorZ Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_gravity_vector_z(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(16, "GravityVectorZ", "fractional", 10.0, refresh)
    }

    /// Temperature of the Pigeon 2.
    ///
    /// - Minimum Value: -128.0
    /// - Maximum Value: 127.99609375
    /// - Default Value: 0
    /// - Units: ℃
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Temperature Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_temperature(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(17, "Temperature", "℃", 4.0, refresh)
    }

    /// Whether the no-motion calibration feature is enabled.
    ///
    /// - Default Value: 0
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns NoMotionEnabled Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_no_motion_enabled(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(18, "NoMotionEnabled", "", 4.0, refresh)
    }

    /// The number of times a no-motion event occurred, wraps at 15.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 15
    /// - Default Value: 0
    /// - Units:
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns NoMotionCount Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_no_motion_count(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(19, "NoMotionCount", "fractional", 4.0, refresh)
    }

    /// Whether the temperature-compensation feature is disabled.
    ///
    /// - Default Value: 0
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns TemperatureCompensationDisabled Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_temperature_compensation_disabled(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(20, "TemperatureCompensationDisabled", "", 4.0, refresh)
    }

    /// How long the Pigeon 2's been up in seconds, caps at 255
    /// seconds.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 255
    /// - Default Value: 0
    /// - Units: s
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns UpTime Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_up_time(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(21, "UpTime", "s", 4.0, refresh)
    }

    /// The accumulated gyro about the X axis without any sensor
    /// fusing.
    ///
    /// - Minimum Value: -23040.0
    /// - Maximum Value: 23039.9560546875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AccumGyroX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_accum_gyro_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(22, "AccumGyroX", "deg", 4.0, refresh)
    }

    /// The accumulated gyro about the Y axis without any sensor
    /// fusing.
    ///
    /// - Minimum Value: -23040.0
    /// - Maximum Value: 23039.9560546875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AccumGyroY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_accum_gyro_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(23, "AccumGyroY", "deg", 4.0, refresh)
    }

    /// The accumulated gyro about the Z axis without any sensor
    /// fusing.
    ///
    /// - Minimum Value: -23040.0
    /// - Maximum Value: 23039.9560546875
    /// - Default Value: 0
    /// - Units: deg
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AccumGyroZ Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_accum_gyro_z(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(24, "AccumGyroZ", "deg", 4.0, refresh)
    }

    /// The angular velocity (ω) of the Pigeon 2 about the X axis
    /// with respect to the world frame.  This value is mount-calibrated.
    ///
    /// - Minimum Value: -2048.0
    /// - Maximum Value: 2047.99609375
    /// - Default Value: 0
    /// - Units: dps
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AngularVelocityXWorld Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_angular_velocity_x_world(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(25, "AngularVelocityXWorld", "deg/s", 10.0, refresh)
    }

    /// The angular velocity (ω) of the Pigeon 2 about the Y axis
    /// with respect to the world frame.  This value is mount-calibrated.
    ///
    /// - Minimum Value: -2048.0
    /// - Maximum Value: 2047.99609375
    /// - Default Value: 0
    /// - Units: dps
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AngularVelocityYWorld Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_angular_velocity_y_world(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(26, "AngularVelocityYWorld", "deg/s", 10.0, refresh)
    }

    /// The angular velocity (ω) of the Pigeon 2 about the Z axis
    /// with respect to the world frame.  This value is mount-calibrated.
    ///
    /// - Minimum Value: -2048.0
    /// - Maximum Value: 2047.99609375
    /// - Default Value: 0
    /// - Units: dps
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AngularVelocityZWorld Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_angular_velocity_z_world(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(27, "AngularVelocityZWorld", "deg/s", 10.0, refresh)
    }

    /// The acceleration measured by Pigeon2 in the X direction.
    ///
    /// This value includes the acceleration due to gravity. If
    /// this is undesirable, get the gravity vector and subtract out the
    /// contribution in this direction.
    ///
    /// - Minimum Value: -2.0
    /// - Maximum Value: 1.99993896484375
    /// - Default Value: 0
    /// - Units: g
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AccelerationX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_acceleration_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(28, "AccelerationX", "g", 10.0, refresh)
    }

    /// The acceleration measured by Pigeon2 in the Y direction.
    ///
    /// This value includes the acceleration due to gravity. If
    /// this is undesirable, get the gravity vector and subtract out the
    /// contribution in this direction.
    ///
    /// - Minimum Value: -2.0
    /// - Maximum Value: 1.99993896484375
    /// - Default Value: 0
    /// - Units: g
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AccelerationY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_acceleration_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(29, "AccelerationY", "g", 10.0, refresh)
    }

    /// The acceleration measured by Pigeon2 in the Z direction.
    ///
    /// This value includes the acceleration due to gravity. If
    /// this is undesirable, get the gravity vector and subtract out the
    /// contribution in this direction.
    ///
    /// - Minimum Value: -2.0
    /// - Maximum Value: 1.99993896484375
    /// - Default Value: 0
    /// - Units: g
    ///
    /// Default Rates:
    /// - CAN 2.0: 10.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AccelerationZ Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_acceleration_z(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(30, "AccelerationZ", "g", 10.0, refresh)
    }

    /// Measured supply voltage to the Pigeon2.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 31.99951171875
    /// - Default Value: 0
    /// - Units: V
    ///
    /// Default Rates:
    /// - CAN 2.0: 4.0 Hz
    /// - CAN FD: 100.0 Hz (TimeSynced with Pro)
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns SupplyVoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_supply_voltage(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(31, "SupplyVoltage", "V", 4.0, refresh)
    }

    /// The angular velocity (ω) of the Pigeon 2 about the device's
    /// X axis.
    ///
    /// This value is not mount-calibrated.
    ///
    /// - Minimum Value: -1998.048780487805
    /// - Maximum Value: 1997.987804878049
    /// - Default Value: 0
    /// - Units: dps
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AngularVelocityXDevice Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_angular_velocity_x_device(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(32, "AngularVelocityXDevice", "deg/s", 4.0, refresh)
    }

    /// The angular velocity (ω) of the Pigeon 2 about the device's
    /// Y axis.
    ///
    /// This value is not mount-calibrated.
    ///
    /// - Minimum Value: -1998.048780487805
    /// - Maximum Value: 1997.987804878049
    /// - Default Value: 0
    /// - Units: dps
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AngularVelocityYDevice Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_angular_velocity_y_device(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(33, "AngularVelocityYDevice", "deg/s", 4.0, refresh)
    }

    /// The angular velocity (ω) of the Pigeon 2 about the device's
    /// Z axis.
    ///
    /// This value is not mount-calibrated.
    ///
    /// - Minimum Value: -1998.048780487805
    /// - Maximum Value: 1997.987804878049
    /// - Default Value: 0
    /// - Units: dps
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns AngularVelocityZDevice Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_angular_velocity_z_device(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(34, "AngularVelocityZDevice", "deg/s", 4.0, refresh)
    }

    /// The biased magnitude of the magnetic field measured by the
    /// Pigeon 2 in the X direction. This is only valid after performing a
    /// magnetometer calibration.
    ///
    /// - Minimum Value: -19660.8
    /// - Maximum Value: 19660.2
    /// - Default Value: 0
    /// - Units: uT
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MagneticFieldX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_magnetic_field_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(35, "MagneticFieldX", "uT", 4.0, refresh)
    }

    /// The biased magnitude of the magnetic field measured by the
    /// Pigeon 2 in the Y direction. This is only valid after performing a
    /// magnetometer calibration.
    ///
    /// - Minimum Value: -19660.8
    /// - Maximum Value: 19660.2
    /// - Default Value: 0
    /// - Units: uT
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MagneticFieldY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_magnetic_field_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(36, "MagneticFieldY", "uT", 4.0, refresh)
    }

    /// The biased magnitude of the magnetic field measured by the
    /// Pigeon 2 in the Z direction. This is only valid after performing a
    /// magnetometer calibration.
    ///
    /// - Minimum Value: -19660.8
    /// - Maximum Value: 19660.2
    /// - Default Value: 0
    /// - Units: uT
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns MagneticFieldZ Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_magnetic_field_z(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(37, "MagneticFieldZ", "uT", 4.0, refresh)
    }

    /// The raw magnitude of the magnetic field measured by the
    /// Pigeon 2 in the X direction. This is only valid after performing a
    /// magnetometer calibration.
    ///
    /// - Minimum Value: -19660.8
    /// - Maximum Value: 19660.2
    /// - Default Value: 0
    /// - Units: uT
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RawMagneticFieldX Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_raw_magnetic_field_x(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(38, "RawMagneticFieldX", "uT", 4.0, refresh)
    }

    /// The raw magnitude of the magnetic field measured by the
    /// Pigeon 2 in the Y direction. This is only valid after performing a
    /// magnetometer calibration.
    ///
    /// - Minimum Value: -19660.8
    /// - Maximum Value: 19660.2
    /// - Default Value: 0
    /// - Units: uT
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RawMagneticFieldY Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_raw_magnetic_field_y(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(39, "RawMagneticFieldY", "uT", 4.0, refresh)
    }

    /// The raw magnitude of the magnetic field measured by the
    /// Pigeon 2 in the Z direction. This is only valid after performing a
    /// magnetometer calibration.
    ///
    /// - Minimum Value: -19660.8
    /// - Maximum Value: 19660.2
    /// - Default Value: 0
    /// - Units: uT
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns RawMagneticFieldZ Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_raw_magnetic_field_z(&self, refresh: bool) -> StatusSignal<f64> {
        self.signal(40, "RawMagneticFieldZ", "uT", 4.0, refresh)
    }

    /// Whether the device is Phoenix Pro licensed.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns IsProLicensed Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_is_pro_licensed(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(41, "IsProLicensed", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(42, "Fault_Hardware", "", 4.0, refresh)
    }

    /// Hardware fault occurred
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Hardware Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_hardware(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(43, "StickyFault_Hardware", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(44, "Fault_Undervoltage", "", 4.0, refresh)
    }

    /// Device supply voltage dropped to near brownout levels
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_Undervoltage Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_undervoltage(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(45, "StickyFault_Undervoltage", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(46, "Fault_BootDuringEnable", "", 4.0, refresh)
    }

    /// Device boot while detecting the enable signal
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootDuringEnable Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_boot_during_enable(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(47, "StickyFault_BootDuringEnable", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(48, "Fault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// An unlicensed feature is in use, device may not behave as
    /// expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_UnlicensedFeatureInUse Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_unlicensed_feature_in_use(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(49, "StickyFault_UnlicensedFeatureInUse", "", 4.0, refresh)
    }

    /// Bootup checks failed: Accelerometer
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootupAccelerometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_bootup_accelerometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(50, "Fault_BootupAccelerometer", "", 4.0, refresh)
    }

    /// Bootup checks failed: Accelerometer
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootupAccelerometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_bootup_accelerometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(51, "StickyFault_BootupAccelerometer", "", 4.0, refresh)
    }

    /// Bootup checks failed: Gyroscope
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootupGyroscope Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_bootup_gyroscope(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(52, "Fault_BootupGyroscope", "", 4.0, refresh)
    }

    /// Bootup checks failed: Gyroscope
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootupGyroscope Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_bootup_gyroscope(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(53, "StickyFault_BootupGyroscope", "", 4.0, refresh)
    }

    /// Bootup checks failed: Magnetometer
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootupMagnetometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_bootup_magnetometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(54, "Fault_BootupMagnetometer", "", 4.0, refresh)
    }

    /// Bootup checks failed: Magnetometer
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootupMagnetometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_bootup_magnetometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(55, "StickyFault_BootupMagnetometer", "", 4.0, refresh)
    }

    /// Motion Detected during bootup.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_BootIntoMotion Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_boot_into_motion(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(56, "Fault_BootIntoMotion", "", 4.0, refresh)
    }

    /// Motion Detected during bootup.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_BootIntoMotion Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_boot_into_motion(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(57, "StickyFault_BootIntoMotion", "", 4.0, refresh)
    }

    /// Motion stack data acquisition was slower than expected
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_DataAcquiredLate Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_data_acquired_late(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(58, "Fault_DataAcquiredLate", "", 4.0, refresh)
    }

    /// Motion stack data acquisition was slower than expected
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_DataAcquiredLate Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_data_acquired_late(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(59, "StickyFault_DataAcquiredLate", "", 4.0, refresh)
    }

    /// Motion stack loop time was slower than expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_LoopTimeSlow Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_loop_time_slow(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(60, "Fault_LoopTimeSlow", "", 4.0, refresh)
    }

    /// Motion stack loop time was slower than expected.
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_LoopTimeSlow Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_loop_time_slow(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(61, "StickyFault_LoopTimeSlow", "", 4.0, refresh)
    }

    /// Magnetometer values are saturated
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_SaturatedMagnetometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_saturated_magnetometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(62, "Fault_SaturatedMagnetometer", "", 4.0, refresh)
    }

    /// Magnetometer values are saturated
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_SaturatedMagnetometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_saturated_magnetometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(63, "StickyFault_SaturatedMagnetometer", "", 4.0, refresh)
    }

    /// Accelerometer values are saturated
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_SaturatedAccelerometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_saturated_accelerometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(64, "Fault_SaturatedAccelerometer", "", 4.0, refresh)
    }

    /// Accelerometer values are saturated
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_SaturatedAccelerometer Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_saturated_accelerometer(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(65, "StickyFault_SaturatedAccelerometer", "", 4.0, refresh)
    }

    /// Gyroscope values are saturated
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns Fault_SaturatedGyroscope Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_fault_saturated_gyroscope(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(66, "Fault_SaturatedGyroscope", "", 4.0, refresh)
    }

    /// Gyroscope values are saturated
    ///
    /// - Default Value: False
    ///
    /// Default Rates:
    /// - CAN: 4.0 Hz
    ///
    /// This refreshes and returns a cached StatusSignal object.
    ///
    /// returns StickyFault_SaturatedGyroscope Status Signal Object
    ///
    /// `refresh`: whether to refresh the StatusSignal before returning it.
    pub fn get_sticky_fault_saturated_gyroscope(&self, refresh: bool) -> StatusSignal<bool> {
        self.signal(67, "StickyFault_SaturatedGyroscope", "", 4.0, refresh)
    }
}

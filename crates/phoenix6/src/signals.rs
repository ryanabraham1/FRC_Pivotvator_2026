// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (ctre/phoenix6/signals/SpnEnums.hpp). Do not edit by hand.
//! Phoenix 6 signal enums (`ctre::phoenix6::signals`). Each C++ `struct XValue { int value; }`
//! becomes a Rust enum whose discriminants are the C++ values; `value()` gives the int back.

// C++ type names are kept (some, like `System_StateValue`, are not UpperCamelCase).
#![allow(
    non_camel_case_types,
    clippy::doc_lazy_continuation,
    clippy::doc_overindented_list_items
)]

/// System state of the device.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum System_StateValue {
    Bootup0 = 0,
    Bootup1 = 1,
    Bootup2 = 2,
    Bootup3 = 3,
    Bootup4 = 4,
    Bootup5 = 5,
    Bootup6 = 6,
    Bootup7 = 7,
    BootBeep = 8,
    ControlDisabled = 9,
    ControlEnabled = 10,
    ControlEnabled11 = 11,
    Fault = 12,
    Recover = 13,
    NotLicensed = 14,
    Production = 15,
}

impl System_StateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Bootup0),
            1 => Some(Self::Bootup1),
            2 => Some(Self::Bootup2),
            3 => Some(Self::Bootup3),
            4 => Some(Self::Bootup4),
            5 => Some(Self::Bootup5),
            6 => Some(Self::Bootup6),
            7 => Some(Self::Bootup7),
            8 => Some(Self::BootBeep),
            9 => Some(Self::ControlDisabled),
            10 => Some(Self::ControlEnabled),
            11 => Some(Self::ControlEnabled11),
            12 => Some(Self::Fault),
            13 => Some(Self::Recover),
            14 => Some(Self::NotLicensed),
            15 => Some(Self::Production),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Bootup0 => "Bootup_0",
            Self::Bootup1 => "Bootup_1",
            Self::Bootup2 => "Bootup_2",
            Self::Bootup3 => "Bootup_3",
            Self::Bootup4 => "Bootup_4",
            Self::Bootup5 => "Bootup_5",
            Self::Bootup6 => "Bootup_6",
            Self::Bootup7 => "Bootup_7",
            Self::BootBeep => "BootBeep",
            Self::ControlDisabled => "ControlDisabled",
            Self::ControlEnabled => "ControlEnabled",
            Self::ControlEnabled11 => "ControlEnabled_11",
            Self::Fault => "Fault",
            Self::Recover => "Recover",
            Self::NotLicensed => "NotLicensed",
            Self::Production => "Production",
        }
    }
}

impl std::fmt::Display for System_StateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for System_StateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Bootup0)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the device is Pro licensed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum IsPROLicensedValue {
    NotLicensed = 0,
    Licensed = 1,
}

impl IsPROLicensedValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NotLicensed),
            1 => Some(Self::Licensed),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::NotLicensed => "NotLicensed",
            Self::Licensed => "Licensed",
        }
    }
}

impl std::fmt::Display for IsPROLicensedValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for IsPROLicensedValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::NotLicensed)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the device is Season Pass licensed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Licensing_IsSeasonPassedValue {
    NotLicensed = 0,
    Licensed = 1,
}

impl Licensing_IsSeasonPassedValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NotLicensed),
            1 => Some(Self::Licensed),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::NotLicensed => "NotLicensed",
            Self::Licensed => "Licensed",
        }
    }
}

impl std::fmt::Display for Licensing_IsSeasonPassedValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Licensing_IsSeasonPassedValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::NotLicensed)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Direction of the sensor to determine positive rotation, as seen facing
/// the LED side of the CANcoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SensorDirectionValue {
    /// Counter-clockwise motion reports positive rotation.
    CounterClockwisePositive = 0,
    /// Clockwise motion reports positive rotation.
    ClockwisePositive = 1,
}

impl SensorDirectionValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::CounterClockwisePositive),
            1 => Some(Self::ClockwisePositive),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::CounterClockwisePositive => "CounterClockwise_Positive",
            Self::ClockwisePositive => "Clockwise_Positive",
        }
    }
}

impl std::fmt::Display for SensorDirectionValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for SensorDirectionValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::CounterClockwisePositive)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether device is locked by FRC.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum FrcLockValue {
    FrcLocked = 1,
    FrcUnlocked = 0,
}

impl FrcLockValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::FrcLocked),
            0 => Some(Self::FrcUnlocked),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::FrcLocked => "Frc_Locked",
            Self::FrcUnlocked => "Frc_Unlocked",
        }
    }
}

impl std::fmt::Display for FrcLockValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for FrcLockValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::FrcLocked)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the robot is enabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum RobotEnableValue {
    Enabled = 1,
    Disabled = 0,
}

impl RobotEnableValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::Enabled),
            0 => Some(Self::Disabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Enabled => "Enabled",
            Self::Disabled => "Disabled",
        }
    }
}

impl std::fmt::Display for RobotEnableValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for RobotEnableValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Enabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The Color of LED1 when it's "On".
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Led1OnColorValue {
    Off = 0,
    Red = 1,
    Green = 2,
    Orange = 3,
    Blue = 4,
    Pink = 5,
    Cyan = 6,
    White = 7,
}

impl Led1OnColorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Off),
            1 => Some(Self::Red),
            2 => Some(Self::Green),
            3 => Some(Self::Orange),
            4 => Some(Self::Blue),
            5 => Some(Self::Pink),
            6 => Some(Self::Cyan),
            7 => Some(Self::White),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Red => "Red",
            Self::Green => "Green",
            Self::Orange => "Orange",
            Self::Blue => "Blue",
            Self::Pink => "Pink",
            Self::Cyan => "Cyan",
            Self::White => "White",
        }
    }
}

impl std::fmt::Display for Led1OnColorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Led1OnColorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Off)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The Color of LED1 when it's "Off".
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Led1OffColorValue {
    Off = 0,
    Red = 1,
    Green = 2,
    Orange = 3,
    Blue = 4,
    Pink = 5,
    Cyan = 6,
    White = 7,
}

impl Led1OffColorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Off),
            1 => Some(Self::Red),
            2 => Some(Self::Green),
            3 => Some(Self::Orange),
            4 => Some(Self::Blue),
            5 => Some(Self::Pink),
            6 => Some(Self::Cyan),
            7 => Some(Self::White),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Red => "Red",
            Self::Green => "Green",
            Self::Orange => "Orange",
            Self::Blue => "Blue",
            Self::Pink => "Pink",
            Self::Cyan => "Cyan",
            Self::White => "White",
        }
    }
}

impl std::fmt::Display for Led1OffColorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Led1OffColorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Off)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The Color of LED2 when it's "On".
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Led2OnColorValue {
    Off = 0,
    Red = 1,
    Green = 2,
    Orange = 3,
    Blue = 4,
    Pink = 5,
    Cyan = 6,
    White = 7,
}

impl Led2OnColorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Off),
            1 => Some(Self::Red),
            2 => Some(Self::Green),
            3 => Some(Self::Orange),
            4 => Some(Self::Blue),
            5 => Some(Self::Pink),
            6 => Some(Self::Cyan),
            7 => Some(Self::White),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Red => "Red",
            Self::Green => "Green",
            Self::Orange => "Orange",
            Self::Blue => "Blue",
            Self::Pink => "Pink",
            Self::Cyan => "Cyan",
            Self::White => "White",
        }
    }
}

impl std::fmt::Display for Led2OnColorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Led2OnColorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Off)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The Color of LED2 when it's "Off".
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Led2OffColorValue {
    Off = 0,
    Red = 1,
    Green = 2,
    Orange = 3,
    Blue = 4,
    Pink = 5,
    Cyan = 6,
    White = 7,
}

impl Led2OffColorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Off),
            1 => Some(Self::Red),
            2 => Some(Self::Green),
            3 => Some(Self::Orange),
            4 => Some(Self::Blue),
            5 => Some(Self::Pink),
            6 => Some(Self::Cyan),
            7 => Some(Self::White),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Red => "Red",
            Self::Green => "Green",
            Self::Orange => "Orange",
            Self::Blue => "Blue",
            Self::Pink => "Pink",
            Self::Cyan => "Cyan",
            Self::White => "White",
        }
    }
}

impl std::fmt::Display for Led2OffColorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Led2OffColorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Off)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the device is enabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum DeviceEnableValue {
    Enabled = 1,
    Disabled = 0,
}

impl DeviceEnableValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::Enabled),
            0 => Some(Self::Disabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Enabled => "Enabled",
            Self::Disabled => "Disabled",
        }
    }
}

impl std::fmt::Display for DeviceEnableValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for DeviceEnableValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Enabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Forward Limit Pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ForwardLimitValue {
    ClosedToGround = 0,
    Open = 1,
}

impl ForwardLimitValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ClosedToGround),
            1 => Some(Self::Open),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::ClosedToGround => "ClosedToGround",
            Self::Open => "Open",
        }
    }
}

impl std::fmt::Display for ForwardLimitValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ForwardLimitValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::ClosedToGround)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Reverse Limit Pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ReverseLimitValue {
    ClosedToGround = 0,
    Open = 1,
}

impl ReverseLimitValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ClosedToGround),
            1 => Some(Self::Open),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::ClosedToGround => "ClosedToGround",
            Self::Open => "Open",
        }
    }
}

impl std::fmt::Display for ReverseLimitValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ReverseLimitValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::ClosedToGround)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The applied rotor polarity as seen from the front of the motor.  This
/// typically is determined by the Inverted config, but can be overridden
/// if using Follower features.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum AppliedRotorPolarityValue {
    /// Positive motor output results in counter-clockwise motion.
    PositiveIsCounterClockwise = 0,
    /// Positive motor output results in clockwise motion.
    PositiveIsClockwise = 1,
}

impl AppliedRotorPolarityValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::PositiveIsCounterClockwise),
            1 => Some(Self::PositiveIsClockwise),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::PositiveIsCounterClockwise => "PositiveIsCounterClockwise",
            Self::PositiveIsClockwise => "PositiveIsClockwise",
        }
    }
}

impl std::fmt::Display for AppliedRotorPolarityValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for AppliedRotorPolarityValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::PositiveIsCounterClockwise)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The active control mode of the motor controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ControlModeValue {
    DisabledOutput = 0,
    NeutralOut = 1,
    StaticBrake = 2,
    DutyCycleOut = 3,
    PositionDutyCycle = 4,
    VelocityDutyCycle = 5,
    MotionMagicDutyCycle = 6,
    DutyCycleFOC = 7,
    PositionDutyCycleFOC = 8,
    VelocityDutyCycleFOC = 9,
    MotionMagicDutyCycleFOC = 10,
    VoltageOut = 11,
    PositionVoltage = 12,
    VelocityVoltage = 13,
    MotionMagicVoltage = 14,
    VoltageFOC = 15,
    PositionVoltageFOC = 16,
    VelocityVoltageFOC = 17,
    MotionMagicVoltageFOC = 18,
    TorqueCurrentFOC = 19,
    PositionTorqueCurrentFOC = 20,
    VelocityTorqueCurrentFOC = 21,
    MotionMagicTorqueCurrentFOC = 22,
    Follower = 23,
    Reserved = 24,
    CoastOut = 25,
    UnauthorizedDevice = 26,
    MusicTone = 27,
    MotionMagicVelocityDutyCycle = 28,
    MotionMagicVelocityDutyCycleFOC = 29,
    MotionMagicVelocityVoltage = 30,
    MotionMagicVelocityVoltageFOC = 31,
    MotionMagicVelocityTorqueCurrentFOC = 32,
    MotionMagicExpoDutyCycle = 33,
    MotionMagicExpoDutyCycleFOC = 34,
    MotionMagicExpoVoltage = 35,
    MotionMagicExpoVoltageFOC = 36,
    MotionMagicExpoTorqueCurrentFOC = 37,
}

impl ControlModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::DisabledOutput),
            1 => Some(Self::NeutralOut),
            2 => Some(Self::StaticBrake),
            3 => Some(Self::DutyCycleOut),
            4 => Some(Self::PositionDutyCycle),
            5 => Some(Self::VelocityDutyCycle),
            6 => Some(Self::MotionMagicDutyCycle),
            7 => Some(Self::DutyCycleFOC),
            8 => Some(Self::PositionDutyCycleFOC),
            9 => Some(Self::VelocityDutyCycleFOC),
            10 => Some(Self::MotionMagicDutyCycleFOC),
            11 => Some(Self::VoltageOut),
            12 => Some(Self::PositionVoltage),
            13 => Some(Self::VelocityVoltage),
            14 => Some(Self::MotionMagicVoltage),
            15 => Some(Self::VoltageFOC),
            16 => Some(Self::PositionVoltageFOC),
            17 => Some(Self::VelocityVoltageFOC),
            18 => Some(Self::MotionMagicVoltageFOC),
            19 => Some(Self::TorqueCurrentFOC),
            20 => Some(Self::PositionTorqueCurrentFOC),
            21 => Some(Self::VelocityTorqueCurrentFOC),
            22 => Some(Self::MotionMagicTorqueCurrentFOC),
            23 => Some(Self::Follower),
            24 => Some(Self::Reserved),
            25 => Some(Self::CoastOut),
            26 => Some(Self::UnauthorizedDevice),
            27 => Some(Self::MusicTone),
            28 => Some(Self::MotionMagicVelocityDutyCycle),
            29 => Some(Self::MotionMagicVelocityDutyCycleFOC),
            30 => Some(Self::MotionMagicVelocityVoltage),
            31 => Some(Self::MotionMagicVelocityVoltageFOC),
            32 => Some(Self::MotionMagicVelocityTorqueCurrentFOC),
            33 => Some(Self::MotionMagicExpoDutyCycle),
            34 => Some(Self::MotionMagicExpoDutyCycleFOC),
            35 => Some(Self::MotionMagicExpoVoltage),
            36 => Some(Self::MotionMagicExpoVoltageFOC),
            37 => Some(Self::MotionMagicExpoTorqueCurrentFOC),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::DisabledOutput => "DisabledOutput",
            Self::NeutralOut => "NeutralOut",
            Self::StaticBrake => "StaticBrake",
            Self::DutyCycleOut => "DutyCycleOut",
            Self::PositionDutyCycle => "PositionDutyCycle",
            Self::VelocityDutyCycle => "VelocityDutyCycle",
            Self::MotionMagicDutyCycle => "MotionMagicDutyCycle",
            Self::DutyCycleFOC => "DutyCycleFOC",
            Self::PositionDutyCycleFOC => "PositionDutyCycleFOC",
            Self::VelocityDutyCycleFOC => "VelocityDutyCycleFOC",
            Self::MotionMagicDutyCycleFOC => "MotionMagicDutyCycleFOC",
            Self::VoltageOut => "VoltageOut",
            Self::PositionVoltage => "PositionVoltage",
            Self::VelocityVoltage => "VelocityVoltage",
            Self::MotionMagicVoltage => "MotionMagicVoltage",
            Self::VoltageFOC => "VoltageFOC",
            Self::PositionVoltageFOC => "PositionVoltageFOC",
            Self::VelocityVoltageFOC => "VelocityVoltageFOC",
            Self::MotionMagicVoltageFOC => "MotionMagicVoltageFOC",
            Self::TorqueCurrentFOC => "TorqueCurrentFOC",
            Self::PositionTorqueCurrentFOC => "PositionTorqueCurrentFOC",
            Self::VelocityTorqueCurrentFOC => "VelocityTorqueCurrentFOC",
            Self::MotionMagicTorqueCurrentFOC => "MotionMagicTorqueCurrentFOC",
            Self::Follower => "Follower",
            Self::Reserved => "Reserved",
            Self::CoastOut => "CoastOut",
            Self::UnauthorizedDevice => "UnauthorizedDevice",
            Self::MusicTone => "MusicTone",
            Self::MotionMagicVelocityDutyCycle => "MotionMagicVelocityDutyCycle",
            Self::MotionMagicVelocityDutyCycleFOC => "MotionMagicVelocityDutyCycleFOC",
            Self::MotionMagicVelocityVoltage => "MotionMagicVelocityVoltage",
            Self::MotionMagicVelocityVoltageFOC => "MotionMagicVelocityVoltageFOC",
            Self::MotionMagicVelocityTorqueCurrentFOC => "MotionMagicVelocityTorqueCurrentFOC",
            Self::MotionMagicExpoDutyCycle => "MotionMagicExpoDutyCycle",
            Self::MotionMagicExpoDutyCycleFOC => "MotionMagicExpoDutyCycleFOC",
            Self::MotionMagicExpoVoltage => "MotionMagicExpoVoltage",
            Self::MotionMagicExpoVoltageFOC => "MotionMagicExpoVoltageFOC",
            Self::MotionMagicExpoTorqueCurrentFOC => "MotionMagicExpoTorqueCurrentFOC",
        }
    }
}

impl std::fmt::Display for ControlModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ControlModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::DisabledOutput)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Status of the temperature sensor of the external motor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ExternalMotorTempStatusValue {
    /// Talon is collecting information on the sensor.
    Collecting = 0,
    /// Temperature sensor appears to be disconnected.
    Disconnected = 1,
    /// Temperature sensor is too hot to allow motor operation.
    TooHot = 2,
    /// Temperature sensor is normal.
    Normal = 3,
    /// Temperature sensor is present but is not used.  Most likely the motor
    /// arrangement is brushed or disabled.
    NotUsed = 4,
    /// Temperature sensor appears to be for the wrong motor arrangement, or
    /// signals are shorted.
    WrongMotorOrShorted = 5,
}

impl ExternalMotorTempStatusValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Collecting),
            1 => Some(Self::Disconnected),
            2 => Some(Self::TooHot),
            3 => Some(Self::Normal),
            4 => Some(Self::NotUsed),
            5 => Some(Self::WrongMotorOrShorted),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Collecting => "Collecting",
            Self::Disconnected => "Disconnected",
            Self::TooHot => "TooHot",
            Self::Normal => "Normal",
            Self::NotUsed => "NotUsed",
            Self::WrongMotorOrShorted => "WrongMotorOrShorted",
        }
    }
}

impl std::fmt::Display for ExternalMotorTempStatusValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ExternalMotorTempStatusValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Collecting)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the closed-loop is running on position or velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum PIDRefPIDErr_ClosedLoopModeValue {
    Position = 0,
    Velocity = 1,
}

impl PIDRefPIDErr_ClosedLoopModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Position),
            1 => Some(Self::Velocity),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Position => "Position",
            Self::Velocity => "Velocity",
        }
    }
}

impl std::fmt::Display for PIDRefPIDErr_ClosedLoopModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for PIDRefPIDErr_ClosedLoopModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Position)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The output mode of the PID controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum PIDOutput_PIDOutputModeValue {
    DutyCycle = 0,
    Voltage = 1,
    TorqueCurrentFOC = 2,
}

impl PIDOutput_PIDOutputModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::DutyCycle),
            1 => Some(Self::Voltage),
            2 => Some(Self::TorqueCurrentFOC),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::DutyCycle => "DutyCycle",
            Self::Voltage => "Voltage",
            Self::TorqueCurrentFOC => "TorqueCurrentFOC",
        }
    }
}

impl std::fmt::Display for PIDOutput_PIDOutputModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for PIDOutput_PIDOutputModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::DutyCycle)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the closed-loop is running on position or velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum PIDRefSlopeECUTime_ClosedLoopModeValue {
    Position = 0,
    Velocity = 1,
}

impl PIDRefSlopeECUTime_ClosedLoopModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Position),
            1 => Some(Self::Velocity),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Position => "Position",
            Self::Velocity => "Velocity",
        }
    }
}

impl std::fmt::Display for PIDRefSlopeECUTime_ClosedLoopModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for PIDRefSlopeECUTime_ClosedLoopModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Position)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Assess the status of the motor output with respect to load and supply.
///
/// This routine can be used to determine the general status of motor
/// commutation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum MotorOutputStatusValue {
    /// The status of motor output could not be determined.
    Unknown = 0,
    /// Motor output is disabled.
    Off = 1,
    /// The motor is in neutral-brake.
    StaticBraking = 2,
    /// The motor is loaded in a typical fashion, drawing current from the
    /// supply, and successfully turning the rotor in the direction of applied
    /// voltage.
    Motoring = 3,
    /// The same as Motoring, except the rotor is being backdriven as the
    /// motor output is not enough to defeat load forces.
    DiscordantMotoring = 4,
    /// The motor is braking in such a way where motor current is traveling
    /// back to the supply (typically a battery).
    RegenBraking = 5,
}

impl MotorOutputStatusValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Unknown),
            1 => Some(Self::Off),
            2 => Some(Self::StaticBraking),
            3 => Some(Self::Motoring),
            4 => Some(Self::DiscordantMotoring),
            5 => Some(Self::RegenBraking),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Unknown => "Unknown",
            Self::Off => "Off",
            Self::StaticBraking => "StaticBraking",
            Self::Motoring => "Motoring",
            Self::DiscordantMotoring => "DiscordantMotoring",
            Self::RegenBraking => "RegenBraking",
        }
    }
}

impl std::fmt::Display for MotorOutputStatusValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for MotorOutputStatusValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Unknown)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The active control mode of the differential controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum DifferentialControlModeValue {
    DisabledOutput = 0,
    NeutralOut = 1,
    StaticBrake = 2,
    DutyCycleOut = 3,
    PositionDutyCycle = 4,
    VelocityDutyCycle = 5,
    MotionMagicDutyCycle = 6,
    DutyCycleFOC = 7,
    PositionDutyCycleFOC = 8,
    VelocityDutyCycleFOC = 9,
    MotionMagicDutyCycleFOC = 10,
    VoltageOut = 11,
    PositionVoltage = 12,
    VelocityVoltage = 13,
    MotionMagicVoltage = 14,
    VoltageFOC = 15,
    PositionVoltageFOC = 16,
    VelocityVoltageFOC = 17,
    MotionMagicVoltageFOC = 18,
    TorqueCurrentFOC = 19,
    PositionTorqueCurrentFOC = 20,
    VelocityTorqueCurrentFOC = 21,
    MotionMagicTorqueCurrentFOC = 22,
    Follower = 23,
    Reserved = 24,
    CoastOut = 25,
    UnauthorizedDevice = 26,
    MusicTone = 27,
    MotionMagicVelocityDutyCycle = 28,
    MotionMagicVelocityDutyCycleFOC = 29,
    MotionMagicVelocityVoltage = 30,
    MotionMagicVelocityVoltageFOC = 31,
    MotionMagicVelocityTorqueCurrentFOC = 32,
    MotionMagicExpoDutyCycle = 33,
    MotionMagicExpoDutyCycleFOC = 34,
    MotionMagicExpoVoltage = 35,
    MotionMagicExpoVoltageFOC = 36,
    MotionMagicExpoTorqueCurrentFOC = 37,
}

impl DifferentialControlModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::DisabledOutput),
            1 => Some(Self::NeutralOut),
            2 => Some(Self::StaticBrake),
            3 => Some(Self::DutyCycleOut),
            4 => Some(Self::PositionDutyCycle),
            5 => Some(Self::VelocityDutyCycle),
            6 => Some(Self::MotionMagicDutyCycle),
            7 => Some(Self::DutyCycleFOC),
            8 => Some(Self::PositionDutyCycleFOC),
            9 => Some(Self::VelocityDutyCycleFOC),
            10 => Some(Self::MotionMagicDutyCycleFOC),
            11 => Some(Self::VoltageOut),
            12 => Some(Self::PositionVoltage),
            13 => Some(Self::VelocityVoltage),
            14 => Some(Self::MotionMagicVoltage),
            15 => Some(Self::VoltageFOC),
            16 => Some(Self::PositionVoltageFOC),
            17 => Some(Self::VelocityVoltageFOC),
            18 => Some(Self::MotionMagicVoltageFOC),
            19 => Some(Self::TorqueCurrentFOC),
            20 => Some(Self::PositionTorqueCurrentFOC),
            21 => Some(Self::VelocityTorqueCurrentFOC),
            22 => Some(Self::MotionMagicTorqueCurrentFOC),
            23 => Some(Self::Follower),
            24 => Some(Self::Reserved),
            25 => Some(Self::CoastOut),
            26 => Some(Self::UnauthorizedDevice),
            27 => Some(Self::MusicTone),
            28 => Some(Self::MotionMagicVelocityDutyCycle),
            29 => Some(Self::MotionMagicVelocityDutyCycleFOC),
            30 => Some(Self::MotionMagicVelocityVoltage),
            31 => Some(Self::MotionMagicVelocityVoltageFOC),
            32 => Some(Self::MotionMagicVelocityTorqueCurrentFOC),
            33 => Some(Self::MotionMagicExpoDutyCycle),
            34 => Some(Self::MotionMagicExpoDutyCycleFOC),
            35 => Some(Self::MotionMagicExpoVoltage),
            36 => Some(Self::MotionMagicExpoVoltageFOC),
            37 => Some(Self::MotionMagicExpoTorqueCurrentFOC),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::DisabledOutput => "DisabledOutput",
            Self::NeutralOut => "NeutralOut",
            Self::StaticBrake => "StaticBrake",
            Self::DutyCycleOut => "DutyCycleOut",
            Self::PositionDutyCycle => "PositionDutyCycle",
            Self::VelocityDutyCycle => "VelocityDutyCycle",
            Self::MotionMagicDutyCycle => "MotionMagicDutyCycle",
            Self::DutyCycleFOC => "DutyCycleFOC",
            Self::PositionDutyCycleFOC => "PositionDutyCycleFOC",
            Self::VelocityDutyCycleFOC => "VelocityDutyCycleFOC",
            Self::MotionMagicDutyCycleFOC => "MotionMagicDutyCycleFOC",
            Self::VoltageOut => "VoltageOut",
            Self::PositionVoltage => "PositionVoltage",
            Self::VelocityVoltage => "VelocityVoltage",
            Self::MotionMagicVoltage => "MotionMagicVoltage",
            Self::VoltageFOC => "VoltageFOC",
            Self::PositionVoltageFOC => "PositionVoltageFOC",
            Self::VelocityVoltageFOC => "VelocityVoltageFOC",
            Self::MotionMagicVoltageFOC => "MotionMagicVoltageFOC",
            Self::TorqueCurrentFOC => "TorqueCurrentFOC",
            Self::PositionTorqueCurrentFOC => "PositionTorqueCurrentFOC",
            Self::VelocityTorqueCurrentFOC => "VelocityTorqueCurrentFOC",
            Self::MotionMagicTorqueCurrentFOC => "MotionMagicTorqueCurrentFOC",
            Self::Follower => "Follower",
            Self::Reserved => "Reserved",
            Self::CoastOut => "CoastOut",
            Self::UnauthorizedDevice => "UnauthorizedDevice",
            Self::MusicTone => "MusicTone",
            Self::MotionMagicVelocityDutyCycle => "MotionMagicVelocityDutyCycle",
            Self::MotionMagicVelocityDutyCycleFOC => "MotionMagicVelocityDutyCycleFOC",
            Self::MotionMagicVelocityVoltage => "MotionMagicVelocityVoltage",
            Self::MotionMagicVelocityVoltageFOC => "MotionMagicVelocityVoltageFOC",
            Self::MotionMagicVelocityTorqueCurrentFOC => "MotionMagicVelocityTorqueCurrentFOC",
            Self::MotionMagicExpoDutyCycle => "MotionMagicExpoDutyCycle",
            Self::MotionMagicExpoDutyCycleFOC => "MotionMagicExpoDutyCycleFOC",
            Self::MotionMagicExpoVoltage => "MotionMagicExpoVoltage",
            Self::MotionMagicExpoVoltageFOC => "MotionMagicExpoVoltageFOC",
            Self::MotionMagicExpoTorqueCurrentFOC => "MotionMagicExpoTorqueCurrentFOC",
        }
    }
}

impl std::fmt::Display for DifferentialControlModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for DifferentialControlModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::DisabledOutput)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the closed-loop is running on position or velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum DiffPIDRefPIDErr_ClosedLoopModeValue {
    Position = 0,
    Velocity = 1,
}

impl DiffPIDRefPIDErr_ClosedLoopModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Position),
            1 => Some(Self::Velocity),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Position => "Position",
            Self::Velocity => "Velocity",
        }
    }
}

impl std::fmt::Display for DiffPIDRefPIDErr_ClosedLoopModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for DiffPIDRefPIDErr_ClosedLoopModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Position)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The output mode of the differential PID controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum DiffPIDOutput_PIDOutputModeValue {
    DutyCycle = 0,
    Voltage = 1,
    TorqueCurrentFOC = 2,
}

impl DiffPIDOutput_PIDOutputModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::DutyCycle),
            1 => Some(Self::Voltage),
            2 => Some(Self::TorqueCurrentFOC),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::DutyCycle => "DutyCycle",
            Self::Voltage => "Voltage",
            Self::TorqueCurrentFOC => "TorqueCurrentFOC",
        }
    }
}

impl std::fmt::Display for DiffPIDOutput_PIDOutputModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for DiffPIDOutput_PIDOutputModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::DutyCycle)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the closed-loop is running on position or velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum DiffPIDRefSlopeECUTime_ClosedLoopModeValue {
    Position = 0,
    Velocity = 1,
}

impl DiffPIDRefSlopeECUTime_ClosedLoopModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Position),
            1 => Some(Self::Velocity),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Position => "Position",
            Self::Velocity => "Velocity",
        }
    }
}

impl std::fmt::Display for DiffPIDRefSlopeECUTime_ClosedLoopModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for DiffPIDRefSlopeECUTime_ClosedLoopModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Position)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Gravity feedforward/feedback type.
///
/// This determines the type of the gravity feedforward/feedback.
///
/// Choose Elevator_Static for systems where the gravity feedforward is
/// constant, such as an elevator. The gravity feedforward output will
/// always have the same sign.
///
/// Choose Arm_Cosine for systems where the gravity feedback is dependent
/// on the angular position of the mechanism, such as an arm. The gravity
/// feedback output will vary depending on the mechanism angular position.
/// Note that the sensor offset and ratios must be configured so that the
/// sensor reports a position of 0 when the mechanism is horizonal
/// (parallel to the ground), and the reported sensor position is 1:1 with
/// the mechanism.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum GravityTypeValue {
    /// The system's gravity feedforward is constant, such as an elevator. The
    /// gravity feedforward output will always have the same sign.
    ElevatorStatic = 0,
    /// The system's gravity feedback is dependent on the angular position of
    /// the mechanism, such as an arm. The gravity feedback output will vary
    /// depending on the mechanism angular position. Note that the sensor
    /// offset and ratios must be configured so that the sensor reports a
    /// position of 0 when the mechanism is horizonal (parallel to the
    /// ground), and the reported sensor position is 1:1 with the mechanism.
    ArmCosine = 1,
}

impl GravityTypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ElevatorStatic),
            1 => Some(Self::ArmCosine),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::ElevatorStatic => "Elevator_Static",
            Self::ArmCosine => "Arm_Cosine",
        }
    }
}

impl std::fmt::Display for GravityTypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for GravityTypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::ElevatorStatic)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Invert state of the device as seen from the front of the motor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum InvertedValue {
    /// Positive motor output results in counter-clockwise motion.
    CounterClockwisePositive = 0,
    /// Positive motor output results in clockwise motion.
    ClockwisePositive = 1,
}

impl InvertedValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::CounterClockwisePositive),
            1 => Some(Self::ClockwisePositive),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::CounterClockwisePositive => "CounterClockwise_Positive",
            Self::ClockwisePositive => "Clockwise_Positive",
        }
    }
}

impl std::fmt::Display for InvertedValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for InvertedValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::CounterClockwisePositive)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The state of the motor controller bridge when output is neutral or
/// disabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum NeutralModeValue {
    Coast = 0,
    Brake = 1,
}

impl NeutralModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Coast),
            1 => Some(Self::Brake),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Coast => "Coast",
            Self::Brake => "Brake",
        }
    }
}

impl std::fmt::Display for NeutralModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for NeutralModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Coast)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Choose what sensor source is reported via API and used by closed-loop
/// and limit features.  The default is RotorSensor, which uses the
/// internal rotor sensor in the Talon.
///
/// Choose Remote* to use another sensor on the same CAN bus (this also
/// requires setting FeedbackRemoteSensorID).  Talon will update its
/// position and velocity whenever the remote sensor publishes its
/// information on CAN bus, and the Talon internal rotor will not be used.
///
/// Choose Fused* (requires Phoenix Pro) and Talon will fuse another
/// sensor's information with the internal rotor, which provides the best
/// possible position and velocity for accuracy and bandwidth (this also
/// requires setting FeedbackRemoteSensorID).  This was developed for
/// applications such as swerve-azimuth.
///
/// Choose Sync* (requires Phoenix Pro) and Talon will synchronize its
/// internal rotor position against another sensor, then continue to use
/// the rotor sensor for closed loop control (this also requires setting
/// FeedbackRemoteSensorID).  The Talon will report if its internal
/// position differs significantly from the reported remote sensor
/// position.  This was developed for mechanisms where there is a risk of
/// the sensor failing in such a way that it reports a position that does
/// not match the mechanism, such as the sensor mounting assembly breaking
/// off.
///
/// Choose RemotePigeon2Yaw, RemotePigeon2Pitch, and RemotePigeon2Roll to
/// use another Pigeon2 on the same CAN bus (this also requires setting
/// FeedbackRemoteSensorID).  Talon will update its position to match the
/// selected value whenever Pigeon2 publishes its information on CAN bus.
/// Note that the Talon position will be in rotations and not degrees.
///
/// Note: When the feedback source is changed to Fused* or Sync*, the
/// Talon needs a period of time to fuse before sensor-based
/// (soft-limit, closed loop, etc.) features are used. This period of
/// time is determined by the update frequency of the remote sensor's
/// Position signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum FeedbackSensorSourceValue {
    /// Use the internal rotor sensor in the Talon.
    RotorSensor = 0,
    /// Use another CANcoder on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position and velocity
    /// whenever CANcoder publishes its information on CAN bus, and the Talon
    /// internal rotor will not be used.
    RemoteCANcoder = 1,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position to match the
    /// Pigeon2 yaw whenever Pigeon2 publishes its information on CAN bus.
    /// Note that the Talon position will be in rotations and not degrees.
    RemotePigeon2Yaw = 2,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position to match the
    /// Pigeon2 pitch whenever Pigeon2 publishes its information on CAN bus.
    /// Note that the Talon position will be in rotations and not degrees.
    RemotePigeon2Pitch = 3,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position to match the
    /// Pigeon2 roll whenever Pigeon2 publishes its information on CAN bus.
    /// Note that the Talon position will be in rotations and not degrees.
    RemotePigeon2Roll = 4,
    /// Requires Phoenix Pro; Talon will fuse another CANcoder's information
    /// with the internal rotor, which provides the best possible position and
    /// velocity for accuracy and bandwidth (this also requires setting
    /// FeedbackRemoteSensorID).  FusedCANcoder was developed for applications
    /// such as swerve-azimuth.
    FusedCANcoder = 5,
    /// Requires Phoenix Pro; Talon will synchronize its internal rotor
    /// position against another CANcoder, then continue to use the rotor
    /// sensor for closed loop control (this also requires setting
    /// FeedbackRemoteSensorID).  The Talon will report if its internal
    /// position differs significantly from the reported CANcoder position.
    /// SyncCANcoder was developed for mechanisms where there is a risk of the
    /// CANcoder failing in such a way that it reports a position that does
    /// not match the mechanism, such as the sensor mounting assembly breaking
    /// off.
    SyncCANcoder = 6,
    /// Use a pulse-width encoder remotely attached to the Sensor Input 1
    /// (S1IN) on the CTR Electronics' CANdi™ (this also requires setting
    /// FeedbackRemoteSensorID). Talon will update its position and velocity
    /// whenever the CTR Electronics' CANdi™ publishes its information on CAN
    /// bus, and the Talon internal rotor will not be used.
    RemoteCANdiPWM1 = 9,
    /// Use a pulse-width encoder remotely attached to the Sensor Input 2
    /// (S2IN) on the CTR Electronics' CANdi™ (this also requires setting
    /// FeedbackRemoteSensorID). Talon will update its position and velocity
    /// whenever the CTR Electronics' CANdi™ publishes its information on CAN
    /// bus, and the Talon internal rotor will not be used.
    RemoteCANdiPWM2 = 10,
    /// Use a quadrature encoder remotely attached to the two Sensor Inputs on
    /// the CTR Electronics' CANdi™ (this also requires setting
    /// FeedbackRemoteSensorID). Talon will update its position and velocity
    /// whenever the CTR Electronics' CANdi™ publishes its information on CAN
    /// bus, and the Talon internal rotor will not be used.
    RemoteCANdiQuadrature = 11,
    /// Requires Phoenix Pro; Talon will fuse a pulse-width encoder remotely
    /// attached to the Sensor Input 1 (S1IN) on the CTR Electronics' CANdi™,
    /// which provides the best possible position and velocity for accuracy
    /// and bandwidth (this also requires setting FeedbackRemoteSensorID).
    /// FusedCANdi was developed for applications such as swerve-azimuth.
    FusedCANdiPWM1 = 12,
    /// Requires Phoenix Pro; Talon will fuse a pulse-width encoder remotely
    /// attached to the Sensor Input 2 (S2IN) on the CTR Electronics' CANdi™,
    /// which provides the best possible position and velocity for accuracy
    /// and bandwidth (this also requires setting FeedbackRemoteSensorID).
    /// FusedCANdi was developed for applications such as swerve-azimuth.
    FusedCANdiPWM2 = 13,
    /// Requires Phoenix Pro; Talon will fuse a qaudrature encoder remotely
    /// attached to the two Sensor Inputs on the CTR Electronics' CANdi™. This
    /// provides velocity and relative position measurements. This also
    /// requires setting FeedbackRemoteSensorID.
    FusedCANdiQuadrature = 14,
    /// Requires Phoenix Pro; Talon will synchronize its internal rotor
    /// position against the pulse-width encoder attached to Sensor Input 1
    /// (S1IN), then continue to use the rotor sensor for closed loop control
    /// (this also requires setting FeedbackRemoteSensorID).  The Talon will
    /// report if its internal position differs significantly from the
    /// reported PWM position.  SyncCANdi was developed for mechanisms where
    /// there is a risk of the CTR Electronics' CANdi™ failing in such a way
    /// that it reports a position that does not match the mechanism, such as
    /// the sensor mounting assembly breaking off.
    SyncCANdiPWM1 = 15,
    /// Requires Phoenix Pro; Talon will synchronize its internal rotor
    /// position against the pulse-width encoder attached to Sensor Input 1
    /// (S1IN), then continue to use the rotor sensor for closed loop control
    /// (this also requires setting FeedbackRemoteSensorID).  The Talon will
    /// report if its internal position differs significantly from the
    /// reported PWM position.  SyncCANdi was developed for mechanisms where
    /// there is a risk of the CTR Electronics' CANdi™ failing in such a way
    /// that it reports a position that does not match the mechanism, such as
    /// the sensor mounting assembly breaking off.
    SyncCANdiPWM2 = 16,
}

impl FeedbackSensorSourceValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::RotorSensor),
            1 => Some(Self::RemoteCANcoder),
            2 => Some(Self::RemotePigeon2Yaw),
            3 => Some(Self::RemotePigeon2Pitch),
            4 => Some(Self::RemotePigeon2Roll),
            5 => Some(Self::FusedCANcoder),
            6 => Some(Self::SyncCANcoder),
            9 => Some(Self::RemoteCANdiPWM1),
            10 => Some(Self::RemoteCANdiPWM2),
            11 => Some(Self::RemoteCANdiQuadrature),
            12 => Some(Self::FusedCANdiPWM1),
            13 => Some(Self::FusedCANdiPWM2),
            14 => Some(Self::FusedCANdiQuadrature),
            15 => Some(Self::SyncCANdiPWM1),
            16 => Some(Self::SyncCANdiPWM2),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::RotorSensor => "RotorSensor",
            Self::RemoteCANcoder => "RemoteCANcoder",
            Self::RemotePigeon2Yaw => "RemotePigeon2Yaw",
            Self::RemotePigeon2Pitch => "RemotePigeon2Pitch",
            Self::RemotePigeon2Roll => "RemotePigeon2Roll",
            Self::FusedCANcoder => "FusedCANcoder",
            Self::SyncCANcoder => "SyncCANcoder",
            Self::RemoteCANdiPWM1 => "RemoteCANdiPWM1",
            Self::RemoteCANdiPWM2 => "RemoteCANdiPWM2",
            Self::RemoteCANdiQuadrature => "RemoteCANdiQuadrature",
            Self::FusedCANdiPWM1 => "FusedCANdiPWM1",
            Self::FusedCANdiPWM2 => "FusedCANdiPWM2",
            Self::FusedCANdiQuadrature => "FusedCANdiQuadrature",
            Self::SyncCANdiPWM1 => "SyncCANdiPWM1",
            Self::SyncCANdiPWM2 => "SyncCANdiPWM2",
        }
    }
}

impl std::fmt::Display for FeedbackSensorSourceValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for FeedbackSensorSourceValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::RotorSensor)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Determines if the forward limit switch is normally-open (default) or
/// normally-closed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ForwardLimitTypeValue {
    NormallyOpen = 0,
    NormallyClosed = 1,
}

impl ForwardLimitTypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NormallyOpen),
            1 => Some(Self::NormallyClosed),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::NormallyOpen => "NormallyOpen",
            Self::NormallyClosed => "NormallyClosed",
        }
    }
}

impl std::fmt::Display for ForwardLimitTypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ForwardLimitTypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::NormallyOpen)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Determines where to poll the forward limit switch.  This defaults to
/// the forward limit switch pin on the limit switch connector.
///
/// Choose RemoteTalonFX to use the forward limit switch attached to
/// another Talon FX on the same CAN bus (this also requires setting
/// ForwardLimitRemoteSensorID).
///
/// Choose RemoteCANifier to use the forward limit switch attached to
/// another CANifier on the same CAN bus (this also requires setting
/// ForwardLimitRemoteSensorID).
///
/// Choose RemoteCANcoder to use another CANcoder on the same CAN bus
/// (this also requires setting ForwardLimitRemoteSensorID).  The forward
/// limit will assert when the CANcoder magnet strength changes from BAD
/// (red) to ADEQUATE (orange) or GOOD (green).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ForwardLimitSourceValue {
    /// Use the forward limit switch pin on the limit switch connector.
    LimitSwitchPin = 0,
    /// Use the forward limit switch attached to another Talon FX on the same
    /// CAN bus (this also requires setting ForwardLimitRemoteSensorID).
    RemoteTalonFX = 1,
    /// Use the forward limit switch attached to another CANifier on the same
    /// CAN bus (this also requires setting ForwardLimitRemoteSensorID).
    RemoteCANifier = 2,
    /// Use another CANcoder on the same CAN bus (this also requires setting
    /// ForwardLimitRemoteSensorID).  The forward limit will assert when the
    /// CANcoder magnet strength changes from BAD (red) to ADEQUATE (orange)
    /// or GOOD (green).
    RemoteCANcoder = 4,
    /// Use another CANrange on the same CAN bus (this also requires setting
    /// ForwardLimitRemoteSensorID).  The forward limit will assert when the
    /// CANrange proximity detect is tripped.
    RemoteCANrange = 6,
    /// Use another CTR Electronics' CANdi™ on the same CAN bus (this also
    /// requires setting ForwardLimitRemoteSensorID).  The forward limit will
    /// assert when the CTR Electronics' CANdi™ Signal 1 Input (S1IN) pin
    /// matches the configured closed state.
    RemoteCANdiS1 = 7,
    /// Use another CTR Electronics' CANdi™ on the same CAN bus (this also
    /// requires setting ForwardLimitRemoteSensorID).  The forward limit will
    /// assert when the CTR Electronics' CANdi™ Signal 2 Input (S2IN) pin
    /// matches the configured closed state.
    RemoteCANdiS2 = 8,
    /// Disable the forward limit switch.
    Disabled = 3,
}

impl ForwardLimitSourceValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::LimitSwitchPin),
            1 => Some(Self::RemoteTalonFX),
            2 => Some(Self::RemoteCANifier),
            4 => Some(Self::RemoteCANcoder),
            6 => Some(Self::RemoteCANrange),
            7 => Some(Self::RemoteCANdiS1),
            8 => Some(Self::RemoteCANdiS2),
            3 => Some(Self::Disabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::LimitSwitchPin => "LimitSwitchPin",
            Self::RemoteTalonFX => "RemoteTalonFX",
            Self::RemoteCANifier => "RemoteCANifier",
            Self::RemoteCANcoder => "RemoteCANcoder",
            Self::RemoteCANrange => "RemoteCANrange",
            Self::RemoteCANdiS1 => "RemoteCANdiS1",
            Self::RemoteCANdiS2 => "RemoteCANdiS2",
            Self::Disabled => "Disabled",
        }
    }
}

impl std::fmt::Display for ForwardLimitSourceValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ForwardLimitSourceValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::LimitSwitchPin)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Determines if the reverse limit switch is normally-open (default) or
/// normally-closed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ReverseLimitTypeValue {
    NormallyOpen = 0,
    NormallyClosed = 1,
}

impl ReverseLimitTypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::NormallyOpen),
            1 => Some(Self::NormallyClosed),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::NormallyOpen => "NormallyOpen",
            Self::NormallyClosed => "NormallyClosed",
        }
    }
}

impl std::fmt::Display for ReverseLimitTypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ReverseLimitTypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::NormallyOpen)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Determines where to poll the reverse limit switch.  This defaults to
/// the reverse limit switch pin on the limit switch connector.
///
/// Choose RemoteTalonFX to use the reverse limit switch attached to
/// another Talon FX on the same CAN bus (this also requires setting
/// ReverseLimitRemoteSensorID).
///
/// Choose RemoteCANifier to use the reverse limit switch attached to
/// another CANifier on the same CAN bus (this also requires setting
/// ReverseLimitRemoteSensorID).
///
/// Choose RemoteCANcoder to use another CANcoder on the same CAN bus
/// (this also requires setting ReverseLimitRemoteSensorID).  The reverse
/// limit will assert when the CANcoder magnet strength changes from BAD
/// (red) to ADEQUATE (orange) or GOOD (green).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ReverseLimitSourceValue {
    /// Use the reverse limit switch pin on the limit switch connector.
    LimitSwitchPin = 0,
    /// Use the reverse limit switch attached to another Talon FX on the same
    /// CAN bus (this also requires setting ReverseLimitRemoteSensorID).
    RemoteTalonFX = 1,
    /// Use the reverse limit switch attached to another CANifier on the same
    /// CAN bus (this also requires setting ReverseLimitRemoteSensorID).
    RemoteCANifier = 2,
    /// Use another CANcoder on the same CAN bus (this also requires setting
    /// ReverseLimitRemoteSensorID).  The reverse limit will assert when the
    /// CANcoder magnet strength changes from BAD (red) to ADEQUATE (orange)
    /// or GOOD (green).
    RemoteCANcoder = 4,
    /// Use another CANrange on the same CAN bus (this also requires setting
    /// ReverseLimitRemoteSensorID).  The reverse limit will assert when the
    /// CANrange proximity detect is tripped.
    RemoteCANrange = 6,
    /// Use another CTR Electronics' CANdi™ on the same CAN bus (this also
    /// requires setting ForwardLimitRemoteSensorID).  The forward limit will
    /// assert when the CTR Electronics' CANdi™ Signal 1 Input (S1IN) pin
    /// matches the configured closed state.
    RemoteCANdiS1 = 7,
    /// Use another CTR Electronics' CANdi™ on the same CAN bus (this also
    /// requires setting ForwardLimitRemoteSensorID).  The forward limit will
    /// assert when CANdi™ Signal 2 Input (S2IN) pin matches the configured
    /// closed state.
    RemoteCANdiS2 = 8,
    /// Disable the reverse limit switch.
    Disabled = 3,
}

impl ReverseLimitSourceValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::LimitSwitchPin),
            1 => Some(Self::RemoteTalonFX),
            2 => Some(Self::RemoteCANifier),
            4 => Some(Self::RemoteCANcoder),
            6 => Some(Self::RemoteCANrange),
            7 => Some(Self::RemoteCANdiS1),
            8 => Some(Self::RemoteCANdiS2),
            3 => Some(Self::Disabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::LimitSwitchPin => "LimitSwitchPin",
            Self::RemoteTalonFX => "RemoteTalonFX",
            Self::RemoteCANifier => "RemoteCANifier",
            Self::RemoteCANcoder => "RemoteCANcoder",
            Self::RemoteCANrange => "RemoteCANrange",
            Self::RemoteCANdiS1 => "RemoteCANdiS1",
            Self::RemoteCANdiS2 => "RemoteCANdiS2",
            Self::Disabled => "Disabled",
        }
    }
}

impl std::fmt::Display for ReverseLimitSourceValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ReverseLimitSourceValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::LimitSwitchPin)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Magnet health as measured by CANcoder.
///
/// Red indicates too close or too far, Orange is adequate but with
/// reduced accuracy, green is ideal. Invalid means the accuracy cannot be
/// determined.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum MagnetHealthValue {
    /// The magnet is too close or too far from the CANcoder.
    MagnetRed = 1,
    /// Magnet health is adequate but with reduced accuracy.
    MagnetOrange = 2,
    /// Magnet health is ideal.
    MagnetGreen = 3,
    /// The accuracy cannot be determined.
    MagnetInvalid = 0,
}

impl MagnetHealthValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::MagnetRed),
            2 => Some(Self::MagnetOrange),
            3 => Some(Self::MagnetGreen),
            0 => Some(Self::MagnetInvalid),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::MagnetRed => "Magnet_Red",
            Self::MagnetOrange => "Magnet_Orange",
            Self::MagnetGreen => "Magnet_Green",
            Self::MagnetInvalid => "Magnet_Invalid",
        }
    }
}

impl std::fmt::Display for MagnetHealthValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for MagnetHealthValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::MagnetRed)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The applied output of the bridge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum BridgeOutputValue {
    BridgeReqCoast = 0,
    BridgeReqBrake = 1,
    BridgeReqTrapez = 6,
    BridgeReqFOCTorque = 7,
    BridgeReqMusicTone = 8,
    BridgeReqFOCEasy = 9,
    BridgeReqFaultBrake = 12,
    BridgeReqFaultCoast = 13,
    BridgeReqActiveBrake = 14,
    BridgeReqVariableBrake = 15,
}

impl BridgeOutputValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::BridgeReqCoast),
            1 => Some(Self::BridgeReqBrake),
            6 => Some(Self::BridgeReqTrapez),
            7 => Some(Self::BridgeReqFOCTorque),
            8 => Some(Self::BridgeReqMusicTone),
            9 => Some(Self::BridgeReqFOCEasy),
            12 => Some(Self::BridgeReqFaultBrake),
            13 => Some(Self::BridgeReqFaultCoast),
            14 => Some(Self::BridgeReqActiveBrake),
            15 => Some(Self::BridgeReqVariableBrake),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::BridgeReqCoast => "BridgeReq_Coast",
            Self::BridgeReqBrake => "BridgeReq_Brake",
            Self::BridgeReqTrapez => "BridgeReq_Trapez",
            Self::BridgeReqFOCTorque => "BridgeReq_FOCTorque",
            Self::BridgeReqMusicTone => "BridgeReq_MusicTone",
            Self::BridgeReqFOCEasy => "BridgeReq_FOCEasy",
            Self::BridgeReqFaultBrake => "BridgeReq_FaultBrake",
            Self::BridgeReqFaultCoast => "BridgeReq_FaultCoast",
            Self::BridgeReqActiveBrake => "BridgeReq_ActiveBrake",
            Self::BridgeReqVariableBrake => "BridgeReq_VariableBrake",
        }
    }
}

impl std::fmt::Display for BridgeOutputValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for BridgeOutputValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::BridgeReqCoast)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Choose what sensor source is used for differential control of a
/// mechanism.  The default is Disabled.  All other options require
/// setting the DifferentialTalonFXSensorID, as the average of this Talon
/// FX's sensor and the remote TalonFX's sensor is used for the
/// differential controller's primary targets.
///
/// Choose RemoteTalonFX_HalfDiff to use another TalonFX on the same CAN
/// bus.  Talon FX will update its differential position and velocity
/// whenever the remote TalonFX publishes its information on CAN bus.  The
/// differential controller will use half of the difference between this
/// TalonFX's sensor and the remote Talon FX's sensor for the differential
/// component of the output.
///
/// Choose RemotePigeon2Yaw, RemotePigeon2Pitch, and RemotePigeon2Roll to
/// use another Pigeon2 on the same CAN bus (this also requires setting
/// DifferentialRemoteSensorID).  Talon FX will update its differential
/// position to match the selected value whenever Pigeon2 publishes its
/// information on CAN bus. Note that the Talon FX differential position
/// will be in rotations and not degrees.
///
/// Choose RemoteCANcoder to use another CANcoder on the same CAN bus
/// (this also requires setting DifferentialRemoteSensorID).  Talon FX
/// will update its differential position and velocity to match the
/// CANcoder whenever CANcoder publishes its information on CAN bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum DifferentialSensorSourceValue {
    /// Disable differential control.
    Disabled = 0,
    /// Use another TalonFX on the same CAN bus.  Talon FX will update its
    /// differential position and velocity whenever the remote TalonFX
    /// publishes its information on CAN bus.  The differential controller
    /// will use half of the difference between this TalonFX's sensor and the
    /// remote Talon FX's sensor for the differential component of the output.
    RemoteTalonFXHalfDiff = 1,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position to match the Pigeon2 yaw whenever Pigeon2 publishes its
    /// information on CAN bus. Note that the Talon FX differential position
    /// will be in rotations and not degrees.
    RemotePigeon2Yaw = 2,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position to match the Pigeon2 pitch whenever Pigeon2 publishes its
    /// information on CAN bus. Note that the Talon FX differential position
    /// will be in rotations and not degrees.
    RemotePigeon2Pitch = 3,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position to match the Pigeon2 roll whenever Pigeon2 publishes its
    /// information on CAN bus. Note that the Talon FX differential position
    /// will be in rotations and not degrees.
    RemotePigeon2Roll = 4,
    /// Use another CANcoder on the same CAN bus (this also requires setting
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position and velocity to match the CANcoder whenever CANcoder
    /// publishes its information on CAN bus.
    RemoteCANcoder = 5,
    /// Use a pulse-width encoder remotely attached to the Sensor Input 1
    /// (S1IN) on the CTR Electronics' CANdi™ (this also requires setting the
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position and velocity to match the CTR Electronics' CANdi™ whenever
    /// the CTR Electronics' CANdi™ publishes its information on CAN bus.
    RemoteCANdiPWM1 = 6,
    /// Use a pulse-width encoder remotely attached to the Sensor Input 2
    /// (S2IN) on the CTR Electronics' CANdi™ (this also requires setting the
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position and velocity to match the CTR Electronics' CANdi™ whenever
    /// the CTR Electronics' CANdi™ publishes its information on CAN bus.
    RemoteCANdiPWM2 = 7,
    /// Use a quadrature encoder remotely attached to the two Sensor Inputs on
    /// the CTR Electronics' CANdi™ (this also requires setting the
    /// DifferentialRemoteSensorID).  Talon FX will update its differential
    /// position and velocity to match the CTR Electronics' CANdi™ whenever
    /// the CTR Electronics' CANdi™ publishes its information on CAN bus.
    RemoteCANdiQuadrature = 8,
}

impl DifferentialSensorSourceValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Disabled),
            1 => Some(Self::RemoteTalonFXHalfDiff),
            2 => Some(Self::RemotePigeon2Yaw),
            3 => Some(Self::RemotePigeon2Pitch),
            4 => Some(Self::RemotePigeon2Roll),
            5 => Some(Self::RemoteCANcoder),
            6 => Some(Self::RemoteCANdiPWM1),
            7 => Some(Self::RemoteCANdiPWM2),
            8 => Some(Self::RemoteCANdiQuadrature),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Disabled => "Disabled",
            Self::RemoteTalonFXHalfDiff => "RemoteTalonFX_HalfDiff",
            Self::RemotePigeon2Yaw => "RemotePigeon2Yaw",
            Self::RemotePigeon2Pitch => "RemotePigeon2Pitch",
            Self::RemotePigeon2Roll => "RemotePigeon2Roll",
            Self::RemoteCANcoder => "RemoteCANcoder",
            Self::RemoteCANdiPWM1 => "RemoteCANdiPWM1",
            Self::RemoteCANdiPWM2 => "RemoteCANdiPWM2",
            Self::RemoteCANdiQuadrature => "RemoteCANdiQuadrature",
        }
    }
}

impl std::fmt::Display for DifferentialSensorSourceValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for DifferentialSensorSourceValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Disabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Static feedforward sign during position closed loop.
///
/// This determines the sign of the applied kS during position closed-loop
/// modes. The default behavior uses the velocity reference sign. This
/// works well with velocity closed loop, Motion Magic® controls, and
/// position closed loop when velocity reference is specified (motion
/// profiling).
///
/// However, when using position closed loop with zero velocity reference
/// (no motion profiling), the application may want to apply static
/// feedforward based on the sign of closed loop error instead. When doing
/// so, we recommend using the minimal amount of kS, otherwise the motor
/// output may dither when closed loop error is near zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum StaticFeedforwardSignValue {
    /// Use the velocity reference sign. This works well with velocity closed
    /// loop, Motion Magic® controls, and position closed loop when velocity
    /// reference is specified (motion profiling).
    UseVelocitySign = 0,
    /// Use the sign of closed loop error. This is useful when using position
    /// closed loop with zero velocity reference (no motion profiling). We
    /// recommend the minimal amount of kS, otherwise the motor output may
    /// dither when closed loop error is near zero.
    UseClosedLoopSign = 1,
}

impl StaticFeedforwardSignValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::UseVelocitySign),
            1 => Some(Self::UseClosedLoopSign),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::UseVelocitySign => "UseVelocitySign",
            Self::UseClosedLoopSign => "UseClosedLoopSign",
        }
    }
}

impl std::fmt::Display for StaticFeedforwardSignValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for StaticFeedforwardSignValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::UseVelocitySign)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of motor attached to the Talon.
///
/// This can be used to determine what motor is attached to the Talon
/// FX.  Return will be "Unknown" if firmware is too old or device is
/// not present.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ConnectedMotorValue {
    /// Talon could not determine the type of motor attached.
    Unknown = 0,
    /// Talon is attached to an integrated Falcon motor.
    Falcon500Integrated = 1,
    /// Talon is attached to an integrated Kraken X60 motor.
    KrakenX60Integrated = 2,
    /// Talon is attached to an integrated Kraken X44 motor.
    KrakenX44Integrated = 3,
    /// Talon is connected to a CTR Electronics Minion® brushless three phase
    /// motor.
    MinionJST = 4,
    /// Talon is connected to a third party brushed DC motor with leads A and
    /// B.
    BrushedAB = 5,
    /// Talon is connected to a third party brushed DC motor with leads A and
    /// C.
    BrushedAC = 6,
    /// Talon is connected to a third party brushed DC motor with leads B and
    /// C.
    BrushedBC = 7,
    /// Talon is connected to a third party NEO brushless three phase motor.
    NEOJST = 8,
    /// Talon is connected to a third party NEO550 brushless three phase
    /// motor.
    NEO550JST = 9,
    /// Talon is connected to a third party VORTEX brushless three phase
    /// motor.
    VORTEXJST = 10,
    /// Talon is connected to a custom brushless three phase motor. This
    /// requires that the device is not FRC-Locked.
    CustomBrushless = 11,
}

impl ConnectedMotorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Unknown),
            1 => Some(Self::Falcon500Integrated),
            2 => Some(Self::KrakenX60Integrated),
            3 => Some(Self::KrakenX44Integrated),
            4 => Some(Self::MinionJST),
            5 => Some(Self::BrushedAB),
            6 => Some(Self::BrushedAC),
            7 => Some(Self::BrushedBC),
            8 => Some(Self::NEOJST),
            9 => Some(Self::NEO550JST),
            10 => Some(Self::VORTEXJST),
            11 => Some(Self::CustomBrushless),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Unknown => "Unknown",
            Self::Falcon500Integrated => "Falcon500_Integrated",
            Self::KrakenX60Integrated => "KrakenX60_Integrated",
            Self::KrakenX44Integrated => "KrakenX44_Integrated",
            Self::MinionJST => "Minion_JST",
            Self::BrushedAB => "Brushed_AB",
            Self::BrushedAC => "Brushed_AC",
            Self::BrushedBC => "Brushed_BC",
            Self::NEOJST => "NEO_JST",
            Self::NEO550JST => "NEO550_JST",
            Self::VORTEXJST => "VORTEX_JST",
            Self::CustomBrushless => "CustomBrushless",
        }
    }
}

impl std::fmt::Display for ConnectedMotorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ConnectedMotorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Unknown)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Health of the distance measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum MeasurementHealthValue {
    /// Measurement is good.
    Good = 0,
    /// Measurement is likely okay, but the target is either very far away or
    /// moving very quickly.
    Limited = 1,
    /// Measurement is compromised.
    Bad = 2,
}

impl MeasurementHealthValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Good),
            1 => Some(Self::Limited),
            2 => Some(Self::Bad),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Good => "Good",
            Self::Limited => "Limited",
            Self::Bad => "Bad",
        }
    }
}

impl std::fmt::Display for MeasurementHealthValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for MeasurementHealthValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Good)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Update mode of the CANrange. The CANrange supports short-range and
/// long-range detection at various update frequencies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum UpdateModeValue {
    /// Updates distance/proximity at 100hz using short-range detection mode.
    ShortRange100Hz = 0,
    /// Uses short-range detection mode for improved detection under high
    /// ambient infrared light conditions. Uses user-specified update
    /// frequency.
    ShortRangeUserFreq = 1,
    /// Uses long-range detection mode and user-specified update frequency.
    LongRangeUserFreq = 2,
}

impl UpdateModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ShortRange100Hz),
            1 => Some(Self::ShortRangeUserFreq),
            2 => Some(Self::LongRangeUserFreq),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::ShortRange100Hz => "ShortRange100Hz",
            Self::ShortRangeUserFreq => "ShortRangeUserFreq",
            Self::LongRangeUserFreq => "LongRangeUserFreq",
        }
    }
}

impl std::fmt::Display for UpdateModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for UpdateModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::ShortRange100Hz)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Requires Phoenix Pro; Improves commutation and velocity measurement
/// for motors with hall sensors.  Talon can use advanced features to
/// improve commutation and velocity measurement when using a motor with
/// hall sensors.  This can improve peak efficiency by as high as 2% and
/// reduce noise in the measured velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum AdvancedHallSupportValue {
    /// Talon will utilize hall sensors without advanced features.
    Disabled = 0,
    /// Requires Phoenix Pro; Talon uses advanced features to improve
    /// commutation and velocity measurement when using hall sensors.  This
    /// can improve peak efficiency by as high as 2% and reduce noise in the
    /// measured velocity.
    Enabled = 1,
}

impl AdvancedHallSupportValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Disabled),
            1 => Some(Self::Enabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Disabled => "Disabled",
            Self::Enabled => "Enabled",
        }
    }
}

impl std::fmt::Display for AdvancedHallSupportValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for AdvancedHallSupportValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Disabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Selects the motor and motor connections used with Talon.
///
/// This setting determines what kind of motor and sensors are used with
/// the Talon.  This also determines what signals are used on the JST and
/// Gadgeteer port.
///
/// Motor drive will not function correctly if this setting does not match
/// the physical setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum MotorArrangementValue {
    /// Motor is not selected.  This is the default setting to ensure the user
    /// has an opportunity to select the correct motor arrangement before
    /// attempting to drive motor.
    Disabled = 0,
    /// CTR Electronics Minion® brushless three phase motor.
    /// Motor leads: red(terminal A), black (terminal B), and white (terminal
    /// C).
    /// JST Connector: hall \[A, B, C\] is on pins \[4, 3, 2\] and temperature is
    /// on pin \[5\]. Motor JST cable can be plugged directly into the JST
    /// connector.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    MinionJST = 1,
    /// Third party brushed DC motor with two leads.
    /// Use the Brushed Motor Wiring config to determine which leads to use on
    /// the Talon (motor leads may be flipped to correct for clockwise vs
    /// counterclockwise).
    /// Note that the invert configuration can still be used to invert rotor
    /// orientation.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    BrushedDC = 2,
    /// Third party NEO brushless three phase motor (~6000 RPM at 12V).
    /// Motor leads: red(terminal A), black (terminal B), and white (terminal
    /// C).
    /// JST Connector: hall \[A, B, C\] is on pins \[4, 3, 2\] and temperature is
    /// on pin \[5\]. Motor JST cable can be plugged directly into the JST
    /// connector.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    NEOJST = 5,
    /// Third party NEO550 brushless three phase motor (~11000 RPM at 12V).
    /// Motor leads: red(terminal A), black (terminal B), and white (terminal
    /// C).
    /// JST Connector: hall \[A, B, C\] is on pins \[4, 3, 2\] and temperature is
    /// on pin \[5\]. Motor JST cable can be plugged directly into the JST
    /// connector.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    NEO550JST = 6,
    /// Third party VORTEX brushless three phase motor.
    /// Motor leads: red(terminal A), black (terminal B), and white (terminal
    /// C).
    /// JST Connector: hall \[A, B, C\] is on pins \[4, 3, 2\] and temperature is
    /// on pin \[5\]. Motor JST cable can be plugged directly into the JST
    /// connector.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    VORTEXJST = 7,
    /// Third party custom brushless three phase motor.
    /// This setting allows use of TalonFXS with motors that are not
    /// explicitly supported above.  Note that this requires user to set the
    /// Custom Motor configuration parameters.
    /// This setting will only work outside of the FRC use case.  If selected
    /// during FRC use, motor output will be neutral.
    /// Motor leads: red(terminal A), black (terminal B), and white (terminal
    /// C).
    /// JST Connector: hall \[A, B, C\] is on pins \[4, 3, 2\] and temperature is
    /// on pin \[5\]. Motor JST cable can be plugged directly into the JST
    /// connector.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    CustomBrushless = 8,
}

impl MotorArrangementValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Disabled),
            1 => Some(Self::MinionJST),
            2 => Some(Self::BrushedDC),
            5 => Some(Self::NEOJST),
            6 => Some(Self::NEO550JST),
            7 => Some(Self::VORTEXJST),
            8 => Some(Self::CustomBrushless),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Disabled => "Disabled",
            Self::MinionJST => "Minion_JST",
            Self::BrushedDC => "Brushed_DC",
            Self::NEOJST => "NEO_JST",
            Self::NEO550JST => "NEO550_JST",
            Self::VORTEXJST => "VORTEX_JST",
            Self::CustomBrushless => "CustomBrushless",
        }
    }
}

impl std::fmt::Display for MotorArrangementValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for MotorArrangementValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Disabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// State of the Signal 1 input (S1IN).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum S1StateValue {
    /// Input is not driven high or low, it is disconnected from load.
    Floating = 0,
    /// Input is driven low (below 0.5V).
    Low = 1,
    /// Input is driven high (above 3V).
    High = 2,
}

impl S1StateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Floating),
            1 => Some(Self::Low),
            2 => Some(Self::High),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Floating => "Floating",
            Self::Low => "Low",
            Self::High => "High",
        }
    }
}

impl std::fmt::Display for S1StateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for S1StateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Floating)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// State of the Signal 2 input (S2IN).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum S2StateValue {
    /// Input is not driven high or low, it is disconnected from load.
    Floating = 0,
    /// Input is driven low (below 0.5V).
    Low = 1,
    /// Input is driven high (above 3V).
    High = 2,
}

impl S2StateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Floating),
            1 => Some(Self::Low),
            2 => Some(Self::High),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Floating => "Floating",
            Self::Low => "Low",
            Self::High => "High",
        }
    }
}

impl std::fmt::Display for S2StateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for S2StateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Floating)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The floating state of the Signal 1 input (S1IN).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum S1FloatStateValue {
    /// The input will attempt to detect when it is floating. This is enabled
    /// by default.
    FloatDetect = 0,
    /// The input will be pulled high when not loaded by an outside device.
    /// This is useful for NPN-style devices.
    PullHigh = 1,
    /// The input will be pulled low when not loaded by an outside device.
    /// This is useful for PNP-style devices.
    PullLow = 2,
    /// The input will pull in the direction of the last measured state. This
    /// may be useful for devices that can enter into a high-Z tri-state.
    BusKeeper = 3,
}

impl S1FloatStateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::FloatDetect),
            1 => Some(Self::PullHigh),
            2 => Some(Self::PullLow),
            3 => Some(Self::BusKeeper),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::FloatDetect => "FloatDetect",
            Self::PullHigh => "PullHigh",
            Self::PullLow => "PullLow",
            Self::BusKeeper => "BusKeeper",
        }
    }
}

impl std::fmt::Display for S1FloatStateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for S1FloatStateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::FloatDetect)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The floating state of the Signal 2 input (S2IN).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum S2FloatStateValue {
    /// The input will attempt to detect when it is floating. This is enabled
    /// by default.
    FloatDetect = 0,
    /// The input will be pulled high when not loaded by an outside device.
    /// This is useful for NPN-style devices.
    PullHigh = 1,
    /// The input will be pulled low when not loaded by an outside device.
    /// This is useful for PNP-style devices.
    PullLow = 2,
    /// The input will pull in the direction of the last measured state. This
    /// may be useful for devices that can enter into a high-Z tri-state.
    BusKeeper = 3,
}

impl S2FloatStateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::FloatDetect),
            1 => Some(Self::PullHigh),
            2 => Some(Self::PullLow),
            3 => Some(Self::BusKeeper),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::FloatDetect => "FloatDetect",
            Self::PullHigh => "PullHigh",
            Self::PullLow => "PullLow",
            Self::BusKeeper => "BusKeeper",
        }
    }
}

impl std::fmt::Display for S2FloatStateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for S2FloatStateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::FloatDetect)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Choose what sensor source is reported via API and used by closed-loop
/// and limit features.  The default is Commutation, which uses the
/// external sensor used for motor commutation.
///
/// Choose Remote* to use another sensor on the same CAN bus (this also
/// requires setting FeedbackRemoteSensorID).  Talon will update its
/// position and velocity whenever the remote sensor publishes its
/// information on CAN bus, and the Talon commutation sensor will not be
/// used.
///
/// Choose Fused* (requires Phoenix Pro) and Talon will fuse another
/// sensor's information with the commutation sensor, which provides the
/// best possible position and velocity for accuracy and bandwidth (this
/// also requires setting FeedbackRemoteSensorID).  This was developed for
/// applications such as swerve-azimuth.
///
/// Choose Sync* (requires Phoenix Pro) and Talon will synchronize its
/// commutation sensor position against another sensor, then continue to
/// use the rotor sensor for closed loop control (this also requires
/// setting FeedbackRemoteSensorID).  The Talon will report if its
/// internal position differs significantly from the reported remote
/// sensor position.  This was developed for mechanisms where there is a
/// risk of the sensor failing in such a way that it reports a position
/// that does not match the mechanism, such as the sensor mounting
/// assembly breaking off.
///
/// Choose RemotePigeon2Yaw, RemotePigeon2Pitch, and RemotePigeon2Roll to
/// use another Pigeon2 on the same CAN bus (this also requires setting
/// FeedbackRemoteSensorID).  Talon will update its position to match the
/// selected value whenever Pigeon2 publishes its information on CAN bus.
/// Note that the Talon position will be in rotations and not degrees.
///
/// Choose Quadrature to use a quadrature encoder directly attached to the
/// Talon data port. This provides velocity and relative position
/// measurements.
///
/// Choose PulseWidth to use a pulse-width encoder directly attached to
/// the Talon data port. This provides velocity and absolute position
/// measurements.
///
/// Note: When the feedback source is changed to Fused* or Sync*, the
/// Talon needs a period of time to fuse before sensor-based
/// (soft-limit, closed loop, etc.) features are used. This period of
/// time is determined by the update frequency of the remote sensor's
/// Position signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ExternalFeedbackSensorSourceValue {
    /// Use the external sensor used for motor commutation.
    Commutation = 0,
    /// Use another CANcoder on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position and velocity
    /// whenever CANcoder publishes its information on CAN bus, and the Talon
    /// commutation sensor will not be used.
    RemoteCANcoder = 1,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position to match the
    /// Pigeon2 yaw whenever Pigeon2 publishes its information on CAN bus.
    /// Note that the Talon position will be in rotations and not degrees.
    RemotePigeon2Yaw = 2,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position to match the
    /// Pigeon2 pitch whenever Pigeon2 publishes its information on CAN bus.
    /// Note that the Talon position will be in rotations and not degrees.
    RemotePigeon2Pitch = 3,
    /// Use another Pigeon2 on the same CAN bus (this also requires setting
    /// FeedbackRemoteSensorID).  Talon will update its position to match the
    /// Pigeon2 roll whenever Pigeon2 publishes its information on CAN bus.
    /// Note that the Talon position will be in rotations and not degrees.
    RemotePigeon2Roll = 4,
    /// Requires Phoenix Pro; Talon will fuse another CANcoder's information
    /// with the commutation sensor, which provides the best possible position
    /// and velocity for accuracy and bandwidth (this also requires setting
    /// FeedbackRemoteSensorID).  FusedCANcoder was developed for applications
    /// such as swerve-azimuth.
    FusedCANcoder = 5,
    /// Requires Phoenix Pro; Talon will synchronize its commutation sensor
    /// position against another CANcoder, then continue to use the rotor
    /// sensor for closed loop control (this also requires setting
    /// FeedbackRemoteSensorID).  The Talon will report if its internal
    /// position differs significantly from the reported CANcoder position.
    /// SyncCANcoder was developed for mechanisms where there is a risk of the
    /// CANcoder failing in such a way that it reports a position that does
    /// not match the mechanism, such as the sensor mounting assembly breaking
    /// off.
    SyncCANcoder = 6,
    /// Use a quadrature encoder directly attached to the Talon data port.
    /// This provides velocity and relative position measurements.
    Quadrature = 7,
    /// Use a pulse-width encoder directly attached to the Talon data port.
    /// This provides velocity and absolute position measurements.
    PulseWidth = 8,
    /// Use a pulse-width encoder remotely attached to the Sensor Input 1
    /// (S1IN) on CANdi™ (this also requires setting FeedbackRemoteSensorID).
    /// Talon will update its position and velocity whenever CANdi™ publishes
    /// its information on CAN bus, and the Talon internal rotor will not be
    /// used.
    RemoteCANdiPWM1 = 9,
    /// Use a pulse-width encoder remotely attached to the Sensor Input 2
    /// (S2IN) on CANdi™ (this also requires setting FeedbackRemoteSensorID).
    /// Talon will update its position and velocity whenever CANdi™ publishes
    /// its information on CAN bus, and the Talon internal rotor will not be
    /// used.
    RemoteCANdiPWM2 = 10,
    /// Use a quadrature encoder remotely attached to the two Sensor Inputs on
    /// CANdi™ (this also requires setting FeedbackRemoteSensorID). Talon will
    /// update its position and velocity whenever CANdi™ publishes its
    /// information on CAN bus, and the Talon internal rotor will not be used.
    RemoteCANdiQuadrature = 11,
    /// Requires Phoenix Pro; Talon will fuse a pulse-width encoder remotely
    /// attached to the Sensor Input 1 (S1IN) on CANdi™, which provides the
    /// best possible position and velocity for accuracy and bandwidth (this
    /// also requires setting FeedbackRemoteSensorID).  FusedCANdi was
    /// developed for applications such as swerve-azimuth.
    FusedCANdiPWM1 = 12,
    /// Requires Phoenix Pro; Talon will fuse a pulse-width encoder remotely
    /// attached to the Sensor Input 2 (S2IN) on CANdi™, which provides the
    /// best possible position and velocity for accuracy and bandwidth (this
    /// also requires setting FeedbackRemoteSensorID).  FusedCANdi was
    /// developed for applications such as swerve-azimuth.
    FusedCANdiPWM2 = 13,
    /// Requires Phoenix Pro; Talon will fuse a qaudrature encoder remotely
    /// attached to the two Sensor Inputs on CANdi™. This provides velocity
    /// and relative position measurements. This also requires setting
    /// FeedbackRemoteSensorID.
    FusedCANdiQuadrature = 14,
    /// Requires Phoenix Pro; Talon will synchronize its internal rotor
    /// position against the pulse-width encoder attached to Sensor Input 1
    /// (S1IN), then continue to use the rotor sensor for closed loop control
    /// (this also requires setting FeedbackRemoteSensorID).  The Talon will
    /// report if its internal position differs significantly from the
    /// reported PWM position.  SyncCANdi was developed for mechanisms where
    /// there is a risk of the CTR Electronics' CANdi™ failing in such a way
    /// that it reports a position that does not match the mechanism, such as
    /// the sensor mounting assembly breaking off.
    SyncCANdiPWM1 = 15,
    /// Requires Phoenix Pro; Talon will synchronize its internal rotor
    /// position against the pulse-width encoder attached to Sensor Input 1
    /// (S1IN), then continue to use the rotor sensor for closed loop control
    /// (this also requires setting FeedbackRemoteSensorID).  The Talon will
    /// report if its internal position differs significantly from the
    /// reported PWM position.  SyncCANdi was developed for mechanisms where
    /// there is a risk of the CTR Electronics' CANdi™ failing in such a way
    /// that it reports a position that does not match the mechanism, such as
    /// the sensor mounting assembly breaking off.
    SyncCANdiPWM2 = 16,
}

impl ExternalFeedbackSensorSourceValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Commutation),
            1 => Some(Self::RemoteCANcoder),
            2 => Some(Self::RemotePigeon2Yaw),
            3 => Some(Self::RemotePigeon2Pitch),
            4 => Some(Self::RemotePigeon2Roll),
            5 => Some(Self::FusedCANcoder),
            6 => Some(Self::SyncCANcoder),
            7 => Some(Self::Quadrature),
            8 => Some(Self::PulseWidth),
            9 => Some(Self::RemoteCANdiPWM1),
            10 => Some(Self::RemoteCANdiPWM2),
            11 => Some(Self::RemoteCANdiQuadrature),
            12 => Some(Self::FusedCANdiPWM1),
            13 => Some(Self::FusedCANdiPWM2),
            14 => Some(Self::FusedCANdiQuadrature),
            15 => Some(Self::SyncCANdiPWM1),
            16 => Some(Self::SyncCANdiPWM2),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Commutation => "Commutation",
            Self::RemoteCANcoder => "RemoteCANcoder",
            Self::RemotePigeon2Yaw => "RemotePigeon2Yaw",
            Self::RemotePigeon2Pitch => "RemotePigeon2Pitch",
            Self::RemotePigeon2Roll => "RemotePigeon2Roll",
            Self::FusedCANcoder => "FusedCANcoder",
            Self::SyncCANcoder => "SyncCANcoder",
            Self::Quadrature => "Quadrature",
            Self::PulseWidth => "PulseWidth",
            Self::RemoteCANdiPWM1 => "RemoteCANdiPWM1",
            Self::RemoteCANdiPWM2 => "RemoteCANdiPWM2",
            Self::RemoteCANdiQuadrature => "RemoteCANdiQuadrature",
            Self::FusedCANdiPWM1 => "FusedCANdiPWM1",
            Self::FusedCANdiPWM2 => "FusedCANdiPWM2",
            Self::FusedCANdiQuadrature => "FusedCANdiQuadrature",
            Self::SyncCANdiPWM1 => "SyncCANdiPWM1",
            Self::SyncCANdiPWM2 => "SyncCANdiPWM2",
        }
    }
}

impl std::fmt::Display for ExternalFeedbackSensorSourceValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for ExternalFeedbackSensorSourceValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Commutation)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The relationship between the motor controlled by a Talon and the
/// external sensor connected to the data port. This does not affect the
/// commutation sensor or remote sensors.
///
/// To determine the sensor phase, set this config to Aligned and drive
/// the motor with positive output. If the reported sensor velocity is
/// positive, then the phase is Aligned. If the reported sensor velocity
/// is negative, then the phase is Opposed.
///
/// The sensor direction is automatically inverted along with motor
/// invert, so the sensor phase does not need to be changed when motor
/// invert changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SensorPhaseValue {
    /// The sensor direction is normally aligned with the motor.
    Aligned = 0,
    /// The sensor direction is normally opposed to the motor.
    Opposed = 1,
}

impl SensorPhaseValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Aligned),
            1 => Some(Self::Opposed),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Aligned => "Aligned",
            Self::Opposed => "Opposed",
        }
    }
}

impl std::fmt::Display for SensorPhaseValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for SensorPhaseValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Aligned)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// What value the Signal 1 input (S1IN) needs to be for the CTR
/// Electronics' CANdi™ to detect as Closed.
///
/// Devices using the S1 input as a remote limit switch will treat the
/// switch as closed when the S1 input is this state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum S1CloseStateValue {
    /// The S1 input will be treated as closed when it is not floating.
    CloseWhenNotFloating = 0,
    /// The S1 input will be treated as closed when it is floating.
    CloseWhenFloating = 1,
    /// The S1 input will be treated as closed when it is not High.
    CloseWhenNotHigh = 2,
    /// The S1 input will be treated as closed when it is High.
    CloseWhenHigh = 3,
    /// The S1 input will be treated as closed when it is not Low.
    CloseWhenNotLow = 4,
    /// The S1 input will be treated as closed when it is Low.
    CloseWhenLow = 5,
}

impl S1CloseStateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::CloseWhenNotFloating),
            1 => Some(Self::CloseWhenFloating),
            2 => Some(Self::CloseWhenNotHigh),
            3 => Some(Self::CloseWhenHigh),
            4 => Some(Self::CloseWhenNotLow),
            5 => Some(Self::CloseWhenLow),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::CloseWhenNotFloating => "CloseWhenNotFloating",
            Self::CloseWhenFloating => "CloseWhenFloating",
            Self::CloseWhenNotHigh => "CloseWhenNotHigh",
            Self::CloseWhenHigh => "CloseWhenHigh",
            Self::CloseWhenNotLow => "CloseWhenNotLow",
            Self::CloseWhenLow => "CloseWhenLow",
        }
    }
}

impl std::fmt::Display for S1CloseStateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for S1CloseStateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::CloseWhenNotFloating)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// What value the Signal 2 input (S2IN) needs to be for the CTR
/// Electronics' CANdi™ to detect as Closed.
///
/// Devices using the S2 input as a remote limit switch will treat the
/// switch as closed when the S2 input is this state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum S2CloseStateValue {
    /// The S2 input will be treated as closed when it is not floating.
    CloseWhenNotFloating = 0,
    /// The S2 input will be treated as closed when it is floating.
    CloseWhenFloating = 1,
    /// The S2 input will be treated as closed when it is not High.
    CloseWhenNotHigh = 2,
    /// The S2 input will be treated as closed when it is High.
    CloseWhenHigh = 3,
    /// The S2 input will be treated as closed when it is not Low.
    CloseWhenNotLow = 4,
    /// The S2 input will be treated as closed when it is Low.
    CloseWhenLow = 5,
}

impl S2CloseStateValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::CloseWhenNotFloating),
            1 => Some(Self::CloseWhenFloating),
            2 => Some(Self::CloseWhenNotHigh),
            3 => Some(Self::CloseWhenHigh),
            4 => Some(Self::CloseWhenNotLow),
            5 => Some(Self::CloseWhenLow),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::CloseWhenNotFloating => "CloseWhenNotFloating",
            Self::CloseWhenFloating => "CloseWhenFloating",
            Self::CloseWhenNotHigh => "CloseWhenNotHigh",
            Self::CloseWhenHigh => "CloseWhenHigh",
            Self::CloseWhenNotLow => "CloseWhenNotLow",
            Self::CloseWhenLow => "CloseWhenLow",
        }
    }
}

impl std::fmt::Display for S2CloseStateValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for S2CloseStateValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::CloseWhenNotFloating)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// If a brushed motor is selected with Motor Arrangement, this config
/// determines which of three leads to use.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum BrushedMotorWiringValue {
    /// Third party brushed DC motor with two leads.
    /// Motor leads: Use terminal A for the motor red lead and terminal B for
    /// the motor black lead (motor leads may be flipped to correct for
    /// clockwise vs counterclockwise).
    /// Note that the invert configuration can still be used to invert rotor
    /// orientation.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    LeadsAAndB = 0,
    /// Third party brushed DC motor with two leads.
    /// Motor leads: Use terminal A for the motor red lead and terminal C for
    /// the motor black lead (motor leads may be flipped to correct for
    /// clockwise vs counterclockwise).
    /// Note that the invert configuration can still be used to reverse rotor
    /// orientation.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    LeadsAAndC = 1,
    /// Third party brushed DC motor with two leads.
    /// Motor leads: Use terminal B for the motor red lead and terminal C for
    /// the motor black lead (motor leads may be flipped to correct for
    /// clockwise vs counterclockwise).
    /// Note that the invert configuration can still be used to reverse rotor
    /// orientation.
    /// Gadgeteer Connector: quadrature \[A, B\] are on pins \[7, 5\], limit
    /// \[forward, reverse\] are on pins \[4, 8\], and pulse width position is on
    /// pin \[9\].
    LeadsBAndC = 2,
}

impl BrushedMotorWiringValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::LeadsAAndB),
            1 => Some(Self::LeadsAAndC),
            2 => Some(Self::LeadsBAndC),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::LeadsAAndB => "Leads_A_and_B",
            Self::LeadsAAndC => "Leads_A_and_C",
            Self::LeadsBAndC => "Leads_B_and_C",
        }
    }
}

impl std::fmt::Display for BrushedMotorWiringValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for BrushedMotorWiringValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::LeadsAAndB)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of LEDs that are being controlled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum StripTypeValue {
    /// LEDs that are controlled by Green-Red-Blue values.
    GRB = 0,
    /// LEDs that are controlled by Red-Green-Blue values.
    RGB = 1,
    /// LEDs that are controlled by Blue-Red-Green values.
    BRG = 2,
    /// LEDs that are controlled by Green-Red-Blue-White values.
    GRBW = 6,
    /// LEDs that are controlled by Red-Green-Blue-White values.
    RGBW = 7,
    /// LEDs that are controlled by Blue-Red-Green-White values.
    BRGW = 8,
}

impl StripTypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::GRB),
            1 => Some(Self::RGB),
            2 => Some(Self::BRG),
            6 => Some(Self::GRBW),
            7 => Some(Self::RGBW),
            8 => Some(Self::BRGW),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::GRB => "GRB",
            Self::RGB => "RGB",
            Self::BRG => "BRG",
            Self::GRBW => "GRBW",
            Self::RGBW => "RGBW",
            Self::BRGW => "BRGW",
        }
    }
}

impl std::fmt::Display for StripTypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for StripTypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::GRB)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The behavior of the LEDs when the control signal is lost.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum LossOfSignalBehaviorValue {
    /// LEDs remain enabled, and animations continue to run.
    KeepRunning = 0,
    /// LEDs and animations are disabled after the control signal is lost.
    DisableLEDs = 1,
}

impl LossOfSignalBehaviorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::KeepRunning),
            1 => Some(Self::DisableLEDs),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::KeepRunning => "KeepRunning",
            Self::DisableLEDs => "DisableLEDs",
        }
    }
}

impl std::fmt::Display for LossOfSignalBehaviorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for LossOfSignalBehaviorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::KeepRunning)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the 5V rail is enabled. Disabling the 5V rail will also turn
/// off the onboard LEDs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Enable5VRailValue {
    /// The 5V rail is enabled, allowing for LED control.
    Enabled = 0,
    /// The 5V rail is disabled. This will also turn off the onboard LEDs.
    Disabled = 1,
}

impl Enable5VRailValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Enabled),
            1 => Some(Self::Disabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Enabled => "Enabled",
            Self::Disabled => "Disabled",
        }
    }
}

impl std::fmt::Display for Enable5VRailValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Enable5VRailValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Enabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The behavior of the VBat output. CANdle supports modulating VBat
/// output for single-color LED strips.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum VBatOutputModeValue {
    /// VBat output is on at full power.
    On = 0,
    /// VBat output is off.
    Off = 1,
    /// VBat output is on at the specified modulation.
    Modulated = 2,
}

impl VBatOutputModeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::On),
            1 => Some(Self::Off),
            2 => Some(Self::Modulated),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::On => "On",
            Self::Off => "Off",
            Self::Modulated => "Modulated",
        }
    }
}

impl std::fmt::Display for VBatOutputModeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for VBatOutputModeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::On)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether the Status LED is enabled when the CANdle is actively being
/// controlled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum StatusLedWhenActiveValue {
    /// The status LED is enabled during control.
    Enabled = 0,
    /// The status LED is disabled during control.
    Disabled = 1,
}

impl StatusLedWhenActiveValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Enabled),
            1 => Some(Self::Disabled),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Enabled => "Enabled",
            Self::Disabled => "Disabled",
        }
    }
}

impl std::fmt::Display for StatusLedWhenActiveValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for StatusLedWhenActiveValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Enabled)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 0 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation0TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation0TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation0TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation0TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 1 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation1TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation1TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation1TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation1TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 2 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation2TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation2TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation2TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation2TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 3 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation3TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation3TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation3TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation3TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 4 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation4TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation4TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation4TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation4TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 5 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation5TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation5TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation5TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation5TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 6 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation6TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation6TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation6TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation6TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The type of animation running in slot 7 of the CANdle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Animation7TypeValue {
    /// No animation.
    Empty = 0,
    /// Color flow animation.
    ColorFlow = 1,
    /// Fire animation.
    Fire = 2,
    /// Larson animation.
    Larson = 3,
    /// Rainbow animation.
    Rainbow = 4,
    /// RGB Fade animation.
    RgbFade = 5,
    /// Single fade animation.
    SingleFade = 6,
    /// Strobe animation.
    Strobe = 7,
    /// Twinkle animation.
    Twinkle = 8,
    /// Twinkle off animation.
    TwinkleOff = 9,
}

impl Animation7TypeValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Empty),
            1 => Some(Self::ColorFlow),
            2 => Some(Self::Fire),
            3 => Some(Self::Larson),
            4 => Some(Self::Rainbow),
            5 => Some(Self::RgbFade),
            6 => Some(Self::SingleFade),
            7 => Some(Self::Strobe),
            8 => Some(Self::Twinkle),
            9 => Some(Self::TwinkleOff),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::ColorFlow => "ColorFlow",
            Self::Fire => "Fire",
            Self::Larson => "Larson",
            Self::Rainbow => "Rainbow",
            Self::RgbFade => "RgbFade",
            Self::SingleFade => "SingleFade",
            Self::Strobe => "Strobe",
            Self::Twinkle => "Twinkle",
            Self::TwinkleOff => "TwinkleOff",
        }
    }
}

impl std::fmt::Display for Animation7TypeValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for Animation7TypeValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Empty)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Direction of the animation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum AnimationDirectionValue {
    /// The animation starts at the specified LED start index and moves
    /// towards the LED end index.
    Forward = 0,
    /// The animation starts at the specified LED end index and moves towards
    /// the LED start index.
    Backward = 1,
}

impl AnimationDirectionValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Forward),
            1 => Some(Self::Backward),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Forward => "Forward",
            Self::Backward => "Backward",
        }
    }
}

impl std::fmt::Display for AnimationDirectionValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for AnimationDirectionValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Forward)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The behavior of the larson animation pocket of light when it reaches
/// the end of the strip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum LarsonBounceValue {
    /// The animation bounces as soon as the first LED reaches the end of the
    /// strip.
    Front = 0,
    /// The animation bounces once it is midway through the end of the strip.
    Center = 1,
    /// The animation bounces once all LEDs are off the strip.
    Back = 2,
}

impl LarsonBounceValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Front),
            1 => Some(Self::Center),
            2 => Some(Self::Back),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Front => "Front",
            Self::Center => "Center",
            Self::Back => "Back",
        }
    }
}

impl std::fmt::Display for LarsonBounceValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for LarsonBounceValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Front)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// Whether a temperature sensor should be required for motor control.
/// This configuration is ignored in FRC environments and defaults to
/// Required.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum TempSensorRequiredValue {
    /// Temperature sensor is required for motor control.
    Required = 0,
    /// Temperature sensor is not required for motor control.
    NotRequired = 1,
}

impl TempSensorRequiredValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Required),
            1 => Some(Self::NotRequired),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Required => "Required",
            Self::NotRequired => "Not_Required",
        }
    }
}

impl std::fmt::Display for TempSensorRequiredValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for TempSensorRequiredValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Required)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The behavior of kP output as the error crosses the
/// GainSchedErrorThreshold during gain scheduling. The output of kP can
/// be adjusted to maintain continuity in output, or it can be left
/// discontinuous.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum GainSchedKpBehaviorValue {
    /// The gain scheduler will maintain continuity in the kP output as the
    /// error crosses the gain threshold. This results in the best system
    /// stability, but it may result in output that does not match pOut = kP *
    /// error.
    Continuous = 0,
    /// The gain scheduler will allow for a discontinuity in the kP output.
    /// This ensures that pOut = kP * error, but it may result in instability
    /// as the system's error crosses the gain threshold.
    Discontinuous = 1,
}

impl GainSchedKpBehaviorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Continuous),
            1 => Some(Self::Discontinuous),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Continuous => "Continuous",
            Self::Discontinuous => "Discontinuous",
        }
    }
}

impl std::fmt::Display for GainSchedKpBehaviorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for GainSchedKpBehaviorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Continuous)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The behavior of the gain scheduler on this slot. This specifies which
/// gains to use while within the configured GainSchedErrorThreshold. The
/// default is to continue using the specified slot.
///
/// Gain scheduling will not take effect when running velocity
/// closed-loop controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum GainSchedBehaviorValue {
    /// No gain scheduling will occur.
    Inactive = 0,
    /// The output of the PID controller will be completely zeroed, except for
    /// kG and the user FeedForward control request parameter.
    ZeroOutput = 1,
    /// Switch to Slot 0 while within the configured GainSchedErrorThreshold.
    UseSlot0 = 2,
    /// Switch to Slot 1 while within the configured GainSchedErrorThreshold.
    UseSlot1 = 3,
    /// Switch to Slot 2 while within the configured GainSchedErrorThreshold.
    UseSlot2 = 4,
}

impl GainSchedBehaviorValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Inactive),
            1 => Some(Self::ZeroOutput),
            2 => Some(Self::UseSlot0),
            3 => Some(Self::UseSlot1),
            4 => Some(Self::UseSlot2),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Inactive => "Inactive",
            Self::ZeroOutput => "ZeroOutput",
            Self::UseSlot0 => "UseSlot0",
            Self::UseSlot1 => "UseSlot1",
            Self::UseSlot2 => "UseSlot2",
        }
    }
}

impl std::fmt::Display for GainSchedBehaviorValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for GainSchedBehaviorValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Inactive)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

/// The relationship between two motors in a mechanism. Depending on
/// hardware setup, one motor may be inverted relative to the other motor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum MotorAlignmentValue {
    /// The two motor directions are aligned. Positive output on both motors
    /// moves the mechanism forward/backward.
    Aligned = 0,
    /// The two motor directions are opposed. To move forward/backward, one
    /// motor needs positive output, and the other needs negative output.
    Opposed = 1,
}

impl MotorAlignmentValue {
    /// The C++ `value` of this enum.
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The enum for a C++ `value`, `None` if no variant has it.
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Aligned),
            1 => Some(Self::Opposed),
            _ => None,
        }
    }

    /// The C++ `ToString()` (the C++ constant name).
    pub const fn to_str(self) -> &'static str {
        match self {
            Self::Aligned => "Aligned",
            Self::Opposed => "Opposed",
        }
    }
}

impl std::fmt::Display for MotorAlignmentValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.to_str())
    }
}

impl crate::status_signal::SignalValue for MotorAlignmentValue {
    fn from_f64(value: f64) -> Self {
        Self::from_value(value as i32).unwrap_or(Self::Aligned)
    }
    fn to_f64(self) -> f64 {
        self.value() as f64
    }
}

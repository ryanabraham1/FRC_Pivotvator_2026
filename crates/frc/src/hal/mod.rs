//! The WPILib HAL (hardware abstraction layer) calls the framework makes, behind one set of
//! functions with two backends:
//!
//! * `sim` (default): WPILib's simulation HAL (`hal/src/main/native/sim`) in pure Rust, with its
//!   state thread-local (one simulated robot per test thread). The test hooks that drive it are in
//!   [`crate::sim`].
//! * `real` (feature `roborio`): `extern "C"` calls into WPILib's `libwpiHal.so` on the roboRIO.
//!
//! Everything above this module (DriverStation, RobotController, TimedRobot...) is shared, so the
//! simulated robot and the real one run the same framework code.

#[cfg(not(feature = "roborio"))]
mod sim;
#[cfg(not(feature = "roborio"))]
pub(crate) use sim::*;

#[cfg(feature = "roborio")]
mod real;
#[cfg(feature = "roborio")]
pub(crate) use real::*;

/// Most joysticks the Driver Station sends (`HAL_kMaxJoysticks`).
pub const MAX_JOYSTICKS: usize = 6;
/// Most axes per joystick (`HAL_kMaxJoystickAxes`).
pub const MAX_JOYSTICK_AXES: usize = 12;
/// Most POVs per joystick (`HAL_kMaxJoystickPOVs`).
pub const MAX_JOYSTICK_POVS: usize = 12;

/// `HAL_ControlWord`: the Driver Station's mode bits.
///
/// Packed into an int (`to_bits`) the way the C bitfield is laid out: enabled is bit 0, then
/// autonomous, test, eStop, fmsAttached, dsAttached.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ControlWord {
    pub enabled: bool,
    pub autonomous: bool,
    pub test: bool,
    pub e_stop: bool,
    pub fms_attached: bool,
    pub ds_attached: bool,
}

impl ControlWord {
    /// The word as the C bitfield's 32-bit int (what `FMSControlData` publishes).
    pub fn to_bits(&self) -> i32 {
        (self.enabled as i32)
            | (self.autonomous as i32) << 1
            | (self.test as i32) << 2
            | (self.e_stop as i32) << 3
            | (self.fms_attached as i32) << 4
            | (self.ds_attached as i32) << 5
    }

    /// The inverse of [`ControlWord::to_bits`].
    pub fn from_bits(bits: u32) -> Self {
        ControlWord {
            enabled: bits & 1 != 0,
            autonomous: bits & (1 << 1) != 0,
            test: bits & (1 << 2) != 0,
            e_stop: bits & (1 << 3) != 0,
            fms_attached: bits & (1 << 4) != 0,
            ds_attached: bits & (1 << 5) != 0,
        }
    }
}

/// `HAL_AllianceStationID`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(i32)]
pub enum AllianceStationId {
    #[default]
    Unknown = 0,
    Red1 = 1,
    Red2 = 2,
    Red3 = 3,
    Blue1 = 4,
    Blue2 = 5,
    Blue3 = 6,
}

impl AllianceStationId {
    /// From the HAL's int (anything out of range is `Unknown`).
    pub fn from_i32(v: i32) -> Self {
        match v {
            1 => Self::Red1,
            2 => Self::Red2,
            3 => Self::Red3,
            4 => Self::Blue1,
            5 => Self::Blue2,
            6 => Self::Blue3,
            _ => Self::Unknown,
        }
    }
}

/// `HAL_MatchType`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(i32)]
pub enum MatchTypeHal {
    #[default]
    None = 0,
    Practice = 1,
    Qualification = 2,
    Elimination = 3,
}

/// `HAL_JoystickAxes`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JoystickAxes {
    pub count: i16,
    pub axes: [f32; MAX_JOYSTICK_AXES],
    pub raw: [u8; MAX_JOYSTICK_AXES],
}

/// `HAL_JoystickPOVs`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct JoystickPovs {
    pub count: i16,
    pub povs: [i16; MAX_JOYSTICK_POVS],
}

/// `HAL_JoystickButtons`: bit `n - 1` is button `n`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct JoystickButtons {
    pub buttons: u32,
    pub count: u8,
}

/// `HAL_JoystickDescriptor`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct JoystickDescriptor {
    pub is_xbox: bool,
    pub type_: i32,
    pub name: String,
    pub axis_count: u8,
    pub axis_types: [u8; MAX_JOYSTICK_AXES],
    pub button_count: u8,
    pub pov_count: u8,
}

impl Default for JoystickDescriptor {
    /// What the sim HAL resets to (type -1: no joystick).
    fn default() -> Self {
        JoystickDescriptor {
            is_xbox: false,
            type_: -1,
            name: String::new(),
            axis_count: 0,
            axis_types: [0; MAX_JOYSTICK_AXES],
            button_count: 0,
            pov_count: 0,
        }
    }
}

/// `HAL_MatchInfo`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MatchInfo {
    pub event_name: String,
    pub match_type: MatchTypeHal,
    pub match_number: u16,
    pub replay_number: u8,
    pub game_specific_message: Vec<u8>,
}

/// The CAN bus status (`HAL_CAN_GetCANStatus`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CanStatusHal {
    pub percent_bus_utilization: f32,
    pub bus_off_count: u32,
    pub tx_full_count: u32,
    pub receive_error_count: u32,
    pub transmit_error_count: u32,
}

/// `HAL_RuntimeType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum RuntimeType {
    RoboRio = 0,
    RoboRio2 = 1,
    Simulation = 2,
    SystemCore = 3,
}

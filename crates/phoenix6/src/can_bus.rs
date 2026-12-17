//! `ctre::phoenix6::CANBus`: the CAN bus a device is on.

/// Class for getting information about an available CAN bus.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CANBus {
    name: String,
    hoot_filepath: Option<String>,
}

impl CANBus {
    /// Creates a new CAN bus with the given name. Possible CAN bus strings are:
    ///
    /// - "rio" for the native roboRIO CAN bus
    /// - CANivore name or serial number
    /// - SocketCAN interface (non-FRC Linux only)
    /// - "*" for any CANivore seen by the program
    /// - empty string (default) to select the default for the system ("rio" on roboRIO)
    pub fn new(canbus: &str) -> Self {
        Self {
            name: canbus.to_string(),
            hoot_filepath: None,
        }
    }

    /// Creates a new CAN bus with the given name, and loads an associated hoot file for
    /// replay (only effective in simulation with hoot replay; otherwise just the name).
    pub fn with_hoot(canbus: &str, hoot_filepath: &str) -> Self {
        Self {
            name: canbus.to_string(),
            hoot_filepath: Some(hoot_filepath.to_string()),
        }
    }

    /// The native roboRIO CAN bus.
    pub fn robo_rio() -> Self {
        Self::new("rio")
    }

    /// The name used to construct this CAN bus.
    pub fn get_name(&self) -> &str {
        &self.name
    }

    /// The hoot file given at construction, if any.
    pub fn get_hoot_filepath(&self) -> Option<&str> {
        self.hoot_filepath.as_deref()
    }

    /// Whether the CAN bus is a CAN FD network (a CANivore). The roboRIO bus ("rio", "") is not.
    pub fn is_network_fd(&self) -> bool {
        !(self.name.is_empty() || self.name == "rio")
    }
}

impl From<&str> for CANBus {
    fn from(name: &str) -> Self {
        Self::new(name)
    }
}

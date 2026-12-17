//! `Alliance.h`: our alliance, from the Driver Station. Field poses in this code are blue-origin;
//! red's are the blue ones rotated 180 degrees about the field centre
//! ([`crate::field_constants::flip_rotational`]).

use crate::platform::driver_station::{self, Alliance};

/// Red; false when blue or not known yet (the field pose math then assumes blue).
pub fn is_red() -> bool {
    driver_station::get_alliance() == Some(Alliance::Red)
}

/// Red or blue, or empty until the Driver Station has said.
pub fn red() -> Option<bool> {
    driver_station::get_alliance().map(|a| a == Alliance::Red)
}

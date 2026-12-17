//! `subsystems/arm/JointSpec.h`: everything about one joint's hardware, written out in its
//! `*_constants` `spec()`: every field is set there (none has a default), so a reader sees each
//! choice in one place.
//!
//! Units: `update_frequency` is plain hertz (the C++ `units::hertz_t`).

use crate::platform::phoenix6::configs::TalonFXConfiguration;

/// A follower motor of a joint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Follower {
    pub id: i32,
    /// Turns opposite to the leader.
    pub opposed: bool,
}

/// One joint: its motors (a leader and followers on one configuration) and its travel.
#[derive(Clone, Debug, PartialEq)]
pub struct JointSpec {
    pub name: String,
    pub leader_id: i32,
    pub followers: Vec<Follower>,
    pub config: TalonFXConfiguration,
    /// Kraken X44 (else X60): the motor model the simulator uses.
    pub kraken_x44: bool,
    /// Field-oriented commutation for the configured Motion Magic profile, and for the
    /// per-request profile (Dynamic Motion Magic: the pivot always, the wrist on the rear barge
    /// shot). FOC needs a Phoenix Pro license on the real motors; without one those requests do
    /// not drive.
    pub foc: bool,
    pub dynamic_profile_foc: bool,
    /// Position, velocity, profile, voltage and current signals (Hz).
    pub update_frequency: f64,
    /// Mechanism units: in position within `tolerance`, requests clamped to [min, max].
    pub tolerance: f64,
    pub min_position: f64,
    pub max_position: f64,
}

impl JointSpec {
    /// Followers get the same configuration without the soft limits: an opposed follower's own
    /// position counts the other way, so the leader's limits would block it (and it would brake
    /// against the leader). The leader enforces the limits for the whole joint.
    pub fn follower_config(&self) -> TalonFXConfiguration {
        let mut c = self.config;
        c.software_limit_switch.forward_soft_limit_enable = false;
        c.software_limit_switch.reverse_soft_limit_enable = false;
        c
    }
}

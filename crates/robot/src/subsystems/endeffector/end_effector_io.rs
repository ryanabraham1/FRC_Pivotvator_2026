//! `subsystems/endeffector/EndEffectorIO.h`: what the rollers and their sensors report, and their
//! motors.

/// What the rollers and their sensors report each loop.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EndEffectorInputs {
    /// Roller rot/s; positive pulls a piece in.
    pub coral_velocity: f64,
    pub coral_voltage: f64,
    pub coral_stator_current: f64,
    /// Coral roller position (roller rotations; positive pulls in).
    pub coral_position: f64,
    /// The coral CANranges at the open and far ends: distance to what each sees (m), and
    /// validity.
    pub coral_open_range_m: f64,
    pub coral_far_range_m: f64,
    pub coral_ranges_valid: bool,
    pub algae_velocity: f64,
    pub algae_voltage: f64,
    pub algae_stator_current: f64,
}

/// The roller motors and coral CANranges: real (EndEffectorIOTalonFX) or simulated.
pub trait EndEffectorIO {
    fn update_inputs(&mut self, inputs: &mut EndEffectorInputs);
    /// Coral wheels at `volts`. The CANrange limits stop a coral coming in at the middle unless
    /// `ignore_limits` (scoring and ejecting push it out past them).
    fn set_coral_voltage(&mut self, volts: f64, ignore_limits: bool);
    fn set_algae_voltage(&mut self, volts: f64);
    fn off(&mut self);
}

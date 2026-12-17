//! `subsystems/arm/JointIO.h`: what a position-controlled joint reports, and its motors.

/// What a position-controlled joint (pivot, elevator, wrist) reports each loop.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointInputs {
    /// Mechanism units (rotations, or metres for the elevator).
    pub position: f64,
    pub velocity: f64,
    /// Motion Magic's current setpoint (the profile, not the goal).
    pub profile_position: f64,
    pub leader_voltage: f64,
    /// Summed over every motor of the joint.
    pub stator_current: f64,
    pub supply_current: f64,
}

/// The motors of a joint: real Talons (JointIOTalonFX) or the same Talons simulated (JointIOSim).
pub trait JointIO {
    fn update_inputs(&mut self, inputs: &mut JointInputs);
    /// Motion Magic to `position` with `feedforward_volts` added (gravity). With `cruise` and
    /// `acceleration` > 0 (mechanism units / s, / s^2), this request's own profile (Dynamic
    /// Motion Magic) instead of the configured one.
    fn set_position(
        &mut self,
        position: f64,
        feedforward_volts: f64,
        cruise: f64,
        acceleration: f64,
    );
    fn off(&mut self);
    fn reset_position(&mut self, position: f64);
}

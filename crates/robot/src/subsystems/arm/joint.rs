//! `subsystems/arm/Joint.h` + `Joint.cpp`.

use super::joint_io::{JointIO, JointInputs};
use super::joint_spec::JointSpec;
use crate::cpp;
use crate::platform::logging::{LogValue, LoggedTracer, Output};

/// One position-controlled joint of the arm (pivot, elevator or wrist). The superstructure calls
/// one request (`set_position` or `off`) every loop; the leader runs Motion Magic on the Talon.
pub struct Joint {
    name: String,
    io: Box<dyn JointIO>,
    inputs: JointInputs,
    tolerance: f64,
    min: f64,
    max: f64,
    requested: f64,
    feedforward: f64,
    neutral: bool,
    /// The C++ `logging::InputsLogger` "<name>/<field>" entries, in its registration order:
    /// position, velocity, profilePosition, leaderVoltage, statorCurrent, supplyCurrent.
    inputs_log: [LogValue<f64>; 6],
    requested_log: Output<f64>,
    feedforward_log: Output<f64>,
    at_position_log: Output<bool>,
}

impl Joint {
    pub fn new(spec: &JointSpec, io: Box<dyn JointIO>) -> Self {
        let key = |field: &str| LogValue::new(&format!("{}/{}", spec.name, field));
        Joint {
            name: spec.name.clone(),
            io,
            inputs: JointInputs::default(),
            tolerance: spec.tolerance,
            min: spec.min_position,
            max: spec.max_position,
            requested: 0.0,
            feedforward: 0.0,
            neutral: false,
            inputs_log: [
                key("position"),
                key("velocity"),
                key("profilePosition"),
                key("leaderVoltage"),
                key("statorCurrent"),
                key("supplyCurrent"),
            ],
            requested_log: Output::new(&format!("{}/reqPosition", spec.name)),
            feedforward_log: Output::new(&format!("{}/feedforwardVolts", spec.name)),
            at_position_log: Output::new(&format!("{}/atPosition", spec.name)),
        }
    }

    /// Reads and logs the inputs. Call once per loop, before any request.
    pub fn periodic(&mut self) {
        self.io.update_inputs(&mut self.inputs);
        let i = self.inputs;
        for (log, v) in self.inputs_log.iter_mut().zip([
            i.position,
            i.velocity,
            i.profile_position,
            i.leader_voltage,
            i.stator_current,
            i.supply_current,
        ]) {
            log.set(v);
        }
        self.requested_log.set(self.requested);
        self.feedforward_log.set(self.feedforward);
        self.at_position_log.set(self.at_position());
        LoggedTracer::record(&self.name);
    }

    /// To `position`; with `acceleration` > 0, that profile (Dynamic Motion Magic). (C++
    /// defaults: `cruise = 0`, `acceleration = 0`.)
    pub fn set_position(
        &mut self,
        position: f64,
        feedforward_volts: f64,
        cruise: f64,
        acceleration: f64,
    ) {
        self.neutral = false;
        self.requested = cpp::clamp(position, self.min, self.max);
        self.feedforward = feedforward_volts;
        self.io
            .set_position(self.requested, feedforward_volts, cruise, acceleration);
    }
    /// Motors to neutral (brake). Sent once: the Talon keeps applying it.
    pub fn off(&mut self) {
        if !self.neutral {
            self.neutral = true;
            self.feedforward = 0.0;
            self.io.off();
        }
    }
    /// Tells the motors where the joint is (it boots stowed against its hardstop).
    pub fn reset_position(&mut self, position: f64) {
        self.io.reset_position(position);
    }

    pub fn position(&self) -> f64 {
        self.inputs.position
    }
    pub fn velocity(&self) -> f64 {
        self.inputs.velocity
    }
    pub fn requested_position(&self) -> f64 {
        self.requested
    }
    /// Within tolerance of the requested position and nearly stopped.
    pub fn at_position(&self) -> bool {
        self.at_position_of(self.requested)
    }
    /// C++ `AtPosition(double position)`.
    pub fn at_position_of(&self, position: f64) -> bool {
        (self.inputs.position - position).abs() <= self.tolerance
            && self.inputs.velocity.abs() <= self.tolerance * 8.0
    }
    pub fn inputs(&self) -> &JointInputs {
        &self.inputs
    }
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }
}

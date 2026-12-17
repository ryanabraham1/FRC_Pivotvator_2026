//! `subsystems/endeffector/EndEffectorIOSim.h` + `.cpp`: the rollers on the physics world: the
//! real TalonFX IO's devices and requests, the world's rollers, coral and CANranges.
//!
//! Rust: the C++ class derives from EndEffectorIOTalonFX; this one wraps it.

use mayhem_sim::DcMotor;

use super::physics_world::{self, Mechanism};
use crate::subsystems::endeffector::end_effector_constants as end_effector;
use crate::subsystems::endeffector::end_effector_io::{EndEffectorIO, EndEffectorInputs};
use crate::subsystems::endeffector::end_effector_io_talon_fx::EndEffectorIOTalonFX;

pub struct EndEffectorIOSim {
    base: EndEffectorIOTalonFX,
}

impl Default for EndEffectorIOSim {
    fn default() -> Self {
        Self::new()
    }
}

impl EndEffectorIOSim {
    pub fn new() -> Self {
        let base = EndEffectorIOTalonFX::new();
        physics_world::with(|world| {
            world.attach_motor(
                Mechanism::CoralRollers,
                base.coral_leader(),
                &end_effector::coral_leader_configs(),
                DcMotor::kraken_x44(),
                DcMotor::kraken_x44_foc(),
            );
            world.attach_motor(
                Mechanism::CoralRollers,
                base.coral_follower(),
                &end_effector::coral_motor_configs(),
                DcMotor::kraken_x44(),
                DcMotor::kraken_x44_foc(),
            );
            world.attach_motor(
                Mechanism::AlgaeRoller,
                base.algae(),
                &end_effector::algae_motor_configs(),
                DcMotor::kraken_x60(),
                DcMotor::kraken_x60_foc(),
            );
        });
        Self { base }
    }

    /// The wrapped TalonFX IO (`CoralLeader()`, `CoralFollower()`, `Algae()`).
    pub fn base(&self) -> &EndEffectorIOTalonFX {
        &self.base
    }
}

impl EndEffectorIO for EndEffectorIOSim {
    fn update_inputs(&mut self, inputs: &mut EndEffectorInputs) {
        physics_world::with(|world| {
            let coral = world.motor(self.base.coral_leader());
            let algae = world.motor(self.base.algae());
            inputs.coral_velocity = coral.velocity();
            inputs.coral_voltage = coral.motor_voltage();
            inputs.coral_stator_current = coral.stator_current();
            inputs.coral_position = world.coral_roller_rotations();
            inputs.coral_open_range_m = world.coral_range_m(true);
            inputs.coral_far_range_m = world.coral_range_m(false);
            inputs.coral_ranges_valid = true;
            inputs.algae_velocity = algae.velocity();
            inputs.algae_voltage = algae.motor_voltage();
            inputs.algae_stator_current = algae.stator_current();
        });
    }

    fn set_coral_voltage(&mut self, volts: f64, ignore_limits: bool) {
        self.base.set_coral_voltage(volts, ignore_limits);
    }

    fn set_algae_voltage(&mut self, volts: f64) {
        self.base.set_algae_voltage(volts);
    }

    fn off(&mut self) {
        self.base.off();
    }
}

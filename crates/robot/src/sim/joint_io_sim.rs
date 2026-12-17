//! `subsystems/arm/JointIOSim.h` + `.cpp`: simulated joint: the real TalonFX IO (so the robot code
//! sends exactly the same control requests) with every motor running on Mayhem's TalonFX emulator
//! and the joint's plant in the physics world.
//!
//! Rust: the C++ class derives from JointIOTalonFX; this one wraps it (the same devices, configs
//! and requests) and implements JointIO itself.

use mayhem_sim::DcMotor;

use super::physics_world::{self, Mechanism};
use crate::subsystems::arm::joint_io::{JointIO, JointInputs};
use crate::subsystems::arm::joint_io_talon_fx::JointIOTalonFX;
use crate::subsystems::arm::joint_spec::JointSpec;

pub struct JointIOSim {
    base: JointIOTalonFX,
}

impl JointIOSim {
    pub fn new(spec: JointSpec, mechanism: Mechanism) -> Self {
        let base = JointIOTalonFX::new(spec);
        let x44 = base.spec().kraken_x44;
        physics_world::with(|world| {
            for (i, motor) in base.motors().iter().enumerate() {
                let config = if i == 0 {
                    base.spec().config
                } else {
                    base.spec().follower_config()
                };
                world.attach_motor(
                    mechanism,
                    motor,
                    &config,
                    if x44 {
                        DcMotor::kraken_x44()
                    } else {
                        DcMotor::kraken_x60()
                    },
                    if x44 {
                        DcMotor::kraken_x44_foc()
                    } else {
                        DcMotor::kraken_x60_foc()
                    },
                );
            }
        });
        Self { base }
    }

    /// The wrapped TalonFX IO (`Spec()`, `Motors()`, `Leader()`).
    pub fn base(&self) -> &JointIOTalonFX {
        &self.base
    }
}

impl JointIO for JointIOSim {
    fn update_inputs(&mut self, inputs: &mut JointInputs) {
        physics_world::with(|world| {
            {
                let leader = world.motor(self.base.leader());
                inputs.position = leader.position();
                inputs.velocity = leader.velocity();
                inputs.profile_position = leader.closed_loop_reference();
                inputs.leader_voltage = leader.motor_voltage();
            }
            inputs.stator_current = 0.0;
            inputs.supply_current = 0.0;
            for motor in self.base.motors() {
                let m = world.motor(motor);
                inputs.stator_current += m.stator_current().abs();
                inputs.supply_current += m.supply_current();
            }
        });
    }

    fn set_position(
        &mut self,
        position: f64,
        feedforward_volts: f64,
        cruise: f64,
        acceleration: f64,
    ) {
        self.base
            .set_position(position, feedforward_volts, cruise, acceleration);
    }

    fn off(&mut self) {
        self.base.off();
    }

    fn reset_position(&mut self, position: f64) {
        self.base.reset_position(position);
        physics_world::with(|world| {
            for motor in self.base.motors() {
                world.set_mechanism_position(motor, position);
            }
        });
    }
}

//! `subsystems/arm/JointIOTalonFX.h` + `.cpp`: a joint on real TalonFXs: the leader runs the
//! closed loop, the followers follow it.
//!
//! The C++ `JointIOSim` derives from this class and uses its protected `Spec()`, `Motors()` and
//! `Leader()`; the Rust sim IO wraps a `JointIOTalonFX` and calls the same accessors (public
//! here).

use phoenix6::controls::{DynamicMotionMagicVoltage, Follower, MotionMagicVoltage, NeutralOut};
use phoenix6::signals::MotorAlignmentValue;
use phoenix6::{StatusSignal, TalonFX};

use super::joint_io::{JointIO, JointInputs};
use super::joint_spec::JointSpec;
use crate::utils::phoenix_util;

/// A joint on real TalonFXs: the leader runs the closed loop, the followers follow it.
pub struct JointIOTalonFX {
    spec: JointSpec,
    /// Leader first, then the followers in JointSpec order.
    motors: Vec<TalonFX>,
    motion_magic: MotionMagicVoltage,
    dynamic_motion_magic: DynamicMotionMagicVoltage,
    neutral: NeutralOut,
    position: StatusSignal<f64>,
    velocity: StatusSignal<f64>,
    reference: StatusSignal<f64>,
    voltage: StatusSignal<f64>,
    stator: Vec<StatusSignal<f64>>,
    supply: Vec<StatusSignal<f64>>,
}

impl JointIOTalonFX {
    pub fn new(spec: JointSpec) -> Self {
        let mut motors = vec![TalonFX::new_default_bus(spec.leader_id)];
        for follower in &spec.followers {
            motors.push(TalonFX::new_default_bus(follower.id));
        }
        let motion_magic = MotionMagicVoltage::new(0.0)
            .with_slot(0)
            .with_enable_foc(spec.foc);
        let dynamic_motion_magic =
            DynamicMotionMagicVoltage::new(0.0, 0.0, 0.0).with_enable_foc(spec.dynamic_profile_foc);
        // In this order: Apply() waits for each Talon to answer, so the rates set after it reach a
        // device that is up, and OptimizeBusUtilization() then turns off only the signals nothing
        // set.
        let mut names = Vec::new();
        for (i, motor) in motors.iter().enumerate() {
            names.push(format!(
                "{}{}",
                spec.name,
                if i == 0 {
                    " leader motor".to_string()
                } else {
                    format!(" follower motor {i}")
                }
            ));
            let config = if i == 0 {
                spec.config
            } else {
                spec.follower_config()
            };
            phoenix_util::apply(motor, &config, &names[i]);
        }
        let leader = &motors[0];
        let position = leader.get_position(false);
        let velocity = leader.get_velocity(false);
        let reference = leader.get_closed_loop_reference(false);
        let voltage = leader.get_motor_voltage(false);
        phoenix_util::register_signals(
            spec.update_frequency,
            &[&position, &velocity, &reference, &voltage],
        );
        let mut stator = Vec::new();
        let mut supply = Vec::new();
        for (i, motor) in motors.iter().enumerate() {
            stator.push(motor.get_stator_current(false));
            supply.push(motor.get_supply_current(false));
            phoenix_util::register_signals(
                spec.update_frequency,
                &[stator.last().unwrap(), supply.last().unwrap()],
            );
            phoenix_util::watch_device(motor, &names[i]);
            phoenix_util::watch_temperature(&motor.get_device_temp(false), &names[i]);
        }
        for motor in &motors {
            motor.optimize_bus_utilization();
        }
        for (i, follower) in spec.followers.iter().enumerate() {
            motors[i + 1].set_control(Follower::new(
                spec.leader_id,
                if follower.opposed {
                    MotorAlignmentValue::Opposed
                } else {
                    MotorAlignmentValue::Aligned
                },
            ));
        }
        JointIOTalonFX {
            spec,
            motors,
            motion_magic,
            dynamic_motion_magic,
            neutral: NeutralOut::new(),
            position,
            velocity,
            reference,
            voltage,
            stator,
            supply,
        }
    }

    /// `Spec()`.
    pub fn spec(&self) -> &JointSpec {
        &self.spec
    }
    /// `Motors()`: leader first, then the followers in JointSpec order.
    pub fn motors(&self) -> &[TalonFX] {
        &self.motors
    }
    /// `Leader()`.
    pub fn leader(&self) -> &TalonFX {
        &self.motors[0]
    }
}

impl JointIO for JointIOTalonFX {
    fn update_inputs(&mut self, inputs: &mut JointInputs) {
        inputs.position = self.position.get_value();
        inputs.velocity = self.velocity.get_value();
        inputs.profile_position = self.reference.get_value();
        inputs.leader_voltage = self.voltage.get_value();
        inputs.stator_current = 0.0;
        inputs.supply_current = 0.0;
        for i in 0..self.stator.len() {
            inputs.stator_current += self.stator[i].get_value().abs();
            inputs.supply_current += self.supply[i].get_value();
        }
    }

    fn set_position(
        &mut self,
        position: f64,
        feedforward_volts: f64,
        cruise: f64,
        acceleration: f64,
    ) {
        if cruise > 0.0 && acceleration > 0.0 {
            self.dynamic_motion_magic = self
                .dynamic_motion_magic
                .with_position(position)
                .with_velocity(cruise)
                .with_acceleration(acceleration)
                .with_feed_forward(feedforward_volts);
            self.motors[0].set_control(self.dynamic_motion_magic);
        } else {
            self.motion_magic = self
                .motion_magic
                .with_position(position)
                .with_feed_forward(feedforward_volts);
            self.motors[0].set_control(self.motion_magic);
        }
    }

    fn off(&mut self) {
        self.motors[0].set_control(self.neutral);
    }

    fn reset_position(&mut self, position: f64) {
        for motor in &self.motors {
            motor.set_position(position);
        }
    }
}

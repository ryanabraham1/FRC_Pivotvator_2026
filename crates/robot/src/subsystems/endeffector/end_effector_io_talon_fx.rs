//! `subsystems/endeffector/EndEffectorIOTalonFX.h` + `.cpp`: the rollers on real TalonFXs, the
//! coral CANranges as the coral leader's remote limits.
//!
//! The C++ `EndEffectorIOSim` derives from this class and uses its protected `CoralLeader()`,
//! `CoralFollower()` and `Algae()`; the Rust sim IO wraps an `EndEffectorIOTalonFX` and calls the
//! same accessors (public here).

use phoenix6::controls::{Follower, NeutralOut, VoltageOut};
use phoenix6::signals::MotorAlignmentValue;
use phoenix6::{CANrange, StatusSignal, TalonFX};

use super::end_effector_constants as ee;
use super::end_effector_io::{EndEffectorIO, EndEffectorInputs};
use crate::utils::phoenix_util;

/// The rollers on real TalonFXs, the coral CANranges as the coral leader's remote limits.
pub struct EndEffectorIOTalonFX {
    coral_leader: TalonFX,
    coral_follower: TalonFX,
    algae: TalonFX,
    coral_open_range: CANrange,
    coral_far_range: CANrange,
    coral_position: StatusSignal<f64>,
    coral_open_distance: StatusSignal<f64>,
    coral_far_distance: StatusSignal<f64>,
    coral_request: VoltageOut,
    algae_request: VoltageOut,
    neutral: NeutralOut,
    coral_velocity: StatusSignal<f64>,
    coral_voltage: StatusSignal<f64>,
    coral_stator: StatusSignal<f64>,
    algae_velocity: StatusSignal<f64>,
    algae_voltage: StatusSignal<f64>,
    algae_stator: StatusSignal<f64>,
}

impl Default for EndEffectorIOTalonFX {
    fn default() -> Self {
        Self::new()
    }
}

impl EndEffectorIOTalonFX {
    pub fn new() -> Self {
        // (The C++ member initializers, in declaration order.)
        let coral_leader = TalonFX::new_default_bus(ee::CORAL_LEADER_ID);
        let coral_follower = TalonFX::new_default_bus(ee::CORAL_FOLLOWER_ID);
        let algae = TalonFX::new_default_bus(ee::ALGAE_MOTOR_ID);
        let coral_open_range = CANrange::new_default_bus(ee::CORAL_OPEN_RANGE_ID);
        let coral_far_range = CANrange::new_default_bus(ee::CORAL_FAR_RANGE_ID);
        let coral_position = coral_leader.get_position(false);
        let coral_open_distance = coral_open_range.get_distance(false);
        let coral_far_distance = coral_far_range.get_distance(false);
        let coral_velocity = coral_leader.get_velocity(false);
        let coral_voltage = coral_leader.get_motor_voltage(false);
        let coral_stator = coral_leader.get_stator_current(false);
        let algae_velocity = algae.get_velocity(false);
        let algae_voltage = algae.get_motor_voltage(false);
        let algae_stator = algae.get_stator_current(false);

        // The CANranges stop the coral wheels (remote hardware limits) the moment a coral reaches
        // the middle from either end (CoralLeaderConfigs).
        phoenix_util::apply(
            &coral_open_range,
            &ee::coral_range_configs(),
            "Coral CANrange (open end)",
        );
        phoenix_util::apply(
            &coral_far_range,
            &ee::coral_range_configs(),
            "Coral CANrange (far end)",
        );
        phoenix_util::apply(
            &coral_leader,
            &ee::coral_leader_configs(),
            "Coral roller leader motor",
        );
        phoenix_util::apply(
            &coral_follower,
            &ee::coral_motor_configs(),
            "Coral roller follower motor",
        );
        phoenix_util::apply(&algae, &ee::algae_motor_configs(), "Algae roller motor");
        let coral_request = VoltageOut::new(0.0).with_enable_foc(ee::USE_FOC);
        let algae_request = VoltageOut::new(0.0).with_enable_foc(ee::USE_FOC);
        phoenix_util::register_signals(
            ee::UPDATE_FREQUENCY,
            &[
                &coral_velocity,
                &coral_voltage,
                &coral_stator,
                &algae_velocity,
                &algae_voltage,
                &algae_stator,
                &coral_position,
                &coral_open_distance,
                &coral_far_distance,
            ],
        );
        let motors: [(&TalonFX, &str); 3] = [
            (&coral_leader, "Coral roller leader motor"),
            (&coral_follower, "Coral roller follower motor"),
            (&algae, "Algae roller motor"),
        ];
        for (motor, name) in motors {
            phoenix_util::watch_device(motor, name);
            phoenix_util::watch_temperature(&motor.get_device_temp(false), name);
            motor.optimize_bus_utilization();
        }
        phoenix_util::watch_device(&coral_open_range, "Coral CANrange (open end)");
        phoenix_util::watch_device(&coral_far_range, "Coral CANrange (far end)");
        coral_open_range.optimize_bus_utilization();
        coral_far_range.optimize_bus_utilization();
        coral_follower.set_control(Follower::new(
            ee::CORAL_LEADER_ID,
            if ee::CORAL_FOLLOWER_OPPOSED {
                MotorAlignmentValue::Opposed
            } else {
                MotorAlignmentValue::Aligned
            },
        ));
        EndEffectorIOTalonFX {
            coral_leader,
            coral_follower,
            algae,
            coral_open_range,
            coral_far_range,
            coral_position,
            coral_open_distance,
            coral_far_distance,
            coral_request,
            algae_request,
            neutral: NeutralOut::new(),
            coral_velocity,
            coral_voltage,
            coral_stator,
            algae_velocity,
            algae_voltage,
            algae_stator,
        }
    }

    /// `CoralLeader()`.
    pub fn coral_leader(&self) -> &TalonFX {
        &self.coral_leader
    }
    /// `CoralFollower()`.
    pub fn coral_follower(&self) -> &TalonFX {
        &self.coral_follower
    }
    /// `Algae()`.
    pub fn algae(&self) -> &TalonFX {
        &self.algae
    }
    /// The open-end coral CANrange.
    pub fn coral_open_range(&self) -> &CANrange {
        &self.coral_open_range
    }
    /// The far-end coral CANrange.
    pub fn coral_far_range(&self) -> &CANrange {
        &self.coral_far_range
    }
}

impl EndEffectorIO for EndEffectorIOTalonFX {
    fn update_inputs(&mut self, inputs: &mut EndEffectorInputs) {
        inputs.coral_velocity = self.coral_velocity.get_value();
        inputs.coral_voltage = self.coral_voltage.get_value();
        inputs.coral_stator_current = self.coral_stator.get_value();
        inputs.coral_position = self.coral_position.get_value();
        inputs.coral_open_range_m = self.coral_open_distance.get_value();
        inputs.coral_far_range_m = self.coral_far_distance.get_value();
        inputs.coral_ranges_valid = self.coral_open_distance.get_status().is_ok()
            && self.coral_far_distance.get_status().is_ok();
        inputs.algae_velocity = self.algae_velocity.get_value();
        inputs.algae_voltage = self.algae_voltage.get_value();
        inputs.algae_stator_current = self.algae_stator.get_value();
    }

    fn set_coral_voltage(&mut self, volts: f64, ignore_limits: bool) {
        self.coral_request = self
            .coral_request
            .with_output(volts)
            .with_ignore_hardware_limits(ignore_limits);
        self.coral_leader.set_control(self.coral_request);
    }

    fn set_algae_voltage(&mut self, volts: f64) {
        self.algae_request = self.algae_request.with_output(volts);
        self.algae.set_control(self.algae_request);
    }

    fn off(&mut self) {
        self.coral_leader.set_control(self.neutral);
        self.algae.set_control(self.neutral);
    }
}

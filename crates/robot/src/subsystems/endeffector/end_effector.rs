//! `subsystems/endeffector/EndEffector.h` + `EndEffector.cpp`.

use super::end_effector_constants as ee;
use super::end_effector_io::{EndEffectorIO, EndEffectorInputs};
use crate::platform::driver_station;
use crate::platform::logging::{LogValue, LoggedTracer, Output};
use crate::platform::timer;
use wpimath::{DebounceType, Debouncer};

/// One possession latch's debouncers.
struct Detector {
    stall: Debouncer,
    free: Debouncer,
}

impl Detector {
    fn new() -> Self {
        let now = timer::get_fpga_timestamp();
        Detector {
            stall: Debouncer::new(ee::DETECT_SECONDS, DebounceType::Rising, now),
            free: Debouncer::new(ee::RELEASE_SECONDS, DebounceType::Rising, now),
        }
    }
}

/// Coral rollers and algae roller.
/// Coral: two CANranges just inside the ends of the coral path, which also stop the wheels (the
/// Talon's remote limits) when a coral coming in is centred. `has_coral()`: both see it; it
/// turns false once both have seen nothing for [`ee::CORAL_GONE_SECONDS`]. `coral_seen()`:
/// either sees it.
/// Algae: latched from the roller stalling on the seated ball under hold voltage.
pub struct EndEffector {
    io: Box<dyn EndEffectorIO>,
    inputs: EndEffectorInputs,
    coral_volts: f64,
    algae_volts: f64,
    neutral: bool,
    has_coral: bool,
    has_algae: bool,
    coral_side: i32,
    algae_detector: Detector,
    coral_gone_debouncer: Debouncer,
    coral_seen: bool,

    /// The C++ `logging::InputsLogger{"EndEffector"}` entries, in its registration order.
    inputs_log: [LogValue<f64>; 9],
    coral_ranges_valid_log: LogValue<bool>,
    has_coral_log: Output<bool>,
    has_algae_log: Output<bool>,
    coral_seen_log: Output<bool>,
    coral_volts_log: Output<f64>,
    algae_volts_log: Output<f64>,
}

impl EndEffector {
    pub fn new(io: Box<dyn EndEffectorIO>) -> Self {
        let key = |field: &str| LogValue::new(&format!("EndEffector/{field}"));
        EndEffector {
            io,
            inputs: EndEffectorInputs::default(),
            coral_volts: 0.0,
            algae_volts: 0.0,
            neutral: false,
            has_coral: false,
            has_algae: false,
            coral_side: 0,
            algae_detector: Detector::new(),
            coral_gone_debouncer: Debouncer::new(
                ee::CORAL_GONE_SECONDS,
                DebounceType::Rising,
                timer::get_fpga_timestamp(),
            ),
            coral_seen: false,
            inputs_log: [
                key("coralVelocity"),
                key("coralVoltage"),
                key("coralStatorCurrent"),
                key("coralPosition"),
                key("coralOpenRangeM"),
                key("coralFarRangeM"),
                key("algaeVelocity"),
                key("algaeVoltage"),
                key("algaeStatorCurrent"),
            ],
            coral_ranges_valid_log: LogValue::new("EndEffector/coralRangesValid"),
            has_coral_log: Output::new("EndEffector/HasCoral"),
            has_algae_log: Output::new("EndEffector/HasAlgae"),
            coral_seen_log: Output::new("EndEffector/CoralSeen"),
            coral_volts_log: Output::new("EndEffector/reqCoralVolts"),
            algae_volts_log: Output::new("EndEffector/reqAlgaeVolts"),
        }
    }

    /// Updates one latch from its roller: commanded volts, measured roller rot/s, free rot/s at
    /// 12 V.
    fn update(d: &mut Detector, held: &mut bool, volts: f64, velocity: f64, free_rps: f64) {
        let driven = volts.abs() >= ee::MIN_DETECT_VOLTS && driver_station::is_enabled();
        let expected = volts.abs() / 12.0 * free_rps;
        // Pulling in against a seated piece stalls the rollers; pushing out, a piece leaving lets
        // them spin up. Only a driven roller says anything.
        let stalled = driven && volts > 0.0 && velocity.abs() < ee::STALL_FRACTION * expected;
        let spinning = driven && velocity.abs() > ee::RELEASE_FRACTION * expected;
        let now = timer::get_fpga_timestamp();
        if d.stall.calculate(stalled, now) {
            *held = true;
        }
        if d.free.calculate(spinning, now) {
            *held = false;
        }
    }

    /// Reads the sensors and updates possession. Call once per loop, before any request.
    pub fn periodic(&mut self) {
        self.io.update_inputs(&mut self.inputs);
        let i = self.inputs;
        for (log, v) in self.inputs_log.iter_mut().zip([
            i.coral_velocity,
            i.coral_voltage,
            i.coral_stator_current,
            i.coral_position,
            i.coral_open_range_m,
            i.coral_far_range_m,
            i.algae_velocity,
            i.algae_voltage,
            i.algae_stator_current,
        ]) {
            log.set(v);
        }
        self.coral_ranges_valid_log.set(i.coral_ranges_valid);
        self.update_coral();
        Self::update(
            &mut self.algae_detector,
            &mut self.has_algae,
            self.algae_volts,
            self.inputs.algae_velocity,
            ee::ALGAE_FREE_RPS,
        );
        self.has_coral_log.set(self.has_coral);
        self.coral_seen_log.set(self.coral_seen);
        self.has_algae_log.set(self.has_algae);
        self.coral_volts_log.set(self.coral_volts);
        self.algae_volts_log.set(self.algae_volts);
        LoggedTracer::record("EndEffector");
    }

    fn update_coral(&mut self) {
        let valid = self.inputs.coral_ranges_valid;
        let open = valid && self.inputs.coral_open_range_m < ee::CORAL_DETECT_M;
        let far = valid && self.inputs.coral_far_range_m < ee::CORAL_DETECT_M;
        // Seen at once; given up only after CORAL_GONE_SECONDS of nothing (the CANranges flicker
        // on a coral's edge).
        let gone = self
            .coral_gone_debouncer
            .calculate(!open && !far, timer::get_fpga_timestamp());
        self.coral_seen = open || far || (self.coral_seen && !gone);
        self.coral_side = if open && !far {
            1
        } else if far && !open {
            -1
        } else {
            0
        };
        if open && far {
            self.has_coral = true;
        } else if gone {
            self.has_coral = false;
        }
    }

    // Requests: one every loop.
    /// Coral and algae wheels; `coral_ignore_limits` lets a coral out past the CANranges. (C++
    /// default: `coral_ignore_limits = false`.)
    pub fn set_voltages(&mut self, coral_volts: f64, algae_volts: f64, coral_ignore_limits: bool) {
        self.neutral = false;
        self.coral_volts = coral_volts;
        self.algae_volts = algae_volts;
        self.io.set_coral_voltage(coral_volts, coral_ignore_limits);
        self.io.set_algae_voltage(algae_volts);
    }
    /// Both rollers to neutral (brake). Sent once: the Talons keep applying it.
    pub fn off(&mut self) {
        self.coral_volts = 0.0;
        self.algae_volts = 0.0;
        if !self.neutral {
            self.neutral = true;
            self.io.off();
        }
    }

    pub fn has_coral(&self) -> bool {
        self.has_coral
    }
    pub fn has_algae(&self) -> bool {
        self.has_algae
    }
    /// Either CANrange sees a coral (one coming in, or held).
    pub fn coral_seen(&self) -> bool {
        self.coral_seen
    }
    /// Which end a coral seen by only one CANrange is toward: +1 the open end, -1 the far end, 0
    /// both (or neither) see it.
    pub fn coral_side(&self) -> i32 {
        self.coral_side
    }
    pub fn inputs(&self) -> &EndEffectorInputs {
        &self.inputs
    }
}

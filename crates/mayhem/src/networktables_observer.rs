//! Optional WPILib NetworkTables publishing for live Mayhem inspection
//! (`mayhem/networktables_observer.hpp`).
//!
//! TODO(frc): `NtStateObserver` (publishes /Mayhem/States/<machine>/{state,transition},
//! /Mayhem/Schema/<machine>, /Mayhem/Goals/<machine>/{id,translationError,rotationError,reached},
//! one boolean topic per registered guard and one typed topic per registered input) needs the
//! `frc` crate's NetworkTables publishers; port it when that crate lands.

use crate::signals::{MachineInput, SignalValue};
use crate::state_observer::StateObserver;

/// Forwards every observation to two observers. Like the C++ class it has no describe or
/// register_guard (they stay the trait's no-op defaults), so neither sink is described through
/// it.
pub struct CombinedObserver<'o> {
    first: &'o mut dyn StateObserver,
    second: &'o mut dyn StateObserver,
}

impl<'o> CombinedObserver<'o> {
    pub fn new(first: &'o mut dyn StateObserver, second: &'o mut dyn StateObserver) -> Self {
        CombinedObserver { first, second }
    }
}

impl StateObserver for CombinedObserver<'_> {
    fn enter(&mut self, machine: &str, state: &str, timestamp: f64) {
        self.first.enter(machine, state, timestamp);
        self.second.enter(machine, state, timestamp);
    }
    fn guard(
        &mut self,
        machine: &str,
        transition: &str,
        input: &str,
        result: bool,
        timestamp: f64,
    ) {
        self.first
            .guard(machine, transition, input, result, timestamp);
        self.second
            .guard(machine, transition, input, result, timestamp);
    }
    fn transition(
        &mut self,
        machine: &str,
        transition: &str,
        from: &str,
        to: &str,
        timestamp: f64,
    ) {
        self.first
            .transition(machine, transition, from, to, timestamp);
        self.second
            .transition(machine, transition, from, to, timestamp);
    }
    fn goal_progress(
        &mut self,
        goal: &str,
        translation_error: f64,
        rotation_error: f64,
        reached: bool,
        timestamp: f64,
    ) {
        self.first
            .goal_progress(goal, translation_error, rotation_error, reached, timestamp);
        self.second
            .goal_progress(goal, translation_error, rotation_error, reached, timestamp);
    }
    fn register_input(&mut self, machine: &str, input: &MachineInput) {
        self.first.register_input(machine, input);
        self.second.register_input(machine, input);
    }
    fn input(&mut self, machine: &str, key: &str, value: &SignalValue, timestamp: f64) {
        self.first.input(machine, key, value, timestamp);
        self.second.input(machine, key, value, timestamp);
    }
}

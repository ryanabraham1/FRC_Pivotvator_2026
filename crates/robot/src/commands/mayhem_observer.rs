//! `commands/MayhemObserver.h`: one machine's observations, to NetworkTables and the robot's own
//! data log.
//!
//! The C++ observer always publishes to NetworkTables (`mayhem::NtStateObserver` on the default
//! instance) and also writes the .wpilog when file logging is on (`mayhem::WpiLogObserver` on
//! `logging::Logger::GetLog()`). Neither sink is ported yet (they need the `frc` NetworkTables and
//! `wpilog` crates): [`MayhemObserver::new`] builds the observer without sinks, and
//! [`MayhemObserver::with_sinks`] takes them once they exist.
//!
//! TODO(frc, wpilog): `new` builds `NtStateObserver::new(nt::default_instance(), machine)` and,
//! when `frc::logging::Logger::get_log()` is some, `WpiLogObserver::new(log, machine)`.
//! Observation never changes what the robot does.

use mayhem::{MachineInput, SignalValue, StateObserver};

/// Use the robot's existing DataLog (including USB/fallback policy) and NT4 server.
pub struct MayhemObserver {
    machine: String,
    nt: Option<Box<dyn StateObserver>>,
    log: Option<Box<dyn StateObserver>>,
}

impl MayhemObserver {
    pub fn new(machine: &str) -> Self {
        Self::with_sinks(machine, None, None)
    }
    /// The observer with its NetworkTables and data log sinks.
    pub fn with_sinks(
        machine: &str,
        nt: Option<Box<dyn StateObserver>>,
        log: Option<Box<dyn StateObserver>>,
    ) -> Self {
        MayhemObserver {
            machine: machine.to_string(),
            nt,
            log,
        }
    }
    /// The machine this observer was made for.
    pub fn machine(&self) -> &str {
        &self.machine
    }
    fn each(&mut self, mut f: impl FnMut(&mut dyn StateObserver)) {
        if let Some(nt) = self.nt.as_mut() {
            f(nt.as_mut());
        }
        if let Some(log) = self.log.as_mut() {
            f(log.as_mut());
        }
    }
}

impl StateObserver for MayhemObserver {
    fn describe(&mut self, json: &str) {
        self.each(|o| o.describe(json));
    }
    fn register_guard(&mut self, transition: String, input: String) {
        self.each(|o| o.register_guard(transition.clone(), input.clone()));
    }
    fn register_input(&mut self, m: &str, i: &MachineInput) {
        self.each(|o| o.register_input(m, i));
    }
    fn input(&mut self, m: &str, k: &str, v: &SignalValue, t: f64) {
        self.each(|o| o.input(m, k, v, t));
    }
    fn enter(&mut self, m: &str, s: &str, t: f64) {
        self.each(|o| o.enter(m, s, t));
    }
    fn guard(&mut self, m: &str, e: &str, i: &str, b: bool, t: f64) {
        self.each(|o| o.guard(m, e, i, b, t));
    }
    fn transition(&mut self, m: &str, e: &str, f: &str, s: &str, t: f64) {
        self.each(|o| o.transition(m, e, f, s, t));
    }
    fn goal_progress(&mut self, g: &str, x: f64, h: f64, b: bool, t: f64) {
        self.each(|o| o.goal_progress(g, x, h, b, t));
    }
}

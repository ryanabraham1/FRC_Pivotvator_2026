//! Observation of state machines and autos (`mayhem/state_observer.hpp`).

use crate::signals::{MachineInput, SignalValue};
use std::cell::RefCell;
use std::rc::Rc;

/// Instrument your existing state machine, behavior tree, command, or custom auto.
/// This interface does not own or restrict robot execution. Implement a sink using
/// WPILib DataLog/NetworkTables or another telemetry transport.
///
/// `describe` and `register_guard` are not part of the C++ `StateObserver`: C++ calls them only
/// when the sink type has them (`detail::Describe` / `detail::RegisterGuard`). Here they are
/// trait methods that default to doing nothing, so a sink without them behaves the same.
pub trait StateObserver {
    fn enter(&mut self, machine: &str, state: &str, timestamp: f64);
    fn guard(&mut self, machine: &str, transition: &str, input: &str, result: bool, timestamp: f64);
    fn transition(&mut self, machine: &str, transition: &str, from: &str, to: &str, timestamp: f64);
    fn goal_progress(
        &mut self,
        goal: &str,
        translation_error: f64,
        rotation_error: f64,
        reached: bool,
        timestamp: f64,
    );
    /// Optional input logging (StateMachine::attach with InputLogging::On). register_input is
    /// called once per declared input during attach (allocate there); input reports each
    /// declared input's value on the first step of every tick/settle and must not allocate.
    /// Default: ignored.
    fn register_input(&mut self, _machine: &str, _input: &MachineInput) {}
    fn input(&mut self, _machine: &str, _key: &str, _value: &SignalValue, _timestamp: f64) {}
    /// The machine's manifest JSON (C++: only on sinks with `Describe(json)`). Default: ignored.
    fn describe(&mut self, _manifest: &str) {}
    /// One guard channel per transition (C++: only on sinks with `RegisterGuard(transition,
    /// input)`). Default: ignored.
    fn register_guard(&mut self, _transition: String, _input: String) {}
}

/// A shared sink: lets robot code keep reading an observer it attached (and lets one sink
/// observe several machines).
impl<T: StateObserver + ?Sized> StateObserver for Rc<RefCell<T>> {
    fn enter(&mut self, machine: &str, state: &str, timestamp: f64) {
        self.borrow_mut().enter(machine, state, timestamp)
    }
    fn guard(
        &mut self,
        machine: &str,
        transition: &str,
        input: &str,
        result: bool,
        timestamp: f64,
    ) {
        self.borrow_mut()
            .guard(machine, transition, input, result, timestamp)
    }
    fn transition(
        &mut self,
        machine: &str,
        transition: &str,
        from: &str,
        to: &str,
        timestamp: f64,
    ) {
        self.borrow_mut()
            .transition(machine, transition, from, to, timestamp)
    }
    fn goal_progress(
        &mut self,
        goal: &str,
        translation_error: f64,
        rotation_error: f64,
        reached: bool,
        timestamp: f64,
    ) {
        self.borrow_mut()
            .goal_progress(goal, translation_error, rotation_error, reached, timestamp)
    }
    fn register_input(&mut self, machine: &str, input: &MachineInput) {
        self.borrow_mut().register_input(machine, input)
    }
    fn input(&mut self, machine: &str, key: &str, value: &SignalValue, timestamp: f64) {
        self.borrow_mut().input(machine, key, value, timestamp)
    }
    fn describe(&mut self, manifest: &str) {
        self.borrow_mut().describe(manifest)
    }
    fn register_guard(&mut self, transition: String, input: String) {
        self.borrow_mut().register_guard(transition, input)
    }
}

/// Seconds for observer timestamps. Without a clock, StateMachine and AutoRunner pass 0,
/// which WpiLogObserver records as "now" and NtStateObserver ignores. A plain function (C++
/// `double (*)()`): robot code reads its thread-local clock in it.
pub type Clock = fn() -> f64;

/// Input name used when a runner reports a whole transition condition as one guard.
pub const GUARD_INPUT: &str = "condition";
/// Machine name AutoRunner reports to observers by default.
pub const AUTONOMOUS_MACHINE: &str = "Autonomous";

/// Transition IDs are unique within a routine but not across routines, so the
/// combined Autonomous manifest and all auto observations use "<routine>/<transition>".
pub fn qualified_transition_id(routine: &str, transition: &str) -> String {
    let mut id = String::with_capacity(routine.len() + 1 + transition.len());
    id.push_str(routine);
    id.push('/');
    id.push_str(transition);
    id
}

/// C++ `detail::Describe`: describe a nonempty manifest.
pub(crate) fn describe(observer: &mut dyn StateObserver, manifest: &str) {
    if !manifest.is_empty() {
        observer.describe(manifest);
    }
}
/// C++ `detail::RegisterGuard`: register a transition's guard as input "condition".
pub(crate) fn register_guard(observer: &mut dyn StateObserver, transition: String) {
    observer.register_guard(transition, GUARD_INPUT.to_string());
}

//! Runner for exported mayhem-machine graphs (project extensions.machines)
//! (`mayhem/state_machine.hpp`).

use crate::signals::{MachineInput, ManifestView, SignalSource, SignalValue};
use crate::state_observer::{self, Clock, StateObserver, GUARD_INPUT};

/// One state of a machine graph.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MachineState {
    pub id: &'static str,
}

/// A machine transition guard: reads the machine's signals (inputs plus the built-in
/// "stateTime").
pub type MachineGuard = fn(&dyn SignalSource) -> bool;

/// `from` "*" ([`ANY_STATE`]) leaves every state except `to` and the `except` states.
#[derive(Clone, Copy, Debug, Default)]
pub struct MachineTransition {
    pub id: &'static str,
    pub from: &'static str,
    pub to: &'static str,
    /// None never fires (C++ nullptr guard).
    pub guard: Option<MachineGuard>,
    pub except: &'static [&'static str],
}

/// One machine graph: states, transitions in priority order, the manifest for observers and the
/// declared inputs.
#[derive(Clone, Copy, Debug, Default)]
pub struct MachineView<'a> {
    pub id: &'static str,
    pub initial: &'static str,
    pub states: &'a [MachineState],
    pub transitions: &'a [MachineTransition],
    /// The machine's mayhem-machine JSON, for observers.
    pub manifest: ManifestView<'a>,
    /// Manifest `selection: "priority"`: rows are checked top to bottom every tick, a "*" row also
    /// in its own target state, and the first true row decides; if that is the current state the
    /// machine stays (no re-entry, no lower row fires).
    pub priority_select: bool,
    /// Declared manifest inputs (exporter 0.9.29+): logged by InputLogging::On, and the `event`
    /// ones are hidden after the first step of settle. Older headers leave this empty.
    pub inputs: &'a [MachineInput],
}

/// Attach option: also log every declared input (MachineView::inputs) each tick/settle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum InputLogging {
    #[default]
    Off,
    On,
}

/// Default bound on transitions taken by one settle().
pub const DEFAULT_SETTLE_STEPS: i32 = 8;
/// Built-in input: real seconds since the active state was entered.
pub const STATE_TIME_SIGNAL: &str = "stateTime";
/// MachineTransition::from for a transition checked in every state but its target.
pub const ANY_STATE: &str = "*";

const ANY: i32 = -2;

/// How a step reads its inputs: the untyped string API, or a typed machine's Inputs struct.
trait Eval {
    /// The robot's value for `key` (before stateTime and event masking).
    fn signal(&self, key: &str) -> SignalValue<'_>;
    /// A typed machine's guard for transition `i`; None for the untyped API.
    fn typed_guard(&self, i: usize, state_time: f64) -> Option<bool>;
    /// Reset one-shot events after the first step of a loop (typed machines).
    fn consume(&mut self) {}
}

/// The machine state shared by [`StateMachine`] and [`TypedMachine`] (C++ `StateMachine`
/// without its signal source).
struct Core<'a> {
    machine: MachineView<'a>,
    from: Vec<i32>,
    to: Vec<i32>,
    skip: Vec<u8>,
    initial: i32,
    current: i32,
    last_transition: i32,
    valid: bool,
    masking: bool,
    settled: bool,
    log_inputs: bool,
    state_time: f64,
    last: f64,
    observer: Option<Box<dyn StateObserver + 'a>>,
    clock: Option<Clock>,
}

/// What guards see: the machine's signal lookup over a step's inputs.
struct MachineSignals<'c, 'a> {
    core: &'c Core<'a>,
    eval: &'c dyn Eval,
}
impl SignalSource for MachineSignals<'_, '_> {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        self.core.signal_with(key, |k| self.eval.signal(k))
    }
}

impl<'a> Core<'a> {
    fn new(machine: MachineView<'a>) -> Self {
        let mut core = Core {
            machine,
            from: Vec::new(),
            to: Vec::new(),
            skip: Vec::new(),
            initial: -1,
            current: -1,
            last_transition: -1,
            valid: false,
            masking: false,
            settled: true,
            log_inputs: false,
            state_time: 0.0,
            last: 0.0,
            observer: None,
            clock: None,
        };
        core.build();
        core
    }

    fn attach(
        &mut self,
        mut observer: Box<dyn StateObserver + 'a>,
        clock: Option<Clock>,
        inputs: InputLogging,
    ) {
        if clock.is_some() {
            self.set_clock(clock);
        }
        if !self.machine.manifest.empty() {
            state_observer::describe(observer.as_mut(), &self.machine.manifest.text());
        }
        for t in self.machine.transitions {
            state_observer::register_guard(observer.as_mut(), t.id.to_string());
        }
        self.log_inputs = inputs == InputLogging::On && !self.machine.inputs.is_empty();
        if self.log_inputs {
            for input in self.machine.inputs {
                observer.register_input(self.machine.id, input);
            }
        }
        if self.current >= 0 {
            observer.enter(self.machine.id, self.state(), self.now());
        }
        self.observer = Some(observer);
    }

    fn detach(&mut self) {
        self.observer = None;
        self.log_inputs = false;
    }

    fn set_clock(&mut self, clock: Option<Clock>) {
        self.clock = clock;
        self.last = self.now();
    }

    fn reset(&mut self) -> bool {
        if !self.valid {
            return false;
        }
        self.last_transition = -1;
        self.last = self.now();
        self.enter(self.initial);
        true
    }

    fn settle(&mut self, dt: f64, max_steps: i32, eval: &mut dyn Eval) -> i32 {
        if self.current < 0 {
            return 0;
        }
        let mut taken = if self.step(dt, true, eval) { 1 } else { 0 };
        self.settled = taken == 0;
        if taken != 0 {
            self.masking = true;
            while taken < max_steps {
                if !self.step(0.0, false, eval) {
                    self.settled = true;
                    break;
                }
                taken += 1;
            }
            self.masking = false;
        }
        taken
    }

    fn state(&self) -> &'static str {
        if self.current >= 0 {
            self.machine.states[self.current as usize].id
        } else {
            ""
        }
    }

    fn last_transition(&self) -> &'static str {
        if self.last_transition >= 0 {
            self.machine.transitions[self.last_transition as usize].id
        } else {
            ""
        }
    }

    /// C++ `StateMachine::Signal`: "stateTime" is the state time; an event input reads as its
    /// initial value after the first step of a settle; everything else comes from `source`.
    fn signal_with<'s>(
        &self,
        key: &str,
        source: impl FnOnce(&str) -> SignalValue<'s>,
    ) -> SignalValue<'s> {
        if key == STATE_TIME_SIGNAL {
            return SignalValue::Number(self.state_time);
        }
        if self.masking {
            for input in self.machine.inputs {
                if input.event && input.key == key {
                    return input.initial;
                }
            }
        }
        source(key)
    }

    fn step(&mut self, dt: f64, first: bool, eval: &mut dyn Eval) -> bool {
        if self.current < 0 {
            return false;
        }
        if dt.is_finite() && dt > 0.0 {
            self.state_time += dt;
        }
        if first && self.log_inputs && self.observer.is_some() {
            for input in self.machine.inputs {
                let value = self.signal_with(input.key, |k| eval.signal(k));
                let now = self.now();
                if let Some(observer) = self.observer.as_mut() {
                    observer.input(self.machine.id, input.key, &value, now);
                }
            }
        }
        let state_count = self.machine.states.len();
        let mut taken = false;
        for i in 0..self.machine.transitions.len() {
            let current = self.current as usize;
            if if self.from[i] == ANY {
                self.skip[i * state_count + current] != 0
            } else {
                self.from[i] != self.current
            } {
                continue;
            }
            let t = self.machine.transitions[i];
            let accepted = match eval.typed_guard(i, self.state_time) {
                Some(accepted) => accepted,
                None => match t.guard {
                    Some(guard) => guard(&MachineSignals {
                        core: self,
                        eval: &*eval,
                    }),
                    None => false,
                },
            };
            let now = self.now();
            if let Some(observer) = self.observer.as_mut() {
                observer.guard(self.machine.id, t.id, GUARD_INPUT, accepted, now);
            }
            if !accepted {
                continue;
            }
            if self.machine.priority_select && self.to[i] == self.current {
                break; // the current state wins
            }
            self.last_transition = i as i32;
            let from = self.state();
            if let Some(observer) = self.observer.as_mut() {
                observer.transition(self.machine.id, t.id, from, t.to, now);
            }
            self.enter(self.to[i]);
            taken = true;
            break;
        }
        if first {
            eval.consume();
        }
        taken
    }

    fn clock_dt(&mut self) -> f64 {
        let Some(clock) = self.clock else {
            return 0.0;
        };
        let now = clock();
        let dt = now - self.last;
        self.last = now;
        dt
    }

    fn index(&self, id: &str) -> i32 {
        for (i, s) in self.machine.states.iter().enumerate() {
            if s.id == id {
                return i as i32;
            }
        }
        -1
    }

    fn build(&mut self) {
        let n = self.machine.transitions.len();
        let state_count = self.machine.states.len();
        self.from.resize(n, 0);
        self.to.resize(n, 0);
        self.initial = self.index(self.machine.initial);
        self.valid = self.initial >= 0;
        let mut i = 0;
        while self.valid && i < n {
            let t = self.machine.transitions[i];
            self.from[i] = if t.from == ANY_STATE {
                ANY
            } else {
                self.index(t.from)
            };
            self.to[i] = self.index(t.to);
            self.valid = self.from[i] != -1
                && self.to[i] >= 0
                && (t.except.is_empty() || self.from[i] == ANY);
            if !self.valid || self.from[i] != ANY {
                i += 1;
                continue;
            }
            // States a "*" transition is not checked in: `except`, and its target unless
            // prioritySelect.
            if self.skip.is_empty() {
                self.skip = vec![0; n * state_count];
            }
            if !self.machine.priority_select {
                self.skip[i * state_count + self.to[i] as usize] = 1;
            }
            let mut e = 0;
            while self.valid && e < t.except.len() {
                let s = self.index(t.except[e]);
                self.valid = s >= 0;
                if self.valid {
                    self.skip[i * state_count + s as usize] = 1;
                }
                e += 1;
            }
            i += 1;
        }
        self.reset();
    }

    fn enter(&mut self, state: i32) {
        self.current = state;
        self.state_time = 0.0;
        let now = self.now();
        let name = self.state();
        if let Some(observer) = self.observer.as_mut() {
            observer.enter(self.machine.id, name, now);
        }
    }

    fn now(&self) -> f64 {
        match self.clock {
            Some(clock) => clock(),
            None => 0.0,
        }
    }
}

/// Where an untyped machine reads its inputs.
enum Source<'a> {
    Ref(&'a dyn SignalSource),
    Callback(Box<dyn Fn(&str) -> SignalValue<'a> + 'a>),
}

struct UntypedEval<'s, 'a> {
    source: &'s Source<'a>,
}
impl Eval for UntypedEval<'_, '_> {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        match self.source {
            Source::Ref(source) => source.signal(key),
            Source::Callback(callback) => callback(key),
        }
    }
    fn typed_guard(&self, _i: usize, _state_time: f64) -> Option<bool> {
        None
    }
}

/// Evaluates one machine graph. Each tick(dt) adds dt to state_time(), then evaluates the
/// active state's outgoing guards in declaration order (declaration order is priority)
/// and takes at most one transition. A "*" transition is checked, at its position, in every
/// state except its target and its `except` states; observers see the actual source state.
/// With MachineView::priority_select, a true transition to the current state (including a "*"
/// row in its own target) keeps the state: tick returns false and lower rows are not checked.
/// Guards fail closed: a missing or mistyped input is false, including under Not. settle(dt)
/// repeats the step within one loop until no transition fires (time advances on the first step
/// only; one-shot event inputs are visible to that first step only). The machine only decides
/// state; robot code reads state() and drives mechanisms. Construction resolves states to
/// indices and allocates; tick/settle/reset never allocate. A graph whose initial state or a
/// transition endpoint is missing is !valid(): state() is empty and tick does nothing.
pub struct StateMachine<'a> {
    core: Core<'a>,
    source: Source<'a>,
}

impl<'a> StateMachine<'a> {
    /// C++ `StateMachine(MachineView, const SignalSource&)`: `signals` must outlive the machine
    /// (robot code that changes the values needs interior mutability, e.g. `Cell`/`RefCell`).
    pub fn from_source(machine: MachineView<'a>, signals: &'a dyn SignalSource) -> Self {
        StateMachine {
            core: Core::new(machine),
            source: Source::Ref(signals),
        }
    }
    /// C++ `StateMachine(MachineView, SignalCallback)`.
    pub fn from_callback(
        machine: MachineView<'a>,
        signals: impl Fn(&str) -> SignalValue<'a> + 'a,
    ) -> Self {
        StateMachine {
            core: Core::new(machine),
            source: Source::Callback(Box::new(signals)),
        }
    }

    /// Describe the manifest, register every transition guard (input "condition") when the
    /// observer supports it, and report enter/guard/transition from now on. Reports the
    /// current state immediately. A `clock` also times tick_clocked() and settle_clocked() (see
    /// set_clock). InputLogging::On registers every declared input (register_input) and reports
    /// its value (input) on the first step of each tick/settle. Allocates; call during
    /// initialization. The machine owns the observer (share one with `Rc<RefCell<_>>`).
    pub fn attach(
        &mut self,
        observer: Box<dyn StateObserver + 'a>,
        clock: Option<Clock>,
        inputs: InputLogging,
    ) {
        self.core.attach(observer, clock, inputs);
    }
    pub fn detach(&mut self) {
        self.core.detach();
    }
    /// Seconds (e.g. the FPGA timestamp) for observer timestamps and for tick_clocked() /
    /// settle_clocked(), which use the time since the previous clocked call (or set_clock/reset).
    pub fn set_clock(&mut self, clock: Option<Clock>) {
        self.core.set_clock(clock);
    }
    /// Enter the initial state with state_time() = 0. Returns valid().
    pub fn reset(&mut self) -> bool {
        self.core.reset()
    }
    /// One step: returns true when a transition was taken. dt is real elapsed seconds; a
    /// negative or non-finite dt does not advance state_time() but guards are still evaluated.
    pub fn tick(&mut self, dt: f64) -> bool {
        let mut eval = UntypedEval {
            source: &self.source,
        };
        self.core.step(dt, true, &mut eval)
    }
    /// C++ `Tick()`: tick with dt from the clock (0 without one: guards run, state_time() does
    /// not advance).
    pub fn tick_clocked(&mut self) -> bool {
        let dt = self.core.clock_dt();
        self.tick(dt)
    }
    /// C++ `Settle(dt)`: [`StateMachine::settle_steps`] with [`DEFAULT_SETTLE_STEPS`].
    pub fn settle(&mut self, dt: f64) -> i32 {
        self.settle_steps(dt, DEFAULT_SETTLE_STEPS)
    }
    /// Steps until no transition fires, at most `max_steps` transitions, all within one loop: the
    /// first step adds dt, later steps add nothing and see one-shot event inputs as their initial
    /// value (a press is used once: X toggles INTAKING on, not on and off again). Returns the
    /// transitions taken; settled() says whether the machine ended stable.
    pub fn settle_steps(&mut self, dt: f64, max_steps: i32) -> i32 {
        let mut eval = UntypedEval {
            source: &self.source,
        };
        self.core.settle(dt, max_steps, &mut eval)
    }
    /// C++ `Settle()`: settle with dt from the clock.
    pub fn settle_clocked(&mut self) -> i32 {
        let dt = self.core.clock_dt();
        self.settle(dt)
    }
    /// False when the last settle() stopped at max_steps (possibly a cycle).
    pub fn settled(&self) -> bool {
        self.core.settled
    }
    pub fn valid(&self) -> bool {
        self.core.valid
    }
    pub fn state(&self) -> &'static str {
        self.core.state()
    }
    /// Index into the MachineView's states (declaration order), or -1 before reset / if invalid.
    pub fn state_index(&self) -> i32 {
        self.core.current
    }
    pub fn state_time(&self) -> f64 {
        self.core.state_time
    }
    /// ID of the most recent transition taken, empty if none since reset.
    pub fn last_transition(&self) -> &'static str {
        self.core.last_transition()
    }
    pub fn view(&self) -> &MachineView<'a> {
        &self.core.machine
    }
    /// What guards see: "stateTime" is state_time(); every other key comes from the
    /// SignalSource or callback given at construction (an event input reads as its initial
    /// value after the first step of a settle).
    pub fn signal(&self, key: &str) -> SignalValue<'_> {
        let source = &self.source;
        self.core.signal_with(key, |k| match source {
            Source::Ref(source) => source.signal(k),
            Source::Callback(callback) => callback(k),
        })
    }
}

impl SignalSource for StateMachine<'_> {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        StateMachine::signal(self, key)
    }
}

/// The exporter's typed definition of one machine (C++ `Def`): `State` (one value per state, in
/// declaration order), `Inputs` (one field per declared input, with the manifest type and
/// initial value; `stateTime` is built in), and typed guards that read Inputs directly.
pub trait MachineDef {
    type State: Copy + PartialEq + std::fmt::Debug;
    type Inputs: Default;
    fn view() -> &'static MachineView<'static>;
    /// Transition `transition`'s guard over `inputs` (and the built-in state time).
    fn guard(inputs: &Self::Inputs, transition: usize, state_time: f64) -> bool;
    /// The input called `key` (its declared type), or None.
    fn signal<'i>(inputs: &'i Self::Inputs, key: &str) -> SignalValue<'i>;
    /// Reset every one-shot event input to its initial value.
    fn clear_events(inputs: &mut Self::Inputs);
    /// The state at `index` (declaration order).
    fn state_from_index(index: usize) -> Option<Self::State>;
    /// The declaration index of `state`.
    fn state_index(state: Self::State) -> usize;
}

struct TypedEval<'i, D: MachineDef> {
    inputs: &'i mut D::Inputs,
}
impl<D: MachineDef> Eval for TypedEval<'_, D> {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        D::signal(self.inputs, key)
    }
    fn typed_guard(&self, i: usize, state_time: f64) -> Option<bool> {
        Some(D::guard(self.inputs, i, state_time))
    }
    fn consume(&mut self) {
        D::clear_events(self.inputs);
    }
}

/// A generated machine with compile-time names: `mayhem_project::<machine>::Machine` is
/// `TypedMachine<Def>`, where the exporter's Def has `State` (one value per state, in
/// declaration order), `Inputs` (one field per declared input, with the manifest type and
/// initial value; `stateTime` is built in), and typed guards that read Inputs directly. A
/// misspelled input or state does not compile. Set inputs_mut() fields, then tick() or settle()
/// each loop; event inputs are reset to their initial value after the first step.
pub struct TypedMachine<D: MachineDef> {
    inputs: D::Inputs,
    core: Core<'static>,
}

impl<D: MachineDef> Default for TypedMachine<D> {
    fn default() -> Self {
        Self::new()
    }
}

impl<D: MachineDef> TypedMachine<D> {
    pub fn new() -> Self {
        TypedMachine {
            inputs: D::Inputs::default(),
            core: Core::new(*D::view()),
        }
    }
    /// C++ `In()`: this loop's inputs. Event fields are reset after the first step of
    /// tick/settle.
    pub fn inputs(&self) -> &D::Inputs {
        &self.inputs
    }
    /// C++ `In()` (mutable).
    pub fn inputs_mut(&mut self) -> &mut D::Inputs {
        &mut self.inputs
    }
    /// The active state. Panics on an invalid graph (C++ casts -1 to State); generated machines
    /// are always valid.
    pub fn current(&self) -> D::State {
        D::state_from_index(self.core.current as usize).expect("TypedMachine: invalid machine")
    }
    pub fn is(&self, state: D::State) -> bool {
        self.core.current == D::state_index(state) as i32
    }
    /// The state's manifest ID (e.g. for a log): name(State::Shooting) == "SHOOTING".
    pub fn name(state: D::State) -> &'static str {
        let i = D::state_index(state);
        let view = D::view();
        if i < view.states.len() {
            view.states[i].id
        } else {
            ""
        }
    }
    pub fn state_name(&self) -> &'static str {
        self.core.state()
    }
    pub fn tick(&mut self, dt: f64) -> bool {
        let mut eval = TypedEval::<D> {
            inputs: &mut self.inputs,
        };
        self.core.step(dt, true, &mut eval)
    }
    pub fn tick_clocked(&mut self) -> bool {
        let dt = self.core.clock_dt();
        self.tick(dt)
    }
    pub fn settle(&mut self, dt: f64) -> i32 {
        self.settle_steps(dt, DEFAULT_SETTLE_STEPS)
    }
    pub fn settle_steps(&mut self, dt: f64, max_steps: i32) -> i32 {
        let mut eval = TypedEval::<D> {
            inputs: &mut self.inputs,
        };
        self.core.settle(dt, max_steps, &mut eval)
    }
    pub fn settle_clocked(&mut self) -> i32 {
        let dt = self.core.clock_dt();
        self.settle(dt)
    }
    pub fn settled(&self) -> bool {
        self.core.settled
    }
    pub fn reset(&mut self) -> bool {
        self.core.reset()
    }
    pub fn state_time(&self) -> f64 {
        self.core.state_time
    }
    pub fn last_transition(&self) -> &'static str {
        self.core.last_transition()
    }
    pub fn valid(&self) -> bool {
        self.core.valid
    }
    pub fn set_clock(&mut self, clock: Option<Clock>) {
        self.core.set_clock(clock);
    }
    pub fn attach(
        &mut self,
        observer: Box<dyn StateObserver>,
        clock: Option<Clock>,
        inputs: InputLogging,
    ) {
        self.core.attach(observer, clock, inputs);
    }
    pub fn detach(&mut self) {
        self.core.detach();
    }
    /// The string API (signal(key), view(), ...) over the same machine.
    pub fn untyped(&self) -> UntypedMachine<'_, D> {
        UntypedMachine { machine: self }
    }
}

/// C++ `TypedMachine::Untyped()`: the string API of a typed machine.
pub struct UntypedMachine<'m, D: MachineDef> {
    machine: &'m TypedMachine<D>,
}

impl<'m, D: MachineDef> UntypedMachine<'m, D> {
    /// What guards see: "stateTime", event masking, then the typed inputs.
    pub fn signal(&self, key: &str) -> SignalValue<'m> {
        let inputs = &self.machine.inputs;
        self.machine.core.signal_with(key, |k| D::signal(inputs, k))
    }
    pub fn state(&self) -> &'static str {
        self.machine.core.state()
    }
    pub fn state_index(&self) -> i32 {
        self.machine.core.current
    }
    pub fn state_time(&self) -> f64 {
        self.machine.core.state_time
    }
    pub fn last_transition(&self) -> &'static str {
        self.machine.core.last_transition()
    }
    pub fn valid(&self) -> bool {
        self.machine.core.valid
    }
    pub fn settled(&self) -> bool {
        self.machine.core.settled
    }
    pub fn view(&self) -> &'m MachineView<'static> {
        &self.machine.core.machine
    }
}

impl<D: MachineDef> SignalSource for UntypedMachine<'_, D> {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        UntypedMachine::signal(self, key)
    }
}

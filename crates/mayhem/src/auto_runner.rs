//! Autonomous routine runner (`mayhem/auto_runner.hpp`).
//!
//! Rust shape of the C++ API: the robot's callbacks object (C++ `RobotHooks&` held by the
//! runner) is passed to every call that can reach it (`start`, `tick`, `cancel`) as `&mut H`,
//! and bound actions/signals/the stop-deceleration function receive it too, so robot code can
//! reach its subsystems from them without shared pointers. `AutoRunner::new` is the C++
//! constructor without hooks (only bindings; `H` is then just the context the closures get);
//! `AutoRunner::with_hooks` routes everything not bound to `H`'s RobotHooks methods.

use crate::pose_controller::{
    cmin, wrap, Constraints, ControlResult, Goal, MarkerKind, MarkerTrigger, PathFollower, Pose,
    Velocity,
};
use crate::signals::{ManifestView, SignalSource, SignalValue};
use crate::state_observer::{self, Clock, StateObserver, AUTONOMOUS_MACHINE, GUARD_INPUT};
use std::borrow::Cow;

/// Result of one tick of an action.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ActionStatus {
    #[default]
    Running,
    Succeeded,
    Failed,
}

/// Optional integration layer. Robot code owns scheduling, mechanisms, custom logic,
/// and all signal acquisition. The controller and observer can be used independently.
/// `signal(key)` is inherited from SignalSource.
pub trait RobotHooks: SignalSource {
    fn begin_action(&mut self, _id: &str) {}
    fn tick_action(&mut self, _id: &str) -> ActionStatus {
        ActionStatus::Running
    }
    fn end_action(&mut self, _id: &str, _cancelled: bool) {}
    fn state_entered(&mut self, _id: &str) {}
    fn guard_evaluated(&mut self, _id: &str, _accepted: bool) {}
    fn transitioned(&mut self, _id: &str, _from: &str, _to: &str) {}
    /// A path event trigger was passed (fires once per path run, in marker order). A marker with
    /// `hold` calls begin_action / tick_action / end_action with its key instead.
    fn path_event(&mut self, _key: &str) {}
}

/// Hooks that do nothing (C++ `mayhem::RobotHooks idle;`), and the default context of a runner
/// that only uses bindings.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoHooks;
impl SignalSource for NoHooks {}
impl RobotHooks for NoHooks {}

/// The kind of a routine step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NodeKind {
    #[default]
    Pose,
    Action,
    Custom,
    Finish,
}

/// What a step's watchdog expiry means. Fail (default) fails the routine; Succeed (action and
/// custom steps, project `onTimeout: "succeed"`) ends the step as done, for fixed windows such
/// as "aim and shoot for 3.5 s". Pose steps always fail: running out of time is not arrival.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TimeoutOutcome {
    #[default]
    Fail,
    Succeed,
}

/// One step of a routine.
#[derive(Clone, Debug, PartialEq)]
pub struct AutoNode {
    pub id: &'static str,
    pub kind: NodeKind,
    pub goal: Goal,
    pub timeout: f64,
    pub action: &'static str,
    pub constraints: Constraints,
    pub during: &'static [&'static str],
    /// Pass-through anchor: the robot hands off here instead of stopping. `next` is
    /// the pose node reached through this node's single "Always" transition, or -1. An
    /// intermediate node with next -1 (explicit handoff radius, conditional exits) passes
    /// through while one of its exits is true and holds its own pose while none is.
    pub next: i32,
    pub intermediate: bool,
    pub on_timeout: TimeoutOutcome,
}

impl AutoNode {
    /// The C++ member initializers (`goal` default, no during actions, next -1).
    pub const DEFAULT: AutoNode = AutoNode {
        id: "",
        kind: NodeKind::Pose,
        goal: Goal::DEFAULT,
        timeout: 0.0,
        action: "",
        constraints: Constraints::DEFAULT,
        during: &[],
        next: -1,
        intermediate: false,
        on_timeout: TimeoutOutcome::Fail,
    };
}
impl Default for AutoNode {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// A routine transition guard: reads signals through the hooks it is given.
pub type AutoGuard = fn(&dyn RobotHooks) -> bool;

/// `interrupt`: checked every tick while its step runs, so the step is left as soon as the guard
/// is true (a pose step before its pose is reached, an action step before its action is done):
/// driveToPoint.raceWith(condition). Other transitions are checked once the step is done.
#[derive(Clone, Copy, Debug, Default)]
pub struct AutoTransition {
    pub id: &'static str,
    pub from: &'static str,
    pub to: &'static str,
    /// None never fires (C++ nullptr guard).
    pub guard: Option<AutoGuard>,
    pub interrupt: bool,
}

/// A routine graph. `nodes` is a Cow so a runner can own transformed nodes
/// ([`crate::alliance::AllianceRoutine::owned_view`]).
#[derive(Clone, Debug, Default)]
pub struct RoutineView<'a> {
    pub id: &'static str,
    pub initial: &'static str,
    pub nodes: Cow<'a, [AutoNode]>,
    pub transitions: &'a [AutoTransition],
    /// Signal keys the transition guards read (exporter 0.9.30+; empty in older headers).
    pub signals: &'a [&'static str],
}

/// One exported routine: chooser label, graph, blue-origin start pose, and the path preview: the
/// poses the editor's path-only playback drives through (about every 0.1 m), blue origin.
#[derive(Clone, Debug, Default)]
pub struct RoutineInfo<'a> {
    pub name: &'static str,
    pub routine: RoutineView<'a>,
    pub start_pose: Pose,
    pub preview: &'a [Pose],
}

/// A robot action bound by ID (AutoRunner::bind): `begin` when its step is entered (or when a
/// path event with this key fires), `tick` every loop until it returns Succeeded or Failed
/// (None: Succeeded at once), `end(cancelled)` once when the step exits. A path event runs
/// only `begin`, unless its marker has `hold`: then it is ticked until it succeeds, and ended.
/// Every callback receives the context the runner is ticked with.
pub struct Action<'a, H> {
    pub begin: Option<ActionBegin<'a, H>>,
    pub tick: Option<ActionTick<'a, H>>,
    pub end: Option<ActionEnd<'a, H>>,
}
/// [`Action::begin`]: called with the runner's context.
pub type ActionBegin<'a, H> = Box<dyn FnMut(&mut H) + 'a>;
/// [`Action::tick`]: Running until Succeeded or Failed.
pub type ActionTick<'a, H> = Box<dyn FnMut(&mut H) -> ActionStatus + 'a>;
/// [`Action::end`]: `cancelled` is true when the step was left before the action finished.
pub type ActionEnd<'a, H> = Box<dyn FnMut(&mut H, bool) + 'a>;

impl<'a, H> Action<'a, H> {
    /// An action with all three callbacks.
    pub fn new(
        begin: impl FnMut(&mut H) + 'a,
        tick: impl FnMut(&mut H) -> ActionStatus + 'a,
        end: impl FnMut(&mut H, bool) + 'a,
    ) -> Self {
        Action {
            begin: Some(Box::new(begin)),
            tick: Some(Box::new(tick)),
            end: Some(Box::new(end)),
        }
    }
    /// An action with no callbacks (begin/end do nothing, tick succeeds at once).
    pub fn empty() -> Self {
        Action {
            begin: None,
            tick: None,
            end: None,
        }
    }
}

/// An action that does `f` once and succeeds: bind("superstructure.intake", instant(...)).
pub fn instant<'a, H>(f: impl FnMut(&mut H) + 'a) -> Action<'a, H> {
    Action {
        begin: Some(Box::new(f)),
        tick: None,
        end: None,
    }
}

/// One ID the routine uses that nothing is bound to (AutoRunner::unbound). `kind` is "action"
/// (action/custom step), "during", "event" (path event marker) or "signal" (guard input).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnboundId {
    pub kind: &'static str,
    pub id: &'static str,
    pub node: &'static str,
}

/// Look up an exported routine by chooser label or routine ID; None if absent.
pub fn find_routine<'r, 'a>(
    routines: &'r [RoutineInfo<'a>],
    name_or_id: &str,
) -> Option<&'r RoutineInfo<'a>> {
    routines
        .iter()
        .find(|r| r.name == name_or_id || r.routine.id == name_or_id)
}

/// Where a runner is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RunStatus {
    #[default]
    Idle,
    Running,
    Completed,
    Failed,
    Cancelled,
}

/// What AutoRunner::set_stop_deceleration's function is asked each tick of a pose step whose
/// path ends ahead: the robot, the active step, and where the path ends (`end`, `remaining` m
/// away along the path).
#[derive(Clone, Copy, Debug)]
pub struct StopQuery<'q> {
    pub pose: Pose,
    pub measured: Velocity,
    pub node: &'q AutoNode,
    pub end: Pose,
    pub remaining: f64,
}

/// What a tick longer than RunnerOptions::max_dt does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DtOverrun {
    #[default]
    Clamp,
    Fail,
}

/// Runner settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunnerOptions {
    /// Longest dt the follower integrates in one tick. A longer loop (first enabled
    /// loop, GC, log flush) is integrated as max_dt with DtOverrun::Clamp, or fails the
    /// routine with DtOverrun::Fail. Node watchdogs always count the real dt.
    pub max_dt: f64,
    pub overrun: DtOverrun,
}
impl Default for RunnerOptions {
    fn default() -> Self {
        RunnerOptions {
            max_dt: PathFollower::DEFAULT_MAX_DT,
            overrun: DtOverrun::Clamp,
        }
    }
}

struct ActionBinding<'a, H> {
    id: String,
    action: Action<'a, H>,
}
type SignalFn<'a, H> = Box<dyn Fn(&H) -> SignalValue<'_> + 'a>;
struct SignalBinding<'a, H> {
    key: String,
    value: Option<SignalFn<'a, H>>,
}

/// C++ `AutoRunner::Dispatch`: routes RobotHooks calls to bound actions and signals first, then
/// to the user's hooks (when the runner was built with hooks).
struct Bindings<'a, H> {
    actions: Vec<ActionBinding<'a, H>>,
    signals: Vec<SignalBinding<'a, H>>,
    user: bool,
}

impl<'a, H: RobotHooks> Bindings<'a, H> {
    fn find_action(&self, id: &str) -> Option<usize> {
        self.actions.iter().position(|b| b.id == id)
    }
    fn find_signal(&self, key: &str) -> Option<&SignalBinding<'a, H>> {
        self.signals.iter().find(|b| b.key == key)
    }
    fn begin_action(&mut self, hooks: &mut H, id: &str) {
        if let Some(i) = self.find_action(id) {
            if let Some(begin) = self.actions[i].action.begin.as_mut() {
                begin(hooks);
            }
        } else if self.user {
            hooks.begin_action(id);
        }
    }
    fn tick_action(&mut self, hooks: &mut H, id: &str) -> ActionStatus {
        if let Some(i) = self.find_action(id) {
            return match self.actions[i].action.tick.as_mut() {
                Some(tick) => tick(hooks),
                None => ActionStatus::Succeeded,
            };
        }
        if self.user {
            hooks.tick_action(id)
        } else {
            ActionStatus::Failed
        }
    }
    fn end_action(&mut self, hooks: &mut H, id: &str, cancelled: bool) {
        if let Some(i) = self.find_action(id) {
            if let Some(end) = self.actions[i].action.end.as_mut() {
                end(hooks, cancelled);
            }
        } else if self.user {
            hooks.end_action(id, cancelled);
        }
    }
    fn state_entered(&self, hooks: &mut H, id: &str) {
        if self.user {
            hooks.state_entered(id);
        }
    }
    fn guard_evaluated(&self, hooks: &mut H, id: &str, accepted: bool) {
        if self.user {
            hooks.guard_evaluated(id, accepted);
        }
    }
    fn transitioned(&self, hooks: &mut H, id: &str, from: &str, to: &str) {
        if self.user {
            hooks.transitioned(id, from, to);
        }
    }
    /// A bound path event runs its `begin` (an instant's function).
    fn path_event(&mut self, hooks: &mut H, key: &str) {
        if let Some(i) = self.find_action(key) {
            if let Some(begin) = self.actions[i].action.begin.as_mut() {
                begin(hooks);
            }
        } else if self.user {
            hooks.path_event(key);
        }
    }
    /// Guards receive the robot's own hooks object unless signals are bound, in which case they
    /// read through the dispatcher (bound signals first, then the hooks' signal).
    fn guard(&self, hooks: &H, guard: Option<AutoGuard>) -> bool {
        let Some(guard) = guard else {
            return false;
        };
        if self.user && self.signals.is_empty() {
            return guard(hooks);
        }
        guard(&DispatchSignals {
            bindings: self,
            hooks,
        })
    }
}

/// The dispatcher as guards see it (C++ guards get a `const RobotHooks&`: only Signal).
struct DispatchSignals<'d, 'a, H> {
    bindings: &'d Bindings<'a, H>,
    hooks: &'d H,
}
impl<H: RobotHooks> SignalSource for DispatchSignals<'_, '_, H> {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        if let Some(s) = self.bindings.find_signal(key) {
            return match &s.value {
                Some(value) => value(self.hooks),
                None => SignalValue::None,
            };
        }
        if self.bindings.user {
            self.hooks.signal(key)
        } else {
            SignalValue::None
        }
    }
}
impl<H: RobotHooks> RobotHooks for DispatchSignals<'_, '_, H> {}

const MAX_LOOKAHEAD: usize = 64;

/// The fields of the active step that AutoRunner::step reads.
struct NodeHead {
    id: &'static str,
    kind: NodeKind,
    timeout: f64,
    action: &'static str,
    constraints: Constraints,
    during: &'static [&'static str],
    on_timeout: TimeoutOutcome,
    markers: usize,
}

type StopFn<'a, H> = Box<dyn FnMut(&mut H, &StopQuery<'_>) -> f64 + 'a>;

/// Runs one routine: drives pose steps with the path follower (looking ahead through
/// pass-through steps), runs actions, during actions and path events, checks exits in list
/// order, and enforces each step's watchdog.
pub struct AutoRunner<'a, H: RobotHooks = NoHooks> {
    routine: RoutineView<'a>,
    bindings: Bindings<'a, H>,
    options: RunnerOptions,
    last_tick: f64,
    follower: PathFollower,
    current: Option<usize>,
    during_succeeded: Vec<bool>,
    held: Vec<&'static str>,
    stop_deceleration: Option<StopFn<'a, H>>,
    action_succeeded: bool,
    elapsed: f64,
    status: RunStatus,
    last: ControlResult,
    last_command: Velocity,
    overruns: usize,
    observer: Option<Box<dyn StateObserver + 'a>>,
    clock: Option<Clock>,
    machine: String,
    qualified: Vec<String>,
}

impl<'a, H: RobotHooks> AutoRunner<'a, H> {
    /// C++ `AutoRunner(routine, hooks, options)`: robot callbacks through `H`'s RobotHooks; IDs
    /// bound with bind/bind_signal take precedence.
    pub fn with_hooks(routine: RoutineView<'a>, options: RunnerOptions) -> Self {
        Self::build(routine, true, options)
    }
    /// C++ `AutoRunner(routine, options)`: robot callbacks only through bind/bind_signal (`H` is
    /// only the context the bound closures receive). An unbound action fails its step; check
    /// unbound() at startup.
    pub fn new(routine: RoutineView<'a>, options: RunnerOptions) -> Self {
        Self::build(routine, false, options)
    }

    fn build(routine: RoutineView<'a>, user: bool, options: RunnerOptions) -> Self {
        let mut maximum = 0;
        for n in routine.nodes.iter() {
            maximum = maximum.max(n.during.len());
        }
        let mut markers = 0;
        for n in routine.nodes.iter() {
            markers = markers.max(n.goal.markers.len());
        }
        let mut follower = PathFollower::default();
        follower.set_max_dt(options.max_dt);
        AutoRunner {
            routine,
            bindings: Bindings {
                actions: Vec::new(),
                signals: Vec::new(),
                user,
            },
            options,
            last_tick: 0.0,
            follower,
            current: None,
            during_succeeded: Vec::with_capacity(maximum),
            held: Vec::with_capacity(markers),
            stop_deceleration: None,
            action_succeeded: false,
            elapsed: 0.0,
            status: RunStatus::Idle,
            last: ControlResult::default(),
            last_command: Velocity::default(),
            overruns: 0,
            observer: None,
            clock: None,
            machine: String::new(),
            qualified: Vec::new(),
        }
    }

    /// Bind an action, custom step or path event ID (allocates; call at startup). Rebinding an
    /// ID replaces it. Returns self for chaining.
    pub fn bind(&mut self, id: &str, action: Action<'a, H>) -> &mut Self {
        for b in &mut self.bindings.actions {
            if b.id == id {
                b.action = action;
                return self;
            }
        }
        self.bindings.actions.push(ActionBinding {
            id: id.to_string(),
            action,
        });
        self
    }
    /// Bind a guard input read by transitions (e.g. "superstructure.ready"). Once any signal is
    /// bound, guards receive an internal RobotHooks (bound signals first, then your hooks'
    /// signal). The function gets the context the runner is ticked with; state it must change
    /// needs interior mutability (C++ captured `this`).
    pub fn bind_signal(
        &mut self,
        key: &str,
        value: impl Fn(&H) -> SignalValue<'_> + 'a,
    ) -> &mut Self {
        for b in &mut self.bindings.signals {
            if b.key == key {
                b.value = Some(Box::new(value));
                return self;
            }
        }
        self.bindings.signals.push(SignalBinding {
            key: key.to_string(),
            value: Some(Box::new(value)),
        });
        self
    }
    /// The deceleration the robot can brake at right now, in m/s^2 (e.g. an anti-tip limit that
    /// depends on the arm's pose), asked every tick of a pose step whose path ends ahead. A
    /// finite positive value turns on the braking profile for that tick (Constraints::
    /// stop_deceleration; the lower of the two when the step sets one). Anything else leaves
    /// the step's own setting. Allocates; call at startup.
    pub fn set_stop_deceleration(
        &mut self,
        limit: impl FnMut(&mut H, &StopQuery<'_>) -> f64 + 'a,
    ) -> &mut Self {
        self.stop_deceleration = Some(Box::new(limit));
        self
    }
    /// Every action, during action, path event and guard signal the routine uses that has no
    /// binding, each ID once (with the first node using it). Call at startup and fail loudly
    /// when it is not empty. With RobotHooks, the list names the IDs the hooks must handle
    /// themselves.
    pub fn unbound(&self) -> Vec<UnboundId> {
        let mut missing: Vec<UnboundId> = Vec::new();
        let mut add = |kind: &'static str, id: &'static str, node: &'static str, bound: bool| {
            if bound || id.is_empty() {
                return;
            }
            if missing.iter().any(|m| m.kind == kind && m.id == id) {
                return;
            }
            missing.push(UnboundId { kind, id, node });
        };
        for n in self.routine.nodes.iter() {
            if n.kind == NodeKind::Action || n.kind == NodeKind::Custom {
                add(
                    "action",
                    n.action,
                    n.id,
                    self.bindings.find_action(n.action).is_some(),
                );
            }
            for d in n.during {
                add("during", d, n.id, self.bindings.find_action(d).is_some());
            }
            if n.kind == NodeKind::Pose {
                for m in n.goal.markers.iter() {
                    if m.kind == MarkerKind::Event {
                        add(
                            "event",
                            m.key,
                            n.id,
                            self.bindings.find_action(m.key).is_some(),
                        );
                    }
                }
            }
        }
        for s in self.routine.signals {
            add("signal", s, "", self.bindings.find_signal(s).is_some());
        }
        missing
    }
    /// unbound() as text, one "<kind> <id> (node <node>)" per line; empty when all are bound.
    pub fn unbound_report(&self) -> String {
        let mut text = String::new();
        for m in self.unbound() {
            text.push_str(m.kind);
            text.push(' ');
            text.push_str(m.id);
            if !m.node.is_empty() {
                text.push_str(" (node ");
                text.push_str(m.node);
                text.push(')');
            }
            text.push('\n');
        }
        text
    }
    /// Seconds for observer timestamps and for tick_clocked().
    pub fn set_clock(&mut self, clock: Option<Clock>) {
        self.clock = clock;
        self.last_tick = self.now();
    }
    /// Report enter/guard/transition/goal_progress for this routine to `observer`. When the
    /// observer has describe(json) and register_guard(transition, input), the manifest is
    /// described and every transition registered as "<routine>/<transition>" with input
    /// "condition". Allocates; call during initialization. The runner owns the observer
    /// (share one with `Rc<RefCell<_>>`). `machine`: C++ default [`AUTONOMOUS_MACHINE`].
    pub fn attach(
        &mut self,
        mut observer: Box<dyn StateObserver + 'a>,
        manifest: ManifestView<'_>,
        clock: Option<Clock>,
        machine: &str,
    ) {
        if clock.is_some() {
            self.set_clock(clock);
        }
        self.machine = machine.to_string();
        self.qualified.clear();
        self.qualified.reserve(self.routine.transitions.len());
        for t in self.routine.transitions {
            self.qualified.push(state_observer::qualified_transition_id(
                self.routine.id,
                t.id,
            ));
        }
        if !manifest.empty() {
            state_observer::describe(observer.as_mut(), &manifest.text());
        }
        for id in &self.qualified {
            state_observer::register_guard(observer.as_mut(), id.clone());
        }
        self.observer = Some(observer);
    }
    /// attach with the default machine name "Autonomous".
    pub fn attach_autonomous(
        &mut self,
        observer: Box<dyn StateObserver + 'a>,
        manifest: ManifestView<'_>,
        clock: Option<Clock>,
    ) {
        self.attach(observer, manifest, clock, AUTONOMOUS_MACHINE);
    }
    pub fn detach(&mut self) {
        self.observer = None;
    }
    /// Rust addition: replace the graph the runner drives (C++ robot code shares
    /// AllianceRoutine storage with the runner, so `Apply` changes what a built runner sees;
    /// here pass `AllianceRoutine::owned_view()` after `apply`). Bindings, options and the
    /// observer are kept; call before start().
    pub fn set_routine(&mut self, routine: RoutineView<'a>) {
        self.routine = routine;
    }
    pub fn start(&mut self, hooks: &mut H, measured: Velocity) -> bool {
        if self.status == RunStatus::Running {
            self.leave(hooks, true);
        }
        self.current = self.find(self.routine.initial);
        self.elapsed = 0.0;
        self.follower.restart(measured);
        self.last = ControlResult::default();
        self.last_command = Velocity::default();
        self.overruns = 0;
        self.last_tick = self.now();
        if self.current.is_none() || !self.options.max_dt.is_finite() || self.options.max_dt <= 0.0
        {
            self.current = None;
            self.status = RunStatus::Failed;
            return false;
        }
        self.status = RunStatus::Running;
        self.enter(hooks);
        true
    }
    /// dt == 0 (execute in the same timestamp as initialize) changes nothing and repeats the
    /// last command. Negative or non-finite dt fails. See RunnerOptions for dt > max_dt.
    pub fn tick(&mut self, hooks: &mut H, pose: Pose, measured: Velocity, dt: f64) -> Velocity {
        if self.status != RunStatus::Running || self.current.is_none() {
            return Velocity::default();
        }
        if !dt.is_finite() || dt < 0.0 {
            return self.fail(hooks);
        }
        if dt == 0.0 {
            return self.last_command;
        }
        if dt > self.options.max_dt {
            self.overruns += 1;
            if self.options.overrun == DtOverrun::Fail {
                return self.fail(hooks);
            }
        }
        self.last_command = self.step(hooks, pose, measured, dt);
        self.last_command
    }
    /// C++ `Tick(pose, measured)`: tick with dt from the clock (set_clock, or attach with a
    /// clock): the time since start() or the previous clocked tick. Without a clock the routine
    /// fails, so a missing clock is not a stall.
    pub fn tick_clocked(&mut self, hooks: &mut H, pose: Pose, measured: Velocity) -> Velocity {
        if self.status != RunStatus::Running || self.current.is_none() {
            return Velocity::default();
        }
        let Some(clock) = self.clock else {
            return self.fail(hooks);
        };
        let now = clock();
        let dt = now - self.last_tick;
        self.last_tick = now;
        self.tick(hooks, pose, measured, dt)
    }
    pub fn cancel(&mut self, hooks: &mut H) {
        if self.status == RunStatus::Running {
            self.leave(hooks, true);
        }
        self.status = RunStatus::Cancelled;
    }
    pub fn status(&self) -> RunStatus {
        self.status
    }
    pub fn active_state(&self) -> &'static str {
        match self.current {
            Some(i) => self.routine.nodes[i].id,
            None => "",
        }
    }
    pub fn active_node(&self) -> Option<&AutoNode> {
        self.current.map(|i| &self.routine.nodes[i])
    }
    /// The goal being driven to, or None outside pose states. Coordinates are those of
    /// the RoutineView (already alliance-transformed when built from AllianceRoutine).
    pub fn active_goal(&self) -> Option<&Goal> {
        match self.current {
            Some(i) if self.routine.nodes[i].kind == NodeKind::Pose => {
                Some(&self.routine.nodes[i].goal)
            }
            _ => None,
        }
    }
    /// Follower output from the latest pose tick of the active state (errors, reached,
    /// handoff, progress). Reset to defaults on every state entry.
    pub fn last_result(&self) -> &ControlResult {
        &self.last
    }
    /// Real seconds in the active state (the watchdog clock).
    pub fn state_time(&self) -> f64 {
        self.elapsed
    }
    /// Ticks since start() whose dt exceeded RunnerOptions::max_dt.
    pub fn overruns(&self) -> usize {
        self.overruns
    }
    pub fn routine(&self) -> &RoutineView<'a> {
        &self.routine
    }
    pub fn options(&self) -> &RunnerOptions {
        &self.options
    }

    fn step(&mut self, hooks: &mut H, pose: Pose, measured: Velocity, dt: f64) -> Velocity {
        self.elapsed += dt;
        let cur = self.current.expect("running");
        // The step's scalar fields (the node itself stays in the routine: no per-tick clone).
        let node = {
            let n = &self.routine.nodes[cur];
            NodeHead {
                id: n.id,
                kind: n.kind,
                timeout: n.timeout,
                action: n.action,
                constraints: n.constraints,
                during: n.during,
                on_timeout: n.on_timeout,
                markers: n.goal.markers.len(),
            }
        };
        if node.kind == NodeKind::Finish {
            self.status = RunStatus::Completed;
            return Velocity::default();
        }
        let mut timed_out = false;
        if !node.timeout.is_finite() || self.elapsed >= node.timeout {
            // onTimeout Succeed: the action/custom step is done when its window ends.
            let action = node.kind == NodeKind::Action || node.kind == NodeKind::Custom;
            if !action || node.on_timeout != TimeoutOutcome::Succeed || !node.timeout.is_finite() {
                return self.fail(hooks);
            }
            timed_out = true;
        }
        for i in 0..node.during.len() {
            if self.during_succeeded[i] {
                continue;
            }
            let result = self.bindings.tick_action(hooks, node.during[i]);
            if result == ActionStatus::Failed {
                return self.fail(hooks);
            }
            self.during_succeeded[i] = result == ActionStatus::Succeeded;
        }
        // Held path events (marker `hold`): ticked until they succeed.
        let mut i = 0;
        while i < self.held.len() {
            let key = self.held[i];
            let result = self.bindings.tick_action(hooks, key);
            if result == ActionStatus::Failed {
                return self.fail(hooks);
            }
            if result == ActionStatus::Succeeded {
                self.bindings.end_action(hooks, key, false);
                self.held.remove(i);
            } else {
                i += 1;
            }
        }
        let mut command = Velocity::default();
        let ready;
        let mut handed_off = false;
        if node.kind == NodeKind::Pose {
            let mut anchors = [0usize; MAX_LOOKAHEAD];
            let mut caps = [0.0f64; MAX_LOOKAHEAD];
            let mut count = 0;
            let mut walk = Some(cur);
            let mut final_ = true;
            // A step already ahead (a loop): the route is open past the anchors collected.
            let ahead = |anchors: &[usize; MAX_LOOKAHEAD], count: usize, n: usize| {
                anchors[..count].contains(&n)
            };
            while let Some(w) = walk {
                if count >= MAX_LOOKAHEAD {
                    break;
                }
                let wn = &self.routine.nodes[w];
                caps[count] = wn.constraints.max_velocity;
                anchors[count] = w;
                count += 1;
                if !wn.intermediate {
                    final_ = true;
                    break;
                }
                if wn.next < 0 || wn.next as usize >= self.routine.nodes.len() {
                    // A pass-through step with conditional exits (an explicit handoff radius):
                    // the path continues through it only while one of its exits is true.
                    // Otherwise it ends here, so the robot slows to this step's pose and waits
                    // like a stop step; once an exit turns true it hands off again without a
                    // restart. While an exit is open the step after it is known (the first true
                    // exit), so its pose and speed cap are looked ahead to like any other step's.
                    let Some(open) = self.open_exit(hooks, wn.id) else {
                        final_ = true;
                        break;
                    };
                    final_ = false;
                    let to = self.find(open.to);
                    match to {
                        Some(t)
                            if self.routine.nodes[t].kind == NodeKind::Pose
                                && !ahead(&anchors, count, t) =>
                        {
                            walk = Some(t);
                            continue;
                        }
                        _ => break,
                    }
                }
                final_ = false;
                let next = wn.next as usize;
                walk = Some(next);
                if ahead(&anchors, count, next) {
                    break;
                }
            }
            let mut limits = node.constraints;
            if final_ && count > 0 {
                if let Some(stop) = self.stop_deceleration.as_mut() {
                    let nodes = &self.routine.nodes;
                    let g0 = &nodes[anchors[0]].goal.pose;
                    let mut remaining = (g0.x - pose.x).hypot(g0.y - pose.y);
                    for i in 1..count {
                        let a = &nodes[anchors[i]].goal.pose;
                        let b = &nodes[anchors[i - 1]].goal.pose;
                        remaining += (a.x - b.x).hypot(a.y - b.y);
                    }
                    let live = stop(
                        hooks,
                        &StopQuery {
                            pose,
                            measured,
                            node: &nodes[cur],
                            end: nodes[anchors[count - 1]].goal.pose,
                            remaining,
                        },
                    );
                    if live.is_finite() && live > 0.0 {
                        limits.stop_deceleration = if limits.stop_deceleration > 0.0 {
                            cmin(limits.stop_deceleration, live)
                        } else {
                            live
                        };
                    }
                }
            }
            let result = {
                let nodes = &self.routine.nodes;
                let first = &nodes[anchors[0]].goal;
                let mut goals: [&Goal; MAX_LOOKAHEAD] = [first; MAX_LOOKAHEAD];
                for i in 0..count {
                    goals[i] = &nodes[anchors[i]].goal;
                }
                self.follower.calculate(
                    pose,
                    measured,
                    &goals[..count],
                    final_,
                    &limits,
                    dt,
                    Some(&caps[..count]),
                )
            };
            if !result.valid {
                return self.fail(hooks);
            }
            self.last = result;
            command = result.command;
            ready = result.reached;
            handed_off = result.handoff;
            let now = self.now();
            if let Some(observer) = self.observer.as_mut() {
                observer.goal_progress(
                    node.id,
                    result.translation_error,
                    result.rotation_error,
                    result.reached,
                    now,
                );
            }
            for i in 0..node.markers {
                let marker = self.routine.nodes[cur].goal.markers[i];
                if marker.kind != MarkerKind::Event {
                    continue;
                }
                if if marker.trigger == MarkerTrigger::Progress {
                    i < result.events_begin || i >= result.events_end
                } else {
                    i >= 64 || (result.distance_events >> i) & 1 == 0
                } {
                    continue;
                }
                if !marker.hold {
                    self.bindings.path_event(hooks, marker.key);
                    continue;
                }
                // Begun and ticked now, then every loop until it succeeds (or the step exits).
                self.bindings.begin_action(hooks, marker.key);
                let status = self.bindings.tick_action(hooks, marker.key);
                if status == ActionStatus::Failed {
                    self.held.push(marker.key);
                    return self.fail(hooks);
                }
                if status == ActionStatus::Succeeded {
                    self.bindings.end_action(hooks, marker.key, false);
                } else {
                    self.held.push(marker.key);
                }
            }
        } else {
            let result = if self.action_succeeded || timed_out {
                ActionStatus::Succeeded
            } else {
                self.bindings.tick_action(hooks, node.action)
            };
            if result == ActionStatus::Failed {
                return self.fail(hooks);
            }
            self.action_succeeded = result == ActionStatus::Succeeded;
            ready = self.action_succeeded;
        }
        // Exits in list order: `interrupt` exits every tick, the rest once the step is done.
        let transitions = self.routine.transitions;
        for (i, transition) in transitions.iter().enumerate() {
            if transition.from != node.id {
                continue;
            }
            if !ready && !transition.interrupt {
                continue;
            }
            let accepted = self.bindings.guard(hooks, transition.guard);
            self.bindings
                .guard_evaluated(hooks, transition.id, accepted);
            let now = self.now();
            if let Some(observer) = self.observer.as_mut() {
                let id = if i < self.qualified.len() {
                    self.qualified[i].as_str()
                } else {
                    transition.id
                };
                observer.guard(&self.machine, id, GUARD_INPUT, accepted, now);
            }
            if !accepted {
                continue;
            }
            let Some(next) = self.find(transition.to) else {
                return self.fail(hooks);
            };
            let previous = node.id;
            self.leave(hooks, false);
            self.current = Some(next);
            self.elapsed = 0.0;
            let next_node = &self.routine.nodes[next];
            let (next_id, next_kind) = (next_node.id, next_node.kind);
            if !(handed_off && next_kind == NodeKind::Pose) {
                self.follower.restart(command);
            }
            self.bindings
                .transitioned(hooks, transition.id, previous, next_id);
            let now = self.now();
            if let Some(observer) = self.observer.as_mut() {
                let id = if i < self.qualified.len() {
                    self.qualified[i].as_str()
                } else {
                    transition.id
                };
                observer.transition(&self.machine, id, previous, next_id, now);
            }
            self.enter(hooks);
            return if self.routine.nodes[next].kind == NodeKind::Pose {
                command
            } else {
                Velocity::default()
            };
        }
        command
    }

    /// A lookahead probe: it reports nothing to the hooks or the observer (the transition
    /// itself is evaluated and reported as usual). The first true transition out of `node`
    /// (the one that would be taken), or None.
    fn open_exit(&self, hooks: &H, node: &str) -> Option<AutoTransition> {
        self.routine
            .transitions
            .iter()
            .find(|t| t.from == node && t.guard.is_some() && self.bindings.guard(hooks, t.guard))
            .copied()
    }
    fn find(&self, id: &str) -> Option<usize> {
        self.routine.nodes.iter().position(|n| n.id == id)
    }
    fn now(&self) -> f64 {
        match self.clock {
            Some(clock) => clock(),
            None => 0.0,
        }
    }
    fn enter(&mut self, hooks: &mut H) {
        let cur = self.current.expect("entered a node");
        self.action_succeeded = false;
        self.last = ControlResult::default();
        let (id, kind, action, during) = {
            let n = &self.routine.nodes[cur];
            (n.id, n.kind, n.action, n.during)
        };
        self.during_succeeded.clear();
        self.during_succeeded.resize(during.len(), false);
        self.bindings.state_entered(hooks, id);
        let now = self.now();
        if let Some(observer) = self.observer.as_mut() {
            observer.enter(&self.machine, id, now);
        }
        if kind == NodeKind::Finish {
            self.status = RunStatus::Completed;
            return;
        }
        if kind == NodeKind::Action || kind == NodeKind::Custom {
            self.bindings.begin_action(hooks, action);
        }
        for d in during {
            self.bindings.begin_action(hooks, d);
        }
    }
    fn leave(&mut self, hooks: &mut H, cancelled: bool) {
        let Some(cur) = self.current else {
            return;
        };
        let (kind, action, during) = {
            let n = &self.routine.nodes[cur];
            (n.kind, n.action, n.during)
        };
        if kind == NodeKind::Action || kind == NodeKind::Custom {
            self.bindings.end_action(hooks, action, cancelled);
        }
        for d in during {
            self.bindings.end_action(hooks, d, cancelled);
        }
        // A held path event still running when its step exits did not finish.
        for i in 0..self.held.len() {
            let key = self.held[i];
            self.bindings.end_action(hooks, key, true);
        }
        self.held.clear();
    }
    fn fail(&mut self, hooks: &mut H) -> Velocity {
        self.leave(hooks, true);
        self.status = RunStatus::Failed;
        self.last_command = Velocity::default();
        Velocity::default()
    }
}

/// Alliance transforms. Flip: rotate the field 180 degrees (opposite alliance).
pub fn flip_pose(pose: Pose, field_length: f64, field_width: f64) -> Pose {
    Pose {
        x: field_length - pose.x,
        y: field_width - pose.y,
        heading: wrap(pose.heading + std::f64::consts::PI),
    }
}
/// Mirror: reflect across the long centerline (left/right variant).
pub fn mirror_pose(pose: Pose, field_width: f64) -> Pose {
    Pose {
        x: pose.x,
        y: field_width - pose.y,
        heading: wrap(-pose.heading),
    }
}

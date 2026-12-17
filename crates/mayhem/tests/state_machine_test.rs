//! Port of Mayhem's lib-cpp/tests/state_machine_test.cpp. The C++ counts heap allocations with
//! a replaced operator new to prove ticks do not allocate; that needs a GlobalAlloc (unsafe), so
//! the Rust port keeps every behavior check and drops the allocation counts.

use mayhem::*;
use std::borrow::Cow;
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::rc::Rc;

fn is_true(h: &dyn SignalSource, key: &str) -> bool {
    compare(h.signal(key), CompareOp::Eq, SignalValue::Bool(true)).unwrap_or(false)
}
fn requested(h: &dyn SignalSource) -> bool {
    is_true(h, "requested")
}
fn cancel(h: &dyn SignalSource) -> bool {
    is_true(h, "cancel")
}
fn not_cancel(h: &dyn SignalSource) -> bool {
    not(compare(
        h.signal("cancel"),
        CompareOp::Eq,
        SignalValue::Bool(true),
    ))
    .unwrap_or(false)
}
fn deadline(h: &dyn SignalSource) -> bool {
    compare(
        h.signal("stateTime"),
        CompareOp::Gt,
        SignalValue::Number(0.5),
    )
    .unwrap_or(false)
}
fn ready(h: &dyn SignalSource) -> bool {
    compare(h.signal("speed"), CompareOp::Gt, SignalValue::Number(90.0)).unwrap_or(false)
}

static STATES: [MachineState; 4] = [
    MachineState { id: "IDLE" },
    MachineState { id: "SPINNING" },
    MachineState { id: "FEEDING" },
    MachineState { id: "FAULT" },
];
fn edge(
    id: &'static str,
    from: &'static str,
    to: &'static str,
    guard: Option<MachineGuard>,
) -> MachineTransition {
    MachineTransition {
        id,
        from,
        to,
        guard,
        except: &[],
    }
}
// Declaration order is priority: cancel beats readiness, readiness beats the deadline.
static EDGES: [MachineTransition; 5] = [
    MachineTransition {
        id: "start",
        from: "IDLE",
        to: "SPINNING",
        guard: Some(requested),
        except: &[],
    },
    MachineTransition {
        id: "cancel",
        from: "SPINNING",
        to: "IDLE",
        guard: Some(cancel),
        except: &[],
    },
    MachineTransition {
        id: "ready",
        from: "SPINNING",
        to: "FEEDING",
        guard: Some(ready),
        except: &[],
    },
    MachineTransition {
        id: "timeout",
        from: "SPINNING",
        to: "FAULT",
        guard: Some(deadline),
        except: &[],
    },
    MachineTransition {
        id: "clear",
        from: "FAULT",
        to: "IDLE",
        guard: Some(not_cancel),
        except: &[],
    },
];
static PARTS: [&str; 2] = ["{\"id\":\"Shooter\",", "\"states\":[]}"];
static MACHINE: MachineView<'static> = MachineView {
    id: "Shooter",
    initial: "IDLE",
    states: &STATES,
    transitions: &EDGES,
    manifest: ManifestView { parts: &PARTS },
    priority_select: false,
    inputs: &[],
};

#[derive(Default)]
struct Inputs {
    values: RefCell<HashMap<String, SignalValue<'static>>>,
}
impl Inputs {
    fn put(&self, key: &str, value: impl Into<SignalValue<'static>>) {
        self.values
            .borrow_mut()
            .insert(key.to_string(), value.into());
    }
    fn erase(&self, key: &str) {
        self.values.borrow_mut().remove(key);
    }
    fn set(&self, values: &[(&str, SignalValue<'static>)]) {
        let mut map = self.values.borrow_mut();
        map.clear();
        for (k, v) in values {
            map.insert(k.to_string(), *v);
        }
    }
}
impl SignalSource for Inputs {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        self.values.borrow().get(key).copied().unwrap_or_default()
    }
}

#[derive(Default)]
struct Recorder {
    described: String,
    guards: Vec<String>,
    log: Vec<String>,
}
impl StateObserver for Recorder {
    fn describe(&mut self, json: &str) {
        self.described = json.to_string();
    }
    fn register_guard(&mut self, transition: String, input: String) {
        self.guards.push(transition + "|" + &input);
    }
    fn enter(&mut self, m: &str, s: &str, t: f64) {
        self.log.push(format!("enter {m} {s} {}", t as i32));
    }
    fn guard(&mut self, _: &str, e: &str, i: &str, b: bool, _: f64) {
        self.log
            .push(format!("guard {e} {i}{}", if b { " 1" } else { " 0" }));
    }
    fn transition(&mut self, m: &str, e: &str, f: &str, s: &str, _: f64) {
        self.log.push(format!("transition {m} {e} {f} {s}"));
    }
    fn goal_progress(&mut self, _: &str, _: f64, _: f64, _: bool, _: f64) {}
}

#[derive(Default)]
struct Counter {
    enters: i32,
    guards: i32,
    transitions: i32,
}
impl StateObserver for Counter {
    fn enter(&mut self, _: &str, _: &str, _: f64) {
        self.enters += 1;
    }
    fn guard(&mut self, _: &str, _: &str, _: &str, _: bool, _: f64) {
        self.guards += 1;
    }
    fn transition(&mut self, _: &str, _: &str, _: &str, _: &str, _: f64) {
        self.transitions += 1;
    }
    fn goal_progress(&mut self, _: &str, _: f64, _: f64, _: bool, _: f64) {}
}

// A hand-written typed machine definition (the exporter generates the same shape).
mod def {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum State {
        Idle,
        Running,
    }
    pub struct Inputs {
        pub go: bool,
        pub stop: bool,
        pub speed: f64,
        pub mode: String,
    }
    impl Default for Inputs {
        fn default() -> Self {
            Inputs {
                go: false,
                stop: false,
                speed: 0.0,
                mode: "auto".to_string(),
            }
        }
    }
    static STATES: [MachineState; 2] =
        [MachineState { id: "IDLE" }, MachineState { id: "RUNNING" }];
    static EDGES: [MachineTransition; 2] = [
        MachineTransition {
            id: "start",
            from: "IDLE",
            to: "RUNNING",
            guard: None,
            except: &[],
        },
        MachineTransition {
            id: "halt",
            from: "RUNNING",
            to: "IDLE",
            guard: None,
            except: &[],
        },
    ];
    static INPUTS: [MachineInput; 4] = [
        MachineInput {
            key: "go",
            channel: "",
            input_type: InputType::Boolean,
            event: true,
            initial: SignalValue::Bool(false),
        },
        MachineInput {
            key: "stop",
            channel: "",
            input_type: InputType::Boolean,
            event: false,
            initial: SignalValue::Bool(false),
        },
        MachineInput {
            key: "speed",
            channel: "",
            input_type: InputType::Number,
            event: false,
            initial: SignalValue::Number(0.0),
        },
        MachineInput {
            key: "mode",
            channel: "",
            input_type: InputType::String,
            event: false,
            initial: SignalValue::Str("auto"),
        },
    ];
    static VIEW: MachineView<'static> = MachineView {
        id: "Typed",
        initial: "IDLE",
        states: &STATES,
        transitions: &EDGES,
        manifest: ManifestView { parts: &[] },
        priority_select: false,
        inputs: &INPUTS,
    };
    pub struct Def;
    impl MachineDef for Def {
        type State = State;
        type Inputs = Inputs;
        fn view() -> &'static MachineView<'static> {
            &VIEW
        }
        fn guard(inp: &Inputs, t: usize, state_time: f64) -> bool {
            if t == 0 {
                return all(&[
                    compare_typed_bool(inp.go, CompareOp::Eq, true),
                    compare_typed_str(&inp.mode, CompareOp::Eq, "auto"),
                ])
                .unwrap_or(false);
            }
            any(&[
                compare_typed_bool(inp.stop, CompareOp::Eq, true),
                compare_typed_number(inp.speed, CompareOp::Gt, 5.0),
                compare_typed_number(state_time, CompareOp::Gt, 1.0),
            ])
            .unwrap_or(false)
        }
        fn signal<'i>(inp: &'i Inputs, key: &str) -> SignalValue<'i> {
            match key {
                "go" => SignalValue::Bool(inp.go),
                "stop" => SignalValue::Bool(inp.stop),
                "speed" => SignalValue::Number(inp.speed),
                "mode" => SignalValue::Str(&inp.mode),
                _ => SignalValue::None,
            }
        }
        fn clear_events(inp: &mut Inputs) {
            inp.go = false;
        }
        fn state_from_index(index: usize) -> Option<State> {
            [State::Idle, State::Running].get(index).copied()
        }
        fn state_index(state: State) -> usize {
            state as usize
        }
    }
}

thread_local! {
    static NOW: Cell<f64> = const { Cell::new(10.0) };
}
fn now() -> f64 {
    NOW.with(|n| n.get())
}
fn set_now(t: f64) {
    NOW.with(|n| n.set(t));
}
fn three() -> f64 {
    3.0
}
fn one() -> f64 {
    1.0
}

#[test]
fn shooter_machine() {
    let inputs = Inputs::default();
    let mut machine = StateMachine::from_source(MACHINE, &inputs);
    assert!(
        machine.valid()
            && machine.state() == "IDLE"
            && machine.state_index() == 0
            && machine.state_time() == 0.0
    );
    // Missing inputs fail closed: no transition, including through Not.
    assert!(!machine.tick(0.02) && machine.state() == "IDLE");
    inputs.put("requested", 1.0); // wrong type: still closed
    assert!(!machine.tick(0.02));
    inputs.put("requested", true);
    assert!(
        machine.tick(0.02)
            && machine.state() == "SPINNING"
            && machine.last_transition() == "start"
            && machine.state_time() == 0.0
    );
    // Built-in stateTime: at most one transition per tick, deadline after > 0.5 s.
    for _ in 0..24 {
        assert!(!machine.tick(0.02));
    }
    assert!(
        (machine.state_time() - 0.48).abs() < 1e-9
            && machine.signal("stateTime") == SignalValue::Number(machine.state_time())
    );
    // Non-finite or negative dt never advances time, but guards still run.
    assert!(!machine.tick(f64::NAN) && !machine.tick(-1.0));
    assert!((machine.state_time() - 0.48).abs() < 1e-9);
    // Priority: with cancel, readiness and the deadline (0.53 s) all true, cancel wins.
    inputs.put("cancel", true);
    inputs.put("speed", 95.0);
    assert!(
        machine.tick(0.05) && machine.state() == "IDLE" && machine.last_transition() == "cancel"
    );
    assert!(machine.tick(0.02) && machine.state() == "SPINNING"); // requested is still true
    inputs.erase("cancel");
    assert!(
        machine.tick(0.02) && machine.state() == "FEEDING" && machine.last_transition() == "ready"
    );
    // Deadline path, then NOT(missing) stays closed until cancel is known false.
    machine.reset();
    assert!(machine.state() == "IDLE" && machine.last_transition().is_empty());
    inputs.put("speed", 10.0);
    machine.tick(0.02);
    for _ in 0..26 {
        machine.tick(0.02);
    }
    assert!(machine.state() == "FAULT" && machine.last_transition() == "timeout");
    for _ in 0..5 {
        assert!(!machine.tick(0.02));
    }
    inputs.put("cancel", false);
    assert!(machine.tick(0.02) && machine.state() == "IDLE");

    // Callback signals; the built-in stateTime takes precedence over the callback.
    let requested_cell = Cell::new(false);
    let mut callback = StateMachine::from_callback(MACHINE, |key: &str| match key {
        "requested" => SignalValue::Bool(requested_cell.get()),
        "stateTime" => SignalValue::Number(1000.0),
        _ => SignalValue::None,
    });
    assert!(!callback.tick(0.02));
    requested_cell.set(true);
    assert!(callback.tick(0.02) && callback.state() == "SPINNING");
    for _ in 0..10 {
        callback.tick(0.02);
    }
    assert!(callback.state() == "SPINNING");

    // Observation: describe, register every guard, report enter/guard/transition.
    let recorder = Rc::new(RefCell::new(Recorder::default()));
    let mut observed = StateMachine::from_source(MACHINE, &inputs);
    inputs.set(&[("requested", SignalValue::Bool(true))]);
    observed.attach(Box::new(recorder.clone()), Some(three), InputLogging::Off);
    {
        let r = recorder.borrow();
        assert!(r.described == "{\"id\":\"Shooter\",\"states\":[]}");
        assert!(
            r.guards.len() == 5
                && r.guards[0] == "start|condition"
                && r.guards[4] == "clear|condition"
        );
        assert!(r.log.len() == 1 && r.log[0] == "enter Shooter IDLE 3");
    }
    observed.tick(0.02);
    {
        let r = recorder.borrow();
        assert!(r.log.len() == 4 && r.log[1] == "guard start condition 1");
        assert!(
            r.log[2] == "transition Shooter start IDLE SPINNING"
                && r.log[3] == "enter Shooter SPINNING 3"
        );
    }
    observed.tick(0.02); // cancel/ready/timeout evaluated in order, all false
    {
        let r = recorder.borrow();
        assert!(
            r.log.len() == 7
                && r.log[4] == "guard cancel condition 0"
                && r.log[6] == "guard timeout condition 0"
        );
    }
    observed.detach();
    observed.tick(0.02);
    assert!(recorder.borrow().log.len() == 7);

    // A missing initial state or transition endpoint makes the graph invalid.
    let dangling = [edge("bad", "IDLE", "NOWHERE", Some(requested))];
    let mut broken = StateMachine::from_source(
        MachineView {
            id: "Broken",
            initial: "IDLE",
            states: &STATES,
            transitions: &dangling,
            ..Default::default()
        },
        &inputs,
    );
    assert!(!broken.valid() && broken.state().is_empty() && !broken.tick(0.02) && !broken.reset());
    let no_initial = StateMachine::from_source(
        MachineView {
            id: "Broken",
            initial: "MISSING",
            states: &STATES,
            transitions: &EDGES,
            ..Default::default()
        },
        &inputs,
    );
    assert!(!no_initial.valid() && no_initial.state_index() == -1);
}

#[derive(Default)]
struct RunnerHooks;
impl SignalSource for RunnerHooks {}
impl RobotHooks for RunnerHooks {
    fn tick_action(&mut self, _: &str) -> ActionStatus {
        ActionStatus::Succeeded
    }
}
fn always(_: &dyn RobotHooks) -> bool {
    true
}

#[test]
fn observers_with_many_ticks() {
    // C++: "No allocation per tick, with or without an observer" (allocation counts dropped).
    let counter = Rc::new(RefCell::new(Counter::default()));
    let want = Cell::new(false);
    let mut quiet = StateMachine::from_callback(MACHINE, |key: &str| match key {
        "requested" => SignalValue::Bool(want.get()),
        "cancel" => SignalValue::Bool(!want.get()),
        _ => SignalValue::Number(50.0),
    });
    quiet.attach(Box::new(counter.clone()), None, InputLogging::Off);
    for i in 0..2000 {
        want.set((i / 40) % 2 == 0);
        quiet.tick(0.02);
    }
    {
        let c = counter.borrow();
        assert!(c.transitions > 10 && c.guards > 2000 && c.enters > 10);
    }

    let mut hooks = RunnerHooks;
    static DURING: [&str; 1] = ["hold"];
    let nodes = [
        AutoNode {
            id: "go",
            kind: NodeKind::Pose,
            goal: Goal::at(Pose {
                x: 3.0,
                y: 1.0,
                heading: 0.5,
            }),
            timeout: 10.0,
            during: &DURING,
            ..AutoNode::DEFAULT
        },
        AutoNode {
            id: "act",
            kind: NodeKind::Action,
            timeout: 10.0,
            action: "act",
            during: &DURING,
            ..AutoNode::DEFAULT
        },
        AutoNode {
            id: "done",
            kind: NodeKind::Finish,
            timeout: 1.0,
            ..AutoNode::DEFAULT
        },
    ];
    let edges = [
        AutoTransition {
            id: "t1",
            from: "go",
            to: "act",
            guard: Some(always),
            interrupt: false,
        },
        AutoTransition {
            id: "t2",
            from: "act",
            to: "done",
            guard: Some(always),
            interrupt: false,
        },
    ];
    let routine = RoutineView {
        id: "r",
        initial: "go",
        nodes: Cow::Borrowed(&nodes),
        transitions: &edges,
        signals: &[],
    };
    let mut runner: AutoRunner<RunnerHooks> =
        AutoRunner::with_hooks(routine, RunnerOptions::default());
    runner.attach_autonomous(Box::new(counter.clone()), ManifestView::default(), None);
    for _ in 0..3 {
        let mut pose = Pose::default();
        let mut v = Velocity::default();
        runner.start(&mut hooks, Velocity::default());
        let mut i = 0;
        while i < 1500 && runner.status() == RunStatus::Running {
            v = runner.tick(&mut hooks, pose, v, if i % 50 == 0 { 0.3 } else { 0.02 });
            pose.x += v.vx * 0.02;
            pose.y += v.vy * 0.02;
            pose.heading = wrap(pose.heading + v.omega * 0.02);
            i += 1;
        }
        assert!(runner.status() == RunStatus::Completed && runner.overruns() > 0);
    }
}

fn home(h: &dyn SignalSource) -> bool {
    is_true(h, "home")
}
fn shoot(h: &dyn SignalSource) -> bool {
    is_true(h, "shoot")
}
fn intake(h: &dyn SignalSource) -> bool {
    is_true(h, "intake")
}
fn idle(h: &dyn SignalSource) -> bool {
    is_true(h, "idle")
}
fn otherwise(_: &dyn SignalSource) -> bool {
    true
}

#[test]
fn any_state_transitions() {
    // "*" transitions: checked at their position in every state but the target and `except`,
    // so a priority supervisor needs one transition per target. Observers see the real source.
    static STATES: [MachineState; 4] = [
        MachineState { id: "IDLE" },
        MachineState { id: "SHOOT" },
        MachineState { id: "INTAKE" },
        MachineState { id: "HOME" },
    ];
    static NOT_HOME: [&str; 1] = ["HOME"];
    static EDGES: [MachineTransition; 4] = [
        MachineTransition {
            id: "toHome",
            from: "*",
            to: "HOME",
            guard: Some(home),
            except: &[],
        },
        MachineTransition {
            id: "toShoot",
            from: "*",
            to: "SHOOT",
            guard: Some(shoot),
            except: &NOT_HOME,
        },
        MachineTransition {
            id: "intake",
            from: "IDLE",
            to: "INTAKE",
            guard: Some(intake),
            except: &[],
        },
        MachineTransition {
            id: "toIdle",
            from: "*",
            to: "IDLE",
            guard: Some(idle),
            except: &[],
        },
    ];
    let inp = Inputs::default();
    let view = |transitions: &'static [MachineTransition]| MachineView {
        id: "Super",
        initial: "IDLE",
        states: &STATES,
        transitions,
        ..Default::default()
    };
    let mut m = StateMachine::from_source(view(&EDGES), &inp);
    let rec = Rc::new(RefCell::new(Recorder::default()));
    m.attach(Box::new(rec.clone()), None, InputLogging::Off);
    inp.put("idle", true);
    assert!(m.valid() && !m.tick(0.02) && m.state() == "IDLE"); // toIdle never leaves IDLE itself
    inp.put("idle", false);
    inp.put("shoot", true);
    inp.put("intake", true);
    assert!(m.tick(0.02) && m.state() == "SHOOT" && m.last_transition() == "toShoot"); // priority over "intake"
    {
        let r = rec.borrow();
        assert!(
            r.log.last().unwrap() == "enter Super SHOOT 0"
                && r.log[r.log.len() - 2] == "transition Super toShoot IDLE SHOOT"
        );
    }
    assert!(!m.tick(0.02) && m.state() == "SHOOT"); // toShoot does not leave SHOOT itself
    inp.put("home", true);
    assert!(m.tick(0.02) && m.state() == "HOME");
    inp.put("home", false);
    inp.put("idle", true);
    assert!(m.tick(0.02) && m.state() == "IDLE"); // except HOME: toShoot is skipped, toIdle wins
    {
        let r = rec.borrow();
        assert!(r.log[r.log.len() - 2] == "transition Super toIdle HOME IDLE");
    }
    static BOGUS: [&str; 1] = ["NOPE"];
    static BAD_EXCEPT: [MachineTransition; 1] = [MachineTransition {
        id: "x",
        from: "*",
        to: "IDLE",
        guard: None,
        except: &BOGUS,
    }];
    static EXCEPT_ON_PLAIN: [MachineTransition; 1] = [MachineTransition {
        id: "x",
        from: "SHOOT",
        to: "IDLE",
        guard: None,
        except: &NOT_HOME,
    }];
    assert!(!StateMachine::from_source(
        MachineView {
            id: "B",
            ..view(&BAD_EXCEPT)
        },
        &inp
    )
    .valid());
    assert!(!StateMachine::from_source(
        MachineView {
            id: "B",
            ..view(&EXCEPT_ON_PLAIN)
        },
        &inp
    )
    .valid());
}

#[test]
fn priority_select() {
    // Priority select: the first true row decides; holding a higher row keeps its state (no
    // re-entry: stateTime keeps counting), and "always" is the otherwise row.
    static STATES: [MachineState; 3] = [
        MachineState { id: "IDLE" },
        MachineState { id: "SHOOT" },
        MachineState { id: "HOME" },
    ];
    static ROWS: [MachineTransition; 3] = [
        MachineTransition {
            id: "home",
            from: "*",
            to: "HOME",
            guard: Some(home),
            except: &[],
        },
        MachineTransition {
            id: "shoot",
            from: "*",
            to: "SHOOT",
            guard: Some(shoot),
            except: &[],
        },
        MachineTransition {
            id: "otherwise",
            from: "*",
            to: "IDLE",
            guard: Some(otherwise),
            except: &[],
        },
    ];
    let plain_view = MachineView {
        id: "Super",
        initial: "IDLE",
        states: &STATES,
        transitions: &ROWS,
        ..Default::default()
    };
    let inp = Inputs::default();
    let mut m = StateMachine::from_source(
        MachineView {
            priority_select: true,
            ..plain_view
        },
        &inp,
    );
    let rec = Rc::new(RefCell::new(Recorder::default()));
    m.attach(Box::new(rec.clone()), None, InputLogging::Off);
    assert!(m.valid() && !m.tick(0.02) && m.state() == "IDLE"); // otherwise keeps IDLE, no re-entry
    inp.put("home", true);
    inp.put("shoot", true);
    assert!(m.tick(0.02) && m.state() == "HOME");
    for _ in 0..10 {
        assert!(!m.tick(0.02) && m.state() == "HOME"); // shoot never fires
    }
    assert!(m.state_time() > 0.19 && rec.borrow().log.last().unwrap().starts_with("guard home")); // stayed, not re-entered
    inp.put("home", false);
    assert!(m.tick(0.02) && m.state() == "SHOOT");
    inp.put("shoot", false);
    assert!(m.tick(0.02) && m.state() == "IDLE" && m.last_transition() == "otherwise");
    // Without priority select the same rows skip their own target, so HOME would fall through.
    let mut plain = StateMachine::from_source(plain_view, &inp);
    inp.put("home", true);
    inp.put("shoot", true);
    assert!(
        plain.tick(0.02) && plain.state() == "HOME" && plain.tick(0.02) && plain.state() == "SHOOT"
    );
}

fn shoot_held(h: &dyn SignalSource) -> bool {
    is_true(h, "shootHeld")
}
fn released(h: &dyn SignalSource) -> bool {
    compare(
        h.signal("shootHeld"),
        CompareOp::Eq,
        SignalValue::Bool(false),
    )
    .unwrap_or(false)
}
fn zone(h: &dyn SignalSource) -> bool {
    is_true(h, "inZone")
}
fn pressed(h: &dyn SignalSource) -> bool {
    is_true(h, "pressed")
}
fn slow(h: &dyn SignalSource) -> bool {
    compare(
        h.signal("stateTime"),
        CompareOp::Gt,
        SignalValue::Number(0.5),
    )
    .unwrap_or(false)
}

static S_STATES: [MachineState; 4] = [
    MachineState { id: "OFF" },
    MachineState { id: "REV" },
    MachineState { id: "SHOOTING" },
    MachineState { id: "INTAKING" },
];
static S_EDGES: [MachineTransition; 6] = [
    MachineTransition {
        id: "shoot",
        from: "OFF",
        to: "SHOOTING",
        guard: Some(shoot_held),
        except: &[],
    },
    MachineTransition {
        id: "released",
        from: "SHOOTING",
        to: "OFF",
        guard: Some(released),
        except: &[],
    },
    MachineTransition {
        id: "zone",
        from: "OFF",
        to: "REV",
        guard: Some(zone),
        except: &[],
    },
    MachineTransition {
        id: "intakeOn",
        from: "OFF",
        to: "INTAKING",
        guard: Some(pressed),
        except: &[],
    },
    MachineTransition {
        id: "intakeOff",
        from: "INTAKING",
        to: "OFF",
        guard: Some(pressed),
        except: &[],
    },
    MachineTransition {
        id: "slow",
        from: "REV",
        to: "OFF",
        guard: Some(slow),
        except: &[],
    },
];
static DECLARED: [MachineInput; 4] = [
    MachineInput {
        key: "shootHeld",
        channel: "",
        input_type: InputType::Boolean,
        event: false,
        initial: SignalValue::Bool(false),
    },
    MachineInput {
        key: "inZone",
        channel: "/RealOutputs/Zone",
        input_type: InputType::Boolean,
        event: false,
        initial: SignalValue::Bool(false),
    },
    MachineInput {
        key: "pressed",
        channel: "",
        input_type: InputType::Boolean,
        event: true,
        initial: SignalValue::Bool(false),
    },
    MachineInput {
        key: "stateTime",
        channel: "",
        input_type: InputType::Number,
        event: false,
        initial: SignalValue::Number(0.0),
    },
];
static S_VIEW: MachineView<'static> = MachineView {
    id: "Shooter",
    initial: "OFF",
    states: &S_STATES,
    transitions: &S_EDGES,
    manifest: ManifestView { parts: &[] },
    priority_select: false,
    inputs: &DECLARED,
};

#[derive(Default)]
struct InputRecorder {
    registered: Vec<String>,
    values: Vec<String>,
}
impl StateObserver for InputRecorder {
    fn enter(&mut self, _: &str, _: &str, _: f64) {}
    fn guard(&mut self, _: &str, _: &str, _: &str, _: bool, _: f64) {}
    fn transition(&mut self, _: &str, _: &str, _: &str, _: &str, _: f64) {}
    fn goal_progress(&mut self, _: &str, _: f64, _: f64, _: bool, _: f64) {}
    fn register_input(&mut self, machine: &str, input: &MachineInput) {
        self.registered.push(format!(
            "{machine} {} {}{}",
            input.key,
            input.channel,
            if input.event { " event" } else { "" }
        ));
    }
    fn input(&mut self, _: &str, key: &str, value: &SignalValue, t: f64) {
        let text = match value {
            SignalValue::Bool(b) => (if *b { "1" } else { "0" }).to_string(),
            // std::to_string(double).substr(0, 4)
            SignalValue::Number(n) => format!("{n:.6}")[..4].to_string(),
            _ => "?".to_string(),
        };
        self.values.push(format!("{key}={text}@{}", t as i32));
    }
}

#[derive(Default)]
struct Quiet {
    inputs: i32,
}
impl StateObserver for Quiet {
    fn enter(&mut self, _: &str, _: &str, _: f64) {}
    fn guard(&mut self, _: &str, _: &str, _: &str, _: bool, _: f64) {}
    fn transition(&mut self, _: &str, _: &str, _: &str, _: &str, _: f64) {}
    fn goal_progress(&mut self, _: &str, _: f64, _: f64, _: bool, _: f64) {}
    fn input(&mut self, _: &str, _: &str, _: &SignalValue, _: f64) {
        self.inputs += 1;
    }
}

#[test]
fn settle_events_clock_and_input_logging() {
    use SignalValue::Bool;
    // Settle and one-shot events (string API): A released inside the zone goes SHOOTING -> OFF ->
    // REV in one loop; an X press toggles INTAKING once, not on and off again.
    let inp = Inputs::default();
    inp.set(&[
        ("shootHeld", Bool(true)),
        ("inZone", Bool(true)),
        ("pressed", Bool(false)),
    ]);
    let mut m = StateMachine::from_source(S_VIEW, &inp);
    assert!(m.settle(0.02) == 1 && m.state() == "SHOOTING" && m.settled());
    inp.put("shootHeld", false);
    assert!(m.settle(0.02) == 2 && m.state() == "REV" && m.settled() && m.state_time() == 0.0);
    // Time advances on the first step only.
    assert!(m.settle(0.3) == 0 && (m.state_time() - 0.3).abs() < 1e-12);
    inp.put("inZone", false);
    assert!(m.settle(0.3) == 1 && m.state() == "OFF" && m.state_time() == 0.0); // slow: 0.6 s > 0.5
                                                                                // The event is hidden after the first step: OFF -> INTAKING, but not back to OFF.
    inp.set(&[
        ("shootHeld", Bool(false)),
        ("inZone", Bool(false)),
        ("pressed", Bool(true)),
    ]);
    assert!(m.settle(0.02) == 1 && m.state() == "INTAKING" && m.settled());
    // Robot code owns string-API values: still pressed next loop, so it toggles off once.
    assert!(m.settle(0.02) == 1 && m.state() == "OFF");
    // A cycle stops at maxSteps and reports it.
    assert!(m.settle_steps(0.02, 1) == 1 && m.state() == "INTAKING" && !m.settled());
    // Tick is one step and sees the event every time.
    assert!(m.tick(0.02) && m.state() == "OFF" && m.tick(0.02) && m.state() == "INTAKING");

    // Clocked ticks: dt from the clock since set_clock / reset / the previous clocked call.
    set_now(10.0);
    inp.set(&[
        ("shootHeld", Bool(false)),
        ("inZone", Bool(true)),
        ("pressed", Bool(false)),
    ]);
    let mut clocked = StateMachine::from_source(S_VIEW, &inp);
    clocked.set_clock(Some(now));
    set_now(10.25);
    assert!(clocked.settle_clocked() == 1 && clocked.state() == "REV");
    set_now(10.5);
    assert!(!clocked.tick_clocked() && (clocked.state_time() - 0.25).abs() < 1e-12);
    set_now(10.8);
    assert!(clocked.tick_clocked() && clocked.state() == "OFF"); // 0.55 s in REV
    let mut unclocked = StateMachine::from_source(S_VIEW, &inp);
    assert!(
        unclocked.tick_clocked()
            && unclocked.state() == "REV"
            && !unclocked.tick_clocked()
            && unclocked.state_time() == 0.0
    );

    // Input logging: off by default; with InputLogging::On every declared input is registered
    // once and reported on the first step of each loop (not on settle's later steps).
    let quiet_log = Rc::new(RefCell::new(InputRecorder::default()));
    let input_log = Rc::new(RefCell::new(InputRecorder::default()));
    inp.set(&[
        ("shootHeld", Bool(true)),
        ("inZone", Bool(true)),
        ("pressed", Bool(true)),
    ]);
    let mut silent = StateMachine::from_source(S_VIEW, &inp);
    silent.attach(Box::new(quiet_log.clone()), None, InputLogging::Off);
    silent.settle(0.02);
    assert!(quiet_log.borrow().registered.is_empty() && quiet_log.borrow().values.is_empty());
    let mut logged = StateMachine::from_source(S_VIEW, &inp);
    set_now(7.0);
    logged.attach(Box::new(input_log.clone()), Some(now), InputLogging::On);
    {
        let l = input_log.borrow();
        assert!(
            l.registered.len() == 4
                && l.registered[1] == "Shooter inZone /RealOutputs/Zone"
                && l.registered[2] == "Shooter pressed  event"
        );
    }
    set_now(8.0);
    logged.settle_clocked();
    {
        let l = input_log.borrow();
        assert!(
            l.values.len() == 4
                && l.values[0] == "shootHeld=1@8"
                && l.values[2] == "pressed=1@8"
                && l.values[3] == "stateTime=1.00@8"
        );
    }
    inp.put("shootHeld", false);
    logged.settle(0.02); // SHOOTING -> OFF -> REV: still one report per input
    {
        let l = input_log.borrow();
        assert!(l.values.len() == 8 && logged.state() == "REV" && l.values[4] == "shootHeld=0@8");
    }

    // C++: no allocation per settle with input logging on (allocation counts dropped).
    let sink = Rc::new(RefCell::new(Quiet::default()));
    let held = Cell::new(false);
    let mut fast = StateMachine::from_callback(S_VIEW, |key: &str| match key {
        "shootHeld" => Bool(held.get()),
        "inZone" => Bool(true),
        _ => Bool(false),
    });
    fast.attach(Box::new(sink.clone()), None, InputLogging::On);
    for i in 0..1000 {
        held.set((i / 10) % 2 == 0);
        fast.settle(0.02);
    }
    assert!(sink.borrow().inputs == 4000);
}

#[test]
fn typed_machine() {
    // TypedMachine over the hand-written Def above.
    use def::State as S;
    let mut m: TypedMachine<def::Def> = TypedMachine::new();
    assert!(m.valid() && m.is(S::Idle) && m.current() == S::Idle && m.state_name() == "IDLE");
    m.inputs_mut().go = true;
    assert!(m.tick(0.02) && m.is(S::Running) && !m.inputs().go); // the event was used and reset
    assert!(
        m.untyped().signal("go") == SignalValue::Bool(false)
            && m.untyped().signal("mode") == SignalValue::Str("auto")
    );
    m.inputs_mut().speed = f64::NAN; // non-finite fails closed
    assert!(m.settle(0.5) == 0 && m.is(S::Running));
    m.inputs_mut().speed = 6.0;
    assert!(m.settle(0.02) == 1 && m.is(S::Idle));
    m.inputs_mut().speed = 0.0;
    m.inputs_mut().mode = "manual".to_string();
    m.inputs_mut().go = true;
    assert!(m.settle(0.02) == 0 && m.is(S::Idle) && !m.inputs().go); // the press is gone even when unused
    assert!(TypedMachine::<def::Def>::name(S::Running) == "RUNNING");
    m.inputs_mut().mode = "auto".to_string();
    m.inputs_mut().go = true;
    m.settle(0.02);
    assert!(m.settle(1.1) == 1 && m.is(S::Idle) && m.last_transition() == "halt"); // stateTime is built in
    let rec = Rc::new(RefCell::new(Recorder::default()));
    m.attach(Box::new(rec.clone()), Some(one), InputLogging::Off);
    m.reset();
    assert!(m.is(S::Idle) && rec.borrow().log.last().unwrap() == "enter Typed IDLE 1");
}

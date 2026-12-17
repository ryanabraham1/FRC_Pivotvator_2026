//! Port of Mayhem's lib-cpp/tests/runner_test.cpp. C++ guards that downcast the hooks
//! (`static_cast<const LifecycleHooks&>(h).allow`) read the same value as a hooks signal here,
//! since a Rust guard is a plain `fn(&dyn RobotHooks)`. Bound callbacks count through `Cell`s.

mod common;

use mayhem::*;
use std::borrow::Cow;
use std::cell::{Cell, RefCell};
use std::f64::consts::PI;
use std::rc::Rc;

fn always(_: &dyn RobotHooks) -> bool {
    true
}
fn signal_true(h: &dyn RobotHooks, key: &str) -> bool {
    compare(h.signal(key), CompareOp::Eq, SignalValue::Bool(true)).unwrap_or(false)
}
fn goal(x: f64, y: f64, heading: f64) -> Goal {
    Goal::at(Pose { x, y, heading })
}
fn pose_node(id: &'static str, goal: Goal, timeout: f64) -> AutoNode {
    AutoNode {
        id,
        kind: NodeKind::Pose,
        goal,
        timeout,
        ..AutoNode::DEFAULT
    }
}
fn finish(id: &'static str) -> AutoNode {
    AutoNode {
        id,
        kind: NodeKind::Finish,
        timeout: 1.0,
        ..AutoNode::DEFAULT
    }
}
fn edge(
    id: &'static str,
    from: &'static str,
    to: &'static str,
    guard: AutoGuard,
) -> AutoTransition {
    AutoTransition {
        id,
        from,
        to,
        guard: Some(guard),
        interrupt: false,
    }
}
fn view<'a>(
    id: &'static str,
    initial: &'static str,
    nodes: &'a [AutoNode],
    edges: &'a [AutoTransition],
) -> RoutineView<'a> {
    RoutineView {
        id,
        initial,
        nodes: Cow::Borrowed(nodes),
        transitions: edges,
        signals: &[],
    }
}
fn integrate(pose: &mut Pose, v: Velocity) {
    pose.x += v.vx * 0.02;
    pose.y += v.vy * 0.02;
    pose.heading = wrap(pose.heading + v.omega * 0.02);
}
fn speed(v: Velocity) -> f64 {
    v.vx.hypot(v.vy)
}

struct Hooks {
    has_piece: bool,
    starts: i32,
    ends: i32,
}
impl SignalSource for Hooks {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        if key == "pieceDetected" {
            return SignalValue::Bool(self.has_piece);
        }
        if key == "shooterReady" || key == "shotComplete" {
            return SignalValue::Bool(true);
        }
        SignalValue::None
    }
}
impl RobotHooks for Hooks {
    fn begin_action(&mut self, _: &str) {
        self.starts += 1;
    }
    fn tick_action(&mut self, action: &str) -> ActionStatus {
        if action == "intake.acquire" && !self.has_piece {
            ActionStatus::Running
        } else {
            ActionStatus::Succeeded
        }
    }
    fn end_action(&mut self, _: &str, _: bool) {
        self.ends += 1;
    }
}

#[derive(Default)]
struct LifecycleHooks {
    main_ticks: i32,
    during_ticks: i32,
    ends: i32,
    allow: bool,
}
impl SignalSource for LifecycleHooks {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        if key == "allow" {
            SignalValue::Bool(self.allow)
        } else {
            SignalValue::None
        }
    }
}
impl RobotHooks for LifecycleHooks {
    fn tick_action(&mut self, id: &str) -> ActionStatus {
        if id == "main" {
            self.main_ticks += 1;
        } else {
            self.during_ticks += 1;
        }
        ActionStatus::Succeeded
    }
    fn end_action(&mut self, _: &str, _: bool) {
        self.ends += 1;
    }
}
fn allowed(h: &dyn RobotHooks) -> bool {
    signal_true(h, "allow")
}

#[test]
fn competition_routine_and_lifecycle() {
    let mut hooks = Hooks {
        has_piece: true,
        starts: 0,
        ends: 0,
    };
    let mut runner = AutoRunner::with_hooks(common::routine_0::ROUTINE, RunnerOptions::default());
    assert!(runner.start(&mut hooks, Velocity::default()));
    let mut pose = common::START_POSE;
    let mut velocity = Velocity::default();
    let mut i = 0;
    while i < 1500 && runner.status() == RunStatus::Running {
        velocity = runner.tick(&mut hooks, pose, velocity, 0.02);
        integrate(&mut pose, velocity);
        i += 1;
    }
    assert_eq!(runner.status(), RunStatus::Completed);
    assert!(hooks.starts == 2 && hooks.ends == 2);
    runner.start(&mut hooks, Velocity::default());
    let mut i = 0;
    while i < 500 && runner.status() == RunStatus::Running {
        runner.tick(
            &mut hooks,
            Pose {
                x: 1.4,
                y: 4.0,
                heading: 0.0,
            },
            Velocity::default(),
            0.02,
        );
        i += 1;
    }
    assert_eq!(runner.status(), RunStatus::Failed);
    assert_eq!(runner.active_state(), "pickup");
    // Unknown inputs fail closed even through NOT.
    assert!(!not(compare(
        SignalValue::None,
        CompareOp::Eq,
        SignalValue::Bool(true)
    ))
    .unwrap_or(false));
    assert!(!not(compare(
        SignalValue::Number(f64::NAN),
        CompareOp::Gt,
        SignalValue::Number(1.0)
    ))
    .unwrap_or(false));
    let red = flip_pose(
        Pose {
            x: 1.0,
            y: 2.0,
            heading: 0.0,
        },
        16.0,
        8.0,
    );
    assert!(red.x == 15.0 && red.y == 6.0);

    // A successful callback must not run again while a transition waits on input.
    let mut lifecycle = LifecycleHooks::default();
    static DURING: [&str; 1] = ["hold"];
    let nodes = [
        AutoNode {
            id: "action",
            kind: NodeKind::Action,
            timeout: 1.0,
            action: "main",
            during: &DURING,
            ..AutoNode::DEFAULT
        },
        finish("done"),
    ];
    let edges = [edge("exit", "action", "done", allowed)];
    let mut latched = AutoRunner::with_hooks(
        view("test", "action", &nodes, &edges),
        RunnerOptions::default(),
    );
    assert!(latched.start(&mut lifecycle, Velocity::default()));
    for _ in 0..5 {
        latched.tick(&mut lifecycle, Pose::default(), Velocity::default(), 0.02);
    }
    assert!(lifecycle.main_ticks == 1 && lifecycle.during_ticks == 1);
    assert_eq!(latched.status(), RunStatus::Running);
    lifecycle.allow = true;
    latched.tick(&mut lifecycle, Pose::default(), Velocity::default(), 0.02);
    assert!(latched.status() == RunStatus::Completed && lifecycle.ends == 2);
    latched.start(&mut lifecycle, Velocity::default());
    latched.tick(&mut lifecycle, Pose::default(), Velocity::default(), 0.02);
    assert!(lifecycle.main_ticks == 2 && lifecycle.during_ticks == 2);
}

#[test]
fn loop_overruns_clamp() {
    // Loop overruns clamp instead of failing; the watchdog still counts real time.
    let mut idle = NoHooks;
    let drive = [pose_node("drive", goal(2.0, 0.0, 0.0), 1.0), finish("done")];
    let arrive = [edge("arrive", "drive", "done", always)];
    let v = view("drive-test", "drive", &drive, &arrive);
    let (o, z) = (Pose::default(), Velocity::default());
    let mut clamp = AutoRunner::with_hooks(v.clone(), RunnerOptions::default());
    assert!(clamp.start(&mut idle, z));
    let first = clamp.tick(&mut idle, o, z, 0.5);
    assert!(clamp.status() == RunStatus::Running && clamp.overruns() == 1);
    // Integrated as maxDt = 0.1 s: the 12 m/s^2 rate limit allows at most 1.2 m/s.
    assert!(speed(first) <= 1.2 + 1e-9 && first.vx > 0.0);
    // dt == 0 repeats the last command without advancing anything.
    let same = clamp.tick(&mut idle, o, z, 0.0);
    assert!(
        same.vx == first.vx && clamp.state_time() == 0.5 && clamp.status() == RunStatus::Running
    );
    clamp.tick(&mut idle, o, z, 0.6); // real time 1.1 s >= 1 s watchdog
    assert!(clamp.status() == RunStatus::Failed && clamp.overruns() == 2);
    let strict = RunnerOptions {
        overrun: DtOverrun::Fail,
        ..RunnerOptions::default()
    };
    let mut failing = AutoRunner::with_hooks(v.clone(), strict);
    assert!(failing.start(&mut idle, z));
    failing.tick(&mut idle, o, z, 0.11);
    assert_eq!(failing.status(), RunStatus::Failed);
    let loose = RunnerOptions {
        max_dt: 0.25,
        ..RunnerOptions::default()
    };
    let mut wide = AutoRunner::with_hooks(v.clone(), loose);
    assert!(wide.start(&mut idle, z));
    let big = wide.tick(&mut idle, o, z, 0.2);
    assert!(wide.overruns() == 0 && speed(big) > 1.2 + 1e-9 && speed(big) <= 2.4 + 1e-9);
    for bad in [-0.02, f64::NAN, f64::INFINITY] {
        assert!(clamp.start(&mut idle, z));
        clamp.tick(&mut idle, o, z, bad);
        assert_eq!(clamp.status(), RunStatus::Failed);
    }
    let invalid = RunnerOptions {
        max_dt: 0.0,
        ..RunnerOptions::default()
    };
    let mut broken = AutoRunner::with_hooks(v, invalid);
    assert!(!broken.start(&mut idle, z) && broken.status() == RunStatus::Failed);
}

#[derive(Default)]
struct Recorder {
    described: String,
    guards: Vec<String>,
    log: Vec<String>,
    last_translation: f64,
    last_rotation: f64,
    last_reached: bool,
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
    fn guard(&mut self, m: &str, e: &str, i: &str, b: bool, _: f64) {
        self.log
            .push(format!("guard {m} {e} {i} {}", if b { "1" } else { "0" }));
    }
    fn transition(&mut self, m: &str, e: &str, f: &str, s: &str, _: f64) {
        self.log.push(format!("transition {m} {e} {f} {s}"));
    }
    fn goal_progress(&mut self, _: &str, x: f64, h: f64, b: bool, _: f64) {
        self.last_translation = x;
        self.last_rotation = h;
        self.last_reached = b;
    }
}
fn seven() -> f64 {
    7.0
}

#[test]
fn goal_telemetry_and_observation() {
    // Goal telemetry and built-in observation.
    let recorder = Rc::new(RefCell::new(Recorder {
        last_translation: -1.0,
        last_rotation: -1.0,
        ..Default::default()
    }));
    let mut idle = NoHooks;
    let mut aimed = goal(2.0, 0.0, 0.0);
    aimed.heading_mode = HeadingMode::PointAt;
    aimed.aim_x = 2.0;
    aimed.aim_y = 5.0;
    let drive = [pose_node("drive", aimed, 5.0), finish("done")];
    let arrive = [edge("arrive", "drive", "done", always)];
    let mut runner2 = AutoRunner::with_hooks(
        view("drive-test", "drive", &drive, &arrive),
        RunnerOptions::default(),
    );
    let parts = ["{\"id\":", "\"Autonomous\"}"];
    runner2.attach_autonomous(
        Box::new(recorder.clone()),
        ManifestView { parts: &parts },
        Some(seven),
    );
    {
        let r = recorder.borrow();
        assert!(r.described == "{\"id\":\"Autonomous\"}");
        assert!(r.guards.len() == 1 && r.guards[0] == "drive-test/arrive|condition");
    }
    assert!(
        runner2.start(&mut idle, Velocity::default())
            && recorder.borrow().log.last().unwrap() == "enter Autonomous drive 7"
    );
    assert!(
        runner2.active_goal().unwrap().pose.x == 2.0
            && runner2.active_node().unwrap().id == "drive"
    );
    runner2.tick(&mut idle, Pose::default(), Velocity::default(), 0.02);
    // PointAt from the origin to (2, 5): the follower's own heading target, not goal.pose.heading.
    assert!((runner2.last_result().translation_error - 2.0).abs() < 1e-9);
    assert!((runner2.last_result().rotation_error - 5f64.atan2(2.0)).abs() < 1e-9);
    assert!(
        recorder.borrow().last_translation == runner2.last_result().translation_error
            && !recorder.borrow().last_reached
    );
    let mut at = Pose::default();
    let mut v = Velocity::default();
    let mut i = 0;
    while i < 1000 && runner2.status() == RunStatus::Running {
        v = runner2.tick(&mut idle, at, v, 0.02);
        integrate(&mut at, v);
        i += 1;
    }
    assert!(
        runner2.status() == RunStatus::Completed
            && recorder.borrow().last_reached
            && runner2.active_goal().is_none()
    );
    let r = recorder.borrow();
    let tail = &r.log[r.log.len() - 3..];
    assert_eq!(tail[0], "guard Autonomous drive-test/arrive condition 1");
    assert_eq!(
        tail[1],
        "transition Autonomous drive-test/arrive drive done"
    );
    assert_eq!(tail[2], "enter Autonomous done 7");
}

struct Pickup {
    heading_at_event: f64,
    travel_at_event: f64,
    pose: Pose,
    v: Velocity,
}
impl SignalSource for Pickup {}
impl RobotHooks for Pickup {
    fn path_event(&mut self, _: &str) {
        self.heading_at_event = self.pose.heading;
        self.travel_at_event = self.v.vy.atan2(self.v.vx);
    }
}

/// Returns |heading - travel - offset| at the pickup event and the speed entering "b".
fn pickup_drive(offset: f64, anticipate: bool, cap: f64) -> (f64, f64) {
    let mut a = goal(4.0, 1.0, 0.0);
    a.heading_mode = HeadingMode::Free;
    let mut b = goal(7.0, 1.0, 0.0);
    b.heading_mode = HeadingMode::Motion;
    b.heading_offset = offset;
    b.markers = Cow::Owned(vec![PathMarker {
        kind: MarkerKind::Event,
        t: 0.6,
        heading: 0.0,
        key: "intake",
        profiled: true,
        ..PathMarker::DEFAULT
    }]);
    let c = goal(7.0, 4.0, PI);
    let fast = Constraints {
        anticipate_speed_caps: anticipate,
        ..Constraints::DEFAULT
    };
    let slow = Constraints {
        max_velocity: cap,
        ..fast
    };
    let nodes = [
        AutoNode {
            constraints: fast,
            next: 1,
            intermediate: true,
            ..pose_node("a", a, 15.0)
        },
        AutoNode {
            constraints: slow,
            next: 2,
            intermediate: true,
            ..pose_node("b", b, 15.0)
        },
        AutoNode {
            constraints: fast,
            ..pose_node("c", c, 15.0)
        },
        finish("f"),
    ];
    let edges = [
        edge("1", "a", "b", always),
        edge("2", "b", "c", always),
        edge("3", "c", "f", always),
    ];
    let mut hooks = Pickup {
        heading_at_event: f64::NAN,
        travel_at_event: f64::NAN,
        pose: Pose::default(),
        v: Velocity::default(),
    };
    let mut r = AutoRunner::with_hooks(view("p", "a", &nodes, &edges), RunnerOptions::default());
    hooks.pose = Pose {
        x: 1.0,
        y: 1.0,
        heading: std::f64::consts::FRAC_PI_2,
    };
    r.start(&mut hooks, Velocity::default());
    let mut entry = -1.0;
    let mut i = 0;
    while i < 3000 && r.status() == RunStatus::Running {
        let (p, v) = (hooks.pose, hooks.v);
        hooks.v = r.tick(&mut hooks, p, v, 0.02);
        if entry < 0.0 && r.active_state() == "b" {
            entry = speed(hooks.v);
        }
        let v = hooks.v;
        integrate(&mut hooks.pose, v);
        i += 1;
    }
    assert_eq!(r.status(), RunStatus::Completed);
    (
        wrap(hooks.heading_at_event - hooks.travel_at_event - offset).abs(),
        entry,
    )
}

#[test]
fn motion_heading_offset_and_speed_caps() {
    // Motion heading faces travel through a pickup; headingOffset pi drives backward;
    // anticipateSpeedCaps reaches a slower step's handoff at its cap.
    assert!(pickup_drive(0.0, false, 4.5).0 < 10.0 * PI / 180.0);
    assert!(pickup_drive(PI, false, 4.5).0 < 10.0 * PI / 180.0);
    assert!(pickup_drive(0.0, false, 1.0).1 > 2.0);
    assert!(pickup_drive(0.0, true, 1.0).1 <= 1.05);
}

thread_local! {
    static NOW: Cell<f64> = const { Cell::new(0.0) };
}
fn now() -> f64 {
    NOW.with(|n| n.get())
}

#[test]
fn action_binding_without_hooks() {
    // Action binding without RobotHooks: bind/instant/bind_signal, and the startup check.
    let routine = common::routine_0::ROUTINE;
    let acquires = Cell::new(0);
    let fires = Cell::new(0);
    let fire_ticks = Cell::new(0);
    let ends = Cell::new(0);
    let cancelled_end = Cell::new(true);
    let piece = Cell::new(false);
    let mut idle = NoHooks;
    let mut bound: AutoRunner = AutoRunner::new(routine.clone(), RunnerOptions::default());
    assert_eq!(
        bound.unbound_report(),
        "action intake.acquire (node collect)\naction shooter.fire (node shoot)\nsignal pieceDetected\nsignal shooterReady\nsignal shotComplete\n"
    );
    bound
        .bind(
            "intake.acquire",
            instant(|_| acquires.set(acquires.get() + 1)),
        )
        .bind(
            "shooter.fire",
            Action::new(
                |_| fires.set(fires.get() + 1),
                |_| {
                    fire_ticks.set(fire_ticks.get() + 1);
                    if fire_ticks.get() >= 3 {
                        ActionStatus::Succeeded
                    } else {
                        ActionStatus::Running
                    }
                },
                |_, cancelled| {
                    ends.set(ends.get() + 1);
                    cancelled_end.set(cancelled);
                },
            ),
        )
        .bind_signal("pieceDetected", |_| SignalValue::Bool(piece.get()))
        .bind_signal("shooterReady", |_| SignalValue::Bool(true));
    let missing = bound.unbound();
    assert!(
        missing.len() == 1
            && missing[0].kind == "signal"
            && missing[0].id == "shotComplete"
            && missing[0].node.is_empty()
    );
    bound.bind_signal("shotComplete", |_| SignalValue::Bool(fire_ticks.get() >= 3));
    assert!(bound.unbound().is_empty() && bound.unbound_report().is_empty());
    NOW.with(|n| n.set(0.0));
    bound.set_clock(Some(now));
    assert!(bound.start(&mut idle, Velocity::default()));
    let mut pose = common::START_POSE;
    let mut velocity = Velocity::default();
    let mut i = 0;
    while i < 1500 && bound.status() == RunStatus::Running {
        NOW.with(|n| n.set(n.get() + 0.02));
        if bound.active_state() == "collect" && i % 20 == 0 {
            piece.set(true);
        }
        velocity = bound.tick_clocked(&mut idle, pose, velocity); // dt from the clock
        integrate(&mut pose, velocity);
        i += 1;
    }
    assert!(
        bound.status() == RunStatus::Completed
            && acquires.get() == 1
            && fires.get() == 1
            && fire_ticks.get() == 3
            && ends.get() == 1
            && !cancelled_end.get()
    );
    // Without a clock the clocked tick fails instead of stalling.
    let mut unclocked: AutoRunner = AutoRunner::new(routine.clone(), RunnerOptions::default());
    assert!(unclocked.start(&mut idle, Velocity::default()));
    unclocked.tick_clocked(&mut idle, pose, Velocity::default());
    assert_eq!(unclocked.status(), RunStatus::Failed);
    // An unbound action fails its step (and unbound() said so at startup).
    let mut partial: AutoRunner = AutoRunner::new(routine.clone(), RunnerOptions::default());
    partial.bind_signal("pieceDetected", |_| SignalValue::Bool(true));
    assert!(partial.start(&mut idle, Velocity::default()));
    pose = common::START_POSE;
    velocity = Velocity::default();
    let mut i = 0;
    while i < 1500 && partial.status() == RunStatus::Running {
        velocity = partial.tick(&mut idle, pose, velocity, 0.02);
        integrate(&mut pose, velocity);
        i += 1;
    }
    assert!(partial.status() == RunStatus::Failed && partial.active_state() == "collect");
    // Bindings take precedence over RobotHooks; everything else still reaches the hooks.
    let mut fallback = Hooks {
        has_piece: false,
        starts: 0,
        ends: 0,
    };
    let mut mixed = AutoRunner::with_hooks(routine, RunnerOptions::default());
    mixed
        .bind(
            "intake.acquire",
            instant(|_: &mut Hooks| acquires.set(acquires.get() + 1)),
        )
        .bind_signal("pieceDetected", |_| SignalValue::Bool(true));
    assert!(mixed.start(&mut fallback, Velocity::default()));
    pose = common::START_POSE;
    velocity = Velocity::default();
    let mut i = 0;
    while i < 1500 && mixed.status() == RunStatus::Running {
        velocity = mixed.tick(&mut fallback, pose, velocity, 0.02);
        integrate(&mut pose, velocity);
        i += 1;
    }
    // shooter.fire via hooks
    assert!(
        mixed.status() == RunStatus::Completed
            && acquires.get() == 2
            && fallback.starts == 1
            && fallback.ends == 1
    );
}

#[test]
fn on_timeout_succeed() {
    // onTimeout Succeed: a fixed action window ends the step as done; Fail (default) fails.
    let ticks = Cell::new(0);
    let ends = Cell::new(0);
    let mut idle = NoHooks;
    let (o, z) = (Pose::default(), Velocity::default());
    let window = [
        AutoNode {
            id: "aim",
            kind: NodeKind::Custom,
            timeout: 0.5,
            action: "aim",
            on_timeout: TimeoutOutcome::Succeed,
            ..AutoNode::DEFAULT
        },
        finish("done"),
    ];
    let next = [edge("t", "aim", "done", always)];
    let mut timed: AutoRunner =
        AutoRunner::new(view("w", "aim", &window, &next), RunnerOptions::default());
    timed.bind(
        "aim",
        Action {
            begin: None,
            tick: Some(Box::new(|_| {
                ticks.set(ticks.get() + 1);
                ActionStatus::Running
            })),
            end: Some(Box::new(|_, _| ends.set(ends.get() + 1))),
        },
    );
    assert!(timed.start(&mut idle, z));
    let mut i = 0;
    while i < 100 && timed.status() == RunStatus::Running {
        timed.tick(&mut idle, o, z, 0.02);
        i += 1;
    }
    // 25th tick reaches 0.5 s
    assert!(timed.status() == RunStatus::Completed && ticks.get() == 24 && ends.get() == 1);
    let mut strict = window.clone();
    strict[0].on_timeout = TimeoutOutcome::Fail;
    let mut failing: AutoRunner =
        AutoRunner::new(view("w", "aim", &strict, &next), RunnerOptions::default());
    failing.bind(
        "aim",
        Action {
            begin: None,
            tick: Some(Box::new(|_| ActionStatus::Running)),
            end: None,
        },
    );
    assert!(failing.start(&mut idle, z));
    let mut i = 0;
    while i < 100 && failing.status() == RunStatus::Running {
        failing.tick(&mut idle, o, z, 0.02);
        i += 1;
    }
    assert_eq!(failing.status(), RunStatus::Failed);
    // A pose step never succeeds by timing out.
    let mut pose = [pose_node("go", goal(9.0, 0.0, 0.0), 0.5), window[1].clone()];
    pose[0].on_timeout = TimeoutOutcome::Succeed;
    let arrive = [edge("t", "go", "done", always)];
    let mut drive: AutoRunner =
        AutoRunner::new(view("p", "go", &pose, &arrive), RunnerOptions::default());
    assert!(drive.start(&mut idle, z));
    let mut i = 0;
    while i < 100 && drive.status() == RunStatus::Running {
        drive.tick(&mut idle, o, z, 0.02);
        i += 1;
    }
    assert_eq!(drive.status(), RunStatus::Failed);
}

#[test]
fn path_events_reach_bound_actions() {
    // Path events reach bound actions (begin only).
    let mut g = goal(2.0, 0.0, 0.0);
    g.markers = Cow::Owned(vec![PathMarker {
        kind: MarkerKind::Event,
        t: 0.5,
        heading: 0.0,
        key: "intake.on",
        profiled: true,
        ..PathMarker::DEFAULT
    }]);
    let nodes = [pose_node("go", g, 5.0), finish("done")];
    let arrive = [edge("t", "go", "done", always)];
    let on = Cell::new(0);
    let mut idle = NoHooks;
    let mut r: AutoRunner =
        AutoRunner::new(view("e", "go", &nodes, &arrive), RunnerOptions::default());
    assert_eq!(r.unbound_report(), "event intake.on (node go)\n");
    r.bind("intake.on", instant(|_| on.set(on.get() + 1)));
    assert!(r.start(&mut idle, Velocity::default()));
    let mut at = Pose::default();
    let mut v = Velocity::default();
    let mut i = 0;
    while i < 1000 && r.status() == RunStatus::Running {
        v = r.tick(&mut idle, at, v, 0.02);
        at.x += v.vx * 0.02;
        at.y += v.vy * 0.02;
        i += 1;
    }
    assert!(r.status() == RunStatus::Completed && on.get() == 1);
}

struct Arm {
    up: bool,
    guards: i32,
}
impl SignalSource for Arm {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        if key == "superstructure.atGoal" {
            SignalValue::Bool(self.up)
        } else {
            SignalValue::None
        }
    }
}
impl RobotHooks for Arm {
    fn guard_evaluated(&mut self, id: &str, _: bool) {
        if id == "armUp" {
            self.guards += 1;
        }
    }
}
fn arm_up(h: &dyn RobotHooks) -> bool {
    signal_true(h, "superstructure.atGoal")
}

struct GateRun {
    max_x: f64,
    speed_at_handoff: f64,
    wait_speed: f64,
    completed: bool,
    guards_before_arrival: i32,
    state_at_arm_up: String,
}

/// lead: optional always-chained point before the approach. arm_up_at: time the arm is up (<0
/// never).
fn gate_run(lead: bool, arm_up_at: f64) -> GateRun {
    let lead_goal = goal(1.5, 0.0, 0.0);
    let mut approach = goal(3.0, 0.0, 0.0);
    approach.handoff_radius = 0.4;
    let reef = goal(5.0, 0.0, 0.0);
    let nodes = [
        AutoNode {
            next: 1,
            intermediate: true,
            ..pose_node("lead", lead_goal, 15.0)
        },
        AutoNode {
            next: -1,
            intermediate: true,
            ..pose_node("approach", approach, 15.0)
        },
        pose_node("reef", reef, 15.0),
        finish("done"),
    ];
    let edges = [
        edge("go", "lead", "approach", always),
        edge("armUp", "approach", "reef", arm_up),
        edge("score", "reef", "done", always),
    ];
    let mut arm = Arm {
        up: false,
        guards: 0,
    };
    let mut r = AutoRunner::with_hooks(
        view(
            "wait",
            if lead { "lead" } else { "approach" },
            &nodes,
            &edges,
        ),
        RunnerOptions::default(),
    );
    let mut pose = Pose::default();
    let mut v = Velocity::default();
    let mut out = GateRun {
        max_x: -1e9,
        speed_at_handoff: -1.0,
        wait_speed: -1.0,
        completed: false,
        guards_before_arrival: -1,
        state_at_arm_up: String::new(),
    };
    arm.up = arm_up_at == 0.0;
    r.start(&mut arm, Velocity::default());
    let mut i = 0;
    while i < 1500 && r.status() == RunStatus::Running {
        let t = i as f64 * 0.02;
        if arm_up_at > 0.0 && t >= arm_up_at && !arm.up {
            arm.up = true;
            out.state_at_arm_up = r.active_state().to_string();
            out.wait_speed = speed(v);
        }
        let before = r.active_state() != "reef";
        v = r.tick(&mut arm, pose, v, 0.02);
        if before && r.active_state() == "reef" && out.speed_at_handoff < 0.0 {
            out.speed_at_handoff = speed(v);
        }
        if out.guards_before_arrival < 0 && (pose.x - 3.0).hypot(pose.y) <= 0.4 {
            out.guards_before_arrival = arm.guards;
        }
        integrate(&mut pose, v);
        if r.active_state() != "reef" && r.active_state() != "done" {
            out.max_x = out.max_x.max(pose.x);
        }
        i += 1;
    }
    out.completed = r.status() == RunStatus::Completed;
    out
}

#[test]
fn conditional_pass_through() {
    // A pass-through step whose exit is conditional ("go through the approach point if the arm
    // is up, otherwise wait there"): while the guard is false the path ends at the approach and
    // the robot slows to it and waits; once it is true the robot hands off and drives on.
    for lead in [false, true] {
        // Arm never up in time: the robot stops at the approach (no overshoot) and waits there.
        let waiting = gate_run(lead, 6.0);
        assert!(waiting.completed);
        assert!(waiting.max_x <= 3.03);
        assert!(waiting.state_at_arm_up == "approach" && waiting.wait_speed < 0.05);
        // The lookahead probe does not report guards; only the arrival evaluation does.
        assert_eq!(waiting.guards_before_arrival, 0);
        // Arm already up: the robot drives through the approach at speed.
        let through = gate_run(lead, 0.0);
        assert!(through.completed && through.speed_at_handoff > 2.0);
        // Arm comes up while the robot is still slowing for the approach: it hands off and
        // carries on without stopping.
        let late = gate_run(lead, 0.8);
        assert!(late.completed && late.state_at_arm_up == "approach" && late.wait_speed > 0.3);
        assert!(late.speed_at_handoff > 0.3 && late.max_x <= 3.03);
    }
}

struct Arrival {
    overshoot: f64,
    time: f64,
    completed: bool,
}

/// The drivetrain follows the command at no more than `brake` m/s^2 (an anti-tip limit).
fn brake_run(stop_deceleration: f64, live: bool, brake: f64) -> Arrival {
    let c = Constraints {
        stop_deceleration,
        ..Constraints::DEFAULT
    };
    let mut stop = goal(3.0, 0.0, 0.0);
    stop.settle_time = 0.1; // arrived means stopped on the point
    let nodes = [
        AutoNode {
            constraints: c,
            ..pose_node("go", stop, 15.0)
        },
        finish("done"),
    ];
    let arrive = [edge("t", "go", "done", always)];
    let asked = Cell::new(0);
    let mut idle = NoHooks;
    let mut r: AutoRunner = AutoRunner::new(
        view("brake", "go", &nodes, &arrive),
        RunnerOptions::default(),
    );
    if live {
        r.set_stop_deceleration(|_, q| {
            asked.set(asked.get() + 1);
            assert!(
                q.node.id == "go"
                    && q.end.x == 3.0
                    && (q.remaining - (3.0 - q.pose.x)).abs() < 1e-9
            );
            0.9 * brake
        });
    }
    assert!(r.start(&mut idle, Velocity::default()));
    let mut pose = Pose::default();
    let mut v = Velocity::default();
    let mut out = Arrival {
        overshoot: 0.0,
        time: -1.0,
        completed: false,
    };
    let mut i = 0;
    while i < 1500 && r.status() == RunStatus::Running {
        let command = r.tick(&mut idle, pose, v, 0.02);
        v.vx += (command.vx - v.vx).clamp(-brake * 0.02, brake * 0.02);
        pose.x += v.vx * 0.02;
        out.overshoot = out.overshoot.max(pose.x - 3.0);
        out.time = (i + 1) as f64 * 0.02;
        i += 1;
    }
    out.completed = r.status() == RunStatus::Completed;
    assert!(!live || asked.get() > 0);
    out
}

#[test]
fn braking_profile() {
    // Braking profile (Constraints::stop_deceleration, AutoRunner::set_stop_deceleration): a
    // robot that brakes at only 2 m/s^2 overshoots the P law's stop point and crawls back; with
    // the profile it arrives on the point, sooner.
    let plain = brake_run(0.0, false, 2.0);
    let profiled = brake_run(1.8, false, 2.0);
    let supplied = brake_run(0.0, true, 2.0);
    let lower = brake_run(6.0, true, 2.0);
    assert!(plain.overshoot > 0.05);
    for a in [&profiled, &supplied, &lower] {
        assert!(a.completed && a.overshoot < 0.005 && a.time < plain.time - 0.3);
    }
    // A robot that can brake as hard as the P law asks is not slowed by a matching profile.
    let strong = brake_run(0.0, false, 12.0);
    let strong_profiled = brake_run(12.0, false, 12.0);
    assert!(
        strong.completed
            && strong_profiled.completed
            && strong.overshoot < 0.005
            && strong_profiled.overshoot < 0.005
            && strong_profiled.time < strong.time + 0.2
    );
}

struct RaceRun {
    after: String,
    speed_at_exit: f64,
    x_at_exit: f64,
    completed: bool,
    ends: i32,
}
fn seen(h: &dyn RobotHooks) -> bool {
    signal_true(h, "seen")
}
fn stop_signal(h: &dyn RobotHooks) -> bool {
    signal_true(h, "stop")
}

fn race_run(seen_at: f64) -> RaceRun {
    let seen_now = Cell::new(false);
    let ends = Cell::new(0);
    static DURING: [&str; 1] = ["intake"];
    let nodes = [
        AutoNode {
            during: &DURING,
            ..pose_node("pickup", goal(5.0, 0.0, 0.0), 15.0)
        },
        pose_node("score", goal(2.0, 1.0, 0.0), 15.0),
        pose_node("missed", goal(5.0, 1.0, 0.0), 15.0),
        finish("done"),
    ];
    let edges = [
        AutoTransition {
            interrupt: true,
            ..edge("got", "pickup", "score", seen)
        },
        edge("none", "pickup", "missed", always),
        edge("a", "score", "done", always),
        edge("b", "missed", "done", always),
    ];
    let mut idle = NoHooks;
    let mut r: AutoRunner = AutoRunner::new(
        view("race", "pickup", &nodes, &edges),
        RunnerOptions::default(),
    );
    r.bind_signal("seen", |_| SignalValue::Bool(seen_now.get()));
    r.bind(
        "intake",
        Action {
            begin: None,
            tick: Some(Box::new(|_| ActionStatus::Running)),
            end: Some(Box::new(|_, _| ends.set(ends.get() + 1))),
        },
    );
    assert!(r.start(&mut idle, Velocity::default()));
    let mut pose = Pose::default();
    let mut v = Velocity::default();
    let mut out = RaceRun {
        after: String::new(),
        speed_at_exit: -1.0,
        x_at_exit: -1.0,
        completed: false,
        ends: 0,
    };
    let mut i = 0;
    while i < 2000 && r.status() == RunStatus::Running {
        if seen_at >= 0.0 && i as f64 * 0.02 >= seen_at {
            seen_now.set(true);
        }
        let before = r.active_state() == "pickup";
        v = r.tick(&mut idle, pose, v, 0.02);
        if before && r.active_state() != "pickup" {
            out.after = r.active_state().to_string();
            out.speed_at_exit = speed(v);
            out.x_at_exit = pose.x;
        }
        pose.x += v.vx * 0.02;
        pose.y += v.vy * 0.02;
        i += 1;
    }
    out.completed = r.status() == RunStatus::Completed;
    out.ends = ends.get();
    out
}

#[test]
fn interrupt_exits() {
    // Exits checked every tick (AutoTransition::interrupt): driveToPoint raced with a condition.
    // The step is left while still driving, the next path starts from the live velocity, and the
    // plain exit is still taken on arrival when the condition never comes true.
    let early = race_run(0.8);
    assert!(
        early.completed
            && early.after == "score"
            && early.x_at_exit < 4.0
            && early.speed_at_exit > 2.0
            && early.ends == 1
    );
    let never = race_run(-1.0);
    assert!(
        never.completed && never.after == "missed" && never.x_at_exit > 4.95 && never.ends == 1
    );
    // True from the start: left on the first tick.
    let at_once = race_run(0.0);
    assert!(at_once.completed && at_once.after == "score" && at_once.x_at_exit == 0.0);
    // An action step is left the same way, before its action is done.
    let stop = Cell::new(false);
    let ended = Cell::new(0);
    let wait = [
        AutoNode {
            id: "wait",
            kind: NodeKind::Action,
            timeout: 5.0,
            action: "hold",
            ..AutoNode::DEFAULT
        },
        finish("done"),
    ];
    let leave = [AutoTransition {
        interrupt: true,
        ..edge("x", "wait", "done", stop_signal)
    }];
    let mut idle = NoHooks;
    let mut w: AutoRunner =
        AutoRunner::new(view("w", "wait", &wait, &leave), RunnerOptions::default());
    w.bind_signal("stop", |_| SignalValue::Bool(stop.get()))
        .bind(
            "hold",
            Action {
                begin: None,
                tick: Some(Box::new(|_| ActionStatus::Running)),
                end: Some(Box::new(|_, _| ended.set(ended.get() + 1))),
            },
        );
    assert!(w.start(&mut idle, Velocity::default()));
    for _ in 0..10 {
        w.tick(&mut idle, Pose::default(), Velocity::default(), 0.02);
    }
    assert_eq!(w.status(), RunStatus::Running);
    stop.set(true);
    w.tick(&mut idle, Pose::default(), Velocity::default(), 0.02);
    assert!(w.status() == RunStatus::Completed && ended.get() == 1);
}

fn left_signal(h: &dyn RobotHooks) -> bool {
    signal_true(h, "left")
}

#[test]
fn look_ahead_through_open_gate() {
    // Look-ahead through a conditional pass-through whose exit is open: the step after it is the
    // first true exit, so with anticipateSpeedCaps the robot is at that step's cap when it
    // crosses the gate (it used to cross at full speed and brake afterwards).
    let left = Cell::new(false);
    let fast = Constraints {
        anticipate_speed_caps: true,
        ..Constraints::DEFAULT
    };
    let slow = Constraints {
        max_velocity: 1.0,
        ..fast
    };
    let mut gate = goal(3.0, 0.0, 0.0);
    gate.handoff_radius = 0.4;
    let nodes = [
        AutoNode {
            constraints: fast,
            next: -1,
            intermediate: true,
            ..pose_node("gate", gate, 15.0)
        },
        AutoNode {
            constraints: fast,
            ..pose_node("left", goal(5.0, 1.0, 0.0), 15.0)
        },
        AutoNode {
            constraints: slow,
            ..pose_node("slow", goal(5.0, 0.0, 0.0), 15.0)
        },
        finish("done"),
    ];
    let edges = [
        edge("l", "gate", "left", left_signal),
        edge("s", "gate", "slow", always),
        edge("a", "left", "done", always),
        edge("b", "slow", "done", always),
    ];
    let mut idle = NoHooks;
    for go_left in [false, true] {
        left.set(go_left);
        let mut r: AutoRunner = AutoRunner::new(
            view("gate", "gate", &nodes, &edges),
            RunnerOptions::default(),
        );
        r.bind_signal("left", |_| SignalValue::Bool(left.get()));
        assert!(r.start(&mut idle, Velocity::default()));
        let mut pose = Pose::default();
        let mut v = Velocity::default();
        let mut crossing = -1.0;
        let mut top: f64 = 0.0;
        let mut i = 0;
        while i < 1500 && r.status() == RunStatus::Running {
            let before = r.active_state() == "gate";
            v = r.tick(&mut idle, pose, v, 0.02);
            if before && r.active_state() != "gate" {
                crossing = speed(v);
            }
            if before {
                top = top.max(speed(v));
            }
            pose.x += v.vx * 0.02;
            pose.y += v.vy * 0.02;
            i += 1;
        }
        assert!(r.status() == RunStatus::Completed && top > 2.5);
        // The capped step: crossed at its cap. The uncapped one: crossed at speed.
        if go_left {
            assert!(crossing > 2.5);
        } else {
            assert!(crossing <= 1.0 + 1e-6);
        }
    }
}

#[test]
fn distance_and_hold_markers() {
    // Event markers by distance (to the step's goal, or to a field point), and `hold` markers:
    // the action is begun at the marker and ticked until it succeeds.
    // Distance markers fire on their own: "late" (t = 0.95) listed first does not hold them back.
    let events = vec![
        PathMarker {
            kind: MarkerKind::Event,
            t: 0.95,
            heading: 0.0,
            key: "late",
            profiled: true,
            ..PathMarker::DEFAULT
        },
        PathMarker {
            kind: MarkerKind::Event,
            t: 1.0,
            heading: 0.0,
            key: "arm.up",
            profiled: true,
            trigger: MarkerTrigger::GoalDistance,
            distance: 1.2,
            x: 0.0,
            y: 0.0,
            hold: true,
        },
        PathMarker {
            kind: MarkerKind::Event,
            t: 1.0,
            heading: 0.0,
            key: "near.point",
            profiled: true,
            trigger: MarkerTrigger::PointDistance,
            distance: 0.5,
            x: 1.0,
            y: 0.3,
            ..PathMarker::DEFAULT
        },
    ];
    let mut g = goal(4.0, 0.0, 0.0);
    g.markers = Cow::Owned(events);
    let nodes = [pose_node("go", g, 10.0), finish("done")];
    let arrive = [edge("t", "go", "done", always)];
    let mut idle = NoHooks;
    for refusals in [6, 100000] {
        let at_x = Cell::new(0.0);
        let point_at = Cell::new(-1.0);
        let arm_at = Cell::new(-1.0);
        let late_at = Cell::new(-1.0);
        let begins = Cell::new(0);
        let ticks = Cell::new(0);
        let done = Cell::new(0);
        let cancelled = Cell::new(0);
        let mut r: AutoRunner =
            AutoRunner::new(view("e", "go", &nodes, &arrive), RunnerOptions::default());
        r.bind(
            "late",
            instant(|_| {
                assert!(late_at.get() < 0.0 && point_at.get() > 0.0 && arm_at.get() > 0.0);
                late_at.set(at_x.get());
            }),
        );
        r.bind(
            "near.point",
            instant(|_| {
                assert!(point_at.get() < 0.0);
                point_at.set(at_x.get());
            }),
        );
        r.bind(
            "arm.up",
            Action::new(
                |_| {
                    begins.set(begins.get() + 1);
                    arm_at.set(at_x.get());
                },
                |_| {
                    ticks.set(ticks.get() + 1);
                    if ticks.get() > refusals {
                        ActionStatus::Succeeded
                    } else {
                        ActionStatus::Running
                    }
                },
                |_, c| {
                    let counter = if c { &cancelled } else { &done };
                    counter.set(counter.get() + 1);
                },
            ),
        );
        assert!(r.unbound().is_empty() && r.start(&mut idle, Velocity::default()));
        let mut at = Pose::default();
        let mut v = Velocity::default();
        let mut i = 0;
        while i < 1000 && r.status() == RunStatus::Running {
            at_x.set(at.x);
            v = r.tick(&mut idle, at, v, 0.02);
            at.x += v.vx * 0.02;
            at.y += v.vy * 0.02;
            i += 1;
        }
        assert_eq!(r.status(), RunStatus::Completed);
        // Fired on the first tick within 0.5 m of (1, 0.3), and within 1.2 m of the goal.
        assert!(
            point_at.get() > 0.5
                && point_at.get() <= 0.6 + 0.09
                && arm_at.get() > 2.7
                && arm_at.get() <= 2.8 + 0.09
                && begins.get() == 1
                && late_at.get() >= 3.8
        );
        if refusals == 6 {
            assert!(ticks.get() == 7 && done.get() == 1 && cancelled.get() == 0);
        // ticked until it succeeded
        } else {
            assert!(ticks.get() > 20 && done.get() == 0 && cancelled.get() == 1);
            // still running when the step exits
        }
    }
}

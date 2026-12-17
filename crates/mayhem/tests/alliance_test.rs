//! Port of Mayhem's lib-cpp/tests/alliance_test.cpp.

use mayhem::*;
use std::borrow::Cow;

const LENGTH: f64 = 16.541;
const WIDTH: f64 = 8.0692;
const PI: f64 = std::f64::consts::PI;

fn near(a: f64, b: f64, e: f64) -> bool {
    (a - b).abs() <= e
}
fn same_angle(a: f64, b: f64, e: f64) -> bool {
    wrap(a - b).abs() <= e
}

static MARKERS: [PathMarker; 2] = [
    PathMarker {
        kind: MarkerKind::Rotation,
        t: 0.4,
        heading: 0.5,
        ..PathMarker::DEFAULT
    },
    PathMarker {
        kind: MarkerKind::Event,
        t: 0.6,
        key: "intake",
        ..PathMarker::DEFAULT
    },
];
static DURING: [&str; 1] = ["spinUp"];

fn always(_: &dyn RobotHooks) -> bool {
    true
}

fn aimed() -> Goal {
    let mut g = Goal::at(Pose {
        x: 6.0,
        y: 2.0,
        heading: 0.0,
    });
    g.heading_mode = HeadingMode::PointAt;
    g.aim_x = 4.6;
    g.aim_y = 4.0;
    g.translation_tolerance = 0.02;
    g.markers = Cow::Borrowed(&MARKERS);
    g
}

fn nodes() -> Vec<AutoNode> {
    vec![
        AutoNode {
            id: "aim",
            kind: NodeKind::Pose,
            goal: aimed(),
            timeout: 8.0,
            during: &DURING,
            ..AutoNode::DEFAULT
        },
        AutoNode {
            id: "settle",
            kind: NodeKind::Pose,
            goal: Goal::at(Pose {
                x: 3.0,
                y: 6.0,
                heading: 1.2,
            }),
            timeout: 8.0,
            ..AutoNode::DEFAULT
        },
        AutoNode {
            id: "shoot",
            kind: NodeKind::Action,
            timeout: 2.0,
            action: "shooter.fire",
            ..AutoNode::DEFAULT
        },
        AutoNode {
            id: "done",
            kind: NodeKind::Finish,
            timeout: 1.0,
            ..AutoNode::DEFAULT
        },
    ]
}
static EDGES: [AutoTransition; 3] = [
    AutoTransition {
        id: "a",
        from: "aim",
        to: "settle",
        guard: Some(always),
        interrupt: false,
    },
    AutoTransition {
        id: "b",
        from: "settle",
        to: "shoot",
        guard: Some(always),
        interrupt: false,
    },
    AutoTransition {
        id: "c",
        from: "shoot",
        to: "done",
        guard: Some(always),
        interrupt: false,
    },
];

fn blue(nodes: &[AutoNode]) -> RoutineView<'_> {
    RoutineView {
        id: "test",
        initial: "aim",
        nodes: Cow::Borrowed(nodes),
        transitions: &EDGES,
        signals: &[],
    }
}

#[derive(Default)]
struct Hooks {
    events: i32,
}
impl SignalSource for Hooks {}
impl RobotHooks for Hooks {
    fn tick_action(&mut self, _: &str) -> ActionStatus {
        ActionStatus::Succeeded
    }
    fn path_event(&mut self, _: &str) {
        self.events += 1;
    }
}

/// Closed-loop run with an ideal plant; returns the final pose.
fn drive(routine: RoutineView<'_>, mut pose: Pose, events: &mut i32) -> Pose {
    let mut hooks = Hooks::default();
    let mut runner = AutoRunner::with_hooks(routine, RunnerOptions::default());
    let mut v = Velocity::default();
    assert!(runner.start(&mut hooks, Velocity::default()));
    let mut i = 0;
    while i < 2000 && runner.status() == RunStatus::Running {
        v = runner.tick(&mut hooks, pose, v, 0.02);
        pose.x += v.vx * 0.02;
        pose.y += v.vy * 0.02;
        pose.heading = wrap(pose.heading + v.omega * 0.02);
        i += 1;
    }
    assert_eq!(runner.status(), RunStatus::Completed);
    *events = hooks.events;
    pose
}

#[test]
fn alliance_routine() {
    use FieldTransform as T;
    // Pose/heading primitives agree with the existing helpers.
    let p = Pose {
        x: 1.0,
        y: 2.0,
        heading: 0.3,
    };
    let flip = transform_pose(p, T::Flip, LENGTH, WIDTH);
    let legacy = flip_pose(p, LENGTH, WIDTH);
    assert!(flip.x == legacy.x && flip.y == legacy.y && flip.heading == legacy.heading);
    let mirror = transform_pose(p, T::Mirror, LENGTH, WIDTH);
    let legacy_mirror = mirror_pose(p, WIDTH);
    assert!(
        mirror.x == legacy_mirror.x
            && mirror.y == legacy_mirror.y
            && mirror.heading == legacy_mirror.heading
    );
    let across = transform_pose(p, T::MirrorLength, LENGTH, WIDTH);
    assert!(
        near(across.x, LENGTH - 1.0, 1e-9)
            && across.y == 2.0
            && same_angle(across.heading, PI - 0.3, 1e-9)
    );

    let blue_nodes = nodes();
    let info = RoutineInfo {
        name: "Test auto",
        routine: blue(&blue_nodes),
        start_pose: Pose {
            x: 1.5,
            y: 1.0,
            heading: 0.3,
        },
        preview: &[],
    };
    let mut red = AllianceRoutine::from_info(&info, LENGTH, WIDTH, T::Flip);
    {
        let view = red.view();
        // Graph identity is shared with the blue source; only field-frame data is copied.
        assert!(view.id == "test" && view.initial == "aim" && view.nodes.len() == 4);
        assert!(std::ptr::eq(view.transitions, &EDGES[..]) && view.transitions.len() == 3);
        assert!(!std::ptr::eq(view.nodes.as_ptr(), blue_nodes.as_ptr()));
        let g = &view.nodes[0].goal;
        assert!(
            near(g.pose.x, LENGTH - 6.0, 1e-9)
                && near(g.pose.y, WIDTH - 2.0, 1e-9)
                && same_angle(g.pose.heading, PI, 1e-9)
        );
        assert!(near(g.aim_x, LENGTH - 4.6, 1e-9) && near(g.aim_y, WIDTH - 4.0, 1e-9));
        assert!(!std::ptr::eq(g.markers.as_ptr(), MARKERS.as_ptr()) && g.markers.len() == 2);
        assert!(
            g.markers[0].kind == MarkerKind::Rotation
                && same_angle(g.markers[0].heading, 0.5 + PI, 1e-9)
                && g.markers[0].t == 0.4
        );
        assert!(
            g.markers[1].key == "intake" && g.markers[1].heading == 0.0 && g.markers[1].t == 0.6
        );
        assert!(g.heading_mode == HeadingMode::PointAt && g.translation_tolerance == 0.02);
        assert!(
            std::ptr::eq(view.nodes[0].during, &DURING[..])
                && view.nodes[2].action == "shooter.fire"
        );
    }
    assert!(
        near(red.start_pose().x, LENGTH - 1.5, 1e-9)
            && near(red.start_pose().y, WIDTH - 1.0, 1e-9)
            && same_angle(red.start_pose().heading, 0.3 + PI, 1e-9)
    );
    // The blue source is untouched.
    assert!(blue_nodes[0].goal.pose.x == 6.0 && MARKERS[0].heading == 0.5);

    // Apply always re-derives from blue (no accumulation) and reuses its storage.
    let nodes_ptr = red.view().nodes.as_ptr();
    assert!(red.apply(T::Flip) && red.apply(T::Flip));
    assert!(
        std::ptr::eq(red.view().nodes.as_ptr(), nodes_ptr)
            && near(red.view().nodes[0].goal.pose.x, LENGTH - 6.0, 1e-9)
    );
    assert!(
        red.apply(T::None)
            && red.view().nodes[0].goal.pose.x == 6.0
            && red.view().nodes[0].goal.markers[0].heading == 0.5
    );
    assert!(red.transform() == T::None && red.start_pose().x == 1.5);

    red.apply(T::Mirror);
    {
        let v = red.view();
        let n = &v.nodes;
        assert!(
            n[0].goal.pose.x == 6.0
                && near(n[0].goal.pose.y, WIDTH - 2.0, 1e-9)
                && same_angle(n[0].goal.pose.heading, 0.0, 1e-9)
        );
        assert!(
            n[0].goal.aim_x == 4.6
                && near(n[0].goal.aim_y, WIDTH - 4.0, 1e-9)
                && same_angle(n[0].goal.markers[0].heading, -0.5, 1e-9)
        );
        assert!(same_angle(n[1].goal.pose.heading, -1.2, 1e-9));
    }
    red.apply(T::MirrorLength);
    {
        let v = red.view();
        let n = &v.nodes;
        assert!(
            near(n[0].goal.pose.x, LENGTH - 6.0, 1e-9)
                && n[0].goal.pose.y == 2.0
                && near(n[0].goal.aim_x, LENGTH - 4.6, 1e-9)
        );
        assert!(
            same_angle(n[0].goal.markers[0].heading, PI - 0.5, 1e-9)
                && same_angle(n[1].goal.pose.heading, PI - 1.2, 1e-9)
        );
    }

    // Without a field size only None applies.
    let mut unsized_routine =
        AllianceRoutine::new(blue(&blue_nodes), 0.0, 0.0, T::None, Pose::default());
    assert!(!unsized_routine.apply(T::Flip) && unsized_routine.transform() == T::None);
    assert!(unsized_routine.view().nodes[0].goal.pose.x == 6.0);

    // Moving keeps views valid (vector storage moves with it).
    let moved_ptr = red.view().nodes.as_ptr();
    let mut moved = red;
    assert!(
        std::ptr::eq(moved.view().nodes.as_ptr(), moved_ptr)
            && moved.transform() == T::MirrorLength
    );

    // Closed loop: the flipped routine from the flipped start ends at the flipped blue
    // result, PointAt aim and rotation markers included, firing the same events.
    let (mut blue_events, mut red_events) = (0, 0);
    let blue_end = drive(blue(&blue_nodes), info.start_pose, &mut blue_events);
    moved.apply(T::Flip);
    let red_end = drive(moved.view(), moved.start_pose(), &mut red_events);
    let expected = flip_pose(blue_end, LENGTH, WIDTH);
    assert!(
        near(red_end.x, expected.x, 1e-6)
            && near(red_end.y, expected.y, 1e-6)
            && same_angle(red_end.heading, expected.heading, 1e-6)
    );
    assert!(blue_events == 1 && red_events == 1);
    // A runner can own the transformed graph (Rust: owned_view + set_routine).
    let owned = moved.owned_view();
    let mut owned_events = 0;
    let owned_end = drive(owned, moved.start_pose(), &mut owned_events);
    assert!(owned_end == red_end && owned_events == 1);
}

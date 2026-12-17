//! Port of Mayhem's lib-cpp/tests/controller_test.cpp (PoseController and PathFollower).

use mayhem::*;
use std::borrow::Cow;

fn integrate(pose: &mut Pose, v: Velocity) {
    pose.x += v.vx * 0.02;
    pose.y += v.vy * 0.02;
    pose.heading = wrap(pose.heading + v.omega * 0.02);
}

#[test]
fn pose_controller_converges() {
    let c = Constraints::default();
    let g = Goal::at(Pose {
        x: 5.8,
        y: 2.4,
        heading: -0.35,
    });
    let mut pose = Pose {
        x: 1.4,
        y: 4.0,
        heading: 0.0,
    };
    let mut velocity = Velocity::default();
    let mut controller = PoseController::new();
    let mut reached = false;
    for _ in 0..1000 {
        let result = controller.calculate(pose, velocity, &g, &c, 0.02);
        assert!(result.valid);
        assert!(result.command.vx.hypot(result.command.vy) <= c.max_velocity + 1e-9);
        assert!(result.command.omega.abs() <= c.max_angular_velocity + 1e-9);
        if result.reached {
            reached = true;
            break;
        }
        velocity = result.command;
        integrate(&mut pose, velocity);
    }
    assert!(reached);
    assert!((pose.x - g.pose.x).hypot(pose.y - g.pose.y) <= g.translation_tolerance);
}

#[test]
fn frozen_pose_never_reaches_and_settle_and_handoff() {
    let c = Constraints::default();
    let mut g = Goal::at(Pose {
        x: 5.8,
        y: 2.4,
        heading: -0.35,
    });
    let mut controller = PoseController::new();
    // Frozen measured pose cannot become a success merely because time elapsed.
    controller.reset(Velocity::default());
    for _ in 0..1000 {
        assert!(
            !controller
                .calculate(Pose::default(), Velocity::default(), &g, &c, 0.02)
                .reached
        );
    }
    // With a settle time, passing a goal quickly is not a settled arrival.
    controller.reset(Velocity::default());
    g.settle_time = 0.12;
    let fast = Velocity {
        vx: 2.0,
        vy: 0.0,
        omega: 0.0,
    };
    assert!(!controller.calculate(g.pose, fast, &g, &c, 0.02).reached);
    g.settle_time = 0.0;
    g.handoff_radius = 0.3;
    assert!(controller.calculate(g.pose, fast, &g, &c, 0.02).reached);
}

static MARKS: [PathMarker; 2] = [
    PathMarker {
        kind: MarkerKind::Event,
        t: 0.4,
        key: "intake",
        ..PathMarker::DEFAULT
    },
    PathMarker {
        kind: MarkerKind::Rotation,
        t: 0.5,
        heading: 1.2,
        ..PathMarker::DEFAULT
    },
];

#[test]
fn path_hands_off_at_speed_and_fires_events_in_order() {
    // Path: intermediate anchors hand off at speed; events fire in order; ends at the last anchor.
    let c = Constraints::default();
    let mut a = Goal::at(Pose {
        x: 4.0,
        y: 1.0,
        heading: 0.0,
    });
    a.heading_mode = HeadingMode::Free;
    let mut b = Goal::at(Pose {
        x: 6.0,
        y: 3.0,
        heading: 0.0,
    });
    b.markers = Cow::Borrowed(&MARKS);
    let e = Goal::at(Pose {
        x: 9.0,
        y: 3.0,
        heading: 1.57,
    });
    let chain = [&a, &b, &e];
    let mut follower = PathFollower::new();
    let mut p = Pose {
        x: 1.0,
        y: 1.0,
        heading: 0.0,
    };
    let mut v = Velocity::default();
    follower.reset(p, Velocity::default());
    let mut index = 0;
    let mut min_handoff_speed: f64 = 1e9;
    let mut events = 0;
    let mut done = false;
    let mut i = 0;
    while i < 2000 && !done {
        let r = follower.calculate(p, v, &chain[index..], true, &c, 0.02, None);
        assert!(r.valid);
        for m in r.events_begin..r.events_end {
            if chain[index].markers[m].kind == MarkerKind::Event {
                events += 1;
            }
        }
        if r.handoff {
            min_handoff_speed = min_handoff_speed.min(r.command.vx.hypot(r.command.vy));
            index += 1;
        } else if r.reached {
            done = true;
        }
        v = r.command;
        integrate(&mut p, v);
        i += 1;
    }
    assert!(done && index == 2 && events == 1);
    assert!(min_handoff_speed > 1.5);
    assert!((p.x - 9.0).hypot(p.y - 3.0) <= e.translation_tolerance + 1e-9);
}

#[test]
fn shortest_angle_overrun_and_invalid_inputs() {
    let c = Constraints::default();
    let mut controller = PoseController::new();
    // Shortest angular error across the +/-pi boundary.
    let mut g = Goal::at(Pose {
        x: 0.0,
        y: 0.0,
        heading: -3.13,
    });
    g.rotation_tolerance = 0.01;
    controller.reset(Velocity::default());
    let at = Pose {
        x: 0.0,
        y: 0.0,
        heading: 3.13,
    };
    assert!(
        controller
            .calculate(at, Velocity::default(), &g, &c, 0.02)
            .command
            .omega
            > 0.0
    );
    assert!(
        !controller
            .calculate(Pose::default(), Velocity::default(), &g, &c, 0.0)
            .valid
    );
    // A loop overrun is integrated as max_dt() (0.1 s): valid, and rate limited to 12 * 0.1.
    {
        let mut overrun = PoseController::new();
        let far = Goal::at(Pose {
            x: 3.0,
            y: 0.0,
            heading: 0.0,
        });
        let r = overrun.calculate(Pose::default(), Velocity::default(), &far, &c, 0.4);
        assert!(r.valid && r.command.vx > 0.0 && r.command.vx <= c.max_acceleration * 0.1 + 1e-9);
        assert!((r.translation_error - 3.0).abs() < 1e-9 && r.rotation_error == 0.0);
        assert!(
            !overrun
                .calculate(
                    Pose::default(),
                    Velocity::default(),
                    &far,
                    &c,
                    f64::INFINITY
                )
                .valid
        );
    }
    g.pose.x = f64::NAN;
    assert!(
        !controller
            .calculate(Pose::default(), Velocity::default(), &g, &c, 0.02)
            .valid
    );
}

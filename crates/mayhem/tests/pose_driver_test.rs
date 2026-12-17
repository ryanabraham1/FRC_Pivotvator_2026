//! Port of Mayhem's lib-cpp/tests/pose_driver_test.cpp.

use mayhem::*;
use std::cell::{Cell, RefCell};

fn zero(v: Velocity) -> bool {
    v.vx == 0.0 && v.vy == 0.0 && v.omega == 0.0
}

#[test]
fn pose_driver() {
    use PoseCommandStatus as S;
    let pose = Cell::new(Pose {
        x: 1.0,
        y: 1.0,
        heading: 0.0,
    });
    let velocity = Cell::new(Velocity::default());
    let outputs: RefCell<Vec<Velocity>> = RefCell::new(Vec::new());
    let driver = |watchdog: f64, goal: Goal| {
        PoseDriver::new(
            || pose.get(),
            || velocity.get(),
            |v| outputs.borrow_mut().push(v),
            goal,
            Constraints::default(),
            watchdog,
        )
    };
    let default_goal = || {
        Goal::at(Pose {
            x: 3.0,
            y: 1.5,
            heading: 0.3,
        })
    };

    // Drives to the goal, then writes one zero velocity and stays Reached.
    let mut drive = driver(5.0, default_goal());
    assert_eq!(drive.status(), S::Idle);
    drive.start(10.0);
    assert!(drive.running());
    let mut now = 10.0;
    let mut status = S::Running;
    while status == S::Running && now < 14.0 {
        now += 0.02;
        status = drive.update(now);
        if status == S::Running {
            let v = *outputs.borrow().last().unwrap();
            velocity.set(v);
            let mut p = pose.get();
            p.x += v.vx * 0.02;
            p.y += v.vy * 0.02;
            p.heading = wrap(p.heading + v.omega * 0.02);
            pose.set(p);
        }
    }
    assert!(status == S::Reached && zero(*outputs.borrow().last().unwrap()));
    let written = outputs.borrow().len();
    assert!(drive.update(now + 1.0) == S::Reached && outputs.borrow().len() == written);

    // dt == 0 is skipped: no controller step, no output.
    pose.set(Pose {
        x: 1.0,
        y: 1.0,
        heading: 0.0,
    });
    velocity.set(Velocity::default());
    outputs.borrow_mut().clear();
    drive.start(20.0);
    assert!(drive.update(20.0) == S::Running && outputs.borrow().is_empty());
    assert!(drive.update(20.02) == S::Running && outputs.borrow().len() == 1);
    assert!(!zero(*outputs.borrow().last().unwrap()));

    // Cancel stops a running drive and zeroes the output; a later cancel still zeroes.
    drive.cancel();
    assert!(drive.status() == S::Cancelled && zero(*outputs.borrow().last().unwrap()));
    assert!(drive.update(21.0) == S::Cancelled);

    // The watchdog fails a drive that never arrives (frozen pose), with a zero output.
    let mut frozen = driver(0.5, default_goal());
    frozen.start(0.0);
    now = 0.02;
    while frozen.update(now) == S::Running {
        assert!(now < 0.6);
        now += 0.02;
    }
    assert!(frozen.status() == S::Failed && zero(*outputs.borrow().last().unwrap()) && now >= 0.5);

    // A non-positive or non-finite watchdog fails on the first update.
    for bad in [0.0, -1.0, f64::INFINITY, f64::NAN] {
        let mut d = driver(bad, default_goal());
        d.start(0.0);
        assert!(d.update(0.02) == S::Failed && zero(*outputs.borrow().last().unwrap()));
    }

    // An invalid controller result (non-finite pose) fails with a zero output.
    pose.set(Pose {
        x: f64::NAN,
        y: 1.0,
        heading: 0.0,
    });
    let mut invalid = driver(5.0, default_goal());
    invalid.start(0.0);
    assert!(invalid.update(0.02) == S::Failed && zero(*outputs.borrow().last().unwrap()));
}

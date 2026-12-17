#![cfg(not(feature = "roborio"))]
use robot::{commands::mayhem_autos as autos, harness::RobotHarness, sim::physics_world as world};
use std::io::Write;
fn run(h: &mut RobotHarness, tag: &str, start: &mut usize, n: usize, out: &mut impl Write) {
    for _ in 0..n {
        h.step(1);
        let c = h.c();
        let s = &c.superstructure;
        let est = c.drivetrain.state().pose;
        world::with(|w| {
            let p = w.true_pose();
            let a = w.arm_true();
            writeln!(
                out,
                "{tag} {} {} {} {} | {} {} {} | {} {} | {} {} {} {} {} {}",
                *start,
                p.x(),
                p.y(),
                p.rotation().radians(),
                a.pivot,
                a.extension,
                a.wrist,
                est.x(),
                est.y(),
                s.goal_name(),
                s.arm_phase_name(),
                s.rollers_name(),
                s.has_coral() as u8,
                s.has_algae() as u8,
                w.get_metrics().points
            )
            .unwrap();
        });
        *start += 1;
    }
}
#[test]
fn full_match_trace() {
    let mut out: Box<dyn Write> = match std::env::var("BEHAVIOR_TRACE_OUT") {
        Ok(p) => Box::new(std::io::BufWriter::new(std::fs::File::create(p).unwrap())),
        Err(_) => Box::new(std::io::sink()),
    };
    let mut failures = vec![];
    let mut runs = 0;
    for def in &mayhem_project::ROUTINES {
        let (expected, l4, net, ground, knocked) = match def.name {
            "Leave" => (3, 0, 0, false, 0),
            "Center L4" => (10, 1, 0, false, 0),
            "Center L4 + 3 Barge" => (19, 1, 3, false, 0),
            "Left 3 Coral L4" | "Right 3 Coral L4" => (24, 3, 0, false, 0),
            "Staged 2 Coral L4" => (17, 2, 0, true, 0),
            "ABBA 4 Coral" => (29, 2, 0, true, 1),
            other => panic!("Missing scoring expectations for {other}"),
        };
        for red in [false, true] {
            let tag = format!("{}/{}", def.name, if red { "R" } else { "B" });
            if std::env::var("TRACE_ONLY").is_ok_and(|v| v != tag) {
                continue;
            }
            let mut h = RobotHarness::new(red, true);
            runs += 1;
            h.c().auto_chooser.select(def.name);
            h.step(5);
            h.autonomous();
            let trace = std::env::var_os("BEHAVIOR_TRACE_OUT").is_some();
            run(&mut h, &tag, &mut 0, 750, &mut out);
            let completed = h.c().is_auto_completed();
            if trace {
                run(&mut h, &tag, &mut 750, 50, &mut out);
            }
            h.disable();
            h.step(1);
            let m = world::with(|w| w.get_metrics());
            println!(
                "{tag} {} pts {:?} coral {:.3} V {:.3} deg {:.2} in complete={} hits={:?}",
                m.points,
                m.coral_scored,
                m.min_battery_volts,
                m.max_tilt_deg,
                m.max_reach_m / 0.0254,
                completed,
                m.hits
            );
            use robot::subsystems::arm::arm_kinematics as arm;
            let limit = if ground {
                19.9 * 0.0254
            } else {
                arm::MAX_REACH_M + arm::REACH_TOLERANCE_M
            };
            let contacts = m.wall_hits
                + m.reef_hits
                + m.obstacle_hits
                + m.arm_hits
                + m.arm_reef_hits
                + m.arm_field_hits
                + m.algae_pressed
                + m.coral_blocked_by_algae;
            if contacts != 0
                || m.max_reach_m > limit
                || m.algae_knocked_off != knocked
                || m.max_tilt_deg >= 2.0
                || m.coral_scored[3] != l4
                || m.algae_net != net
                || m.points != expected
                || m.min_battery_volts <= 6.5
                || m.browned_out
                || m.tipped_over
                || !completed
            {
                failures.push(tag);
            }
        }
    }
    if std::env::var_os("TRACE_ONLY").is_none() {
        for red in [false, true] {
            let mut h = RobotHarness::new(red, true);
            h.c().drivetrain.reset_pose(&autos::to_wpi(autos::resolve(
                autos::find("Center L4").unwrap().start_pose,
                red,
            )));
            h.teleop();
            let tag = if red { "teleop/R" } else { "teleop/B" };
            let mut i = 0;
            run(&mut h, tag, &mut i, 10, &mut out);
            h.driver.set_y_button(true);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_y_button(false);
            h.driver.set_right_bumper_button(true);
            run(&mut h, tag, &mut i, 150, &mut out);
            h.driver.set_right_trigger_axis(1.0);
            run(&mut h, tag, &mut i, 40, &mut out);
            h.driver.set_right_trigger_axis(0.0);
            h.driver.set_right_bumper_button(false);
            h.driver.set_left_y(0.6);
            h.driver.set_left_x(-0.3);
            run(&mut h, tag, &mut i, 40, &mut out);
            h.driver.set_left_y(0.0);
            h.driver.set_left_x(0.0);
            h.driver.set_right_x(0.4);
            run(&mut h, tag, &mut i, 20, &mut out);
            h.driver.set_right_x(0.0);
            h.driver.set_pov(0);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_pov(-1);
            h.driver.set_right_bumper_button(true);
            run(&mut h, tag, &mut i, 200, &mut out);
            h.driver.set_right_bumper_button(false);
            h.driver.set_pov(90);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_pov(-1);
            h.driver.set_right_bumper_button(true);
            run(&mut h, tag, &mut i, 250, &mut out);
            h.driver.set_right_trigger_axis(1.0);
            run(&mut h, tag, &mut i, 40, &mut out);
            h.driver.set_right_trigger_axis(0.0);
            h.driver.set_right_bumper_button(false);
            h.driver.set_left_trigger_axis(1.0);
            h.driver.set_right_bumper_button(true);
            run(&mut h, tag, &mut i, 350, &mut out);
            h.driver.set_left_trigger_axis(0.0);
            h.driver.set_right_bumper_button(false);
            run(&mut h, tag, &mut i, 30, &mut out);
            h.driver.set_b_button(true);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_b_button(false);
            h.driver.set_left_y(-0.5);
            run(&mut h, tag, &mut i, 60, &mut out);
            h.driver.set_left_y(0.0);
            h.driver.set_right_bumper_button(true);
            run(&mut h, tag, &mut i, 150, &mut out);
            h.driver.set_right_trigger_axis(1.0);
            run(&mut h, tag, &mut i, 40, &mut out);
            h.driver.set_right_trigger_axis(0.0);
            h.driver.set_right_bumper_button(false);
            h.driver.set_pov(270);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_pov(-1);
            run(&mut h, tag, &mut i, 80, &mut out);
            h.driver.set_left_stick_button(true);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_left_stick_button(false);
            h.driver.set_right_bumper_button(true);
            run(&mut h, tag, &mut i, 250, &mut out);
            h.driver.set_right_trigger_axis(1.0);
            run(&mut h, tag, &mut i, 40, &mut out);
            h.driver.set_right_trigger_axis(0.0);
            h.driver.set_right_bumper_button(false);
            h.driver.set_left_bumper_button(true);
            run(&mut h, tag, &mut i, 80, &mut out);
            h.driver.set_left_bumper_button(false);
            h.driver.set_right_stick_button(true);
            run(&mut h, tag, &mut i, 30, &mut out);
            h.driver.set_right_stick_button(false);
            h.driver.set_back_button(true);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_back_button(false);
            h.driver.set_start_button(true);
            run(&mut h, tag, &mut i, 1, &mut out);
            h.driver.set_start_button(false);
            run(&mut h, tag, &mut i, 60, &mut out);
        }
    }
    assert!(runs > 0, "TRACE_ONLY matched no routine");
    assert!(failures.is_empty(), "{failures:?}");
}

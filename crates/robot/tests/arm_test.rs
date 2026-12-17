//! `src/test/cpp/ArmTest.cpp`: the pivotvator's kinematics, mass model and setpoints against the
//! field geometry: every scoring pose puts the piece where the field needs it, from where
//! ScoringTargets stands the robot.

use robot::cpp;
use robot::field_constants;
use robot::subsystems::arm::arm_kinematics::{self as arm, ArmState, Point, DEG};
use robot::subsystems::arm::arm_setpoints::{self as sp, Setpoint};
use robot::subsystems::arm::{
    elevator_constants as elevator, pivot_constants as pivot, wrist_constants as wrist,
};
use robot::subsystems::reef_clearance as rc;
use robot::subsystems::scoring_targets;
use robot::subsystems::station_clearance;

/// `EXPECT_NEAR(a, b, tol)`: |a - b| <= tol (fails on NaN, as gtest does).
macro_rules! expect_near {
    ($a:expr, $b:expr, $tol:expr) => {
        expect_near!($a, $b, $tol, "")
    };
    ($a:expr, $b:expr, $tol:expr, $($msg:tt)+) => {{
        let (a, b, tol): (f64, f64, f64) = ($a, $b, $tol);
        assert!((a - b).abs() <= tol, "{} vs {} (tol {}): {}", a, b, tol, format!($($msg)+));
    }};
}

mod arm_kinematics_test {
    use super::*;

    #[test]
    fn solve_inverts_forward_kinematics() {
        for s in [
            sp::L2,
            sp::L3,
            sp::L4,
            sp::STATION,
            sp::GROUND_CORAL,
            sp::ALGAE_HIGH,
        ] {
            let a = s.state();
            let tip = arm::coral_tip(&a);
            let solved = arm::solve(
                tip,
                arm::end_effector_angle(&a),
                arm::CORAL_TIP_ALONG_M,
                arm::CORAL_TIP_UP_M,
            );
            let solved = solved.unwrap_or_else(|| panic!("{}", s.name));
            expect_near!(solved.pivot, a.pivot, 1e-9, "{}", s.name);
            expect_near!(solved.extension, a.extension, 1e-9, "{}", s.name);
            expect_near!(solved.wrist, a.wrist, 1e-9, "{}", s.name);
        }
        // Beyond the elevator's travel: no solution.
        assert!(arm::solve(
            Point::new(0.2, 2.6),
            0.0,
            arm::CORAL_TIP_ALONG_M,
            arm::CORAL_CENTER_UP_M
        )
        .is_none());
    }

    #[test]
    fn stowed_arm_matches_the_cad() {
        let stowed = ArmState::default();
        // Wrist axis (the cycloidals' spline shaft) at CAD robot x 0.500, z 0.197.
        expect_near!(arm::wrist(&stowed).x, 0.500, 0.002);
        expect_near!(arm::wrist(&stowed).z, 0.197, 0.002);
        // 18 in per stage (the CAD configurations).
        expect_near!(arm::MAX_EXTENSION_M, 36.0 * 0.0254, 1e-9);
        // CAD gear trains.
        expect_near!(pivot::GEAR_RATIO, 110.22, 0.01);
        expect_near!(elevator::ROTATIONS_PER_METER, 23.148, 0.001);
        expect_near!(wrist::BELT_RATIO, 3.0, 1e-12);
    }

    #[test]
    fn gravity_pulls_the_arm_down_and_the_feedforwards_hold_it() {
        let none = arm::Payload::default();
        // Flat: gravity lowers the pivot; extended it is about twice as hard to hold.
        let inward = arm::pivot_gravity_torque(&ArmState::new(0.0, 0.0, 0.0), &none);
        let out = arm::pivot_gravity_torque(&ArmState::new(0.0, arm::MAX_EXTENSION_M, 0.0), &none);
        assert!(inward < 0.0);
        assert!(out.abs() > 1.8 * inward.abs());
        // Vertical: no pivot torque from the elevator line, full elevator load.
        expect_near!(
            arm::elevator_gravity_force(&ArmState::new(arm::PI / 2.0, 0.5, 0.0), &none),
            -arm::elevator_moving_mass(0.5, 0.0) * arm::GRAVITY,
            1e-9
        );
        // Feedforwards push up, and stay small (well under a volt) for these motors and ratios.
        use robot::subsystems::superstructure::Superstructure;
        assert!(Superstructure::pivot_feedforward(&ArmState::new(0.0, 0.4, 0.0), &none) > 0.0);
        assert!(
            Superstructure::pivot_feedforward(
                &ArmState::new(0.0, arm::MAX_EXTENSION_M, 0.0),
                &none
            ) < 1.0
        );
        assert!(Superstructure::elevator_feedforward(&sp::L4.state(), &none) > 0.0);
        assert!(Superstructure::elevator_feedforward(&sp::L4.state(), &none) < 1.0);
    }

    // The elevator's limit for a pivot and wrist angle is where the end effector's outline
    // reaches the extension limit, on the side the elevator points to.
    #[test]
    fn max_legal_extension_puts_the_end_effector_at_the_limit() {
        for pivot_deg in [0.0, 20.0, 45.0, 70.0, 110.0, 135.0] {
            for wrist_deg in [-120.0, -90.0, -30.0, 0.0, 55.0] {
                let (pivot, wrist) = (pivot_deg * DEG, wrist_deg * DEG);
                let e = arm::max_legal_extension(pivot, wrist, 0.0);
                if e <= 0.0 || e >= arm::MAX_EXTENSION_M {
                    continue; // over the limit with the elevator in, or never reaching it
                }
                expect_near!(
                    arm::reach_beyond_frame(&ArmState::new(pivot, e, wrist)),
                    arm::MAX_REACH_M,
                    1e-6,
                    "{pivot_deg}, {wrist_deg}"
                );
            }
        }
        // The ground pose: at the limit with the elevator all the way in.
        expect_near!(
            arm::max_legal_extension(0.0, -90.0 * DEG, 0.0),
            0.0,
            arm::REACH_TOLERANCE_M
        );
    }
}

mod arm_setpoint_test {
    use super::*;
    use mayhem_game::games::reefscape2025::{self as reefscape, Point3};
    use wpimath::{Pose2d, Rotation2d};

    fn to_field(robot: &Pose2d, p: Point) -> Point3 {
        Point3 {
            x: robot.x() + robot.rotation().cos() * p.x,
            y: robot.y() + robot.rotation().sin() * p.x,
            z: p.z,
        }
    }
    fn distance(a: Point3, b: Point3) -> f64 {
        ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
    }

    #[test]
    fn every_setpoint_is_inside_the_joint_limits() {
        for s in [
            sp::STOW,
            sp::STOW_ALGAE,
            sp::L1,
            sp::L2,
            sp::L3,
            sp::L4,
            sp::L2_BACK,
            sp::L3_BACK,
            sp::L4_BACK,
            sp::STATION,
            sp::GROUND_CORAL,
            sp::MARK_PUNCH,
            sp::ALGAE_LOW,
            sp::ALGAE_HIGH,
            sp::ALGAE_GROUND,
            sp::ALGAE_STAGED,
            sp::PROCESSOR,
            sp::BARGE,
            sp::BARGE_BACK,
        ] {
            assert!(s.pivot_deg / 360.0 >= pivot::MIN_ROTATIONS, "{}", s.name);
            assert!(s.pivot_deg / 360.0 <= pivot::MAX_ROTATIONS, "{}", s.name);
            assert!(s.extension_m >= elevator::MIN_METERS, "{}", s.name);
            assert!(s.extension_m <= elevator::MAX_METERS, "{}", s.name);
            assert!(s.wrist_deg / 360.0 >= wrist::MIN_ROTATIONS, "{}", s.name);
            assert!(s.wrist_deg / 360.0 <= wrist::MAX_ROTATIONS, "{}", s.name);
        }
    }

    #[test]
    fn branch_poses_put_the_coral_on_every_branch() {
        for red in [false, true] {
            for face in 0..6 {
                for left in [true, false] {
                    for level in 2..=4 {
                        let s = if level == 2 {
                            sp::L2
                        } else if level == 3 {
                            sp::L3
                        } else {
                            sp::L4
                        };
                        let robot =
                            scoring_targets::branch_pose(face, left, s.standoff_m, red, false);
                        let tip = to_field(&robot, arm::coral_tip(&s.state()));
                        let branch = reefscape::branch_tip(red, face, left, level);
                        assert!(
                            distance(tip, branch) < 0.06,
                            "face {face} left {left} L{level} red {red}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn back_poses_put_the_corals_far_end_at_every_branch() {
        // Over the back the coral leaves through the end effector's far end, at (or just onto)
        // the tip.
        for red in [false, true] {
            for face in 0..6 {
                for left in [true, false] {
                    for level in 2..=4 {
                        let s = if level == 2 {
                            sp::L2_BACK
                        } else if level == 3 {
                            sp::L3_BACK
                        } else {
                            sp::L4_BACK
                        };
                        let robot =
                            scoring_targets::branch_pose(face, left, s.standoff_m, red, true);
                        let end = to_field(&robot, arm::coral_far_end(&s.state()));
                        let branch = reefscape::branch_tip(red, face, left, level);
                        assert!(
                            distance(end, branch) < 0.10,
                            "face {face} left {left} L{level} red {red}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn algae_poses_reach_the_reef_algae() {
        use field_constants::reef;
        for face in 0..6 {
            let s = if reef::HIGH_ALGAE[face] {
                sp::ALGAE_HIGH
            } else {
                sp::ALGAE_LOW
            };
            let robot = scoring_targets::face_pose(face as i32, s.standoff_m, false);
            let seat = to_field(&robot, arm::algae_center(&s.state()));
            let n = reefscape::face_normal(false, face as i32);
            let algae = Point3 {
                x: reef::CENTER_X + n.x * reef::ALGAE_RADIAL_POSITION,
                y: reef::CENTER_Y + n.y * reef::ALGAE_RADIAL_POSITION,
                z: if reef::HIGH_ALGAE[face] {
                    reef::HIGH_ALGAE_HEIGHT
                } else {
                    reef::LOW_ALGAE_HEIGHT
                },
            };
            assert!(distance(seat, algae) < 0.12, "{}", reef::FACE_NAMES[face]);
        }
    }

    #[test]
    fn station_pose_lines_up_with_the_chute() {
        for left in [true, false] {
            let robot = scoring_targets::station_pose(left, sp::STATION.standoff_m, false);
            let tip = to_field(&robot, arm::coral_tip(&sp::STATION.state()));
            let chute = reefscape::chute_exits(false)[if left { 0 } else { 1 }];
            assert!(
                distance(tip, chute) < 0.15,
                "{}",
                if left { "left" } else { "right" }
            );
        }
    }

    #[test]
    fn stowed_arm_fits_inside_the_frame_perimeter() {
        let a = sp::STOW.state();
        assert!(arm::arm_top_height(&a) < 0.6);
    }

    #[test]
    fn algae_seats_against_both_wheel_rows() {
        // The seat is where the ball touches both rows of flex wheels, squished by
        // ALGAE_SQUISH_M, on the mouth side.
        for (along, up) in [
            (
                arm::ALGAE_BOTTOM_ROLLER_ALONG_M,
                arm::ALGAE_BOTTOM_ROLLER_UP_M,
            ),
            (arm::ALGAE_TOP_ROLLER_ALONG_M, arm::ALGAE_TOP_ROLLER_UP_M),
        ] {
            let d = (arm::ALGAE_CENTER_ALONG_M - along).hypot(arm::ALGAE_CENTER_UP_M - up);
            expect_near!(
                d,
                arm::ALGAE_RADIUS_M + arm::ALGAE_WHEEL_RADIUS_M - arm::ALGAE_SQUISH_M,
                0.001
            );
        }
        let mx = (arm::ALGAE_BOTTOM_ROLLER_ALONG_M + arm::ALGAE_TOP_ROLLER_ALONG_M) / 2.0;
        let mu = (arm::ALGAE_BOTTOM_ROLLER_UP_M + arm::ALGAE_TOP_ROLLER_UP_M) / 2.0;
        expect_near!(
            (arm::ALGAE_CENTER_UP_M - mu).atan2(arm::ALGAE_CENTER_ALONG_M - mx),
            arm::ALGAE_MOUTH_ANGLE,
            0.002
        );
    }

    #[test]
    fn every_pose_keeps_the_end_effector_off_the_carpet_and_bumpers() {
        for s in [
            sp::STOW,
            sp::L1,
            sp::L2,
            sp::L3,
            sp::L4,
            sp::L2_BACK,
            sp::L3_BACK,
            sp::STATION,
            sp::GROUND_CORAL,
            sp::MARK_PUNCH,
            sp::ALGAE_LOW,
            sp::ALGAE_HIGH,
        ] {
            assert!(
                arm::end_effector_clearance(&s.state(), false) >= 0.0,
                "{}",
                s.name
            );
        }
        // Poses that hold an algae: the ball too.
        for s in [
            sp::STOW_ALGAE,
            sp::ALGAE_STAGED,
            sp::PROCESSOR,
            sp::BARGE,
            sp::BARGE_BACK,
        ] {
            assert!(
                arm::end_effector_clearance(&s.state(), true) >= 0.0,
                "{}",
                s.name
            );
        }
        // Taking an algae off the carpet: the end effector clear of it, the ball's seat 1.6 cm
        // lower than a ball on the carpet sits (it is taken that much high, and seats as the arm
        // lifts).
        assert!(arm::end_effector_clearance(&sp::ALGAE_GROUND.state(), false) >= 0.0);
        expect_near!(
            arm::algae_center(&sp::ALGAE_GROUND.state()).z,
            arm::ALGAE_RADIUS_M - 0.016,
            0.002
        );
    }

    // 2025 G415 / R105: nothing more than 18 in beyond the frame perimeter. Every pose the arm
    // holds is inside it (the ground poses at it, to what the CAD outline is good for).
    #[test]
    fn every_pose_is_inside_the_extension_limit() {
        for s in [
            sp::STOW,
            sp::STOW_ALGAE,
            sp::L1,
            sp::L2,
            sp::L3,
            sp::L4,
            sp::L2_BACK,
            sp::L3_BACK,
            sp::L4_BACK,
            sp::STATION,
            sp::GROUND_CORAL,
            sp::MARK_PUNCH,
            sp::ALGAE_LOW,
            sp::ALGAE_HIGH,
            sp::ALGAE_GROUND,
            sp::ALGAE_STAGED,
            sp::BARGE,
            sp::BARGE_BACK,
        ] {
            let reach = arm::reach_beyond_frame(&s.state());
            println!("{:<13} {:5.2} in", s.name, reach / 0.0254);
            assert!(
                reach <= arm::MAX_REACH_M + arm::REACH_TOLERANCE_M,
                "{}",
                s.name
            );
            assert!(
                arm::max_legal_extension(s.state().pivot, s.state().wrist, -arm::REACH_TOLERANCE_M)
                    >= s.extension_m,
                "{}",
                s.name
            );
        }
        // KNOWN OVER: the processor pose. With the ball level at the opening the end effector is
        // 19.7 in out, and no pose that does that is inside the limit (the wrist axis is already
        // 6 in out with the pivot that low). This pins the number, so a change to it shows up
        // here.
        expect_near!(
            arm::reach_beyond_frame(&sp::PROCESSOR.state()) / 0.0254,
            19.7,
            0.1
        );
    }

    #[test]
    fn staged_algae_pose_takes_the_algae_over_its_coral() {
        use field_constants as fc;
        let a = sp::ALGAE_STAGED.state();
        // The ball seated at the staged algae from the line-up pose, for every mark and alliance.
        for red in [false, true] {
            for y in fc::staged::Y {
                let blue = Pose2d::from_xyr(fc::staged::X, y, Rotation2d::default());
                let mark = if red {
                    fc::flip_rotational_pose(&blue)
                } else {
                    blue
                };
                let pose = scoring_targets::staged_algae_pose(&mark, red).expect("a pose");
                let seat = to_field(&pose, arm::algae_center(&a));
                assert!(
                    distance(
                        seat,
                        Point3 {
                            x: mark.x(),
                            y: mark.y(),
                            z: fc::staged::ALGAE_HEIGHT
                        }
                    ) < 0.02
                );
            }
        }
        // Nothing of the end effector or elevator comes within 3 cm of the standing coral under
        // it.
        let (coral_x, coral_top) = (arm::algae_center(&a).x, arm::CORAL_LENGTH_M);
        let coral_r = 2.25 * 0.0254; // 4.5 in OD pipe
        let check = |p: Point| {
            let (dx, dz) = ((p.x - coral_x).abs() - coral_r, p.z - coral_top);
            let outside = if dx > 0.0 && dz > 0.0 {
                dx.hypot(dz)
            } else {
                cpp::max(dx, dz)
            };
            assert!(outside > 0.03, "({}, {})", p.x, p.z);
        };
        for i in 0..arm::END_EFFECTOR_HULL.len() {
            let p = &arm::END_EFFECTOR_HULL[i];
            let q = &arm::END_EFFECTOR_HULL[(i + 1) % arm::END_EFFECTOR_HULL.len()];
            for k in 0..8 {
                let t = k as f64 / 8.0;
                check(arm::end_effector_point(
                    &a,
                    p[0] + (q[0] - p[0]) * t,
                    p[1] + (q[1] - p[1]) * t,
                ));
            }
        }
        // The bumpers stay off the coral too.
        assert!(coral_x - coral_r - arm::BUMPER_HALF_LENGTH_M > 0.05);
    }
}

mod station_clearance_test {
    use super::*;

    // At the station pose the end effector is right under the chute's lip, a centimetre or two
    // off the station's face: the keep-out lets the robot stop there, and not much further in.
    #[test]
    fn the_robot_may_stop_at_the_station_pose_and_no_further_in() {
        for red in [false, true] {
            for left in [true, false] {
                let robot = scoring_targets::station_pose(left, sp::STATION.standoff_m, red);
                let k = station_clearance::r#for(
                    robot.x(),
                    robot.y(),
                    robot.rotation().radians(),
                    &[sp::STATION.state()],
                );
                let which = format!(
                    "{} {}",
                    if red { "red" } else { "blue" },
                    if left { "left" } else { "right" }
                );
                assert!(k.active, "{which}");
                assert!(
                    k.lo < k.gap,
                    "{which}: the keep-out stops it short of the station pose"
                );
                assert!(
                    k.lo > k.gap - 0.025,
                    "{which}: it lets it in past where the arm touches"
                );
            }
        }
    }

    // Turned, a corner of the plates comes nearer the face: the robot is kept further out.
    #[test]
    fn a_turned_robot_is_kept_further_out() {
        let robot = scoring_targets::station_pose(false, sp::STATION.standoff_m, false);
        let (x, y, yaw) = (robot.x(), robot.y(), robot.rotation().radians());
        let straight = station_clearance::r#for(x, y, yaw, &[sp::STATION.state()]);
        for turn in [-5.0, 5.0] {
            let turned = station_clearance::r#for(x, y, yaw + turn * DEG, &[sp::STATION.state()]);
            assert!(turned.lo > straight.lo + 0.005, "{turn} deg");
        }
    }

    // The arm on its way to the station pose counts as soon as it is the goal: the robot slows
    // for where the arm is going, not only for where it is.
    #[test]
    fn the_goal_pose_counts_before_the_arm_is_there() {
        let robot = scoring_targets::station_pose(true, sp::STATION.standoff_m, false);
        let (x, y, yaw) = (robot.x(), robot.y(), robot.rotation().radians());
        let stowed = station_clearance::r#for(x, y, yaw, &[sp::STOW.state()]);
        let going = station_clearance::r#for(x, y, yaw, &[sp::STOW.state(), sp::STATION.state()]);
        assert!(stowed.lo < going.lo - 0.2);
    }

    #[test]
    fn away_from_the_stations_nothing_is_kept_out() {
        assert!(!station_clearance::r#for(8.77, 4.03, 0.0, &[sp::STATION.state()]).active);
        // In the corner a station fills (behind its face): nothing to keep out from.
        assert!(!station_clearance::r#for(0.3, 0.3, 0.0, &[sp::STATION.state()]).active);
    }
}

mod reef_clearance_test {
    use super::*;

    // CapsuleAt scans only the samples near z; it gives exactly what scanning every sample gives.
    #[test]
    fn capsule_at_matches_a_full_scan() {
        let full_scan = |p: &rc::Pipe, rho: f64, z: f64, lo: &mut f64, hi: &mut f64| {
            *lo = f64::INFINITY;
            *hi = -*lo;
            for k in 0..=32 {
                let t = k as f64 / 32.0;
                let (r, zs) = (p.r0 + (p.r1 - p.r0) * t, p.z0 + (p.z1 - p.z0) * t);
                let dz = zs - z;
                if dz.abs() > rho {
                    continue;
                }
                let w = (rho * rho - dz * dz).sqrt();
                *lo = cpp::min(*lo, r - w);
                *hi = cpp::max(*hi, r + w);
            }
            *lo <= *hi
        };
        let mut hits = 0;
        for pipe in &rc::BRANCH_PIPES {
            for rho in [rc::PIPE_RADIUS_M, rc::PIPE_RADIUS_M + rc::MARGIN_M, 0.2] {
                for i in 0..=2500 {
                    let z = -0.1 + 2.1 * i as f64 / 2500.0;
                    let (mut lo, mut hi, mut want_lo, mut want_hi) = (0.0, 0.0, 0.0, 0.0);
                    let want = full_scan(pipe, rho, z, &mut want_lo, &mut want_hi);
                    assert_eq!(
                        rc::detail::capsule_at(pipe, rho, z, &mut lo, &mut hi),
                        want,
                        "{z}"
                    );
                    if want {
                        hits += 1;
                        // exactly: the same samples, the same arithmetic
                        assert_eq!(lo, want_lo, "{z}");
                        assert_eq!(hi, want_hi, "{z}");
                    }
                }
            }
        }
        assert!(hits > 1000);
    }

    // A wrist turning at a pose may be at any angle of its turn: AddWristTurn blocks every gap the
    // end effector blocks at any angle on the turn (with the pose at its start, for the elevator).
    #[test]
    fn wrist_turn_covers_every_angle_on_the_turn() {
        struct Turn {
            from: f64, // deg
            to: f64,   // deg
        }
        let mut checked = 0;
        let setpoints: [&Setpoint; 11] = [
            &sp::STOW,
            &sp::L1,
            &sp::L2,
            &sp::L3,
            &sp::L4,
            &sp::L2_BACK,
            &sp::L3_BACK,
            &sp::L4_BACK,
            &sp::ALGAE_LOW,
            &sp::ALGAE_HIGH,
            &sp::STATION,
        ];
        for s in setpoints {
            for turn in [
                Turn {
                    from: -31.9,
                    to: 0.0,
                },
                Turn {
                    from: -158.2,
                    to: 0.0,
                },
                Turn {
                    from: 42.0,
                    to: 0.0,
                },
                Turn {
                    from: 0.0,
                    to: -90.0,
                },
                Turn {
                    from: 60.0,
                    to: -15.0,
                },
                Turn {
                    from: -5.0,
                    to: 3.0,
                },
            ] {
                for toward in [1.0, -1.0] {
                    for algae in [-1.0, field_constants::reef::HIGH_ALGAE_HEIGHT] {
                        for coral in [false, true] {
                            let f = rc::Facing {
                                toward_reef: toward,
                                algae_height: algae,
                                holding_coral: coral,
                            };
                            let mut a = s.state();
                            a.wrist = turn.from * DEG;
                            let mut swept = rc::Blocked::new();
                            rc::add_pose(&a, &f, &mut swept, rc::MARGIN_M);
                            rc::add_wrist_turn(&a, turn.to * DEG, &f, &mut swept, rc::MARGIN_M);
                            let step = if turn.to > turn.from { 1.0 } else { -1.0 };
                            let mut deg = turn.from;
                            while (deg - turn.to) * step <= 0.0 {
                                let mut at = a;
                                at.wrist = deg * DEG;
                                let mut blocked = rc::Blocked::new();
                                rc::add_pose(&at, &f, &mut blocked, rc::MARGIN_M);
                                let mut gap = -0.2;
                                while gap <= 1.0 {
                                    if rc::is_blocked(&blocked, gap) {
                                        checked += 1;
                                        assert!(
                                            rc::is_blocked(&swept, gap),
                                            "{} turn {} -> {} at {deg} toward {toward} algae {algae} gap {gap}",
                                            s.name,
                                            turn.from,
                                            turn.to
                                        );
                                    }
                                    gap += 0.003;
                                }
                                deg += step;
                            }
                        }
                    }
                }
            }
        }
        assert!(checked > 10000);
    }

    // Every reef scoring pose is clear of the reef's pipes and base at the standoff it scores
    // from (ReefClearance.h, the robot's keep-out), so the keep-out never stops the robot short
    // of it.
    #[test]
    fn scoring_poses_are_free_at_their_standoff() {
        use scoring_targets::CONTACT_GAP_M;
        struct Case {
            setpoint: &'static Setpoint,
            toward: f64, // +1: the reef in front, -1: behind
        }
        for c in [
            Case {
                setpoint: &sp::L2,
                toward: 1.0,
            },
            Case {
                setpoint: &sp::L3,
                toward: 1.0,
            },
            Case {
                setpoint: &sp::L4,
                toward: 1.0,
            },
            Case {
                setpoint: &sp::L2_BACK,
                toward: -1.0,
            },
            Case {
                setpoint: &sp::L3_BACK,
                toward: -1.0,
            },
            Case {
                setpoint: &sp::L4_BACK,
                toward: -1.0,
            },
        ] {
            let mut b = rc::Blocked::new();
            let facing = rc::Facing {
                toward_reef: c.toward,
                algae_height: -1.0,
                ..rc::Facing::default()
            };
            rc::add_pose(&c.setpoint.state(), &facing, &mut b, rc::POSE_MARGIN_M);
            let gap = c.setpoint.standoff_m + CONTACT_GAP_M;
            let free = rc::free_around(&b, gap);
            println!(
                "{:<8} gap {:.3} free [{:.3}, {:.3}]",
                c.setpoint.name, gap, free.lo, free.hi
            );
            assert!(!rc::is_blocked(&b, gap), "{}", c.setpoint.name);
        }
        // Stowed, the end effector reaches 0.28 m out past the front bumper, low (CAD stow): the
        // reef's base keeps the front that far off; nothing reaches past the back bumper.
        let (mut front, mut back) = (rc::Blocked::new(), rc::Blocked::new());
        let high = field_constants::reef::HIGH_ALGAE_HEIGHT;
        let facing = |toward: f64| rc::Facing {
            toward_reef: toward,
            algae_height: high,
            ..rc::Facing::default()
        };
        rc::add_pose(&sp::STOW.state(), &facing(1.0), &mut front, rc::MARGIN_M);
        rc::add_pose(&sp::STOW.state(), &facing(-1.0), &mut back, rc::MARGIN_M);
        assert!(!rc::is_blocked(&back, 0.0));
        expect_near!(rc::free_around(&front, 1.0).lo, 0.30, 0.03);
    }
}

mod superstructure_test {
    // The pivot counts as near its goal inside the band, and stays near until beyond it by the
    // hysteresis; a new goal far away is not near however near the last one was.
    #[test]
    fn pivot_near_has_hysteresis() {
        use robot::subsystems::arm::arm_setpoints as sp;
        use robot::subsystems::superstructure::Superstructure;
        let within = sp::PIVOT_NEAR_DEG;
        let far = within + (sp::PIVOT_FAR_DEG - sp::PIVOT_NEAR_DEG);
        assert!(Superstructure::pivot_near(false, within, within));
        assert!(!Superstructure::pivot_near(false, within + 0.5, within));
        assert!(Superstructure::pivot_near(true, far, within));
        assert!(!Superstructure::pivot_near(true, far + 0.5, within));
        assert!(!Superstructure::pivot_near(true, 60.0, within));
    }
}

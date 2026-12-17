//! `src/test/cpp/ScoringSideTest.cpp`: the rules RobotContainer applies each loop around the
//! superstructure, tested on their own: which end the arm scores from (scoring_side) and where
//! the robot is against the reef (reef_tracker).

use robot::subsystems::reef_clearance as rc;
use robot::subsystems::reef_tracker::ReefTracker;
use robot::subsystems::scoring_side;
use robot::subsystems::scoring_targets;
use robot::subsystems::superstructure::Goal;
use wpimath::{Pose2d, Rotation2d, Translation2d};

/// `EXPECT_NEAR(a, b, tol)`.
macro_rules! expect_near {
    ($a:expr, $b:expr, $tol:expr) => {{
        let (a, b, tol): (f64, f64, f64) = ($a, $b, $tol);
        assert!((a - b).abs() <= tol, "{} vs {} (tol {})", a, b, tol);
    }};
}

/// 0.6 m back from branch A of face 0, facing the reef (or, `turned`, with it behind).
fn near_the_reef(red: bool, turned: bool) -> Pose2d {
    let p = scoring_targets::branch_pose(0, true, 0.6, red, false);
    if turned {
        Pose2d::new(
            p.translation(),
            p.rotation() + Rotation2d::from_degrees(180.0),
        )
    } else {
        p
    }
}

fn level(goal: Goal, chosen_for: Goal, robot: Pose2d, red: bool) -> scoring_side::Inputs {
    scoring_side::Inputs {
        goal,
        chosen_for,
        back_side_now: false,
        auto_running: false,
        auto_back_side: false,
        aiming_or_scoring: false,
        robot,
        red,
    }
}

mod scoring_side_test {
    use super::*;

    #[test]
    fn a_level_scores_out_of_the_end_that_faces_the_reef_when_picked() {
        for red in [false, true] {
            assert_eq!(
                scoring_side::back_side(&level(
                    Goal::PrepL4,
                    Goal::Stow,
                    near_the_reef(red, false),
                    red
                )),
                Some(false)
            );
            assert_eq!(
                scoring_side::back_side(&level(
                    Goal::PrepL4,
                    Goal::Stow,
                    near_the_reef(red, true),
                    red
                )),
                Some(true)
            );
            // Picked already: kept however the robot turns while lining up.
            assert_eq!(
                scoring_side::back_side(&level(
                    Goal::PrepL4,
                    Goal::PrepL4,
                    near_the_reef(red, true),
                    red
                )),
                None
            );
        }
    }

    #[test]
    fn autos_choose_their_own_side() {
        let mut input = level(Goal::PrepL3, Goal::Stow, near_the_reef(false, false), false);
        input.auto_running = true;
        input.auto_back_side = true;
        assert_eq!(scoring_side::back_side(&input), Some(true));
        input.goal = Goal::PrepBarge;
        input.chosen_for = Goal::PrepBarge;
        input.aiming_or_scoring = true;
        assert_eq!(scoring_side::back_side(&input), Some(true));
    }

    #[test]
    fn other_goals_use_the_front() {
        for g in [
            Goal::Stow,
            Goal::PrepL1,
            Goal::IntakeStation,
            Goal::PrepProcessor,
        ] {
            assert_eq!(
                scoring_side::back_side(&level(g, Goal::Stow, near_the_reef(false, true), false)),
                Some(false)
            );
        }
    }

    #[test]
    fn the_barge_side_follows_the_net_with_a_deadband_and_holds_while_aiming() {
        let somewhere = Pose2d::new(Translation2d::new(8.0, 6.0), Rotation2d::from_degrees(0.0));
        let facing_net = scoring_targets::barge_pose(&somewhere, false, false).rotation();
        let at = |off_net_deg: f64| {
            Pose2d::new(
                somewhere.translation(),
                facing_net + Rotation2d::from_degrees(off_net_deg),
            )
        };
        let mut input = level(Goal::PrepBarge, Goal::Stow, at(0.0), false);
        assert_eq!(scoring_side::back_side(&input), Some(false));
        input.robot = at(180.0);
        assert_eq!(scoring_side::back_side(&input), Some(true));
        // Already the barge: 5 degrees past sideways keeps the side it has.
        input.chosen_for = Goal::PrepBarge;
        input.robot = at(95.0);
        input.back_side_now = false;
        assert_eq!(scoring_side::back_side(&input), Some(false));
        input.robot = at(85.0);
        input.back_side_now = true;
        assert_eq!(scoring_side::back_side(&input), Some(true));
        // Well past it, the side changes.
        input.robot = at(120.0);
        input.back_side_now = false;
        assert_eq!(scoring_side::back_side(&input), Some(true));
        // ...but not while the driver is aiming or scoring.
        input.aiming_or_scoring = true;
        assert_eq!(scoring_side::back_side(&input), None);
    }

    #[test]
    fn staged_algae_is_set_by_aligning_and_kept_for_that_intake() {
        assert_eq!(
            scoring_side::staged_algae(Goal::IntakeAlgaeGround, false, true),
            Some(true)
        );
        assert_eq!(
            scoring_side::staged_algae(Goal::IntakeAlgaeGround, false, false),
            None
        );
        assert_eq!(
            scoring_side::staged_algae(Goal::IntakeAlgaeGround, true, true),
            None
        );
        assert_eq!(
            scoring_side::staged_algae(Goal::Stow, false, true),
            Some(false)
        );
    }
}

mod reef_tracker_test {
    use super::*;

    const ALL: rc::Interval = rc::Interval { lo: -1e9, hi: 1e9 };

    #[test]
    fn measures_the_gap_to_the_nearest_face() {
        for red in [false, true] {
            let mut reef = ReefTracker::new();
            let v = reef.update(
                &scoring_targets::branch_pose(0, true, 0.3, red, false),
                red,
                false,
            );
            assert_eq!(v.face, 0);
            expect_near!(v.gap, 0.3 + scoring_targets::CONTACT_GAP_M, 0.01);
            assert!(v.near());
            expect_near!(v.facing.toward_reef, 1.0, 1e-6); // facing straight in
            assert!(v.facing.algae_height > 0.0);
        }
    }

    #[test]
    fn knocked_off_algae_is_forgotten_only_when_disabled() {
        let mut reef = ReefTracker::new();
        let pose = scoring_targets::branch_pose(0, true, 0.3, false, false);
        let v = reef.update(&pose, false, false);
        reef.algae_knocked_off(&v);
        assert!(reef.update(&pose, false, false).facing.algae_height < 0.0);
        // only that face
        assert!(
            reef.update(
                &scoring_targets::branch_pose(1, true, 0.3, false, false),
                false,
                false
            )
            .facing
            .algae_height
                > 0.0
        );
        assert!(reef.update(&pose, false, true).facing.algae_height > 0.0); // a new match
    }

    #[test]
    fn at_the_reef_the_drive_keeps_the_bumpers_off() {
        let mut reef = ReefTracker::new();
        let near = reef.update(
            &scoring_targets::branch_pose(0, true, 0.3, false, false),
            false,
            false,
        );
        let keep_out = ReefTracker::keep_out(&near, &ALL);
        assert!(keep_out.active);
        assert_eq!(keep_out.lo, ReefTracker::MIN_BUMPER_GAP_M);
        let far = reef.update(
            &scoring_targets::branch_pose(0, true, 2.0, false, false),
            false,
            false,
        );
        assert!(!ReefTracker::keep_out(&far, &ALL).active);
    }
}

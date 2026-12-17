//! `src/test/cpp/SuperstructureTest.cpp`: the whole robot program on the physics sim, driven by
//! the driver's controller: every button, the arm's sequencing, possession, scoring and the drive
//! features.
//!

mod superstructure_test {
    use frc::sim::XboxControllerSim as Xbox;
    use robot::{
        cpp, field_constants,
        harness::RobotHarness,
        robot_container::DriveMode,
        sim::physics_world::{self, Metrics},
        subsystems::{
            arm::{arm_kinematics as arm, arm_setpoints as sp},
            scoring_targets,
            superstructure::{ArmPhase, Goal, Rollers, Superstructure},
            swerve::swerve_constants,
        },
    };
    use wpimath::{Pose2d, Rotation2d, Transform2d, Translation2d};
    macro_rules! expect_near {
        ($a:expr,$b:expr,$e:expr) => {{
            let (a, b) = ($a, $b);
            assert!((a - b).abs() <= $e, "{a} vs {b}");
        }};
    }
    type Button = fn(&Xbox, bool);
    trait Tap {
        fn tap(&mut self, button: Button);
    }
    impl Tap for RobotHarness {
        fn tap(&mut self, button: Button) {
            button(self.driver(), true);
            self.step(1);
            button(self.driver(), false);
            self.step(1);
        }
    }
    fn backed_out(at: &Pose2d, back_in: bool) -> Pose2d {
        at.transform_by(&Transform2d::new(
            Translation2d::new(if back_in { 0.6 } else { -0.6 }, 0.0),
            Rotation2d::default(),
        ))
    }
    struct FieldRobot {
        h: RobotHarness,
    }
    impl FieldRobot {
        fn new(pose: Pose2d, red: bool) -> Self {
            let mut h = RobotHarness::new(red, true);
            h.c().drivetrain.reset_pose(&pose);
            h.teleop();
            h.step(10);
            Self { h }
        }
        fn ss(&mut self) -> &mut Superstructure {
            &mut self.h.c().superstructure
        }
        fn metrics(&self) -> Metrics {
            physics_world::with(|w| w.get_metrics())
        }
        fn teleport(&mut self, pose: Pose2d) {
            self.h.c().drivetrain.reset_pose(&pose);
            self.h.step(3);
        }
        fn step_until_at_goal(&mut self, seconds: f64) -> bool {
            self.h
                .step_until(|c| c.superstructure.at_goal(), (seconds / 0.02) as usize)
        }
        fn arm_then_in(&mut self, at: Pose2d, button: Button, seconds: f64, back_in: bool) -> bool {
            self.teleport(backed_out(&at, back_in));
            self.h.tap(button);
            let ok = self.step_until_at_goal(seconds);
            self.teleport(at);
            ok
        }
        fn score(&mut self) {
            self.h.driver().set_right_trigger_axis(1.);
            self.h.step(25);
            self.h.driver().set_right_trigger_axis(0.);
            self.h.step(10);
        }
    }
    const PRESS_A: Button = Xbox::set_a_button;
    const PRESS_B: Button = Xbox::set_b_button;
    const PRESS_X: Button = Xbox::set_x_button;
    const PRESS_Y: Button = Xbox::set_y_button;
    const PRESS_LEFT_STICK: Button = Xbox::set_left_stick_button;
    const PRESS_BACK: Button = Xbox::set_back_button;
    const POV_UP: Button = |c, v| c.set_pov(if v { 0 } else { -1 });
    const POV_RIGHT: Button = |c, v| c.set_pov(if v { 90 } else { -1 });
    const POV_DOWN: Button = |c, v| c.set_pov(if v { 180 } else { -1 });
    const POV_LEFT: Button = |c, v| c.set_pov(if v { 270 } else { -1 });

    #[test]
    fn boots_stowed_and_ignores_buttons_while_disabled() {
        let mut h = RobotHarness::new(false, false);
        h.step(5);
        for button in [PRESS_A, PRESS_Y, POV_UP, PRESS_LEFT_STICK] {
            h.tap(button);
        }
        h.step(5);
        let ss = &h.c().superstructure;
        assert_eq!(ss.get_goal(), Goal::Stow);
        assert_eq!(ss.get_arm_phase(), ArmPhase::Idle);
        assert!(!ss.has_coral());
    }

    #[test]
    fn preload_is_confirmed_by_the_rollers_on_the_field() {
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(3.0, 2.0, 0.0), false);
        assert!(r.ss().has_coral());
    }

    #[test]
    fn preload_is_cleared_when_the_end_effector_is_empty() {
        let mut h = RobotHarness::new(false, false); // empty carpet: no preload in the robot
        h.teleop();
        h.step(40);
        assert!(!&h.c().superstructure.has_coral());
    }

    #[test]
    fn each_level_button_scores_on_its_branch() {
        for (button, setpoint, goal, level) in [
            (PRESS_A, &sp::L1, Goal::PrepL1, 1),
            (PRESS_B, &sp::L2, Goal::PrepL2, 2),
            (PRESS_X, &sp::L3, Goal::PrepL3, 3),
            (PRESS_Y, &sp::L4, Goal::PrepL4, 4),
        ] {
            // (GH's algae rests on its L2 branches, in the way of a coral there: L2 goes on EF,
            // whose algae is the high one.)
            let at = scoring_targets::branch_pose(
                if level == 2 { 2 } else { 3 },
                true,
                setpoint.standoff_m,
                false,
                false,
            );
            let mut r = FieldRobot::new(backed_out(&at, false), false);
            assert!(r.arm_then_in(at, button, 2.5, false), "L{level}");
            assert_eq!(r.ss().get_goal(), goal, "L{level}");
            assert!(r.ss().ready_to_score(), "L{level}");
            r.score();
            assert_eq!(r.metrics().coral_scored[level - 1], 1, "L{level}");
            assert_eq!(r.metrics().arm_reef_hits, 0, "L{level}");
            assert!(!r.ss().has_coral());
            // Scored: the arm goes home by itself.
            assert_eq!(r.ss().get_goal(), Goal::Stow, "L{level}");
        }
    }

    // A reef algae rests on its face's branches at its level (the low one on L2, the high one on
    // L3): a coral let go there does not go on.
    #[test]
    fn a_coral_does_not_go_on_where_the_algae_sits() {
        let at = scoring_targets::branch_pose(3, true, sp::L2.standoff_m, false, false); // GH: low algae
        let mut r = FieldRobot::new(backed_out(&at, false), false);
        assert!(r.arm_then_in(at, PRESS_B, 2.5, false));
        r.score();
        assert_eq!(r.metrics().coral_scored[1], 0);
        assert_eq!(r.metrics().coral_blocked_by_algae, 1);
    }

    #[test]
    fn score_does_nothing_until_the_arm_is_there() {
        let at = scoring_targets::branch_pose(3, true, 0.0, false, false);
        let mut r = FieldRobot::new(backed_out(&at, false), false); // (-0.6 m)
        r.h.tap(PRESS_Y);
        r.h.driver().set_right_trigger_axis(1.0);
        r.h.step(10); // arm still swinging
        assert_ne!(r.ss().get_rollers(), Rollers::ScoringCoral);
        assert!(r.ss().has_coral());
        // Once it gets there (and the robot is in), the held trigger scores.
        r.step_until_at_goal(3.0);
        r.teleport(at);
        r.h.step_until(
            |_| physics_world::with(|w| w.get_metrics()).coral_scored[3] == 1,
            150,
        );
        assert_eq!(r.metrics().coral_scored[3], 1);
    }

    #[test]
    fn elevator_comes_in_before_the_pivot_swings() {
        let at = scoring_targets::branch_pose(3, true, 0.0, false, false);
        let mut r = FieldRobot::new(backed_out(&at, false), false);
        assert!(r.arm_then_in(at, PRESS_Y, 3.0, false));
        r.h.tap(PRESS_BACK); // L4 to stow
                             // Still at the reef: the whole arm waits (coming in, the end effector would slide down
                             // the elevator line through the reef algae).
        r.h.step(40);
        expect_near!(r.ss().measured().extension, sp::L4.extension_m, 0.03);
        expect_near!(r.ss().measured().pivot / arm::DEG, sp::L4.pivot_deg, 3.0);
        // Backed 0.5 m off the reef: now it swings home.
        r.teleport(scoring_targets::branch_pose(3, true, 0.5, false, false));
        let mut worst = 0.0;
        for _ in 0..100 {
            r.h.step(1);
            let m = r.ss().measured();
            // While the pivot is far from stowed and moving, the elevator must be in.
            if r.h.c().superstructure.pivot().velocity().abs() * 360.0 > 20.0
                && m.pivot / arm::DEG > 20.0
            {
                worst = cpp::max(worst, m.extension);
            }
        }
        assert!(worst < sp::SWING_START_EXTENSION_M + 0.03);
        assert_eq!(r.ss().get_goal(), Goal::Stow);
        assert!(r.ss().at_goal());
    }

    #[test]
    fn station_intake_loads_a_coral_and_stows() {
        let at = scoring_targets::branch_pose(3, true, 0.0, false, false);
        let mut r = FieldRobot::new(backed_out(&at, false), false);
        r.arm_then_in(at, PRESS_Y, 3.0, false);
        r.score();
        r.teleport(scoring_targets::station_pose(
            true,
            sp::STATION.standoff_m,
            false,
        ));
        r.h.driver().set_left_trigger_axis(1.0);
        r.h.step(2);
        assert_eq!(r.ss().get_goal(), Goal::IntakeStation);
        assert!(r.h.step_until(|c| c.superstructure.has_coral(), 100));
        r.h.step(2);
        assert_eq!(r.ss().get_goal(), Goal::Stow); // home with it, trigger still held
                                                   // In through the open end, stopped in the middle by the CANrange + encoder index.
        r.h.step(10);
        println!(
            "station coral offset {:.4}",
            physics_world::get().borrow_mut().held_coral_offset()
        );
        expect_near!(
            physics_world::get().borrow_mut().held_coral_offset(),
            0.0,
            0.015
        );
        r.h.driver().set_left_trigger_axis(0.0);
        r.h.step(5);
        assert_eq!(r.ss().get_goal(), Goal::Stow);
    }

    #[test]
    fn releasing_the_trigger_cancels_the_station_intake() {
        let at = scoring_targets::branch_pose(3, true, 0.0, false, false);
        let mut r = FieldRobot::new(backed_out(&at, false), false);
        r.arm_then_in(at, PRESS_Y, 3.0, false);
        r.score();
        r.h.driver().set_left_trigger_axis(1.0);
        r.h.step(10);
        r.h.driver().set_left_trigger_axis(0.0);
        r.h.step(2);
        assert_eq!(r.ss().get_goal(), Goal::Stow);
        assert!(!r.ss().has_coral());
    }

    #[test]
    fn ground_intake_picks_up_a_coral() {
        let at = scoring_targets::branch_pose(3, true, 0.0, false, false);
        let mut r = FieldRobot::new(backed_out(&at, false), false);
        r.arm_then_in(at, PRESS_Y, 3.0, false);
        r.score();
        physics_world::get().borrow_mut().place_coral(3.0, 6.6, 0.);
        r.teleport(Pose2d::from_xy_rad(2.20, 6.6, 0.0));
        r.h.driver().set_left_bumper_button(true);
        assert!(r.h.step_until(|c| c.superstructure.has_coral(), 100));
        r.h.driver().set_left_bumper_button(false);
        r.h.step(10);
        // In through the far end, stopped by the CANrange + encoder index in the middle.
        println!(
            "ground coral offset {:.4}",
            physics_world::get().borrow_mut().held_coral_offset()
        );
        expect_near!(
            physics_world::get().borrow_mut().held_coral_offset(),
            0.0,
            0.015
        );
        assert!(physics_world::get().borrow_mut().holds_coral());
        assert_eq!(r.ss().get_goal(), Goal::Stow);
    }

    #[test]
    fn reef_algae_to_processor_and_barge() {
        // GH low algae from 0.8 m out: the right bumper waits for the arm, then drives the
        // wheels onto the ball.
        let mut r = FieldRobot::new(
            scoring_targets::face_pose(3, sp::ALGAE_LOW.standoff_m + 0.8, false),
            false,
        );
        r.h.tap(POV_DOWN);
        r.h.driver().set_right_bumper_button(true);
        assert!(r.h.step_until(|c| c.superstructure.has_algae(), 200));
        r.h.driver().set_right_bumper_button(false);
        r.h.step(25);
        assert_eq!(r.ss().get_goal(), Goal::StowAlgae);
        r.teleport(scoring_targets::processor_pose(
            sp::PROCESSOR.standoff_m,
            false,
        ));
        r.h.tap(POV_RIGHT);
        assert!(r.step_until_at_goal(2.0));
        r.score();
        r.h.step(30);
        assert_eq!(r.metrics().algae_processor, 1);

        // IJ high algae, then the barge.
        r.teleport(scoring_targets::face_pose(
            4,
            sp::ALGAE_HIGH.standoff_m + 0.8,
            false,
        ));
        r.h.tap(POV_UP);
        r.h.driver().set_right_bumper_button(true);
        assert!(r.h.step_until(|c| c.superstructure.has_algae(), 200));
        r.h.driver().set_right_bumper_button(false);
        let barge = scoring_targets::barge_pose(&Pose2d::from_xy_rad(8.0, 6.0, 0.0), false, false);
        r.teleport(backed_out(&barge, false));
        r.h.tap(PRESS_LEFT_STICK);
        assert!(r.step_until_at_goal(2.5));
        r.teleport(barge);
        r.score();
        r.h.step(60);
        assert_eq!(r.metrics().algae_net, 1);
        assert_eq!(r.ss().get_goal(), Goal::Stow);
        assert_eq!(r.metrics().arm_hits, 0);
        assert_eq!(r.metrics().obstacle_hits, 0);
    }

    #[test]
    fn barge_switches_sides_and_aligns_for_a_rear_shot() {
        let mut r = FieldRobot::new(
            scoring_targets::face_pose(4, sp::ALGAE_HIGH.standoff_m + 0.8, false),
            false,
        );
        r.h.tap(POV_UP);
        r.h.driver().set_right_bumper_button(true);
        assert!(r.h.step_until(|c| c.superstructure.has_algae(), 200));
        r.h.driver().set_right_bumper_button(false);

        let near = Pose2d::from_xy_rad(7.05, 6.0, 0.0);
        r.teleport(near);
        r.h.tap(PRESS_LEFT_STICK);
        assert!(r.step_until_at_goal(2.5));
        assert!(!r.ss().back_side());

        let turned = Pose2d::new(near.translation(), Rotation2d::from_degrees(180.0));
        r.teleport(turned);
        assert!(r.ss().back_side());
        r.teleport(near);
        assert!(!r.ss().back_side());
        r.teleport(turned);
        assert!(r.ss().back_side());

        r.h.driver().set_right_bumper_button(true);
        r.h.driver().set_right_trigger_axis(1.0);
        assert!(r.h.step_until(
            |c| c.superstructure.get_rollers() == Rollers::ScoringAlgae,
            150
        ));
        assert!(r.h.step_until(
            |_| physics_world::with(|w| w.get_metrics()).algae_net == 1,
            200
        ));
        assert_eq!(r.metrics().arm_hits, 0);
        assert_eq!(r.metrics().obstacle_hits, 0);
    }

    #[test]
    fn barge_rim_strips_an_algae_from_the_rollers_on_contact() {
        let mut r = FieldRobot::new(
            scoring_targets::face_pose(4, sp::ALGAE_HIGH.standoff_m + 0.8, false),
            false,
        );
        let world = physics_world::get();
        r.h.tap(POV_UP);
        r.h.driver().set_right_bumper_button(true);
        assert!(r.h.step_until(|c| c.superstructure.has_algae(), 200));
        r.h.driver().set_right_bumper_button(false);
        r.teleport(Pose2d::new(
            Translation2d::new(7.05, 6.0),
            Rotation2d::from_degrees(180.0),
        ));
        r.h.tap(PRESS_LEFT_STICK);
        assert!(r.step_until_at_goal(2.5));
        assert!(world.borrow().holds_algae());

        // Place a prepared shot at the old, intersecting approach position, with the trigger
        // released.
        r.teleport(Pose2d::new(
            Translation2d::new(8.12, 6.0),
            Rotation2d::from_degrees(180.0),
        ));
        assert!(!world.borrow().holds_algae());
        assert!(r.metrics().obstacle_hits > 0);
        assert_eq!(r.metrics().algae_net, 0);
    }

    #[test]
    fn reef_algae_is_only_taken_when_the_wheels_touch_it() {
        // Arm at the low-algae pose with the wheels spinning, 8 cm short of the ball: nothing
        // happens.
        let at = scoring_targets::face_pose(3, sp::ALGAE_LOW.standoff_m + 0.08, false);
        let mut r = FieldRobot::new(backed_out(&at, false), false);
        assert!(r.arm_then_in(at, POV_DOWN, 3.0, false));
        r.h.step(50);
        assert!(!physics_world::get().borrow_mut().holds_algae());
        assert!(!r.ss().has_algae());
        // Drive the last 8 cm: the wheels touch it and pull it in.
        r.h.driver().set_right_bumper_button(true);
        assert!(r.h.step_until(|c| c.superstructure.has_algae(), 100));
        assert_eq!(r.metrics().arm_hits, 0);
    }

    #[test]
    fn ground_algae_and_eject() {
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(2.0, 6.0, 0.0), false);
        physics_world::get()
            .borrow_mut()
            .place_algae(2.0 + 0.4065 + 0.30 + 0.21, 6.0);
        r.h.step(20);
        r.h.tap(POV_LEFT);
        assert!(r.h.step_until(|c| c.superstructure.has_algae(), 120));
        // Right stick held: everything out.
        r.h.driver().set_right_stick_button(true);
        r.h.step(2);
        assert_eq!(r.ss().get_rollers(), Rollers::Ejecting);
        r.h.step(40);
        r.h.driver().set_right_stick_button(false);
        r.h.step(5);
        assert!(!r.ss().has_algae());
        assert!(!r.ss().has_coral());
        assert_eq!(r.ss().get_rollers(), Rollers::Idle);
    }

    #[test]
    fn driving_slows_down_with_the_arm_up() {
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(3.0, 2.0, 0.0), false);
        r.h.step(40); // back to stowed after sagging a little while disabled
        let down = r.h.c().arm_limited_max_speed();
        r.h.tap(PRESS_Y);
        r.step_until_at_goal(3.0);
        let up = r.h.c().arm_limited_max_speed();
        expect_near!(down, swerve_constants::MAX_SPEED, 1e-9);
        assert!(up < 0.45 * down);
        // Full stick forward with the arm at L4: the robot stays under the limit and stays
        // upright.
        r.h.driver().set_left_y(-1.0);
        r.h.step(100);
        r.h.driver().set_left_y(0.0);
        r.h.step(50);
        let m = r.metrics();
        assert!(!m.tipped_over);
        assert!(m.max_tilt_deg < 3.0);
    }

    #[test]
    fn full_stick_reversal_keeps_the_battery_up() {
        // The hardest the drivetrain pulls on the battery: full speed one way, then full stick
        // the other way. The drive motors' supply limit has to keep the bus well clear of a
        // brownout with headroom for the arm.
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(2.5, 1.5, 0.0), false);
        for _ in 0..3 {
            r.h.driver().set_left_y(-1.0);
            r.h.step(60);
            r.h.driver().set_left_y(1.0);
            r.h.step(60);
        }
        r.h.driver().set_left_y(0.0);
        r.h.step(30);
        assert_eq!(
            r.metrics().wall_hits + r.metrics().reef_hits + r.metrics().obstacle_hits,
            0,
            "the robot hit something, so this measured a stall, not the drive"
        );
        assert!(r.metrics().min_battery_volts > 8.0);
    }

    #[test]
    fn right_bumper_aligns_to_the_nearest_branch() {
        // Holding a coral at L4, 1 m off the GH face and 0.3 m to the side.
        let target = scoring_targets::branch_pose(3, true, 0.0, false, false);
        let mut r = FieldRobot::new(
            Pose2d::new(
                Translation2d::new(target.x() + 1.0, target.y() - 0.3),
                Rotation2d::from_degrees(170.0),
            ),
            false,
        );
        r.h.tap(PRESS_Y);
        r.h.driver().set_right_bumper_button(true);
        r.h.step(150);
        assert_eq!(r.h.c().get_drive_mode(), DriveMode::Align);
        let pose = physics_world::get().borrow_mut().true_pose();
        assert!(pose.translation().distance(&target.translation()) < 0.05);
        assert!((pose.rotation() - target.rotation()).degrees().abs() < 3.0);
        r.h.driver().set_right_bumper_button(false);
        r.score();
        assert_eq!(r.metrics().coral_scored[3], 1);
        assert_eq!(r.metrics().reef_hits, 0);
    }

    #[test]
    fn loop_time_is_well_under_budget() {
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(3.0, 2.0, 0.0), false);
        let mut samples = Vec::new();
        for i in 0..102 {
            if i < 2 {
                PRESS_Y(r.h.driver(), i == 0);
            }
            let start = std::time::Instant::now();
            r.h.step(1);
            samples.push(start.elapsed().as_micros());
        }
        samples.sort_unstable();
        assert!(samples[(0.95 * samples.len() as f64) as usize] < 15000);
    }

    #[test]
    fn holding_the_align_button_after_a_pickup_does_not_drive_off() {
        // Grab the CD low algae with the right bumper held, and keep holding it: once the algae
        // is in (goal STOW_ALGAE) there is nowhere to align to, so the robot stays put instead
        // of heading off.
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(3.0, 2.0, 0.0), false);
        r.h.tap(POV_DOWN);
        r.h.driver().set_right_bumper_button(true);
        r.h.step(200);
        r.h.driver().set_right_bumper_button(false);
        assert!(r.ss().has_algae());
        assert_eq!(r.ss().get_goal(), Goal::StowAlgae);
        assert_eq!(r.metrics().reef_hits, 0);
        let expected = scoring_targets::face_pose(1, sp::ALGAE_LOW.standoff_m, false);
        assert!(
            physics_world::get()
                .borrow_mut()
                .true_pose()
                .translation()
                .distance(&expected.translation())
                < 0.1
        );
    }

    // Disabled pending the staged-coral pickup design (push over vs a dedicated preset).
    #[test]
    #[ignore = "DISABLED_ in C++ pending staged coral pickup design"]
    fn staged_coral_is_pushed_over_and_taken_off_the_carpet() {
        // Eject the preload well away, then face the middle staged coral from the reef side,
        // 1.6 m out.
        let (x, y) = (field_constants::staged::X, field_constants::staged::Y[1]);
        let mut r = FieldRobot::new(Pose2d::from_xy_rad(x + 1.6, y - 1.0, 0.0), false);
        r.h.driver().set_right_stick_button(true);
        r.h.step(50);
        r.h.driver().set_right_stick_button(false);
        r.h.step(15);
        assert!(!r.ss().has_coral());
        r.teleport(Pose2d::new(
            Translation2d::new(x + 1.6, y),
            Rotation2d::from_degrees(180.0),
        ));
        // Ground intake (left bumper) and drive slowly through it (field-centric: toward the
        // blue wall).
        r.h.driver().set_left_bumper_button(true);
        r.h.step(30);
        r.h.driver().set_left_y(0.15);
        assert!(r.h.step_until(|c| c.superstructure.has_coral(), 250));
        r.h.driver().set_left_y(0.0);
        r.h.driver().set_left_bumper_button(false);
        r.h.step(15);
        assert_eq!(r.ss().get_goal(), Goal::Stow);
        expect_near!(
            physics_world::get().borrow_mut().held_coral_offset(),
            0.0,
            0.015
        );
        let pushed_over = r
            .metrics()
            .hits
            .iter()
            .any(|hit| hit.contains("knocked over by the end effector"));
        assert!(pushed_over);
        assert_eq!(r.metrics().arm_hits, 0);
    }

    #[test]
    fn scores_l2_to_l4_over_the_back_out_of_the_far_end() {
        for (button, setpoint, level) in [
            (PRESS_B, &sp::L2_BACK, 2),
            (PRESS_X, &sp::L3_BACK, 3),
            (PRESS_Y, &sp::L4_BACK, 4),
        ] {
            // The robot's back to the GH face: the level button picks the back-side pose.
            let at = scoring_targets::branch_pose(3, true, setpoint.standoff_m, false, true);
            let mut r = FieldRobot::new(backed_out(&at, true), false);
            assert!(r.arm_then_in(at, button, 3.5, true), "L{level}");
            assert!(r.ss().back_side(), "L{level}");
            r.score();
            r.h.step(20);
            assert_eq!(r.metrics().coral_scored[level - 1], 1, "L{level}");
            assert_eq!(r.metrics().arm_reef_hits, 0, "L{level}");
            assert_eq!(r.metrics().arm_hits, 0, "L{level}");
            assert!(!r.metrics().tipped_over);
        }
    }

    #[test]
    fn misaligned_rear_l4_coral_stops_at_the_post() {
        let at = scoring_targets::branch_pose(3, true, sp::L4_BACK.standoff_m, false, true);
        let off = Pose2d::new(Translation2d::new(at.x(), at.y() + 0.045), at.rotation());
        let mut r = FieldRobot::new(backed_out(&off, true), false);
        assert!(r.arm_then_in(off, PRESS_Y, 3.5, true));
        r.score();
        assert_eq!(r.metrics().coral_scored[3], 0);
        assert!(r.metrics().arm_reef_hits > 0);
        assert!(physics_world::get().borrow_mut().holds_coral());
    }
}

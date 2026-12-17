//! `src/test/cpp/ArmReachTest.cpp`: the extension limit's planner (ArmReach.h) on its own: what
//! it lets the elevator and wrist do next from a given arm state.

use robot::cpp;
use robot::subsystems::arm::arm_kinematics::{self as arm, ArmState, DEG};
use robot::subsystems::arm::arm_reach;
use robot::subsystems::arm::arm_setpoints as sp;

fn asking(now: ArmState, to: ArmState) -> arm_reach::Request {
    arm_reach::Request {
        now,
        pivot_velocity: 0.0,
        pivot_target: to.pivot,
        extension: to.extension,
        wrist_target: to.wrist,
        goal_wrist: to.wrist,
        rear_barge: false,
        holding_algae: false,
    }
}

mod arm_reach_test {
    use super::*;

    #[test]
    fn the_elevator_is_never_sent_past_the_limit_where_the_arm_is() {
        let mut pivot_deg = 0.0;
        while pivot_deg <= 140.0 {
            let mut wrist_deg = -190.0;
            while wrist_deg <= 60.0 {
                let now = ArmState::new(pivot_deg * DEG, 0.3, wrist_deg * DEG);
                let plan = arm_reach::next(&asking(
                    now,
                    ArmState::new(now.pivot, arm::MAX_EXTENSION_M, now.wrist),
                ));
                // (A pose over the limit even with the elevator in gets the elevator all the way in.)
                let legal = cpp::max(
                    0.0,
                    arm::max_legal_extension(now.pivot, now.wrist, sp::REACH_MARGIN_M),
                );
                assert!(
                    plan.extension <= legal + 1e-9,
                    "pivot {pivot_deg} wrist {wrist_deg}: {} > {legal}",
                    plan.extension
                );
                assert!(plan.extension >= 0.0);
                wrist_deg += 25.0;
            }
            pivot_deg += 10.0;
        }
    }

    #[test]
    fn every_pose_held_still_keeps_its_wrist_and_as_much_elevator_as_is_legal() {
        for s in [
            &sp::STOW,
            &sp::L2,
            &sp::L3,
            &sp::L4,
            &sp::L4_BACK,
            &sp::STATION,
            &sp::ALGAE_LOW,
            &sp::ALGAE_HIGH,
            &sp::BARGE,
        ] {
            let pose = s.state();
            let plan = arm_reach::next(&asking(pose, pose));
            assert!((plan.wrist - pose.wrist).abs() <= 1e-9, "{}", s.name);
            let legal = cpp::max(
                0.0,
                arm::max_legal_extension(pose.pivot, pose.wrist, sp::REACH_MARGIN_M),
            );
            let want = cpp::min(pose.extension, legal);
            assert!(
                (plan.extension - want).abs() <= 1e-9,
                "{}: {} vs {want}",
                s.name,
                plan.extension
            );
        }
    }

    #[test]
    fn a_wrist_turn_that_would_reach_too_far_waits_while_the_elevator_is_out() {
        // The arm low with the elevator out, asked for a wrist angle the end effector could not
        // reach with the elevator where it is: the wrist stops short of it, and what it does turn
        // to fits.
        let mut cases = 0;
        let mut pivot_deg = 10.0;
        while pivot_deg <= 60.0 {
            let now = ArmState::new(pivot_deg * DEG, 0.25, 0.0);
            let room = arm::max_legal_extension(now.pivot, now.wrist, sp::REACH_MARGIN_M);
            if room < now.extension {
                pivot_deg += 10.0;
                continue; // already over with the wrist where it is
            }
            let mut deg = -200.0;
            while deg <= 60.0 {
                let target = deg * DEG;
                if arm::max_legal_extension(now.pivot, target, sp::REACH_MARGIN_M)
                    >= now.extension - 0.05
                {
                    deg += 5.0;
                    continue;
                }
                let plan = arm_reach::next(&asking(
                    now,
                    ArmState::new(now.pivot, now.extension, target),
                ));
                assert!(plan.wrist != target, "pivot {pivot_deg} wrist target {deg}");
                cases += 1;
                deg += 5.0;
            }
            pivot_deg += 10.0;
        }
        assert!(cases > 0, "no blocked turn found to try");
    }

    #[test]
    fn the_rear_barge_shot_keeps_the_carriage_low_until_the_wrist_is_up() {
        let barge = sp::BARGE_BACK.state();
        let mut request = asking(
            ArmState::new(
                barge.pivot,
                sp::ALGAE_HIGH.extension_m,
                barge.wrist - 60.0 * DEG,
            ),
            barge,
        );
        request.rear_barge = true;
        assert!(arm_reach::next(&request).extension <= sp::ALGAE_HIGH.extension_m + 1e-9);
        request.now.wrist = barge.wrist; // turned up
        assert!(arm_reach::next(&request).extension > sp::ALGAE_HIGH.extension_m);
    }
}

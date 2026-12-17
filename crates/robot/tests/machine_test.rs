//! `src/test/cpp/MachineTest.cpp`: the generated state machines on their own (no robot): inputs
//! the model check flags, replayed.

use mayhem_project::end_effector as ee;

/// Superstructure clears the driver's buttons while disabled, but the machine must not depend on
/// that: disabled wins, and one loop settles in Idle instead of flickering Idle -> X -> Idle.
fn expect_disabled_settles_idle(request: impl Fn(&mut ee::Machine)) {
    let mut m = ee::Machine::new();
    m.inputs_mut().enabled = false;
    m.inputs_mut().arm_at_goal = true;
    m.inputs_mut().coral_score_pose = true;
    m.inputs_mut().algae_score_pose = true;
    request(&mut m);
    assert!(m.settle(0.02) < mayhem::DEFAULT_SETTLE_STEPS);
    assert_eq!(m.current(), ee::State::Idle);
}

mod end_effector_machine_test {
    use super::*;

    #[test]
    fn eject_held_while_disabled_settles_idle() {
        expect_disabled_settles_idle(|m| m.inputs_mut().eject_held = true);
    }

    #[test]
    fn intake_goals_while_disabled_settle_idle() {
        expect_disabled_settles_idle(|m| m.inputs_mut().want_coral = true);
        expect_disabled_settles_idle(|m| m.inputs_mut().want_algae = true);
    }

    #[test]
    fn scoring_while_disabled_settles_idle() {
        expect_disabled_settles_idle(|m| {
            m.inputs_mut().score_held = true;
            m.inputs_mut().has_coral = true;
        });
        expect_disabled_settles_idle(|m| {
            m.inputs_mut().auto_score = true;
            m.inputs_mut().has_algae = true;
        });
    }
}

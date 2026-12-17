//! `subsystems/ScoringSide.h` + `ScoringSide.cpp`.
//!
//! Which end of the robot the arm scores out of, and whether a ground algae is the one on a staged
//! coral: rules that depend on where the robot is and what the driver holds, not on the arm.
//! Pure functions; RobotContainer applies them each loop (Superstructure::set_back_side,
//! set_staged_algae).

use crate::subsystems::scoring_targets;
use crate::subsystems::superstructure::Goal;
use wpimath::Pose2d;

/// Within about 10 degrees of sideways to the net the barge side does not change (cos 80 deg).
pub const BARGE_SIDE_DEADBAND: f64 = 0.17;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inputs {
    pub goal: Goal,
    /// The goal the side was last chosen for: a different goal is a new choice.
    pub chosen_for: Goal,
    pub back_side_now: bool,
    pub auto_running: bool,
    /// What the auto asked for (prepL4Back, bargeBack, ...).
    pub auto_back_side: bool,
    /// Barge only: the driver is aligning or scoring, so the side must not flip under them.
    pub aiming_or_scoring: bool,
    pub robot: Pose2d,
    pub red: bool,
}

/// The side to score from, or `None` to keep the one there is.
///  - L2-L4: over the back if the reef is behind the robot when the level is picked, then kept
///    (the arm never flips while lining up). Autos say which side they want.
///  - Barge: the end that faces the net, with a deadband around sideways; held while aiming or
///    scoring. Autos say which side.
///  - Anything else: the front.
pub fn back_side(input: &Inputs) -> Option<bool> {
    let level =
        input.goal == Goal::PrepL2 || input.goal == Goal::PrepL3 || input.goal == Goal::PrepL4;
    let new_goal = input.goal != input.chosen_for;
    if input.goal == Goal::PrepBarge {
        if input.auto_running {
            return Some(input.auto_back_side);
        }
        if !new_goal && input.aiming_or_scoring {
            return None;
        }
        let facing_net = scoring_targets::barge_pose(&input.robot, input.red, false).rotation();
        let forward = (input.robot.rotation() - facing_net).cos();
        let threshold = if input.back_side_now {
            BARGE_SIDE_DEADBAND
        } else {
            -BARGE_SIDE_DEADBAND
        };
        return Some(forward < if new_goal { 0.0 } else { threshold });
    }
    if level {
        if !new_goal {
            return None;
        }
        return Some(if input.auto_running {
            input.auto_back_side
        } else {
            scoring_targets::reef_is_behind(&input.robot, input.red)
        });
    }
    Some(false)
}

/// Ground algae taken off a staged coral (its algae, not the carpet's): set once the driver lines
/// up on one (right bumper with a target), kept for the rest of that intake so letting go of the
/// bumper never lowers the end effector onto the coral, cleared with any other goal. `None`: keep.
pub fn staged_algae(goal: Goal, auto_running: bool, aligning: bool) -> Option<bool> {
    if goal != Goal::IntakeAlgaeGround {
        return Some(false);
    }
    if !auto_running && aligning {
        return Some(true);
    }
    None
}

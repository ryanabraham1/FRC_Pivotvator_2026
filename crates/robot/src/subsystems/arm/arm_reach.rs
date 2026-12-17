//! `subsystems/arm/ArmReach.h` + `ArmReach.cpp`: the extension limit's planner.
//!
//! 2025 G415 / R105: nothing more than 18 in beyond the frame perimeter
//! ([`MAX_REACH_M`](super::arm_kinematics::MAX_REACH_M)). Each loop this works out where the
//! elevator and wrist may go next so the end effector stays inside.
//!
//! The elevator is the joint that takes the end effector out, so it is held to what the pivot and
//! wrist allow: where they are now, where the pivot will be in a moment
//! ([`REACH_LOOKAHEAD_S`](super::arm_setpoints::REACH_LOOKAHEAD_S)), and across the wrist's next
//! stretch toward its target. The wrist only turns as far as fits with the elevator and pivot
//! where they are: it waits for the elevator to come in and for the pivot to swing to where the
//! turn fits. With the elevator in and the pivot flat, arrived, or on its way to nowhere the turn
//! fits, there is nothing to wait for, and the wrist goes. Turning down to a ground pose and back
//! up, the end effector's far corner sweeps 19.5 in out by the CAD outline, for about a tenth of
//! a second. No order of the joints avoids that: the wrist axis is 6 in outside the frame with
//! the pivot down, and the corner is 13 in from it.
//!
//! Pure: no robot state. Superstructure::ApplyArm calls it and sends the result to the joints.
//!
//! Units: radians and metres in [`Request`] / [`Plan`]; the `..._DEG` constants are degrees,
//! converted with `* DEG` exactly where the C++ multiplies by `arm::kDeg`.

use super::arm_kinematics::{self as arm, ArmState, DEG};
use super::arm_setpoints as sp;
use super::wrist_constants as wrist;
use crate::cpp;

/// The wrist's turn is checked in steps of this (deg).
pub const WRIST_STEP_DEG: f64 = 2.0;
/// Points along the pivot's way where a blocked turn might fit.
pub const TURN_FIT_SAMPLES: i32 = 6;
/// Least-reach search around the wrist target: +/- this many steps of [`WRIST_STEP_DEG`].
pub const LEAST_REACH_STEPS: i32 = 20;
/// A nearby wrist angle replaces the target only if it reaches at least this much less (m).
pub const LEAST_REACH_GAIN_M: f64 = 0.002;
/// The elevator's limit is checked at this many points across the wrist's next stretch.
pub const STRETCH_SAMPLES: i32 = 4;
/// Rear barge: the elevator stays at the high-algae height until the loaded wrist is within this
/// of its goal (deg), so it turns up before the carriage rises.
pub const REAR_BARGE_WRIST_DEG: f64 = 18.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Request {
    /// The arm as measured (rad, m).
    pub now: ArmState,
    /// Pivot velocity (rad/s), for where it will be in a moment.
    pub pivot_velocity: f64,
    /// Where the pivot is going (rad), and where the elevator (m) and wrist (rad) are asked to.
    pub pivot_target: f64,
    pub extension: f64,
    pub wrist_target: f64,
    /// The goal pose's wrist (rad); only the rear barge reads it.
    pub goal_wrist: f64,
    pub rear_barge: bool,
    pub holding_algae: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Plan {
    /// What to command this loop: the elevator (m, inside the limit) and the wrist (rad).
    pub extension: f64,
    pub wrist: f64,
}

/// Where the elevator and wrist may go this loop.
pub fn next(r: &Request) -> Plan {
    let now = &r.now;
    let pivot_target = r.pivot_target;
    let wrist_target = r.wrist_target;
    let mut extension = r.extension;
    let pivot_ahead = now.pivot + r.pivot_velocity * sp::REACH_LOOKAHEAD_S;
    if r.rear_barge && (now.wrist - r.goal_wrist).abs() > REAR_BARGE_WRIST_DEG * DEG {
        // The loaded wrist has to turn up before the carriage can rise at the rear shot.
        extension = cpp::min(extension, sp::ALGAE_HIGH.extension_m);
    }
    let elevator_in = now.extension <= sp::REACH_ELEVATOR_IN_M;
    let pivot_arrived = (now.pivot - pivot_target).abs() < sp::REACH_PIVOT_ARRIVED_DEG * DEG;
    let mut turn_to = now.wrist;
    let step = (if wrist_target > now.wrist {
        WRIST_STEP_DEG
    } else {
        -WRIST_STEP_DEG
    }) * DEG;
    let mut blocked = false;
    while turn_to != wrist_target {
        let next = if (wrist_target - turn_to).abs() <= step.abs() {
            wrist_target
        } else {
            turn_to + step
        };
        let room = arm::max_legal_extension(
            now.pivot,
            next,
            if elevator_in { 0.0 } else { sp::REACH_MARGIN_M },
        );
        if room
            < (if elevator_in {
                -arm::REACH_TOLERANCE_M
            } else {
                now.extension - 0.01
            })
        {
            blocked = true;
            break;
        }
        turn_to = next;
    }
    // Waiting for the pivot only helps if the turn fits somewhere on the pivot's way.
    let mut fits_on_the_way = false;
    if blocked && elevator_in {
        let stuck = if (wrist_target - turn_to).abs() <= step.abs() {
            wrist_target
        } else {
            turn_to + step
        };
        let mut k = 1;
        while k <= TURN_FIT_SAMPLES && !fits_on_the_way {
            fits_on_the_way = arm::max_legal_extension(
                now.pivot + (pivot_target - now.pivot) * k as f64 / TURN_FIT_SAMPLES as f64,
                stuck,
                0.0,
            ) >= -arm::REACH_TOLERANCE_M;
            k += 1;
        }
    }
    if blocked
        && elevator_in
        && (pivot_arrived || !fits_on_the_way || now.pivot < sp::REACH_FLAT_PIVOT_DEG * DEG)
    {
        turn_to = wrist_target;
    } else if !blocked
        && elevator_in
        && !pivot_arrived
        && arm::max_legal_extension(pivot_ahead, wrist_target, 0.0) < -arm::REACH_TOLERANCE_M
    {
        // At its target already, but where the pivot is taking it that is over the limit: the
        // angle nearby that reaches least, until the pivot is through.
        let mut best = arm::reach_beyond_frame(&ArmState::new(pivot_ahead, 0.0, wrist_target));
        for k in -LEAST_REACH_STEPS..=LEAST_REACH_STEPS {
            let w = cpp::clamp(
                wrist_target + k as f64 * WRIST_STEP_DEG * DEG,
                wrist::MIN_ROTATIONS * 2.0 * std::f64::consts::PI,
                wrist::MAX_ROTATIONS * 2.0 * std::f64::consts::PI,
            );
            let reach = arm::reach_beyond_frame(&ArmState::new(pivot_ahead, 0.0, w));
            if reach < best - LEAST_REACH_GAIN_M
                && arm::end_effector_clearance(&ArmState::new(pivot_ahead, 0.0, w), r.holding_algae)
                    >= sp::SWING_CLEARANCE_M
                && arm::end_effector_clearance(&ArmState::new(now.pivot, 0.0, w), r.holding_algae)
                    >= sp::SWING_CLEARANCE_M
            {
                best = reach;
                turn_to = w;
            }
        }
    }
    let mut limit = arm::MAX_EXTENSION_M;
    let stretch = cpp::clamp(
        wrist_target - now.wrist,
        -sp::REACH_WRIST_AHEAD_DEG * DEG,
        sp::REACH_WRIST_AHEAD_DEG * DEG,
    );
    for pivot in [now.pivot, pivot_ahead] {
        for k in 0..=STRETCH_SAMPLES {
            limit = cpp::min(
                limit,
                arm::max_legal_extension(
                    pivot,
                    now.wrist + stretch * k as f64 / STRETCH_SAMPLES as f64,
                    sp::REACH_MARGIN_M,
                ),
            );
        }
    }
    Plan {
        extension: cpp::max(0.0, cpp::min(extension, limit)),
        wrist: turn_to,
    }
}

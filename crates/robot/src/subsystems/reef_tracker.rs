//! `subsystems/ReefTracker.h` + `ReefTracker.cpp`.
//!
//! Where the robot is against its alliance's reef, for the arm's reef keep-out
//! (Superstructure::set_reef_context) and the drive's (Drivetrain::SetReefKeepOut). It also
//! remembers which faces' algae the arm has knocked off, so the arm's later moves are not planned
//! around an algae that is gone. That memory lasts until the robot is disabled (a new match).

use crate::cpp;
use crate::field_constants::reef;
use crate::subsystems::reef_clearance as rc;
use crate::subsystems::scoring_targets;
use crate::subsystems::swerve::drive_api::KeepOut;
use wpimath::Pose2d;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    /// Bumper gap to the nearest face (m) and that face (0..5).
    pub gap: f64,
    pub face: i32,
    /// The face's outward normal (rad, field frame).
    pub normal: f64,
    pub facing: rc::Facing,
}

impl View {
    pub fn near(&self) -> bool {
        self.gap < ReefTracker::NEAR_M
    }
}

#[derive(Clone, Debug, Default)]
pub struct ReefTracker {
    algae_gone: [bool; 6],
}

impl ReefTracker {
    /// Closer than this (bumper gap, m) the robot is "at" the reef: the keep-out is on.
    pub const NEAR_M: f64 = 1.0;
    /// At the reef the drive keeps the bumpers at least this far off it (m). Scoring poses stand
    /// scoring_targets::CONTACT_GAP_M (2 cm) off.
    pub const MIN_BUMPER_GAP_M: f64 = 0.012;

    pub fn new() -> Self {
        Self::default()
    }

    /// The reef as seen from `robot` now. Forgets knocked-off algae while disabled.
    pub fn update(&mut self, robot: &Pose2d, red: bool, disabled: bool) -> View {
        if disabled {
            self.algae_gone = [false; 6];
        }
        let gap = scoring_targets::reef_bumper_gap(robot, red);
        let face = scoring_targets::nearest_reef_face(robot, red);
        let normal = reef::face_normal(face, red);
        let mut facing = rc::Facing {
            // Into the reef is against the face's outward normal.
            toward_reef: -(robot.rotation().radians() - normal).cos(),
            algae_height: if reef::HIGH_ALGAE[face as usize] {
                reef::HIGH_ALGAE_HEIGHT
            } else {
                reef::LOW_ALGAE_HEIGHT
            },
            ..rc::Facing::default()
        };
        if self.algae_gone[face as usize] {
            facing.algae_height = -1.0;
        }
        View {
            gap,
            face,
            normal,
            facing,
        }
    }

    /// The arm has gone through the near face's algae: from now on it is gone.
    pub fn algae_knocked_off(&mut self, view: &View) {
        self.algae_gone[view.face as usize] = true;
    }

    /// The drive's keep-out for the arm's free stretch of gaps `free`.
    pub fn keep_out(v: &View, free: &rc::Interval) -> KeepOut {
        let near = v.near();
        KeepOut {
            active: near,
            nx: v.normal.cos(),
            ny: v.normal.sin(),
            gap: v.gap,
            lo: if near {
                cpp::max(free.lo, Self::MIN_BUMPER_GAP_M)
            } else {
                free.lo
            },
            hi: free.hi,
            plan_for_goal: false,
        }
    }
}

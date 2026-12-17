//! `AutoAlign.h` + `AutoAlign.cpp`.
//!
//! Auto-align (right bumper held): drives to the superstructure goal's target, which is the
//! nearest branch for a level, the nearest reef face for algae, the nearest coral station, the
//! processor, or the barge spot (scoring_targets::for).
//!
//! It comes in square: from off to the side of the target's lane it first goes to a point backed
//! out along the target's heading, so the straight line in never clips the reef or a station
//! corner. Until the arm has reached its goal it waits back in the lane wherever the arm still
//! needs room; once in with the arm set it commits and stays in.
//!
//! Ownership: the C++ holds a `FieldObject2d*` owned by the dashboard's Field2d; here AutoAlign
//! owns the field object ([`AutoAlign::field_object`]).

use crate::platform::logging::Output;
use crate::platform::FieldObject2d;
use crate::subsystems::scoring_targets;
use crate::subsystems::superstructure::{Goal, Superstructure};
use crate::subsystems::swerve::drive_api::DriveApi;
use crate::subsystems::swerve::swerve_constants::align;
use wpimath::{Pose2d, Rotation2d, Transform2d, Translation2d};

pub struct AutoAlign {
    field_object: FieldObject2d,
    target: Option<Pose2d>,
    /// The target is backed into (station, reef back side): its outside is ahead of it.
    back_in: bool,
    /// Driven in with the arm at its goal: no more waiting back for the arm on this target.
    committed: bool,
    aligned: bool,
    target_name_log: Output<String>,
    aligned_log: Output<bool>,
}

impl AutoAlign {
    /// `field_object`: where the target is drawn on the dashboard field.
    pub fn new(field_object: FieldObject2d) -> Self {
        AutoAlign {
            field_object,
            target: None,
            back_in: false,
            committed: false,
            aligned: false,
            target_name_log: Output::new("AutoAlign/TargetName"),
            aligned_log: Output::new("AutoAlign/Aligned"),
        }
    }

    pub fn field_object(&self) -> &FieldObject2d {
        &self.field_object
    }

    /// Picks the target for the goal as it is now. Call once per loop.
    pub fn update_target(&mut self, ss: &Superstructure, robot: &Pose2d, red: bool) {
        let target =
            scoring_targets::r#for(ss.get_goal(), ss.has_coral(), robot, red, ss.back_side());
        let Some(target) = target else {
            self.target = None;
            self.target_name_log.set("");
            self.field_object.set_poses(&[]);
            return;
        };
        if self.target.is_none()
            || self.back_in != target.back_in
            || self
                .target
                .is_some_and(|t| t.translation().distance(&target.pose.translation()) > 0.05)
        {
            self.committed = false; // a new target
        }
        self.target = Some(target.pose);
        self.back_in = target.back_in;
        self.target_name_log.set(target.name);
        self.field_object.set_pose(target.pose);
    }

    /// The pose the right bumper drives to right now, if the goal has one.
    pub fn target(&self) -> &Option<Pose2d> {
        &self.target
    }
    /// Last loop's drive reached the target (within drive_to_pose's tolerances).
    pub fn aligned(&self) -> bool {
        self.aligned
    }

    /// One loop of driving to the target (target() must be set), at most `max_speed` m/s.
    pub fn drive(
        &mut self,
        drive: &mut dyn DriveApi,
        ss: &Superstructure,
        max_speed: f64,
        red: bool,
    ) {
        let target = self.target.expect("AutoAlign::drive without a target");
        let pose = drive.pose();
        let rel = (pose.translation() - target.translation()).rotate_by(-target.rotation());
        // Outward from the target (away from the reef / station / wall), in its own frame: behind
        // it when the robot faces in, ahead of it when it backs in.
        let outward = if self.back_in { 1.0 } else { -1.0 };
        let out = outward * rel.x();
        let backed_out = |distance: f64| {
            target.transform_by(&Transform2d::new(
                Translation2d::new(outward * distance, 0.0),
                Rotation2d::default(),
            ))
        };
        let high_algae = ss.get_goal() == Goal::IntakeAlgaeHigh;
        // High algae: room for the elevator to pass the branch tips before driving in.
        const HIGH_ALGAE_WAIT_M: f64 = 0.30;
        let arm_wait_distance = if high_algae {
            HIGH_ALGAE_WAIT_M
        } else {
            align::ARM_WAIT_DISTANCE
        };
        let arm_ready = if high_algae {
            ss.near_goal()
        } else {
            ss.at_goal()
        };
        let in_lane = out > -0.05 && rel.y().abs() < align::LANE_HALF_WIDTH;
        if !in_lane && pose.translation().distance(&target.translation()) > 0.10 {
            drive.drive_to_pose(
                &backed_out(align::APPROACH_DISTANCE),
                max_speed,
                align::MAX_OMEGA,
                0.08,
                0.1,
            );
            self.aligned = false;
        } else if !self.committed
            && !arm_ready
            && (high_algae
                || (out < arm_wait_distance
                    && scoring_targets::reef_bumper_gap(&target, red) > 0.5))
        {
            // Wait in the lane for the arm to clear the structure (the reef keep-out also limits
            // the approach as the arm passes the pipes).
            drive.drive_to_pose(
                &backed_out(arm_wait_distance),
                max_speed,
                align::MAX_OMEGA,
                0.025,
                0.03,
            );
            self.aligned = false;
        } else {
            self.aligned = drive.drive_to_pose(&target, max_speed, align::MAX_OMEGA, 0.025, 0.03);
            // In with the arm set: stay in while the arm finishes (lowering onto a staged coral,
            // say) instead of backing out to wait again.
            if ss.at_goal() && out < align::COMMIT_DISTANCE {
                self.committed = true;
            }
        }
        self.aligned_log.set(self.aligned);
    }

    /// The driver has the drive: the next align starts over.
    pub fn release(&mut self) {
        self.aligned = false;
        self.aligned_log.set(false);
        self.committed = false;
    }
}

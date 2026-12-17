//! `mayhem/sim/wpilib_apriltag.hpp`: the mayhem::sim AprilTag adapter: field layouts and camera
//! estimates as WPILib types.
//!
//! ```text
//! let layout = frc::AprilTagFieldLayout::load_field(frc::AprilTagField::K2025ReefscapeWelded);
//! let cam = mayhem_game::AprilTagCamera::new(params, to_april_tags(&layout));
//! ```
//!
//! The 2025 welded layout is the `frc` crate's (`frc::apriltag`, generated from WPILib 2026.2.1's
//! `2025-reefscape-welded.json` with the numbers' text copied, so the tag poses are the same
//! doubles the C++ JSON reader produces).

use mayhem_game::{AprilTag, RigidPose};
use mayhem_sim::vec::Quat;
use wpimath::{Pose3d, Quaternion, Rotation3d, Transform3d, Translation3d};

/// `ToPose3d(const RigidPose&)`.
pub fn to_pose3d_rigid(p: &RigidPose) -> Pose3d {
    let q = &p.orientation;
    Pose3d::new(
        Translation3d::new(p.position[0], p.position[1], p.position[2]),
        Rotation3d::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
    )
}

/// `ToRigidPose(const frc::Pose3d&)`.
pub fn to_rigid_pose(p: &Pose3d) -> RigidPose {
    let q = p.rotation.quaternion();
    RigidPose {
        position: [p.x(), p.y(), p.z()],
        orientation: Quat {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        },
    }
}

/// A robot-to-camera Transform3d (as PhotonVision takes it) as a RigidPose.
/// (`ToRigidPose(const frc::Transform3d&)`.)
pub fn to_rigid_pose_transform(t: &Transform3d) -> RigidPose {
    let q = t.rotation.quaternion();
    RigidPose {
        position: [t.translation.x, t.translation.y, t.translation.z],
        orientation: Quat {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        },
    }
}

/// The layout's tags, with its origin applied (`GetTagPose`). (`ToAprilTags`.)
pub fn to_april_tags(layout: &frc::AprilTagFieldLayout) -> Vec<AprilTag> {
    let mut out = Vec::new();
    for t in layout.get_tags() {
        if let Some(pose) = layout.get_tag_pose(t.id) {
            out.push(AprilTag {
                id: t.id,
                pose: to_rigid_pose(&pose),
            });
        }
    }
    out
}

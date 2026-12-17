//! `mayhem/sim/wpilib_sim.hpp`: the mayhem::sim WPILib adapter: geometry conversions for logging
//! and AdvantageScope.
//!
//! (The C++ header also has `SteppedTime`, a wrapper over `frc::sim::PauseTiming` /
//! `StepTiming`; nothing in this robot uses it, and the Rust robot steps `frc::sim::step_timing`
//! directly.)

use mayhem_game::{CylinderPose, RigidPose};
use mayhem_sim::{Pose2, Pose3, Vec3};
use wpimath::{Pose2d, Pose3d, Quaternion, Rotation2d, Rotation3d, Translation3d};

/// `ToPose2d(const Pose2&)`.
pub fn to_pose2d(p: &Pose2) -> Pose2d {
    Pose2d::from_xyr(p.x, p.y, Rotation2d::from_radians(p.yaw))
}

/// `ToPose3d(const Pose3&)`.
pub fn to_pose3d(p: &Pose3) -> Pose3d {
    Pose3d::new(
        Translation3d::new(p.x, p.y, p.z),
        Rotation3d::new(p.roll, p.pitch, p.yaw),
    )
}

/// `ToTranslation3d(const Vec3&)`.
pub fn to_translation3d(v: &Vec3) -> Translation3d {
    Translation3d::new(v[0], v[1], v[2])
}

/// `ToTranslations(const std::vector<Vec3>&)`.
pub fn to_translations(points: &[Vec3]) -> Vec<Translation3d> {
    points.iter().map(to_translation3d).collect()
}

/// Pose3d per point (AdvantageScope "Game piece" objects accept Pose3d or Translation3d arrays).
/// (`ToPoses(const std::vector<Vec3>&)`.)
pub fn to_poses_points(points: &[Vec3]) -> Vec<Pose3d> {
    points
        .iter()
        .map(|p| Pose3d::new(to_translation3d(p), Rotation3d::default()))
        .collect()
}

/// A cylinder piece's pose (its axis is the Pose3d's x axis, as Sim/Coral expects).
/// (`ToPose3d(const CylinderPose&)`.)
pub fn to_pose3d_cylinder(p: &CylinderPose) -> Pose3d {
    let q = &p.orientation;
    Pose3d::new(
        to_translation3d(&p.position),
        Rotation3d::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
    )
}

/// Every cylinder piece as a Pose3d[] for AdvantageScope and the Mayhem 3D replay (Sim/Coral).
/// (`ToPoses(const std::vector<CylinderPose>&)`.)
pub fn to_poses(poses: &[CylinderPose]) -> Vec<Pose3d> {
    poses.iter().map(to_pose3d_cylinder).collect()
}

/// `FromPose3d(const frc::Pose3d&)`.
pub fn from_pose3d(p: &Pose3d) -> CylinderPose {
    let q = p.rotation.quaternion();
    CylinderPose {
        position: [p.x(), p.y(), p.z()],
        orientation: mayhem_sim::vec::Quat {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        },
    }
}

/// `FromPose2d(const frc::Pose2d&)`.
pub fn from_pose2d(p: &Pose2d) -> Pose2 {
    Pose2 {
        x: p.x(),
        y: p.y(),
        yaw: p.rotation().radians(),
    }
}

/// A Pose3d as a mechanism-collision rigid pose (PhysicsWorld.cpp's `ToRigid`; the same as
/// `wpilib_apriltag::to_rigid_pose`).
pub fn to_rigid(p: &Pose3d) -> RigidPose {
    crate::sim::wpilib_apriltag::to_rigid_pose(p)
}

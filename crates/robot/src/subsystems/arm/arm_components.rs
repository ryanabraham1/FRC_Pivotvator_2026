//! `subsystems/arm/ArmComponents.h`: the arm's moving parts as AdvantageScope component poses.
//!
//! Units: metres and radians (the C++ builds `frc::Pose3d` from `units::meter_t{x}` and
//! `units::radian_t{...}`, which are the identity conversions).

use super::arm_kinematics::{
    end_effector_angle, stage1_travel, wrist, ArmState, Point, PIVOT_X, PIVOT_Z,
};
use wpimath::{Pose3d, Rotation3d, Translation3d};

/// The arm's moving parts in the AdvantageScope robot model (tools/sim/robot-cad.json, in this
/// order). Each part's mesh is stored in the robot frame at its CAD pose with its joint origin
/// subtracted, so its logged pose is: the joint origin moved by the joint, and the part's
/// rotation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Component {
    FixedStage,
    Stage1,
    Carriage,
    EndEffector,
}

/// Wrist axis with the arm at its CAD pose (pivot 0, extension 0): the end effector's origin.
pub fn wrist_at_cad_pose() -> Point {
    wrist(&ArmState::default())
}

/// The logged pose of component `c` with the arm at `a`.
pub fn component_pose(a: &ArmState, c: Component) -> Pose3d {
    // A positive pivot raises the front: a rotation about the robot's -y axis (negative pitch).
    let (c0, s0) = (a.pivot.cos(), a.pivot.sin());
    let pose = |x: f64, z: f64, pitch_up: f64| {
        Pose3d::new(
            Translation3d::new(x, 0.0, z),
            Rotation3d::new(0.0, -pitch_up, 0.0),
        )
    };
    match c {
        Component::FixedStage => pose(PIVOT_X, PIVOT_Z, a.pivot),
        Component::Stage1 => {
            let s = stage1_travel(a.extension);
            pose(PIVOT_X + s * c0, PIVOT_Z + s * s0, a.pivot)
        }
        Component::Carriage => pose(
            PIVOT_X + a.extension * c0,
            PIVOT_Z + a.extension * s0,
            a.pivot,
        ),
        Component::EndEffector => {
            let w = wrist(a);
            pose(w.x, w.z, end_effector_angle(a))
        }
    }
}

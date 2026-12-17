//! `subsystems/ScoringTargets.h` + `ScoringTargets.cpp`.
//!
//! Where the robot stands to do what the superstructure's goal is set up for: square to a reef
//! branch, a reef face (algae), a coral station, the processor or the barge, with its bumpers the
//! goal's standoff back from touching (arm_setpoints). Blue-origin field frame, for either
//! alliance. The autos are built from the same poses (tools/mayhem/README.md).

use crate::cpp;
use crate::field_constants as fc;
use crate::subsystems::arm::arm_setpoints::{self as sp, Setpoint};
use crate::subsystems::superstructure::{Goal, Superstructure};
use std::f64::consts::PI;
use wpimath::{Pose2d, Rotation2d, Translation2d};

/// Bumpers stop this far short of touching (m), so contact never loads the reef or the wall.
pub const CONTACT_GAP_M: f64 = 0.02;
pub const BUMPER_HALF_M: f64 = 0.813 / 2.0;

fn make(x: f64, y: f64, heading: f64) -> Pose2d {
    Pose2d::new(Translation2d::new(x, y), Rotation2d::from_radians(heading))
}
/// Field-frame pose of a blue element, flipped for red.
fn for_alliance(blue: &Pose2d, red: bool) -> Pose2d {
    if red {
        fc::flip_rotational_pose(blue)
    } else {
        *blue
    }
}
fn distance(a: &Pose2d, b: &Pose2d) -> f64 {
    a.translation().distance(&b.translation())
}

/// Branch `left` (the robot's left when facing the face) of `face` (0..5, AB..KL).
/// (C++ default: `back = false`.)
pub fn branch_pose(face: i32, left: bool, standoff: f64, red: bool, back: bool) -> Pose2d {
    let psi = fc::reef::face_normal(face, false);
    let d = fc::reef::FACE_APOTHEM + BUMPER_HALF_M + CONTACT_GAP_M + standoff;
    let side = if left { 1.0 } else { -1.0 };
    // Facing the reef (heading psi + pi), the robot's left is (sin psi, -cos psi).
    let x = fc::reef::CENTER_X + d * psi.cos() + side * fc::reef::BRANCH_HALF_SPACING * psi.sin();
    let y = fc::reef::CENTER_Y + d * psi.sin() - side * fc::reef::BRANCH_HALF_SPACING * psi.cos();
    // Back side: same spot, the robot's back to the reef.
    for_alliance(&make(x, y, if back { psi } else { psi + PI }), red)
}

/// True when the robot's back points more toward this alliance's reef than its front.
pub fn reef_is_behind(robot: &Pose2d, red: bool) -> bool {
    let to_reef = (fc::reef::center(red) - robot.translation()).rotate_by(-robot.rotation());
    to_reef.x() < 0.0
}

/// Gap between the robot's bumpers and the nearest reef face (m; the hexagon, not its centre).
pub fn reef_bumper_gap(robot: &Pose2d, red: bool) -> f64 {
    let d = robot.translation() - fc::reef::center(red);
    let mut out = f64::NEG_INFINITY;
    for face in 0..fc::reef::FACES {
        let n = fc::reef::face_normal(face, red);
        out = cpp::max(out, d.x() * n.cos() + d.y() * n.sin());
    }
    out - fc::reef::FACE_APOTHEM - BUMPER_HALF_M
}

/// The reef face (0..5) the robot is outside of (the one reef_bumper_gap measures to).
pub fn nearest_reef_face(robot: &Pose2d, red: bool) -> i32 {
    let d = robot.translation() - fc::reef::center(red);
    let mut best = 0;
    let mut out = f64::NEG_INFINITY;
    for face in 0..fc::reef::FACES {
        let n = fc::reef::face_normal(face, red);
        let r = d.x() * n.cos() + d.y() * n.sin();
        if r > out {
            out = r;
            best = face;
        }
    }
    best
}

/// Facing the centre of `face`.
pub fn face_pose(face: i32, standoff: f64, red: bool) -> Pose2d {
    let psi = fc::reef::face_normal(face, false);
    let d = fc::reef::FACE_APOTHEM + BUMPER_HALF_M + CONTACT_GAP_M + standoff;
    for_alliance(
        &make(
            fc::reef::CENTER_X + d * psi.cos(),
            fc::reef::CENTER_Y + d * psi.sin(),
            psi + PI,
        ),
        red,
    )
}

pub fn station_pose(left_station: bool, standoff: f64, red: bool) -> Pose2d {
    use fc::station as st;
    let ax = if left_station {
        st::LEFT_FACE_AX
    } else {
        st::RIGHT_FACE_AX
    };
    let ay = if left_station {
        st::LEFT_FACE_AY
    } else {
        st::RIGHT_FACE_AY
    };
    let bx = if left_station {
        st::LEFT_FACE_BX
    } else {
        st::RIGHT_FACE_BX
    };
    let by = if left_station {
        st::LEFT_FACE_BY
    } else {
        st::RIGHT_FACE_BY
    };
    let length = (bx - ax).hypot(by - ay);
    // Normal into the field (positive x).
    let mut nx = (by - ay) / length;
    let mut ny = -(bx - ax) / length;
    if nx < 0.0 {
        nx = -nx;
        ny = -ny;
    }
    let d = BUMPER_HALF_M + CONTACT_GAP_M + standoff;
    // The robot's back to the station: it loads over the back.
    for_alliance(
        &make(
            (ax + bx) / 2.0 + nx * d,
            (ay + by) / 2.0 + ny * d,
            ny.atan2(nx),
        ),
        red,
    )
}

pub fn processor_pose(standoff: f64, red: bool) -> Pose2d {
    let d = BUMPER_HALF_M + CONTACT_GAP_M + standoff;
    for_alliance(
        &make(fc::processor::BLUE_X, fc::processor::BLUE_Y + d, -PI / 2.0),
        red,
    )
}

/// Barge throw spot at the robot's y, kept inside this alliance's net. (C++ default:
/// `back = false`.)
pub fn barge_pose(robot: &Pose2d, red: bool, back: bool) -> Pose2d {
    // The rear shot releases farther from the robot center, so line up farther from the net.
    const FRONT_STANDOFF: f64 = 0.764;
    const REAR_STANDOFF: f64 = 1.024;
    let as_blue = if red {
        fc::flip_rotational_pose(robot)
    } else {
        *robot
    };
    let y = cpp::clamp(
        as_blue.y(),
        fc::barge::BLUE_NET_MIN_Y + 0.45,
        fc::barge::BLUE_NET_MAX_Y - 0.45,
    );
    for_alliance(
        &make(
            fc::barge::NET_X - if back { REAR_STANDOFF } else { FRONT_STANDOFF },
            y,
            if back { PI } else { 0.0 },
        ),
        red,
    )
}

#[derive(Clone, Debug, PartialEq)]
pub struct Target {
    pub pose: Pose2d,
    pub name: String,
    /// The robot backs in (its back to the reef / station): the approach is ahead of the pose.
    pub back_in: bool,
}

/// Facing the alliance wall at the nearest staged coral (within STAGED_ALGAE_RANGE_M), its algae
/// seated in the staged-algae pose (arm_setpoints ALGAE_STAGED); `None` when none is that close.
pub const STAGED_ALGAE_RANGE_M: f64 = 2.5;
pub fn staged_algae_pose(robot: &Pose2d, red: bool) -> Option<Pose2d> {
    let mut best = None;
    let mut best_distance = STAGED_ALGAE_RANGE_M;
    for y in fc::staged::Y {
        // Coming from the reef side, facing the alliance wall: the ball straight ahead.
        let p = for_alliance(&make(fc::staged::X + sp::ALGAE_STAGED_REACH_M, y, PI), red);
        let d = distance(&p, robot);
        if d < best_distance {
            best_distance = d;
            best = Some(p);
        }
    }
    best
}

/// The target for `goal`, nearest to `robot`; `None` when the goal has none. (C++ `For`;
/// default `back = false`.)
pub fn r#for(
    goal: Goal,
    _has_coral: bool,
    robot: &Pose2d,
    red: bool,
    back: bool,
) -> Option<Target> {
    let nearest_branch = |level: &Setpoint| {
        let mut best = Target {
            pose: *robot,
            name: String::new(),
            back_in: false,
        };
        let mut best_distance = f64::INFINITY;
        for face in 0..fc::reef::FACES {
            for left in [true, false] {
                let p = branch_pose(face, left, level.standoff_m, red, back);
                let d = distance(&p, robot);
                if d < best_distance {
                    best_distance = d;
                    best = Target {
                        pose: p,
                        name: fc::reef::FACE_NAMES[face as usize].to_string()
                            + if left { " left " } else { " right " }
                            + level.name,
                        back_in: back,
                    };
                }
            }
        }
        best
    };
    let nearest_face = |level: &Setpoint| {
        let mut best = Target {
            pose: *robot,
            name: String::new(),
            back_in: false,
        };
        let mut best_distance = f64::INFINITY;
        for face in 0..fc::reef::FACES {
            let p = face_pose(face, level.standoff_m, red);
            let d = distance(&p, robot);
            if d < best_distance {
                best_distance = d;
                best = Target {
                    pose: p,
                    name: fc::reef::FACE_NAMES[face as usize].to_string() + " " + level.name,
                    back_in: false,
                };
            }
        }
        best
    };
    match goal {
        Goal::PrepL1 | Goal::PrepL2 | Goal::PrepL3 | Goal::PrepL4 => Some(nearest_branch(
            Superstructure::setpoint_for(goal, back, false),
        )),
        // Nothing to line up for until a level is picked: stowed, the end effector reaches 28 cm
        // past the bumper and would go into the reef.
        Goal::Stow => None,
        Goal::IntakeAlgaeLow | Goal::IntakeAlgaeHigh => Some(nearest_face(
            Superstructure::setpoint_for(goal, false, false),
        )),
        Goal::IntakeStation => {
            let left = station_pose(true, sp::STATION.standoff_m, red);
            let right = station_pose(false, sp::STATION.standoff_m, red);
            Some(if distance(&left, robot) < distance(&right, robot) {
                Target {
                    pose: left,
                    name: "Left station".to_string(),
                    back_in: true,
                }
            } else {
                Target {
                    pose: right,
                    name: "Right station".to_string(),
                    back_in: true,
                }
            })
        }
        // Right bumper: the nearest staged coral's algae (the carpet has no fixed spot).
        Goal::IntakeAlgaeGround => staged_algae_pose(robot, red).map(|p| Target {
            pose: p,
            name: "Staged algae".to_string(),
            back_in: false,
        }),
        Goal::PrepProcessor => Some(Target {
            pose: processor_pose(sp::PROCESSOR.standoff_m, red),
            name: "Processor".to_string(),
            back_in: false,
        }),
        Goal::PrepBarge => Some(Target {
            pose: barge_pose(robot, red, back),
            name: if back { "Barge rear" } else { "Barge" }.to_string(),
            back_in: back,
        }),
        _ => None,
    }
}

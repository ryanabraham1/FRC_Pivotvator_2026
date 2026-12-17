//! `subsystems/StationClearance.h`: the coral stations against the arm.
//!
//! At the station pose the end effector reaches back over the bumper to about 1.5 cm off the
//! station's face (it has to be right under the chute's lip), so a robot that stops a little in,
//! or turned, puts it into the face. Near a station the drive keeps the robot's centre far enough
//! out that no point of the arm (where it is, and where it is going) is past the face:
//! Drivetrain::SetStationKeepOut, the same speed cap the reef has.
//!
//! Units: metres and radians (plain `double` in the C++ too).

use super::arm::arm_kinematics::{self as arm, ArmState, Point};
use crate::cpp;
use crate::field_constants;

/// Kept between the arm and a station's face, on top of where the pose estimate puts it (m):
/// about the estimate's loop-to-loop jitter, and less than the 1.5 cm the station pose itself
/// leaves.
pub const MARGIN_M: f64 = 0.01;
/// The keep-out applies with the robot's centre this close to a face (m)...
pub const NEAR_M: f64 = 2.0;
/// ...and no further than this past either end of it, along it (m).
pub const PAST_END_M: f64 = 0.6;
/// How high a station stands (the field model's obstacle): an arm point above it passes.
pub const TOP_M: f64 = 1.5;
/// Half the width of the end effector's plates and the elevator's tubes (the sim's colliders).
pub const HALF_WIDTH_M: f64 = 0.12;

/// A station face: from (ax, ay) to (bx, by), field frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Face {
    pub ax: f64,
    pub ay: f64,
    pub bx: f64,
    pub by: f64,
}

/// The four coral stations' faces: blue right, blue left, and the same for red.
pub fn faces() -> [Face; 4] {
    use field_constants::station as st;
    let red = |f: &Face| Face {
        ax: field_constants::FIELD_LENGTH - f.ax,
        ay: field_constants::FIELD_WIDTH - f.ay,
        bx: field_constants::FIELD_LENGTH - f.bx,
        by: field_constants::FIELD_WIDTH - f.by,
    };
    let right = Face {
        ax: st::RIGHT_FACE_AX,
        ay: st::RIGHT_FACE_AY,
        bx: st::RIGHT_FACE_BX,
        by: st::RIGHT_FACE_BY,
    };
    let left = Face {
        ax: st::LEFT_FACE_AX,
        ay: st::LEFT_FACE_AY,
        bx: st::LEFT_FACE_BX,
        by: st::LEFT_FACE_BY,
    };
    [right, left, red(&right), red(&left)]
}

/// How far out from a face (m) a robot's centre has to stay for an arm at pose `a`, with the
/// robot at yaw `yaw` and the face's normal (into the field) `(nx, ny)`: the furthest any point
/// of the arm reaches toward the face, across the plates' and tubes' width (so a turned robot's
/// corner counts). Below zero: the arm reaches no way toward the face.
pub fn reach_toward(a: &ArmState, yaw: f64, nx: f64, ny: f64) -> f64 {
    // A robot-frame point (ahead, left) toward the face is along -(nx, ny).
    let (c, s) = (yaw.cos(), yaw.sin());
    let ahead_toward = -(nx * c + ny * s);
    let left_toward = -(-nx * s + ny * c);
    let mut reach = -1e9;
    let mut add = |p: Point| {
        if p.z > TOP_M {
            return;
        }
        reach = cpp::max(reach, p.x * ahead_toward + HALF_WIDTH_M * left_toward.abs());
    };
    for i in 0..arm::END_EFFECTOR_HULL.len() {
        let p = &arm::END_EFFECTOR_HULL[i];
        let q = &arm::END_EFFECTOR_HULL[(i + 1) % arm::END_EFFECTOR_HULL.len()];
        for k in 0..4 {
            let t = k as f64 / 4.0;
            add(arm::end_effector_point(
                a,
                p[0] + (q[0] - p[0]) * t,
                p[1] + (q[1] - p[1]) * t,
            ));
        }
    }
    // The elevator's tubes, 0.07-0.21 m below its line, from the pivot to 4 cm past the wrist.
    let length = arm::WRIST_ALONG_M + a.extension + 0.04;
    for k in 0..=16 {
        for below in [0.07, 0.21] {
            add(arm::elevator_point(
                a.pivot,
                length * k as f64 / 16.0,
                below,
            ));
        }
    }
    reach
}

/// Where the drive has to keep a robot near a station (Drivetrain::StationKeepOut's fields).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeepOut {
    pub active: bool,
    /// The face's normal into the field.
    pub nx: f64,
    pub ny: f64,
    /// The robot's centre out from the face now, and the least it may be (m).
    pub gap: f64,
    pub lo: f64,
}

impl Default for KeepOut {
    fn default() -> Self {
        Self {
            active: false,
            nx: 1.0,
            ny: 0.0,
            gap: 0.0,
            lo: -1e9,
        }
    }
}

/// The nearest station face a robot's centre at (x, y) is in front of, if it is near one: its
/// normal and the gap (KeepOut without lo).
pub fn nearest(x: f64, y: f64) -> KeepOut {
    let mut best = KeepOut::default();
    let mut best_gap = NEAR_M;
    for f in &faces() {
        let length = (f.bx - f.ax).hypot(f.by - f.ay);
        let (ux, uy) = ((f.bx - f.ax) / length, (f.by - f.ay) / length);
        // Into the field: away from the corner the station fills.
        let (mut nx, mut ny) = (uy, -ux);
        if nx * (field_constants::FIELD_LENGTH / 2.0 - f.ax)
            + ny * (field_constants::FIELD_WIDTH / 2.0 - f.ay)
            < 0.0
        {
            nx = -nx;
            ny = -ny;
        }
        let gap = (x - f.ax) * nx + (y - f.ay) * ny;
        let along = (x - f.ax) * ux + (y - f.ay) * uy;
        if gap < 0.0 || gap >= best_gap || along < -PAST_END_M || along > length + PAST_END_M {
            continue;
        }
        best_gap = gap;
        best = KeepOut {
            active: true,
            nx,
            ny,
            gap,
            ..KeepOut::default()
        };
    }
    best
}

/// The keep-out for a robot at (x, y, yaw) whose arm takes `poses` (where it is, and samples of
/// the rest of its move: Superstructure::RemainingArmPath), at the nearest station face.
/// (C++ `For`; `for` is a Rust keyword, so the raw identifier keeps the mechanical name.)
pub fn r#for(x: f64, y: f64, yaw: f64, poses: &[ArmState]) -> KeepOut {
    let mut k = nearest(x, y);
    if !k.active {
        return k;
    }
    let mut reach = -1e9;
    for a in poses {
        reach = cpp::max(reach, reach_toward(a, yaw, k.nx, k.ny));
    }
    k.lo = reach + MARGIN_M;
    k
}

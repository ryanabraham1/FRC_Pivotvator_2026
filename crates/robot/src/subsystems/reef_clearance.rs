//! `subsystems/ReefClearance.h`: where the arm can be relative to the reef, from the reef's real
//! pipes (the 2025 field model, the same ones the sim's arm-in-the-reef check uses), its base and
//! its algae.
//!
//! Instead of one fixed "stay this far away while the arm moves" distance, this works out, for an
//! arm pose (or the rest of an arm move), which bumper-to-reef gaps would put some part of the
//! arm (elevator stages, end effector outline) into a pipe: a set of blocked gap intervals. The
//! robot may then drive straight in while the arm moves, as long as it never drives into a
//! blocked gap; the drivetrain slows it only when the arm is late (Drivetrain::SetReefKeepOut).
//!
//! The arm is in the robot's x-z plane; the robot is taken as lined up on a branch (the branch's
//! pipes in that plane: the worst case), at an angle to the face normal of `facing`.
//!
//! Units: metres and radians (plain `double` in the C++ too).

use std::sync::LazyLock;

use super::arm::arm_kinematics::{self as arm, ArmState, DEG};
use crate::cpp;

/// Clearance kept from every pipe, the base and an algae while the arm moves (m).
pub const MARGIN_M: f64 = 0.02;
/// At the scoring pose itself: the CAD poses sit closer than that (front L4: the elevator's
/// bottom stage 6 mm off the post; front L3: the end effector's open end 3 mm off the pipe tip
/// the coral goes onto), and the robot only drives that last bit in once the arm is set.
pub const POSE_MARGIN_M: f64 = 0.002;
/// How far the pose estimate wanders while the robot sits still (vision updates: about +-1 cm in
/// the sim). A move already under way stops only when its pose touches something even with the
/// robot this much farther out than the estimate says: the scoring poses sit within millimetres
/// of a pipe, so estimate noise alone would otherwise stop and restart the arm every few loops.
pub const POSE_NOISE_M: f64 = 0.015;
// The reef's pipes and base, as the field has them (Mayhem's game, the same the simulator uses).
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const PIPE_RADIUS_M: f64 = 0.021;
/// The base under the trough: flats 0.82 m from the centre, up to 0.47 m.
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const BASE_APOTHEM_M: f64 = 0.82;
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const BASE_TOP_M: f64 = 0.47;

/// One branch's pipes (r out from the reef centre along the face normal, z up).
// TODO(integration): re-export from mayhem_game::games::reefscape2025 (reef::Pipe)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pipe {
    pub r0: f64,
    pub z0: f64,
    pub r1: f64,
    pub z1: f64,
}
/// The trunk, the L2 and L3 arms, the L4 arm and the L4 post.
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const BRANCH_PIPES: [Pipe; 5] = [
    Pipe {
        r0: 0.537,
        z0: 0.46,
        r1: 0.537,
        z1: 1.45,
    },
    Pipe {
        r0: 0.537,
        z0: 0.625,
        r1: 0.776,
        z1: 0.795,
    },
    Pipe {
        r0: 0.537,
        z0: 1.03,
        r1: 0.776,
        z1: 1.20,
    },
    Pipe {
        r0: 0.537,
        z0: 1.38,
        r1: 0.78,
        z1: 1.58,
    },
    Pipe {
        r0: 0.78,
        z0: 1.58,
        r1: 0.78,
        z1: 1.83,
    },
];
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const L4_POST: usize = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Interval {
    pub lo: f64,
    pub hi: f64,
}

/// Blocked bumper gaps (m), unsorted, may overlap.
pub type Blocked = Vec<Interval>;

/// How the arm sits relative to the nearest reef face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Facing {
    /// cos of the angle between the robot's +x and the direction into the reef (face normal).
    pub toward_reef: f64,
    /// That face's algae height (m), or < 0 for none to count.
    pub algae_height: f64,
    /// The end effector holds a coral. The L4 post can then only go into the coral's bore, lined
    /// up with it, which no move does: the channel between the wheel stacks is not open to the
    /// post.
    pub holding_coral: bool,
}

impl Default for Facing {
    fn default() -> Self {
        Self {
            toward_reef: 0.0,
            algae_height: -1.0,
            holding_coral: false,
        }
    }
}

pub mod detail {
    use super::*;
    use crate::field_constants;

    /// r-extent at height z of a capsule (segment, radius rho) in the r-z plane; false if none.
    /// `lo`/`hi` are written either way (+inf/-inf when nothing is there), as in the C++.
    pub fn capsule_at(p: &Pipe, rho: f64, z: f64, lo: &mut f64, hi: &mut f64) -> bool {
        *lo = f64::INFINITY;
        *hi = -*lo;
        const SAMPLES: i32 = 32;
        // Only the samples within rho of z can count: start and stop one sample beyond where the
        // line crosses z -+ rho (each sample is still checked below, so the result is the same as
        // scanning them all; this runs ~10^5 times a loop).
        let (mut first, mut last) = (0, SAMPLES);
        if p.z1 != p.z0 {
            let ta = (z - rho - p.z0) / (p.z1 - p.z0);
            let tb = (z + rho - p.z0) / (p.z1 - p.z0);
            first = i32::max(0, (cpp::min(ta, tb) * SAMPLES as f64).floor() as i32 - 1);
            last = i32::min(
                SAMPLES,
                (cpp::max(ta, tb) * SAMPLES as f64).ceil() as i32 + 1,
            );
        }
        for k in first..=last {
            let t = k as f64 / SAMPLES as f64;
            let r = p.r0 + (p.r1 - p.r0) * t;
            let zs = p.z0 + (p.z1 - p.z0) * t;
            let dz = zs - z;
            if dz.abs() > rho {
                continue;
            }
            let w = (rho * rho - dz * dz).sqrt();
            *lo = cpp::min(*lo, r - w);
            *hi = cpp::max(*hi, r + w);
        }
        *lo <= *hi
    }

    /// Adds the gaps at which a point (u toward the reef from the robot centre, z) is in
    /// something.
    pub fn add_point(u: f64, z: f64, in_channel: bool, f: &Facing, margin: f64, out: &mut Blocked) {
        // Robot centre at r = apothem + half bumper + gap, so the point is at r = that - u.
        let offset = u - field_constants::reef::FACE_APOTHEM - arm::BUMPER_HALF_LENGTH_M;
        for (i, pipe) in BRANCH_PIPES.iter().enumerate() {
            if in_channel && i == L4_POST && !f.holding_coral {
                continue; // the post goes in between the wheel stacks (where a scored coral was)
            }
            let (mut lo, mut hi) = (0.0, 0.0);
            if capsule_at(pipe, PIPE_RADIUS_M + margin, z, &mut lo, &mut hi) {
                out.push(Interval {
                    lo: lo + offset,
                    hi: hi + offset,
                });
            }
        }
        // (Within the bumpers' footprint the bumpers meet the base first.)
        if z < BASE_TOP_M + margin && u > arm::BUMPER_HALF_LENGTH_M {
            out.push(Interval {
                lo: -1e9,
                hi: BASE_APOTHEM_M + margin + offset,
            });
        }
        if f.algae_height > 0.0 {
            let rho = arm::ALGAE_RADIUS_M + margin;
            let dz = z - f.algae_height;
            if dz.abs() < rho {
                let w = (rho * rho - dz * dz).sqrt();
                out.push(Interval {
                    lo: field_constants::reef::ALGAE_RADIAL_POSITION - w + offset,
                    hi: field_constants::reef::ALGAE_RADIAL_POSITION + w + offset,
                });
            }
        }
    }

    /// Adds the gaps blocked for the end effector at pose `a`, each point of it with the margin
    /// widened by its distance from the wrist axis times `per_radius`.
    pub fn add_end_effector(
        a: &ArmState,
        f: &Facing,
        margin: f64,
        per_radius: f64,
        out: &mut Blocked,
    ) {
        // The end effector's CAD outline (a held coral stays inside it).
        for i in 0..arm::END_EFFECTOR_HULL.len() {
            let p = &arm::END_EFFECTOR_HULL[i];
            let q = &arm::END_EFFECTOR_HULL[(i + 1) % arm::END_EFFECTOR_HULL.len()];
            for k in 0..4 {
                let t = k as f64 / 4.0;
                let along = p[0] + (q[0] - p[0]) * t;
                let across = p[1] + (q[1] - p[1]) * t;
                let w = arm::end_effector_point(a, along, across);
                add_point(
                    w.x * f.toward_reef,
                    w.z,
                    along > 0.06 && along < 0.20,
                    f,
                    margin + along.hypot(across) * per_radius,
                    out,
                );
            }
        }
    }
}

/// Adds the gaps blocked for one arm pose (C++ default: `margin = MARGIN_M`).
pub fn add_pose(a: &ArmState, f: &Facing, out: &mut Blocked, margin: f64) {
    // The elevator stages (0.07-0.21 m below the elevator line, the wrist side; CAD).
    let length = arm::WRIST_ALONG_M + a.extension + 0.04;
    for k in 0..=16 {
        for below in [0.07, 0.14, 0.21] {
            let p = arm::elevator_point(a.pivot, length * k as f64 / 16.0, below);
            detail::add_point(p.x * f.toward_reef, p.z, false, f, margin, out);
        }
    }
    detail::add_end_effector(a, f, margin, 0.0, out);
}

/// How far the end effector's outline reaches from the wrist axis (m): about 0.34.
pub static END_EFFECTOR_REACH_M: LazyLock<f64> = LazyLock::new(|| {
    let mut reach = 0.0;
    for p in &arm::END_EFFECTOR_HULL {
        reach = cpp::max(reach, p[0].hypot(p[1]));
    }
    reach
});

/// The longest step (rad) [`add_wrist_turn`] takes along a turn, and the most steps it takes (a
/// longer turn takes longer steps; the check runs every loop).
pub const WRIST_TURN_STEP_RAD: f64 = 3.0 * DEG;
pub const WRIST_TURN_MAX_STEPS: i32 = 10;

/// Adds the gaps blocked for the end effector anywhere on a wrist turn from `a.wrist` to
/// `to_wrist`, the rest of pose `a` as it is (the wrist turns at its own speed, so it may be at
/// any angle of the turn there). The turn is taken in equal steps, each point of the end effector
/// with the margin widened by the furthest it gets from where it is at the nearest step: its
/// distance from the wrist axis times half a step. (The elevator is [`add_pose`]'s: it is the
/// same at any wrist angle.) (C++ default: `margin = MARGIN_M`.)
pub fn add_wrist_turn(a: &ArmState, to_wrist: f64, f: &Facing, out: &mut Blocked, margin: f64) {
    let turn = (to_wrist - a.wrist).abs();
    let steps = cpp::clamp_i32(
        (turn / WRIST_TURN_STEP_RAD).ceil() as i32,
        1,
        WRIST_TURN_MAX_STEPS,
    );
    let per_radius = (turn / steps as f64) / 2.0;
    // Nothing within the end effector's reach round the wrist (with the widest margin): nothing
    // on the turn touches anything.
    let w = arm::wrist(a);
    let u = w.x * f.toward_reef;
    let reach = margin + *END_EFFECTOR_REACH_M * (1.0 + per_radius);
    let mut near = Blocked::new();
    detail::add_point(u, w.z, false, f, reach, &mut near);
    if near.is_empty() && !(w.z - reach < BASE_TOP_M && u + reach > arm::BUMPER_HALF_LENGTH_M) {
        return;
    }
    for i in 0..=steps {
        let mut at = *a;
        at.wrist = a.wrist + (to_wrist - a.wrist) * i as f64 / steps as f64;
        detail::add_end_effector(&at, f, margin, per_radius, out);
    }
}

/// True if gap g is in a blocked interval.
pub fn is_blocked(b: &[Interval], g: f64) -> bool {
    b.iter().any(|i| g >= i.lo && g <= i.hi)
}

/// The free stretch of gaps around g: the robot may move between lo and hi (m) without the arm
/// reaching into anything. lo = hi = g when g itself is blocked.
pub fn free_around(b: &[Interval], g: f64) -> Interval {
    if is_blocked(b, g) {
        return Interval { lo: g, hi: g };
    }
    let mut free = Interval {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };
    for i in b {
        if i.hi < g {
            free.lo = cpp::max(free.lo, i.hi);
        } else if i.lo > g {
            free.hi = cpp::min(free.hi, i.lo);
        }
    }
    free
}

//! `mayhem::games::reefscape2025` — the 2025 REEFSCAPE game for mayhem::sim.
//!
//! Everything about the game that is the same whichever robot plays it: the welded field (walls,
//! reefs, coral stations, barge, processors), every branch pipe of the reef, the coral (rigid
//! cylinders, CylinderPieces) and the algae (spheres, GamePieces), the human player at the coral
//! station, and the scoring as the manual and the field do it:
//!
//! - a coral counts on a branch once a free branch's tip has gone into its bore, lined up, and it
//!   has slid down the pipe under gravity and PVC-on-PVC friction until it rests (a face's algae on
//!   the branches of its level stops any coral going on there);
//! - a coral let go into a trough counts when it settles there (L1);
//! - an algae counts in the net when it is held up by the net (or by an algae already on it), and
//!   in the processor when it reaches the wall inside the opening moving into it;
//! - leave: bumpers fully off the starting line at the end of AUTO.
//!
//! The robot sim adds its robot to `algae()` and `coral()` (add_robot, its own colliders), then
//! calls `place_field_pieces()` so the reef's colliders come after the robot's (deterministic
//! solver order). Each 1 ms step the robot sets `match` and calls, in order, its coral handling
//! (try_branch / track_shot / station_ready / drop_from_chute / on_coral_picked_up),
//! step_loose_coral, step_coral_on_branches, step_coral_physics, its algae handling, then
//! step_algae_and_net.
//!
//! Field frame: blue-origin WPILib metres and radians; the red half is the blue half rotated 180
//! degrees about the field centre. Numbers are from the 2025 welded field drawings (the same ones
//! WPILib's 2025-reefscape-welded AprilTag layout uses).

// Structs are filled field by field and comparisons written out as in the C++ (same order).
#![allow(clippy::field_reassign_with_default, clippy::manual_range_contains)]

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use crate::cylinder_pieces::{
    ColliderShape as ColliderKind, CylinderParams, CylinderPieces, CylinderPose, CylinderState,
    MechanismCollider,
};
use crate::game_pieces::{on_score, Ball, GamePieces, GoalVolume, PieceState, Shape as GoalShape};
use crate::mechanism_collision::FieldSolids;
use mayhem_sim::cpp;
use mayhem_sim::{vec, Obstacles, Terrain, Vec2, Vec3};

pub const PI: f64 = std::f64::consts::PI;
pub const GRAVITY: f64 = 9.80665;
pub const INCH: f64 = 0.0254;
pub const LB_TO_KG: f64 = 0.45359237;

pub const FIELD_LENGTH: f64 = 17.548;
pub const FIELD_WIDTH: f64 = 8.052;
/// Blue starting line (robots start with bumpers touching it, on the barge side).
pub const STARTING_LINE_X: f64 = 7.6057;

/// Obstacle names (prefixes) a robot sim can match contacts against.
pub const PERIMETER_NAME: &str = "perimeter";
pub const REEF_PREFIX: &str = "reef";
pub const STATION_PREFIX: &str = "station";
pub const BARGE_PREFIX: &str = "barge";

/// Red copy of a blue point: rotated 180 degrees about the field centre.
pub fn flip_rotational(blue: Vec2) -> Vec2 {
    [FIELD_LENGTH - blue[0], FIELD_WIDTH - blue[1]]
}

pub mod reef {
    use super::*;
    /// Blue reef centre (176.746 in, 158.501 in).
    pub const CENTER_X: f64 = 4.4893;
    pub const CENTER_Y: f64 = 4.0259;
    /// Centre to each of the six flat faces (65.5 in across flats).
    pub const FACE_APOTHEM: f64 = 32.75 * INCH;
    /// Centre to the branch pipes' tips (L2-L4), along a face normal.
    pub const BRANCH_RADIUS: f64 = 30.738 * INCH;
    /// Each face's two branches sit this far either side of the face centre.
    pub const BRANCH_HALF_SPACING: f64 = 6.469 * INCH;
    /// Branch tip heights above the carpet. L2/L3 pipes point 35 deg up toward the robot; L4 is a
    /// vertical post.
    pub const L2_TIP_HEIGHT: f64 = 31.875 * INCH;
    pub const L3_TIP_HEIGHT: f64 = 47.625 * INCH;
    pub const L4_TIP_HEIGHT: f64 = 72.0 * INCH;
    pub const BRANCH_PITCH_DEG: f64 = 35.0;
    /// L1 trough: front lip height and how far it stands out from the face.
    pub const TROUGH_HEIGHT: f64 = 18.0 * INCH;
    pub const TROUGH_TOP_HEIGHT: f64 = 25.5 * INCH;
    pub const TROUGH_DEPTH: f64 = 6.0 * INCH;
    /// Algae rest between the branches of each face: low (L2-L3) and high (L3-L4) centres.
    pub const ALGAE_RADIAL_POSITION: f64 = 0.83;
    pub const LOW_ALGAE_HEIGHT: f64 = 0.95;
    pub const HIGH_ALGAE_HEIGHT: f64 = 1.35;

    /// The six faces, by the outward normal's field angle (blue reef): AB faces the blue driver
    /// station (180 deg), then counter-clockwise seen from above: KL (120), IJ (60), GH (0, facing
    /// the barge), EF (-60), CD (-120). The first letter of each pair is the branch on the robot's
    /// left when it faces the reef.
    pub const FACES: i32 = 6;
    pub const FACE_NORMAL_DEG: [f64; FACES as usize] = [180.0, 240.0, 300.0, 0.0, 60.0, 120.0];
    pub const FACE_NAMES: [&str; FACES as usize] = ["AB", "CD", "EF", "GH", "IJ", "KL"];
    /// Which faces hold their algae high (L3-L4): AB, EF and IJ.
    pub const HIGH_ALGAE: [bool; FACES as usize] = [true, false, true, false, true, false];

    /// The branch pipes as collision capsules (radius, m).
    pub const PIPE_RADIUS_M: f64 = 0.021;
    /// 1-1/4 in Sch 40 pipe's outside radius (1.66 in OD): what fits in a coral's bore.
    pub const PIPE_OUTER_RADIUS_M: f64 = 1.66 / 2.0 * INCH;
    /// The base under the trough: flats 0.82 m from the centre, up to 0.47 m.
    pub const BASE_APOTHEM_M: f64 = 0.82;
    pub const BASE_TOP_M: f64 = 0.47;

    /// One branch's pipes (r out from the reef centre along the face normal, z up).
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Pipe {
        pub r0: f64,
        pub z0: f64,
        pub r1: f64,
        pub z1: f64,
    }
    /// The trunk, the L2 and L3 arms, the L4 arm and the L4 post.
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
    pub const L4_POST: usize = 4;

    pub fn center(red: bool) -> Vec2 {
        let blue: Vec2 = [CENTER_X, CENTER_Y];
        if red {
            flip_rotational(blue)
        } else {
            blue
        }
    }
    /// Outward face normal angle (rad) for face `face` of this alliance's reef.
    pub fn face_normal(face: i32, red: bool) -> f64 {
        let a = FACE_NORMAL_DEG[face as usize] * PI / 180.0;
        if red {
            a + PI
        } else {
            a
        }
    }
}

pub mod station {
    use super::*;
    /// Blue coral stations: the right one (as the blue drivers see it) in the y = 0 corner, the
    /// left one in the y = 8.052 corner. Each face runs between two points on the walls; robots
    /// load facing it.
    pub const RIGHT_FACE_AX: f64 = 0.0;
    pub const RIGHT_FACE_AY: f64 = 1.312;
    pub const RIGHT_FACE_BX: f64 = 1.703;
    pub const RIGHT_FACE_BY: f64 = 0.0;
    pub const LEFT_FACE_AX: f64 = 0.0;
    pub const LEFT_FACE_AY: f64 = 6.740;
    pub const LEFT_FACE_BX: f64 = 1.703;
    pub const LEFT_FACE_BY: f64 = 8.052;
    /// Coral leaves the chute at this height (bottom of the opening).
    pub const CHUTE_HEIGHT: f64 = 37.5 * INCH;
    /// The chute's floor rises into the station at this angle from the carpet. (An estimate: the
    /// robots built to load from it take the coral about 55 deg down; not checked against the
    /// field drawings.)
    pub const CHUTE_ANGLE: f64 = 55.0 * PI / 180.0;
    /// The opening runs along the station's face, this far in from each end. The human player
    /// drops the coral wherever along it the robot waits. (An estimate, not from the field
    /// drawings.)
    pub const OPENING_INSET_M: f64 = 0.30;
    /// The chute's lip (at the face) overhangs the face below the opening by this much (an
    /// estimate).
    pub const LIP_OVERHANG_M: f64 = 0.06;
    /// How far up into the station the chute's floor reaches (where the coral starts).
    pub const CHUTE_FLOOR_LENGTH_M: f64 = 0.6;
}

pub mod processor {
    use super::*;
    /// Blue processor opening on the y = 0 wall (robots face -y to score).
    pub const BLUE_X: f64 = 5.988;
    pub const BLUE_Y: f64 = 0.0;
    pub const OPENING_BOTTOM: f64 = 7.0 * INCH;
    pub const OPENING_TOP: f64 = 27.0 * INCH;
    pub const OPENING_HALF_WIDTH: f64 = 14.0 * INCH;
}

pub mod barge {
    use super::*;
    /// Centre line of the barge (the nets hang over it).
    pub const NET_X: f64 = FIELD_LENGTH / 2.0;
    // Welded field CAD, GE-25216 (outer tubes) and GE-25228 (sagging net).
    pub const BLUE_NET_MIN_Y: f64 = FIELD_WIDTH / 2.0 + 0.165;
    pub const BLUE_NET_MAX_Y: f64 = FIELD_WIDTH / 2.0 + 3.822;
    pub const RIM_HALF_WIDTH: f64 = 0.508;
    pub const RIM_HEIGHT: f64 = 2.224;
    pub const RIM_RADIUS: f64 = 0.015;
    pub const NET_BOTTOM_HEIGHT: f64 = 1.908;
}

pub mod staged {
    use super::*;
    /// Blue staged pieces ("lollipops": a coral standing up, an algae on top).
    pub const X: f64 = 48.0 * INCH;
    pub const Y: [f64; 3] = [5.855, 4.026, 2.197];
    pub const ALGAE_HEIGHT: f64 = 0.51;
}

pub mod coral {
    use super::*;
    /// Coral: 11.875 in long, 4.5 in OD PVC tube with a 4 in bore, 1.5 lb.
    pub const LENGTH_M: f64 = 11.875 * 0.0254;
    pub const RADIUS_M: f64 = 4.5 / 2.0 * 0.0254;
    pub const BORE_RADIUS_M: f64 = 4.0 / 2.0 * 0.0254;
    pub const MASS_KG: f64 = 1.5 * LB_TO_KG;
    /// PVC on PVC: a coral slides down a 35 deg branch.
    pub const PIPE_FRICTION: f64 = 0.25;
    /// The coral station chute: the human player's coral comes out at this speed.
    pub const CHUTE_SPEED: f64 = 1.2;
}

pub mod algae {
    use super::*;
    use crate::game_pieces::BallParams;
    /// Algae: 16.25 in playground ball, 1.4 lb.
    pub const RADIUS_M: f64 = 16.25 / 2.0 * 0.0254;
    pub const MASS_KG: f64 = 1.4 * LB_TO_KG;
    pub const RESTITUTION: f64 = 0.55;
    pub const ROLLING_FRICTION: f64 = 0.04;
    pub const DRAG_COEFFICIENT: f64 = 0.5;
    pub const MAGNUS_COEFFICIENT: f64 = 0.0;
    pub fn params() -> BallParams {
        let mut b = BallParams::default();
        b.radius = RADIUS_M;
        b.mass = MASS_KG;
        b.restitution = RESTITUTION;
        b.rolling_friction = ROLLING_FRICTION;
        b.drag_cd = DRAG_COEFFICIENT;
        b.magnus = MAGNUS_COEFFICIENT;
        b
    }
}

/// Point values (Table 6-2 of the 2025 manual).
pub mod points {
    pub const LEAVE: i32 = 3;
    pub const PROCESSOR: i32 = 6;
    pub const NET: i32 = 4;
    /// Coral by level L1..L4: AUTO, TELEOP.
    pub const CORAL_AUTO: [i32; 4] = [3, 4, 6, 7];
    pub const CORAL_TELEOP: [i32; 4] = [2, 3, 4, 5];
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Outward face normal (unit, field frame).
pub fn face_normal(red: bool, face: i32) -> Point3 {
    let a = reef::face_normal(face, red);
    Point3 {
        x: a.cos(),
        y: a.sin(),
        z: 0.0,
    }
}
/// The face centre on the carpet.
pub fn face_center(red: bool, face: i32) -> Point3 {
    let c = reef::center(red);
    let n = face_normal(red, face);
    Point3 {
        x: c[0] + n.x * reef::FACE_APOTHEM,
        y: c[1] + n.y * reef::FACE_APOTHEM,
        z: 0.0,
    }
}
/// Tip of branch `left` of `face` at level 2..4.
pub fn branch_tip(red: bool, face: i32, left: bool, level: i32) -> Point3 {
    let c = reef::center(red);
    let n = face_normal(red, face);
    // Facing the reef, the robot's left is (n.y, -n.x).
    let side = if left { 1.0 } else { -1.0 };
    let height = if level == 2 {
        reef::L2_TIP_HEIGHT
    } else if level == 3 {
        reef::L3_TIP_HEIGHT
    } else {
        reef::L4_TIP_HEIGHT
    };
    Point3 {
        x: c[0] + n.x * reef::BRANCH_RADIUS + side * reef::BRANCH_HALF_SPACING * n.y,
        y: c[1] + n.y * reef::BRANCH_RADIUS - side * reef::BRANCH_HALF_SPACING * n.x,
        z: height,
    }
}
/// A branch pipe end in the world: (r out along the face normal, z) on branch `side` (+1 left).
pub fn pipe_point(red: bool, face: i32, side: f64, r: f64, z: f64) -> Vec3 {
    let c = reef::center(red);
    let n = face_normal(red, face);
    [
        c[0] + n.x * r + side * reef::BRANCH_HALF_SPACING * n.y,
        c[1] + n.y * r - side * reef::BRANCH_HALF_SPACING * n.x,
        z,
    ]
}
pub fn flip(p: Point3, red: bool) -> Point3 {
    if red {
        Point3 {
            x: FIELD_LENGTH - p.x,
            y: FIELD_WIDTH - p.y,
            z: p.z,
        }
    } else {
        p
    }
}
/// Where a coral comes out of each coral station's chute: [left station, right station].
pub fn chute_exits(red: bool) -> [Point3; 2] {
    let left = Point3 {
        x: (station::LEFT_FACE_AX + station::LEFT_FACE_BX) / 2.0,
        y: (station::LEFT_FACE_AY + station::LEFT_FACE_BY) / 2.0,
        z: station::CHUTE_HEIGHT,
    };
    let right = Point3 {
        x: (station::RIGHT_FACE_AX + station::RIGHT_FACE_BX) / 2.0,
        y: (station::RIGHT_FACE_AY + station::RIGHT_FACE_BY) / 2.0,
        z: station::CHUTE_HEIGHT,
    };
    [flip(left, red), flip(right, red)]
}
/// A coral station chute: its opening's two ends (the lip, at the bottom of the opening) and the
/// way out.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Chute {
    pub a: Point3,
    pub b: Point3,
    /// horizontal, from the face toward the field
    pub out: Vec3,
}
impl Chute {
    /// Down the chute: toward the field and down at CHUTE_ANGLE.
    pub fn down(&self) -> Vec3 {
        [
            self.out[0] * station::CHUTE_ANGLE.cos(),
            self.out[1] * station::CHUTE_ANGLE.cos(),
            -station::CHUTE_ANGLE.sin(),
        ]
    }
    /// The point of the opening nearest `p` (horizontally).
    pub fn nearest(&self, p: &Vec3) -> Point3 {
        let (a, b) = (self.a, self.b);
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let t = cpp::clamp(
            ((p[0] - a.x) * dx + (p[1] - a.y) * dy) / (dx * dx + dy * dy),
            0.0,
            1.0,
        );
        Point3 {
            x: a.x + t * dx,
            y: a.y + t * dy,
            z: a.z,
        }
    }
}
/// Each coral station's chute: [left station, right station].
pub fn chutes(red: bool) -> [Chute; 2] {
    let chute = |ax: f64, ay: f64, bx: f64, by: f64| {
        let length = (bx - ax).hypot(by - ay);
        let ux = (bx - ax) / length;
        let uy = (by - ay) / length;
        let inset = station::OPENING_INSET_M;
        let mut c = Chute {
            a: Point3 {
                x: ax + ux * inset,
                y: ay + uy * inset,
                z: station::CHUTE_HEIGHT,
            },
            b: Point3 {
                x: bx - ux * inset,
                y: by - uy * inset,
                z: station::CHUTE_HEIGHT,
            },
            out: [uy, -ux, 0.0],
        };
        // Toward the field: away from the corner the station fills (the field's centre side).
        if c.out[0] * (FIELD_LENGTH / 2.0 - ax) + c.out[1] * (FIELD_WIDTH / 2.0 - ay) < 0.0 {
            c.out = [-uy, ux, 0.0];
        }
        c.a = flip(c.a, red);
        c.b = flip(c.b, red);
        if red {
            c.out = [-c.out[0], -c.out[1], 0.0];
        }
        c
    };
    [
        chute(
            station::LEFT_FACE_AX,
            station::LEFT_FACE_AY,
            station::LEFT_FACE_BX,
            station::LEFT_FACE_BY,
        ),
        chute(
            station::RIGHT_FACE_AX,
            station::RIGHT_FACE_AY,
            station::RIGHT_FACE_BX,
            station::RIGHT_FACE_BY,
        ),
    ]
}
/// Reef algae (per alliance: the six faces, then the three staged ones; blue then red).
pub fn starting_algae() -> Vec<Point3> {
    let mut out = Vec::new();
    for red in [false, true] {
        let c = reef::center(red);
        for face in 0..reef::FACES {
            let n = face_normal(red, face);
            out.push(Point3 {
                x: c[0] + n.x * reef::ALGAE_RADIAL_POSITION,
                y: c[1] + n.y * reef::ALGAE_RADIAL_POSITION,
                z: if reef::HIGH_ALGAE[face as usize] {
                    reef::HIGH_ALGAE_HEIGHT
                } else {
                    reef::LOW_ALGAE_HEIGHT
                },
            });
        }
        for y in staged::Y {
            out.push(flip(
                Point3 {
                    x: staged::X,
                    y,
                    z: staged::ALGAE_HEIGHT,
                },
                red,
            ));
        }
    }
    out
}
/// Staged coral standing under the staged algae.
pub fn staged_coral() -> Vec<Point3> {
    let mut out = Vec::new();
    for red in [false, true] {
        for y in staged::Y {
            out.push(flip(
                Point3 {
                    x: staged::X,
                    y,
                    z: 0.0,
                },
                red,
            ));
        }
    }
    out
}

/// Walls, reefs, coral stations and the barge structure (what robots and algae hit).
pub fn build_field(terrain: &mut Terrain, obstacles: &mut Obstacles) {
    let _ = terrain; // REEFSCAPE has no ramps or bumps on the carpet
    obstacles.set_perimeter(
        0.0,
        0.0,
        FIELD_LENGTH,
        FIELD_WIDTH,
        0.0,
        0.5,
        PERIMETER_NAME,
    );
    // GE-25200: overhead truss, center tower, net rims and end panels. Leave the lanes below open.
    let mut add_box = |name: &str, x: f64, y: f64, dx: f64, dy: f64, bottom: f64, top: f64| {
        obstacles.add_box(
            &format!("{BARGE_PREFIX}/{name}"),
            barge::NET_X + x,
            FIELD_WIDTH / 2.0 + y,
            0.0,
            dx,
            dy,
            bottom,
            top,
        );
    };
    add_box("truss", 0.0, 0.0, 0.305, FIELD_WIDTH, 1.57, 1.881);
    add_box("center_support", 0.0, 0.0, 0.305, 0.305, 0.0, 1.57);
    for side in [-1.0, 1.0] {
        add_box(
            "rim",
            side * barge::RIM_HALF_WIDTH,
            0.0,
            2.0 * barge::RIM_RADIUS,
            7.797,
            barge::RIM_HEIGHT - barge::RIM_RADIUS,
            barge::RIM_HEIGHT + barge::RIM_RADIUS,
        );
        add_box("divider", 0.0, side * 0.156, 1.118, 0.007, 1.881, 2.567);
        add_box("end_panel", 0.0, side * 3.881, 1.118, 0.010, 1.881, 2.262);
    }
    // Thin strips approximate the net's curved cross-section, leaving the top unobstructed.
    const STRIPS: i32 = 24;
    const NET_HALF_WIDTH: f64 = barge::RIM_HALF_WIDTH - barge::RIM_RADIUS;
    const STRIP_WIDTH: f64 = 2.0 * NET_HALF_WIDTH / STRIPS as f64;
    const NET_LENGTH: f64 = barge::BLUE_NET_MAX_Y - barge::BLUE_NET_MIN_Y;
    let net_y = (barge::BLUE_NET_MAX_Y + barge::BLUE_NET_MIN_Y - FIELD_WIDTH) / 2.0;
    for i in 0..STRIPS {
        let x = -NET_HALF_WIDTH + (i as f64 + 0.5) * STRIP_WIDTH;
        let z = barge::NET_BOTTOM_HEIGHT + 1.18 * x * x;
        for side in [-1.0, 1.0] {
            add_box(
                "net",
                x,
                side * net_y,
                STRIP_WIDTH,
                NET_LENGTH,
                z - 0.012,
                z + 0.012,
            );
        }
    }
    for red in [false, true] {
        // Reef base: a hexagon with its flats at the face apothem (vertices at apothem / cos 30).
        let r = reef::FACE_APOTHEM / (PI / 6.0).cos();
        let mut hexagon: Vec<Vec2> = Vec::new();
        for i in 0..6 {
            let a = reef::face_normal(i, red) + PI / 6.0;
            let c = reef::center(red);
            hexagon.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
        }
        obstacles.add_polygon(
            &format!("{REEF_PREFIX}{}", if red { "_red" } else { "_blue" }),
            hexagon,
            0.0,
            2.0,
        );
        // Coral stations fill the field corners on each alliance's wall.
        let right: Vec<Vec2> = vec![
            [station::RIGHT_FACE_AX, 0.0],
            [station::RIGHT_FACE_BX, station::RIGHT_FACE_BY],
            [station::RIGHT_FACE_AX, station::RIGHT_FACE_AY],
        ];
        let left: Vec<Vec2> = vec![
            [station::LEFT_FACE_AX, FIELD_WIDTH],
            [station::LEFT_FACE_AX, station::LEFT_FACE_AY],
            [station::LEFT_FACE_BX, station::LEFT_FACE_BY],
        ];
        for (corner, is_right) in [(&right, true), (&left, false)] {
            let mut v = corner.clone();
            if red {
                for p in v.iter_mut() {
                    *p = [FIELD_LENGTH - p[0], FIELD_WIDTH - p[1]];
                }
            }
            obstacles.add_polygon(
                &format!(
                    "{STATION_PREFIX}{}{}",
                    if red { "_red" } else { "_blue" },
                    if is_right { "_right" } else { "_left" }
                ),
                v,
                0.0,
                1.5,
            );
        }
    }
}

pub mod detail {
    /// C++20 `std::lerp` (the C++ falls back to `a + t * (b - a)` before C++20; the robot builds
    /// with C++20).
    pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
        mayhem_sim::cpp::lerp(a, b, t)
    }
}

/// How far a coral (centre, axis: unit along its length) overlaps an L4 post: distance to its
/// annular wall, so a lined-up post can enter the bore but a sideways strike or an off-centre
/// insertion is stopped. 0 away from the reefs.
pub fn coral_post_overlap_at(center: &Vec3, axis: &Vec3) -> f64 {
    let red = center[0] > FIELD_LENGTH / 2.0;
    let reef_center = reef::center(red);
    if (center[0] - reef_center[0]).hypot(center[1] - reef_center[1]) > 1.1 {
        return 0.0;
    }
    let pipe = &reef::BRANCH_PIPES[reef::L4_POST];
    let mut overlap = 0.0;
    for face in 0..reef::FACES {
        for side in [-1.0, 1.0] {
            let lower = pipe_point(red, face, side, pipe.r0, pipe.z0);
            if (center[0] - lower[0]).hypot(center[1] - lower[1])
                > coral::LENGTH_M / 2.0 + coral::RADIUS_M + reef::PIPE_RADIUS_M
            {
                continue;
            }
            const POST_SAMPLES: i32 = 50;
            for i in 0..=POST_SAMPLES {
                let delta: Vec3 = [
                    lower[0] - center[0],
                    lower[1] - center[1],
                    detail::lerp(pipe.z0, pipe.z1, i as f64 / POST_SAMPLES as f64) - center[2],
                ];
                let along = vec::dot(delta, *axis);
                let radial = vec::norm(vec::sub(delta, vec::scale(*axis, along)));
                let wall =
                    cpp::max_of(&[0.0, coral::BORE_RADIUS_M - radial, radial - coral::RADIUS_M]);
                let end_gap = cpp::max(0.0, along.abs() - coral::LENGTH_M / 2.0);
                overlap = cpp::max(overlap, reef::PIPE_RADIUS_M - wall.hypot(end_gap));
            }
        }
    }
    overlap
}

/// Mechanism collision (mechanism_collision): what a robot's arm, end effector and held pieces
/// meet on this field, and the game's options for them.
///
/// The solids (`Game::mechanism_solids`), by group:
///   "reef"           every branch pipe (trunks, L2-L4 arms, L4 posts: capsules), the base under
///                    the troughs and the core inside the trunks. The troughs are not in it: their
///                    coral-solver shapes (coral_obstacles) are a rough floor and lip, and an end
///                    effector scoring L1 reaches over the real, sloped trough.
///   "barge"          the truss, centre support, rims, dividers, end panels and the net strips
///                    (each 15 mm thicker: the net is soft and thin)
///   "coral station"  the four corner stations. A held coral passes them (STATION_TAG): at the
///                    station it is the coral the chute just handed over, still in the chute.
///   "alliance wall"  each alliance's wall (driver stations), 6 ft 6 in tall
///   "field wall"     the side guardrails, 0.5 m tall, open at each processor's opening
///   "processor"      the processor's face below its opening
pub mod mechanism {
    use super::*;
    use crate::mechanism_collision::{ColliderShape, FieldSolids, WorldShape};
    use mayhem_sim::SurfaceContact;

    /// Solid tags.
    pub const REEF_PIPE_TAG: u32 = 1u32 << 0; // trunks, L2 and L3 arms, L4 arms
    pub const L4_POST_TAG: u32 = 1u32 << 1; // the vertical L4 posts
    pub const REEF_BASE_TAG: u32 = 1u32 << 2; // base and core
    pub const BARGE_TAG: u32 = 1u32 << 3;
    pub const STATION_TAG: u32 = 1u32 << 4;
    /// Shape option (ColliderShape::passes): the channel a coral runs through in an end effector,
    /// where an L4 post may pass (scoring L4 puts the post in the channel).
    pub const OPEN_CHANNEL: u32 = L4_POST_TAG;
    /// Role of a held coral (ColliderShape::role): the reef meets it by its bore over the L4 posts.
    pub const HELD_CORAL_ROLE: u32 = 1u32 << 0;

    pub const REEF: &str = "reef";
    pub const BARGE: &str = "barge";
    pub const STATION: &str = "coral station";
    pub const ALLIANCE_WALL: &str = "alliance wall";
    pub const FIELD_WALL: &str = "field wall";
    pub const PROCESSOR: &str = "processor";

    /// The driver stations' wall (game manual: 6 ft 6 in).
    pub const ALLIANCE_WALL_HEIGHT: f64 = 78.0 * INCH;
    pub const GUARDRAIL_HEIGHT: f64 = 0.5;
    /// How far the walls reach behind the field boundary (anything a mechanism can reach).
    pub const WALL_THICKNESS: f64 = 0.5;
    /// A held algae squeezes this much into what it is pressed against (as into the processor).
    pub const ALGAE_SQUISH: f64 = 0.03;

    /// A held coral, its ends a and b in its component's frame. It goes onto pipes through its
    /// bore, so the reef meets it only at the L4 posts (coral_post_overlap_at: a lined-up post
    /// enters the bore, a sideways one stops it). A coral station's chute hands it over, so it
    /// passes the stations (the station's solid is a block; its chute opening is not cut out).
    /// Every other solid meets it as a capsule.
    pub fn held_coral(a: &Vec3, b: &Vec3) -> ColliderShape {
        let mut s = ColliderShape::capsule(*a, *b, coral::RADIUS_M);
        s.name = "held coral".to_string();
        s.role = HELD_CORAL_ROLE;
        s.passes = REEF_PIPE_TAG | L4_POST_TAG | REEF_BASE_TAG | STATION_TAG;
        s
    }
    /// A held algae, centred at `centre` in its component's frame: a soft ball (ALGAE_SQUISH). It
    /// rests among the reef's pipes where it was picked, and the barge strips it rather than stops
    /// it (the robot decides what the barge does to it), so it passes both.
    pub fn held_algae(centre: &Vec3) -> ColliderShape {
        let mut s = ColliderShape::sphere(*centre, algae::RADIUS_M - ALGAE_SQUISH);
        s.name = "held algae".to_string();
        s.passes = REEF_PIPE_TAG | L4_POST_TAG | BARGE_TAG;
        s
    }

    /// Every REEFSCAPE solid a mechanism can touch (see above).
    pub fn build_solids(solids: &mut FieldSolids) {
        let t = WALL_THICKNESS;
        for red in [false, true] {
            let a = if red { "_red" } else { "_blue" };
            // Alliance walls: across the field's whole width and around its corners.
            solids.add_box(
                &format!("alliance_wall{a}"),
                ALLIANCE_WALL,
                if red {
                    FIELD_LENGTH + t / 2.0
                } else {
                    -t / 2.0
                },
                FIELD_WIDTH / 2.0,
                0.0,
                t,
                FIELD_WIDTH + 2.0 * t,
                0.0,
                ALLIANCE_WALL_HEIGHT,
                0,
                0.0,
            );
            // The side guardrails, with the processor's opening: blue's processor is on the y = 0
            // side.
            let y = if red { FIELD_WIDTH + t / 2.0 } else { -t / 2.0 };
            let px = if red {
                FIELD_LENGTH - processor::BLUE_X
            } else {
                processor::BLUE_X
            };
            let x0 = px - processor::OPENING_HALF_WIDTH;
            let x1 = px + processor::OPENING_HALF_WIDTH;
            let side = if red {
                "field_wall_ymax"
            } else {
                "field_wall_ymin"
            };
            solids.add_box(
                side,
                FIELD_WALL,
                x0 / 2.0,
                y,
                0.0,
                x0,
                t,
                0.0,
                GUARDRAIL_HEIGHT,
                0,
                0.0,
            );
            solids.add_box(
                side,
                FIELD_WALL,
                (x1 + FIELD_LENGTH) / 2.0,
                y,
                0.0,
                FIELD_LENGTH - x1,
                t,
                0.0,
                GUARDRAIL_HEIGHT,
                0,
                0.0,
            );
            solids.add_box(
                &format!("processor{a}"),
                PROCESSOR,
                px,
                y,
                0.0,
                x1 - x0,
                t,
                0.0,
                processor::OPENING_BOTTOM,
                0,
                0.0,
            );
        }
        let mut terrain = Terrain::new();
        let mut field = Obstacles::default();
        build_field(&mut terrain, &mut field);
        let starts = |name: &str, prefix: &str| name.starts_with(prefix);
        solids.add_obstacles(
            &field,
            &|n: &str| {
                if starts(n, STATION_PREFIX) {
                    STATION.to_string()
                } else {
                    String::new()
                }
            },
            STATION_TAG,
            0.0,
        );
        solids.add_obstacles(
            &field,
            &|n: &str| {
                if starts(n, BARGE_PREFIX) {
                    BARGE.to_string()
                } else {
                    String::new()
                }
            },
            BARGE_TAG,
            0.015,
        );
        for red in [false, true] {
            let a = if red { "reef_red" } else { "reef_blue" };
            let c = reef::center(red);
            let hexagon = |apothem: f64| {
                let mut v: Vec<Vec2> = Vec::new();
                let r = apothem / (PI / 6.0).cos();
                for i in 0..6 {
                    let angle = reef::face_normal(i, red) + PI / 6.0;
                    v.push([c[0] + r * angle.cos(), c[1] + r * angle.sin()]);
                }
                v
            };
            solids.add_prism(
                &format!("{a}/base"),
                REEF,
                hexagon(reef::BASE_APOTHEM_M),
                0.0,
                reef::BASE_TOP_M,
                REEF_BASE_TAG,
                0.0,
            );
            solids.add_prism(
                &format!("{a}/core"),
                REEF,
                hexagon(0.45),
                0.0,
                1.45,
                REEF_BASE_TAG,
                0.0,
            );
            for face in 0..reef::FACES {
                let f = format!("{a}/{}", reef::FACE_NAMES[face as usize]);
                for side in [1.0, -1.0] {
                    const PIPE_NAMES: [&str; 5] =
                        ["trunk", "L2 arm", "L3 arm", "L4 arm", "L4 post"];
                    for (i, p) in reef::BRANCH_PIPES.iter().enumerate() {
                        solids.add_capsule(
                            &format!(
                                "{f}{}{}",
                                if side > 0.0 { "/left " } else { "/right " },
                                PIPE_NAMES[i]
                            ),
                            REEF,
                            pipe_point(red, face, side, p.r0, p.z0),
                            pipe_point(red, face, side, p.r1, p.z1),
                            reef::PIPE_RADIUS_M,
                            if i == reef::L4_POST {
                                L4_POST_TAG
                            } else {
                                REEF_PIPE_TAG
                            },
                            0.0,
                        );
                    }
                }
            }
            // A held coral over the L4 posts: through its bore.
            let post = &reef::BRANCH_PIPES[reef::L4_POST];
            solids.add_custom(
                &format!("{a} L4 posts (coral bore)"),
                REEF,
                [c[0] - 1.2, c[1] - 1.2, post.z0 - 0.3],
                [c[0] + 1.2, c[1] + 1.2, post.z1 + 0.3],
                HELD_CORAL_ROLE,
                move |w: &WorldShape| {
                    let mut contact = SurfaceContact::default();
                    let center = vec::scale(vec::add(w.a, w.b), 0.5);
                    let d = vec::sub(w.b, w.a);
                    let len = vec::norm(d);
                    if len < 1e-9 {
                        return contact;
                    }
                    let depth = coral_post_overlap_at(&center, &vec::scale(d, 1.0 / len));
                    if depth <= 0.0 {
                        return contact;
                    }
                    contact.depth = depth;
                    let rx = center[0] - c[0];
                    let ry = center[1] - c[1];
                    let rn = rx.hypot(ry);
                    contact.normal = if rn > 1e-9 {
                        [rx / rn, ry / rn, 0.0]
                    } else {
                        [1.0, 0.0, 0.0]
                    };
                    contact.point = center;
                    contact
                },
                0,
            );
        }
    }
}

/// A coral's pose with its axis along `d`, centred at `c`.
pub fn coral_pose_along(c: &Vec3, d: &Vec3) -> CylinderPose {
    CylinderPose {
        position: *c,
        orientation: vec::from_euler(0.0, -cpp::clamp(d[2], -1.0, 1.0).asin(), d[1].atan2(d[0])),
    }
}

/// What the game recorded for our alliance (a robot sim's metrics extend it).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Score {
    /// Pieces scored for our alliance (any kind).
    pub scored_own_hub: i32,
    /// L1..L4
    pub coral_scored: [i32; 4],
    pub algae_net: i32,
    pub algae_processor: i32,
    pub coral_missed: i32,
    pub points: i32,
    pub auto_points: i32,
    /// Left the starting zone in AUTO.
    pub left: bool,
    /// Corals let go at a branch an algae still sat on (they don't go on).
    pub coral_blocked_by_algae: i32,
    /// Each hit or event worth reading: "<what> at t=<s> ...", in order.
    pub hits: Vec<String>,
    /// Each score: "<piece> <where> at t=<s>".
    pub scores: Vec<String>,
}

/// What the game needs to know about the match this step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Match {
    pub time: f64,
    pub autonomous: bool,
    /// Our alliance is red.
    pub red: bool,
}

/// A reef or staged algae (not a loose ball).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedAlgae {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub present: bool,
    /// Something is pressing it further into the reef (counted once per press).
    pub pressed: bool,
}
impl FixedAlgae {
    /// Staged (on a coral), not on a reef.
    pub fn staged(&self) -> bool {
        self.z < 0.8
    }
}

/// Reef and barge penetration of the points of something (an arm) the robot moves. Superseded by
/// mechanism_solids() (every solid on the field, with MechanismBody); kept for robots that have
/// not moved over.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SolidOverlap {
    pub reef: f64,
    pub barge: f64,
}

/// `snprintf("%.2f")`: Rust's `{:.2}` rounds the exact binary value half to even, which is what
/// glibc and Apple's libc print too.
fn f2(v: f64) -> String {
    format!("{v:.2}")
}

/// A points callback (C++ `std::function<void(const std::string&)>`).
pub type OnPointsFn = Box<dyn FnMut(&str)>;

/// What the game and the processor goals (GamePieces callbacks) both write: the score, the match
/// and the points callback. (C++: the goal callback captures `this`; here they are shared.)
struct Shared {
    score: Rc<RefCell<Score>>,
    match_: Cell<Match>,
    on_points: RefCell<Option<OnPointsFn>>,
}
impl Shared {
    /// Awards points to our alliance, in AUTO's column too if it is AUTO.
    fn add_points(&self, points: i32, what: &str) {
        let m = self.match_.get();
        let text = {
            let mut score = self.score.borrow_mut();
            score.points += points;
            if m.autonomous {
                score.auto_points += points;
            }
            let mut text = format!(
                "{} ({}) at t={} s{}",
                what,
                points,
                f2(m.time),
                if m.autonomous { " (auto)" } else { "" }
            );
            truncate_159(&mut text);
            score.scores.push(text.clone());
            text
        };
        if let Some(f) = self.on_points.borrow_mut().as_mut() {
            f(&text);
        }
    }
}

/// `char text[160]; snprintf(...)` keeps at most 159 bytes.
fn truncate_159(s: &mut String) {
    if s.len() > 159 {
        let mut n = 159;
        while !s.is_char_boundary(n) {
            n -= 1;
        }
        s.truncate(n);
    }
}

#[derive(Clone, Copy, Debug)]
struct StagedPiece {
    piece: i32,
    algae: i32,
    x: f64,
    y: f64,
    knocked: bool,
}
#[derive(Clone, Copy, Debug)]
struct Shot {
    piece: i32,
    time: f64,
}
/// A coral on a branch: s from the tip down the pipe (its centre), v down it.
#[derive(Clone, Copy, Debug, Default)]
struct OnBranch {
    piece: i32,
    alliance: i32,
    face: i32,
    side: i32,
    level: i32,
    /// the pipe's tip
    tip: Vec3,
    /// its direction (toward the tip)
    up: Vec3,
    s: f64,
    v: f64,
    s_max: f64,
    collider: i32,
    resting: bool,
    counted: bool,
}

pub struct Game {
    field_enabled: bool,
    shared: Rc<Shared>,
    terrain: Terrain,
    obstacles: Obstacles,
    coral_obstacles: Obstacles,
    mechanism_solids: FieldSolids,
    algae: GamePieces,
    coral: CylinderPieces,
    fixed_algae: Vec<FixedAlgae>,
    staged: Vec<StagedPiece>,
    shots: Vec<Shot>,
    on_branch: Vec<OnBranch>,
    /// [alliance][face][side][L2..L4]
    branches: [[[[bool; 3]; 2]; 6]; 2],
    trough: [i32; 2],
    algae_scored_in_net: Vec<bool>,
    algae_touching_net: Vec<bool>,
    blocked_piece: i32,
    station_timer: f64,
    normals: RefCell<[[[f64; 2]; reef::FACES as usize]; 2]>,
    normals_valid: Cell<[bool; 2]>,
}

impl Game {
    /// Owners of held coral. The robot's is 0; the reef holds the coral on its branches.
    pub const ROBOT_OWNER: i32 = 0;
    pub const REEF_OWNER: i32 = 1;

    /// `field_enabled`: the REEFSCAPE field (walls, reefs, stations, pieces), or an empty carpet.
    /// `coral_params`: the coral solver's parameters (the robot's body box and push limit).
    /// `score`: where the game records what happened (usually the robot sim's metrics; the C++
    /// holds a `Score&`).
    pub fn new(
        field_enabled: bool,
        coral_params: &CylinderParams,
        score: Rc<RefCell<Score>>,
    ) -> Self {
        let mut g = Game {
            field_enabled,
            shared: Rc::new(Shared {
                score,
                match_: Cell::new(Match::default()),
                on_points: RefCell::new(None),
            }),
            terrain: Terrain::new(),
            obstacles: Obstacles::default(),
            coral_obstacles: Obstacles::default(),
            mechanism_solids: FieldSolids::default(),
            algae: GamePieces::new(algae::params()),
            coral: CylinderPieces::new(*coral_params),
            fixed_algae: Vec::new(),
            staged: Vec::new(),
            shots: Vec::new(),
            on_branch: Vec::new(),
            branches: [[[[false; 3]; 2]; 6]; 2],
            trough: [0; 2],
            algae_scored_in_net: Vec::new(),
            algae_touching_net: Vec::new(),
            blocked_piece: -1,
            station_timer: 0.0,
            normals: RefCell::new([[[0.0; 2]; reef::FACES as usize]; 2]),
            normals_valid: Cell::new([false; 2]),
        };
        if g.field_enabled {
            build_field(&mut g.terrain, &mut g.obstacles);
            mechanism::build_solids(&mut g.mechanism_solids);
            for a in starting_algae() {
                g.fixed_algae.push(FixedAlgae {
                    x: a.x,
                    y: a.y,
                    z: a.z,
                    present: true,
                    pressed: false,
                });
            }
        }
        g
    }

    /// The match this step (the C++ public `match` field).
    pub fn match_(&self) -> Match {
        self.shared.match_.get()
    }
    /// Sets the match this step (the robot sim does every step).
    pub fn set_match(&mut self, m: Match) {
        self.shared.match_.set(m);
    }
    /// Called with the text of each points award (for a "last score" log).
    pub fn set_on_points(&mut self, f: Option<OnPointsFn>) {
        *self.shared.on_points.borrow_mut() = f;
    }
    /// Where the game records what happened (shared with whoever passed it to `new`).
    pub fn score(&self) -> &Rc<RefCell<Score>> {
        &self.shared.score
    }

    pub fn field_enabled(&self) -> bool {
        self.field_enabled
    }
    pub fn field_terrain(&self) -> &Terrain {
        &self.terrain
    }
    pub fn field_terrain_mut(&mut self) -> &mut Terrain {
        &mut self.terrain
    }
    /// The field as robots and algae see it.
    pub fn field_obstacles(&self) -> &Obstacles {
        &self.obstacles
    }
    pub fn field_obstacles_mut(&mut self) -> &mut Obstacles {
        &mut self.obstacles
    }
    /// Every solid a robot's mechanisms (arm, end effector, held pieces) can touch, for
    /// MechanismBody::overlap (mechanism::build_solids lists them). Empty without the field.
    pub fn mechanism_solids(&self) -> &FieldSolids {
        &self.mechanism_solids
    }
    /// The field as coral sees it (the reef's real base, trough and core; its pipes are
    /// colliders).
    pub fn coral_obstacles(&self) -> &Obstacles {
        &self.coral_obstacles
    }
    pub fn algae(&self) -> &GamePieces {
        &self.algae
    }
    pub fn algae_mut(&mut self) -> &mut GamePieces {
        &mut self.algae
    }
    pub fn coral(&self) -> &CylinderPieces {
        &self.coral
    }
    pub fn coral_mut(&mut self) -> &mut CylinderPieces {
        &mut self.coral
    }
    pub fn reef_and_staged_algae(&self) -> &[FixedAlgae] {
        &self.fixed_algae
    }
    pub fn reef_and_staged_algae_mut(&mut self) -> &mut Vec<FixedAlgae> {
        &mut self.fixed_algae
    }

    /// After the robot's coral colliders: the coral's field (reef base, trough, core, every pipe
    /// as a collider, the stations below their chutes), the staged coral, and the processors.
    pub fn place_field_pieces(&mut self) {
        if self.field_enabled {
            self.place_coral_field();
        }
        // The processor is a goal volume. The barge scores when the net catches a loose ball.
        for red in [false, true] {
            // Processor: the ball reaches the wall inside the opening (7 in to 27 in off the
            // carpet, 28 in wide) moving into it. The perimeter wall stops everything else.
            let mut proc = GoalVolume::default();
            proc.name = if red {
                "processor_red"
            } else {
                "processor_blue"
            }
            .to_string();
            proc.shape = GoalShape::Box;
            const R: f64 = algae::RADIUS_M;
            const FIT: f64 = 0.03; // the ball squeezes through a little off-centre
            proc.cx = if red {
                FIELD_LENGTH - processor::BLUE_X
            } else {
                processor::BLUE_X
            };
            proc.cy = if red {
                FIELD_WIDTH - (R - 0.045)
            } else {
                R - 0.045
            };
            proc.half_x = processor::OPENING_HALF_WIDTH - R + FIT;
            proc.half_y = 0.055;
            proc.z_min = processor::OPENING_BOTTOM + R - FIT;
            proc.z_max = processor::OPENING_TOP - R + FIT;
            proc.entry_direction = [0.0, if red { 1.0 } else { -1.0 }, 0.0];
            proc.remove_on_score = true;
            let shared = Rc::clone(&self.shared);
            proc.on_score = on_score(move |_: &mut GamePieces, _: i32, _: i32| {
                if red == shared.match_.get().red {
                    {
                        let mut score = shared.score.borrow_mut();
                        score.algae_processor += 1;
                        score.scored_own_hub += 1;
                    }
                    shared.add_points(points::PROCESSOR, "algae in the processor");
                }
            });
            self.algae.add_goal(proc);
        }
    }

    /// Awards points to our alliance, in AUTO's column too if it is AUTO.
    pub fn add_points(&mut self, points: i32, what: &str) {
        self.shared.add_points(points, what);
    }

    /// End of AUTO: leave points if the robot (centre `x` along the field, blue-origin) is fully
    /// past its starting line with bumpers `bumper_length` long.
    pub fn assess_leave(&mut self, x: f64, bumper_length: f64, red: bool) {
        let own = if red { FIELD_LENGTH - x } else { x };
        let mut score = self.shared.score.borrow_mut();
        if self.field_enabled && own < STARTING_LINE_X - bumper_length / 2.0 && !score.left {
            score.left = true;
            score.points += points::LEAVE;
            score.auto_points += points::LEAVE;
            score.scores.push("leave (3)".to_string());
        }
    }

    // ------------------------------------------------------------------------------- coral

    /// Takes the staged coral nearest (x, y) off the field with its algae (another robot took it).
    pub fn remove_staged_coral(&mut self, x: f64, y: f64) {
        let mut nearest: Option<usize> = None;
        for (i, s) in self.staged.iter().enumerate() {
            if s.piece >= 0
                && (nearest.is_none() || {
                    let n = &self.staged[nearest.unwrap()];
                    (s.x - x).hypot(s.y - y) < (n.x - x).hypot(n.y - y)
                })
            {
                nearest = Some(i);
            }
        }
        let Some(n) = nearest else {
            return;
        };
        self.coral.remove(self.staged[n].piece);
        if self.staged[n].algae >= 0 {
            self.fixed_algae[self.staged[n].algae as usize].present = false;
        }
        self.staged[n].piece = -1;
    }

    /// A robot took coral `piece`: taken standing off its spot, the algae on it falls off.
    pub fn on_coral_picked_up(&mut self, piece: i32) {
        for s in self.staged.iter_mut() {
            if s.piece == piece {
                if !s.knocked && s.algae >= 0 && self.fixed_algae[s.algae as usize].present {
                    let f = &mut self.fixed_algae[s.algae as usize];
                    f.present = false;
                    self.algae.spawn(f.x, f.y, f.z, [0.0, 0.0, 0.0]);
                }
                s.piece = -1;
            }
        }
    }

    /// A coral our robot let go of: watched until it scores in a trough or lands (missed).
    pub fn track_shot(&mut self, piece: i32) {
        self.shots.push(Shot {
            piece,
            time: self.match_().time,
        });
    }

    /// The coral station whose chute opening is within `within` of `p` (0 left, 1 right), or -1.
    pub fn near_chute(&self, p: &Vec3, within: f64, red: bool) -> i32 {
        let chutes = chutes(red);
        let mut at = -1;
        for (k, chute) in chutes.iter().enumerate() {
            let q = chute.nearest(p);
            let d = vec::sub(*p, [q.x, q.y, q.z]);
            if vec::norm(d) <= within {
                at = k as i32;
            }
        }
        at
    }

    /// The human player drops a coral down the chute once the robot has all but stopped there,
    /// pulling in (`waiting`), after their reaction and the coral's slide (`delay`); one coral per
    /// visit (until the robot leaves or has it). True when the coral is dropped now.
    pub fn station_ready(
        &mut self,
        dt: f64,
        at_chute_pulling: bool,
        still: bool,
        delay: f64,
    ) -> bool {
        let waiting = at_chute_pulling && (still || self.station_timer < 0.0);
        self.station_timer = if waiting {
            self.station_timer + dt
        } else {
            0.0
        };
        if self.station_timer < delay {
            return false;
        }
        self.station_timer = -1e9;
        true
    }

    /// The human player's coral down chute `chute`, in line with `at` (the robot's intake: the
    /// nearest point of the opening): it starts up the chute on its floor, end first, moving down
    /// it at the chute's speed, and slides out over the lip (the bottom of the opening) with
    /// gravity. Returns the coral's index.
    pub fn drop_from_chute(&mut self, chute: i32, red: bool, at: &Vec3) -> i32 {
        let c = chutes(red)[chute as usize];
        let exit = c.nearest(at);
        let travel = c.down();
        let off_floor = Self::normalized(&vec::sub(
            c.out,
            vec::scale(travel, vec::dot(c.out, travel)),
        ));
        let center = vec::add(
            vec::sub(
                [exit.x, exit.y, exit.z],
                vec::scale(travel, coral::LENGTH_M / 2.0 + 0.01),
            ),
            vec::scale(off_floor, coral::RADIUS_M + 0.003),
        );
        self.coral.spawn(
            &coral_pose_along(&center, &travel),
            vec::scale(travel, coral::CHUTE_SPEED),
            [0.0, 0.0, 0.0],
        )
    }

    /// A coral out of chute `chute` along `travel`, from the middle of the opening, a radius off
    /// the floor toward `field`. Superseded by drop_from_chute(chute, red, at), which takes the
    /// chute's own slope and drops in line with the robot. (C++ overload `DropFromChute`.)
    pub fn drop_from_chute_along(&mut self, chute: i32, red: bool, travel: &Vec3, field: &Vec3) {
        let exits = chute_exits(red);
        let exit: Vec3 = [
            exits[chute as usize].x,
            exits[chute as usize].y,
            exits[chute as usize].z,
        ];
        let off_floor = Self::normalized(&vec::sub(
            *field,
            vec::scale(*travel, vec::dot(*field, *travel)),
        ));
        let center = vec::add(
            vec::sub(exit, vec::scale(*travel, coral::LENGTH_M / 2.0 + 0.01)),
            vec::scale(off_floor, coral::RADIUS_M + 0.003),
        );
        self.coral.spawn(
            &coral_pose_along(&center, travel),
            vec::scale(*travel, coral::CHUTE_SPEED),
            [0.0, 0.0, 0.0],
        );
    }

    /// The reef algae that starts on this face is still there.
    pub fn reef_algae_present(&self, red: bool, face: i32) -> bool {
        // starting_algae(): per alliance, the six reef faces then the three staged ones.
        let i = (if red { 9usize } else { 0usize }) + face as usize;
        i < self.fixed_algae.len() && self.fixed_algae[i].present
    }

    /// Branch occupancy: [face][left?0:1][level L2..L4].
    pub fn branch_scored(&self, red: bool, face: i32, left: bool, level: i32) -> bool {
        self.branches[if red { 1 } else { 0 }][face as usize][if left { 0 } else { 1 }]
            [(level - 2) as usize]
    }

    /// A coral (centre c, axis d, moving at velocity) whose bore a free branch's tip is going
    /// into, lined up with the pipe: onto the branch it goes, sliding down it. True if it did.
    pub fn try_branch(&mut self, piece: i32, c: &Vec3, d: &Vec3, velocity: &Vec3) -> bool {
        self.try_branch_impl(piece, *c, *d, Some(*velocity))
    }

    /// try_branch, with `velocity` None when it is the piece's own velocity. (step_loose_coral
    /// passes `p.velocity` by reference in the C++, and Hold zeroes it before it is read, so the
    /// coral starts down the pipe at rest; this reads it the same way.)
    fn try_branch_impl(&mut self, piece: i32, c: Vec3, d: Vec3, velocity: Option<Vec3>) -> bool {
        if !self.field_enabled {
            return false;
        }
        for red in [false, true] {
            let alliance = if red { 1 } else { 0 };
            let rcen = reef::center(red);
            if (c[0] - rcen[0]).hypot(c[1] - rcen[1]) > 1.3 {
                continue;
            }
            // A pipe goes into the coral when its tip is inside the coral's bore (just at its end
            // or in), with the coral lined up with the pipe.
            let play = coral::BORE_RADIUS_M - reef::PIPE_OUTER_RADIUS_M;
            for face in 0..6 {
                for side in 0..2 {
                    for level in 2..=4 {
                        if self.branches[alliance][face as usize][side][(level - 2) as usize] {
                            continue;
                        }
                        let pipe = Self::level_pipe(level);
                        let algae_level = level
                            == (if reef::HIGH_ALGAE[face as usize] {
                                3
                            } else {
                                2
                            });
                        let sgn = if side == 0 { 1.0 } else { -1.0 }; // 0: the left branch
                        let base = pipe_point(red, face, sgn, pipe.r0, pipe.z0);
                        let tip = pipe_point(red, face, sgn, pipe.r1, pipe.z1);
                        let up_pipe = Self::normalized(&vec::sub(tip, base));
                        let aligned = vec::dot(d, up_pipe).abs();
                        if aligned < ((if level == 4 { 50.0 } else { 35.0 }) * PI / 180.0).cos() {
                            continue;
                        }
                        let axis = if vec::dot(d, up_pipe) < 0.0 {
                            d
                        } else {
                            vec::scale(d, -1.0)
                        }; // down the pipe
                        let rel = vec::sub(tip, c);
                        let t = vec::dot(rel, axis); // the tip ahead of the centre along the coral
                        let off = vec::sub(rel, vec::scale(axis, t));
                        // (t: the tip ahead of the centre along the coral's travel down the pipe;
                        // at its leading end, t = L/2, or already inside it.)
                        if t > coral::LENGTH_M / 2.0 + 0.015
                            || t < -coral::LENGTH_M / 2.0
                            || vec::norm(off) > play
                        {
                            continue;
                        }
                        // The face's algae rests on this level's two branches (the high one on L3,
                        // the low one on L2): while it is there, a coral cannot go on past it.
                        if algae_level && self.reef_algae_present(red, face) {
                            if self.blocked_piece != piece {
                                self.blocked_piece = piece;
                                let mut score = self.shared.score.borrow_mut();
                                score.coral_blocked_by_algae += 1;
                                let mut text = format!(
                                    "coral at {} L{} at t={} s: the algae is still on those branches",
                                    reef::FACE_NAMES[face as usize],
                                    level,
                                    f2(self.match_().time)
                                );
                                truncate_159(&mut text);
                                score.hits.push(text);
                            }
                            continue;
                        }
                        // On it goes: the coral now follows the pipe (centre s down from the tip).
                        self.branches[alliance][face as usize][side][(level - 2) as usize] = true;
                        self.coral.hold(piece, Self::REEF_OWNER);
                        let mut on = OnBranch {
                            piece,
                            alliance: alliance as i32,
                            face,
                            side: side as i32,
                            level,
                            tip,
                            up: up_pipe,
                            s: vec::dot(vec::sub(tip, c), up_pipe),
                            v: -vec::dot(
                                velocity.unwrap_or(self.coral.pieces()[piece as usize].velocity),
                                up_pipe,
                            ),
                            ..Default::default()
                        };
                        // It rests with its lower end on the trunk (L2, L3) or the post's bend (L4).
                        let pipe_length = vec::norm(vec::sub(tip, base));
                        on.s_max = pipe_length
                            - (if level == 4 { 0.02 } else { 0.03 })
                            - coral::LENGTH_M / 2.0;
                        let mut body = MechanismCollider::default();
                        body.name = "scored coral".to_string();
                        body.shape = ColliderKind::Capsule;
                        body.robot_frame = false;
                        body.radius = coral::RADIUS_M;
                        on.collider = self.coral.add_collider(body);
                        self.on_branch.push(on);
                        self.shots.retain(|s| s.piece != piece);
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Loose coral: one a branch goes into (pushed or dropped onto it), staged coral knocked off
    /// its spot or tipped (its algae falls), and coral our robot let go of landing in a trough
    /// (L1) or somewhere else (missed).
    pub fn step_loose_coral(&mut self) {
        let mut i = 0;
        // (TryBranch only marks pieces held; the C++ keeps a reference to the pieces across it.)
        while i < self.coral.pieces().len() {
            let p = &self.coral.pieces()[i];
            if p.state != CylinderState::Flying
                && p.state != CylinderState::Lying
                && p.state != CylinderState::Standing
            {
                i += 1;
                continue;
            }
            if p.position[2] > 0.5 && !p.asleep {
                let (position, axis) = (p.position, p.axis());
                self.try_branch_impl(i as i32, position, axis, None);
            }
            i += 1;
        }
        for si in 0..self.staged.len() {
            let s = self.staged[si];
            if s.piece < 0 || s.knocked {
                continue;
            }
            let p = &self.coral.pieces()[s.piece as usize];
            let axis = p.axis();
            let tipped =
                axis[2] < (10.0 * PI / 180.0).cos() && -axis[2] < (10.0 * PI / 180.0).cos();
            let moved = (p.position[0] - s.x).hypot(p.position[1] - s.y) > 0.02;
            if !tipped && !moved {
                continue;
            }
            let pv = p.velocity;
            self.staged[si].knocked = true;
            if s.algae >= 0 && self.fixed_algae[s.algae as usize].present {
                let f = &mut self.fixed_algae[s.algae as usize];
                f.present = false;
                self.algae.spawn(f.x, f.y, f.z, [pv[0], pv[1], 0.0]);
            }
            let mut text = format!(
                "staged coral knocked over at t={} s",
                f2(self.match_().time)
            );
            truncate_159(&mut text);
            self.shared.score.borrow_mut().hits.push(text);
        }
        let mut it = 0;
        while it < self.shots.len() {
            let shot = self.shots[it];
            let p = &self.coral.pieces()[shot.piece as usize];
            if p.state == CylinderState::Held || p.state == CylinderState::Removed {
                self.shots.remove(it);
                continue;
            }
            let m = self.match_();
            let settled = p.asleep || (m.time - shot.time > 0.3 && vec::norm(p.velocity) < 0.05);
            if !settled && m.time - shot.time < 4.0 {
                it += 1;
                continue;
            }
            let position = p.position;
            let mut trough = false;
            if self.field_enabled {
                let red = m.red;
                let mut face = 0;
                while face < 6 && !trough {
                    let n = face_normal(red, face);
                    let fcen = face_center(red, face);
                    let out = (position[0] - fcen.x) * n.x + (position[1] - fcen.y) * n.y;
                    let along = -(position[0] - fcen.x) * n.y + (position[1] - fcen.y) * n.x;
                    // (In the trough: between the lip and the trunks, on the base.)
                    if out > -0.24
                        && out < reef::TROUGH_DEPTH + 0.02
                        && along.abs() < 0.42
                        && position[2] > reef::TROUGH_HEIGHT - 0.02
                        && position[2] < reef::TROUGH_TOP_HEIGHT + 0.05
                    {
                        trough = true;
                        self.trough[if red { 1 } else { 0 }] += 1;
                        {
                            let mut score = self.shared.score.borrow_mut();
                            score.coral_scored[0] += 1;
                            score.scored_own_hub += 1;
                        }
                        self.add_points(
                            if m.autonomous {
                                points::CORAL_AUTO[0]
                            } else {
                                points::CORAL_TELEOP[0]
                            },
                            &format!("coral L1 trough {}", reef::FACE_NAMES[face as usize]),
                        );
                    }
                    face += 1;
                }
            }
            if !trough {
                let mut score = self.shared.score.borrow_mut();
                score.coral_missed += 1;
                let mut text = format!(
                    "coral missed at t={} s, landed near ({}, {}, {})",
                    f2(m.time),
                    f2(position[0]),
                    f2(position[1]),
                    f2(position[2])
                );
                truncate_159(&mut text);
                score.scores.push(text);
            }
            self.shots.remove(it);
        }
    }

    /// Coral on branches slide down the pipe (gravity along it, Coulomb friction) and count at
    /// rest.
    pub fn step_coral_on_branches(&mut self, dt: f64) {
        for k in 0..self.on_branch.len() {
            let on = &mut self.on_branch[k];
            if !on.resting {
                let along = GRAVITY * on.up[2];
                let friction = coral::PIPE_FRICTION
                    * GRAVITY
                    * cpp::max(0.0, 1.0 - on.up[2] * on.up[2]).sqrt();
                let mut accel = along;
                if on.v.abs() > 1e-4 {
                    accel -= friction.copysign(on.v);
                } else if along <= friction {
                    accel = 0.0;
                } else {
                    accel -= friction;
                }
                on.v += accel * dt;
                on.s += on.v * dt;
                if on.s >= on.s_max {
                    on.s = on.s_max;
                    on.v = 0.0;
                    on.resting = true;
                }
            }
            let on = *on;
            let c = vec::sub(on.tip, vec::scale(on.up, on.s));
            self.coral
                .set_held_pose(on.piece, &coral_pose_along(&c, &on.up));
            let body = self.coral.collider(on.collider);
            body.a = vec::add(
                c,
                vec::scale(on.up, coral::LENGTH_M / 2.0 - coral::RADIUS_M),
            );
            body.b = vec::sub(
                c,
                vec::scale(on.up, coral::LENGTH_M / 2.0 - coral::RADIUS_M),
            );
            if on.resting && !on.counted {
                self.on_branch[k].counted = true;
                let m = self.match_();
                let ours = on.alliance == (if m.red { 1 } else { 0 });
                if ours {
                    let level = (on.level - 1) as usize;
                    {
                        let mut score = self.shared.score.borrow_mut();
                        score.coral_scored[level] += 1;
                        score.scored_own_hub += 1;
                    }
                    self.add_points(
                        if m.autonomous {
                            points::CORAL_AUTO[level]
                        } else {
                            points::CORAL_TELEOP[level]
                        },
                        &format!(
                            "coral {}{} L{}",
                            reef::FACE_NAMES[on.face as usize],
                            if on.side == 0 { " left" } else { " right" },
                            on.level
                        ),
                    );
                }
            }
        }
    }

    /// The coral solver's step on the coral's field.
    pub fn step_coral_physics(&mut self, dt: f64) {
        self.coral
            .step(dt, Some(&self.terrain), Some(&self.coral_obstacles));
    }

    /// How far a coral (centre, axis: unit along its length) overlaps an L4 post: distance to its
    /// annular wall, so a lined-up post can enter the bore but a sideways strike or an off-centre
    /// insertion is stopped.
    pub fn coral_post_overlap(&self, center: &Vec3, axis: &Vec3) -> f64 {
        if self.field_enabled {
            coral_post_overlap_at(center, axis)
        } else {
            0.0
        }
    }

    /// Adds how far world point (x, y, z) is inside the `red` reef's pipes and base (when
    /// `near_reef`) and the barge (a 15 mm probe, when `near_barge`). `skip_l4_post`: the point is
    /// where an L4 post may pass (the coral path's open channel).
    #[allow(clippy::too_many_arguments)]
    pub fn add_point_overlap(
        &self,
        x: f64,
        y: f64,
        z: f64,
        red: bool,
        near_reef: bool,
        near_barge: bool,
        skip_l4_post: bool,
        overlap: &mut SolidOverlap,
    ) {
        if near_barge && (x - barge::NET_X).abs() < 0.6 {
            for i in 0..self.obstacles.prisms().len() {
                if !self.obstacles.prisms()[i].name.starts_with(BARGE_PREFIX) {
                    continue;
                }
                overlap.barge = cpp::max(
                    overlap.barge,
                    self.obstacles.sphere_vs_prism(x, y, z, 0.015, i).depth,
                );
            }
        }
        if !near_reef {
            return;
        }
        let center = reef::center(red);
        let cx = center[0];
        let cy = center[1];
        let normals = self.normals(red);
        let mut out = -1e9;
        for &[nx, ny] in normals.iter() {
            let r = (x - cx) * nx + (y - cy) * ny;
            out = cpp::max(out, r);
            let lateral = -(x - cx) * ny + (y - cy) * nx;
            for side in [-1.0, 1.0] {
                let dl = lateral - side * reef::BRANCH_HALF_SPACING;
                if dl.abs() > reef::PIPE_RADIUS_M || r < 0.3 {
                    continue;
                }
                for (i, pipe) in reef::BRANCH_PIPES.iter().enumerate() {
                    if skip_l4_post && i == reef::L4_POST {
                        continue;
                    }
                    let dr = pipe.r1 - pipe.r0;
                    let dz = pipe.z1 - pipe.z0;
                    let t = cpp::clamp(
                        ((r - pipe.r0) * dr + (z - pipe.z0) * dz) / (dr * dr + dz * dz),
                        0.0,
                        1.0,
                    );
                    let d = cpp::hypot3(r - pipe.r0 - t * dr, z - pipe.z0 - t * dz, dl);
                    overlap.reef = cpp::max(overlap.reef, reef::PIPE_RADIUS_M - d);
                }
            }
        }
        if z < reef::BASE_TOP_M {
            overlap.reef = cpp::max(overlap.reef, reef::BASE_APOTHEM_M - out);
        }
    }

    // ------------------------------------------------------------------------------- algae

    /// The algae solver's step, then the net: a ball held up by the net (or a ball on it) counts.
    pub fn step_algae_and_net(&mut self, dt: f64) {
        const RADIUS: f64 = algae::RADIUS_M;
        self.algae
            .step(dt, Some(&self.terrain), Some(&self.obstacles));
        if !self.field_enabled {
            return;
        }
        let balls = self.algae.balls();
        self.algae_scored_in_net.resize(balls.len(), false);
        self.algae_touching_net.clear();
        self.algae_touching_net.resize(balls.len(), false);
        let in_net = |ball: &Ball| {
            let x = ball.position[0];
            let y = ball.position[1];
            let z = ball.position[2];
            let blue_y = cpp::max(y, FIELD_WIDTH - y);
            (ball.state == PieceState::Flying || ball.state == PieceState::OnGround)
                && (x - barge::NET_X).abs() < barge::RIM_HALF_WIDTH
                && blue_y >= barge::BLUE_NET_MIN_Y
                && blue_y <= barge::BLUE_NET_MAX_Y
                && z > barge::NET_BOTTOM_HEIGHT
        };
        for (i, ball) in balls.iter().enumerate() {
            if ball.state == PieceState::Removed {
                self.algae_scored_in_net[i] = false;
                continue;
            }
            if !in_net(ball) {
                continue;
            }
            let x = ball.position[0];
            let y = ball.position[1];
            let z = ball.position[2];
            for j in 0..self.obstacles.prisms().len() {
                if self.obstacles.prisms()[j].name != "barge/net" {
                    continue;
                }
                // The ball was already separated by the contact solver. A small probe finds that
                // surface.
                let c = self.obstacles.sphere_vs_prism(x, y, z, RADIUS + 0.001, j);
                if c.depth > 0.0 && c.normal[2] > 0.5 {
                    self.algae_touching_net[i] = true;
                    break;
                }
            }
        }
        let mut scored = Vec::new();
        for i in 0..balls.len() {
            if self.algae_scored_in_net[i] || !in_net(&balls[i]) {
                continue;
            }
            let x = balls[i].position[0];
            let y = balls[i].position[1];
            let z = balls[i].position[2];
            let mut supported = self.algae_touching_net[i];
            // A ball can land on one that's already sitting against the net (REEFSCAPE 6.5.1).
            let mut j = 0;
            while j < balls.len() && !supported {
                if !self.algae_touching_net[j] {
                    j += 1;
                    continue;
                }
                let sx = balls[j].position[0];
                let sy = balls[j].position[1];
                let sz = balls[j].position[2];
                supported = z > sz && cpp::hypot3(x - sx, y - sy, z - sz) <= 2.0 * RADIUS + 0.002;
                j += 1;
            }
            if !supported {
                continue;
            }
            self.algae_scored_in_net[i] = true;
            scored.push(y < FIELD_WIDTH / 2.0);
        }
        // (Awarded in the same order the C++ awards them in the loop above: nothing it reads
        // depends on the awards.)
        for red in scored {
            if red == self.match_().red {
                {
                    let mut score = self.shared.score.borrow_mut();
                    score.algae_net += 1;
                    score.scored_own_hub += 1;
                }
                self.add_points(points::NET, "algae in the net");
            }
        }
    }

    /// A reef algae knocked off, or a staged one taken: off its pipes (or coral) and into the air
    /// at `velocity`.
    pub fn release_fixed_algae(&mut self, i: usize, velocity: &Vec3) {
        let f = &mut self.fixed_algae[i];
        f.present = false;
        self.algae.spawn(f.x, f.y, f.z, *velocity);
    }

    pub fn normalized(v: &Vec3) -> Vec3 {
        let n = vec::norm(*v);
        if n > 1e-12 {
            vec::scale(*v, 1.0 / n)
        } else {
            [1.0, 0.0, 0.0]
        }
    }

    /// The pipe a coral goes onto at a level: the L2 / L3 arm, or the L4 post.
    fn level_pipe(level: i32) -> &'static reef::Pipe {
        &reef::BRANCH_PIPES[if level == 2 {
            1
        } else if level == 3 {
            2
        } else {
            reef::L4_POST
        }]
    }

    fn normals(&self, red: bool) -> [[f64; 2]; reef::FACES as usize] {
        let k = if red { 1 } else { 0 };
        let mut valid = self.normals_valid.get();
        if !valid[k] {
            let mut n = self.normals.borrow_mut();
            for face in 0..reef::FACES {
                let angle = reef::face_normal(face, red);
                n[k][face as usize] = [angle.cos(), angle.sin()];
            }
            valid[k] = true;
            self.normals_valid.set(valid);
        }
        self.normals.borrow()[k]
    }

    /// The field for coral. The robots' reef block (a solid hexagon 2 m tall) becomes what a coral
    /// can actually hit: the base under the trough, the trough's lip, the core inside the trunks
    /// and (colliders) every pipe; the stations stop below their chutes. Then the staged coral,
    /// standing, each with its algae balanced on top.
    fn place_coral_field(&mut self) {
        let mut unused = Terrain::new();
        build_field(&mut unused, &mut self.coral_obstacles);
        for i in 0..self.coral_obstacles.prisms().len() {
            let name = &self.coral_obstacles.prisms()[i].name;
            if name.starts_with(REEF_PREFIX) || name.starts_with(STATION_PREFIX) {
                self.coral_obstacles.set_enabled(i as i32, false);
            }
        }
        for red in [false, true] {
            let c = reef::center(red);
            let hexagon = |apothem: f64| {
                let mut v: Vec<Vec2> = Vec::new();
                let r = apothem / (PI / 6.0).cos();
                for i in 0..6 {
                    let a = reef::face_normal(i, red) + PI / 6.0;
                    v.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
                }
                v
            };
            self.coral_obstacles.add_polygon(
                "reef base",
                hexagon(reef::BASE_APOTHEM_M),
                0.0,
                reef::BASE_TOP_M,
            );
            self.coral_obstacles
                .add_polygon("reef core", hexagon(0.45), 0.0, 1.45);
            // Each face's trough: its floor out to the lip, and the lip (6 in out, 25.5 in tall).
            for face in 0..6 {
                let n = face_normal(red, face);
                let fcen = face_center(red, face);
                let half = 0.42;
                let make_box = |r0: f64, r1: f64| {
                    let t: Vec2 = [-n.y, n.x];
                    vec![
                        [
                            fcen.x + n.x * r0 - t[0] * half,
                            fcen.y + n.y * r0 - t[1] * half,
                        ],
                        [
                            fcen.x + n.x * r1 - t[0] * half,
                            fcen.y + n.y * r1 - t[1] * half,
                        ],
                        [
                            fcen.x + n.x * r1 + t[0] * half,
                            fcen.y + n.y * r1 + t[1] * half,
                        ],
                        [
                            fcen.x + n.x * r0 + t[0] * half,
                            fcen.y + n.y * r0 + t[1] * half,
                        ],
                    ]
                };
                self.coral_obstacles.add_polygon(
                    "trough floor",
                    make_box(-0.05, reef::TROUGH_DEPTH),
                    0.0,
                    reef::TROUGH_HEIGHT,
                );
                self.coral_obstacles.add_polygon(
                    "trough lip",
                    make_box(reef::TROUGH_DEPTH, reef::TROUGH_DEPTH + 0.02),
                    0.0,
                    reef::TROUGH_TOP_HEIGHT,
                );
            }
            // Every branch pipe.
            for face in 0..6 {
                for side in [1.0, -1.0] {
                    for p in &reef::BRANCH_PIPES {
                        let mut pipe = MechanismCollider::default();
                        pipe.name = "reef pipe".to_string();
                        pipe.shape = ColliderKind::Capsule;
                        pipe.robot_frame = false;
                        pipe.a = pipe_point(red, face, side, p.r0, p.z0);
                        pipe.b = pipe_point(red, face, side, p.r1, p.z1);
                        pipe.radius = reef::PIPE_RADIUS_M;
                        pipe.friction = coral::PIPE_FRICTION;
                        self.coral.add_collider(pipe);
                    }
                }
            }
        }
        // The stations up to their chutes.
        {
            let right: Vec<Vec2> = vec![
                [station::RIGHT_FACE_AX, 0.0],
                [station::RIGHT_FACE_BX, station::RIGHT_FACE_BY],
                [station::RIGHT_FACE_AX, station::RIGHT_FACE_AY],
            ];
            let left: Vec<Vec2> = vec![
                [station::LEFT_FACE_AX, FIELD_WIDTH],
                [station::LEFT_FACE_AX, station::LEFT_FACE_AY],
                [station::LEFT_FACE_BX, station::LEFT_FACE_BY],
            ];
            for red in [false, true] {
                for corner in [&right, &left] {
                    let mut v = corner.clone();
                    if red {
                        for p in v.iter_mut() {
                            *p = [FIELD_LENGTH - p[0], FIELD_WIDTH - p[1]];
                        }
                    }
                    // The face below the opening: the chute's lip overhangs it (LIP_OVERHANG_M),
                    // and its top is 25 cm under the lip, so a coral tipping off the lip falls
                    // past it to the carpet (nearer, a tilted coral beside its top edge was held
                    // up there: the coral solver's face-normal test does not see it clear the
                    // edge). (v: the corner, then the face's two ends.)
                    let ex = v[2][0] - v[1][0];
                    let ey = v[2][1] - v[1][1];
                    let el = ex.hypot(ey);
                    let mut nx = -ey / el;
                    let mut ny = ex / el; // square to the face, toward the corner
                    if nx * (v[0][0] - v[1][0]) + ny * (v[0][1] - v[1][1]) < 0.0 {
                        nx = -nx;
                        ny = -ny;
                    }
                    for p in v.iter_mut().skip(1) {
                        *p = [
                            p[0] + nx * station::LIP_OVERHANG_M,
                            p[1] + ny * station::LIP_OVERHANG_M,
                        ];
                    }
                    self.coral_obstacles.add_polygon(
                        "station",
                        v,
                        0.0,
                        station::CHUTE_HEIGHT - 0.25,
                    );
                }
                // Each chute's floor: a slab rising into the station from the lip at CHUTE_ANGLE,
                // as wide as the opening (its frame: x up the chute, y along the face, z off the
                // floor).
                for c in chutes(red) {
                    let mut floor = MechanismCollider::default();
                    floor.name = "chute floor".to_string();
                    floor.shape = ColliderKind::Polygon;
                    floor.robot_frame = false;
                    floor.position = [(c.a.x + c.b.x) / 2.0, (c.a.y + c.b.y) / 2.0, c.a.z];
                    floor.orientation =
                        vec::from_euler(0.0, -station::CHUTE_ANGLE, (-c.out[1]).atan2(-c.out[0]));
                    floor.outline = vec![
                        [0.0, 0.0],
                        [station::CHUTE_FLOOR_LENGTH_M, 0.0],
                        [station::CHUTE_FLOOR_LENGTH_M, -0.03],
                        [0.0, -0.03],
                    ];
                    floor.width = (c.b.x - c.a.x).hypot(c.b.y - c.a.y);
                    floor.friction = 0.2;
                    self.coral.add_collider(floor);
                }
            }
        }
        for p in staged_coral() {
            let mut staged = StagedPiece {
                piece: self.coral.spawn_standing(p.x, p.y, 0.0),
                algae: -1,
                x: p.x,
                y: p.y,
                knocked: false,
            };
            for (i, f) in self.fixed_algae.iter().enumerate() {
                if f.z < 0.8 && (f.x - p.x).hypot(f.y - p.y) < 0.05 {
                    staged.algae = i as i32;
                }
            }
            self.staged.push(staged);
        }
    }
}

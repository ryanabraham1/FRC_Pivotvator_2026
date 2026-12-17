//! `FieldConstants.h`: 2025 REEFSCAPE field geometry (welded field), blue-origin metres and
//! radians, for the robot code.
//!
//! The numbers are Mayhem's (`mayhem::games::reefscape2025`, from the 2025 field drawings), the
//! same field the simulator plays on: change them there. The field is rotationally symmetric: the
//! red copy of any blue element is [`flip_rotational`]`(blue)`.
//!
//! Units: every constant is a plain `f64` in metres (the C++ is already `double` metres, the
//! inch values written as `x * kInch`); angles named `..._DEG` stay in degrees as in the C++.
//!
//! TODO(integration): every value below is a copy of `mayhem_game::games::reefscape2025`, written
//! with the same expression as `reefscape2025.hpp`, so this crate builds on its own. Once
//! `mayhem-game` lands, re-export them from there (as the C++ does) and delete the copies.

use wpimath::{Pose2d, Rotation2d, Translation2d};

// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const FIELD_LENGTH: f64 = 17.548;
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const FIELD_WIDTH: f64 = 8.052;
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const INCH: f64 = 0.0254;

/// Red copy of a blue point: rotated 180 degrees about the field centre.
pub fn flip_rotational(blue: Translation2d) -> Translation2d {
    Translation2d::new(FIELD_LENGTH - blue.x(), FIELD_WIDTH - blue.y())
}
/// Red copy of a blue pose: rotated 180 degrees about the field centre.
pub fn flip_rotational_pose(blue: &Pose2d) -> Pose2d {
    // C++ `frc::Rotation2d{180_deg}`: WPILib's units convert degrees to radians as
    // `(value * pi) / 180` (units/base.h), written out here so the bits match.
    let half_turn = Rotation2d::from_radians(180.0 * std::f64::consts::PI / 180.0);
    Pose2d::new(
        flip_rotational(blue.translation()),
        blue.rotation() + half_turn,
    )
}

/// Blue starting line (robots start with bumpers touching it, on the barge side).
// TODO(integration): re-export from mayhem_game::games::reefscape2025
pub const STARTING_LINE_X: f64 = 7.6057;

pub mod reef {
    use super::{flip_rotational, INCH};
    use wpimath::Translation2d;

    /// Blue reef centre (176.746 in, 158.501 in).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const CENTER_X: f64 = 4.4893;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const CENTER_Y: f64 = 4.0259;
    /// Centre to each of the six flat faces (65.5 in across flats).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const FACE_APOTHEM: f64 = 32.75 * INCH;
    /// Centre to the branch pipes' tips (L2-L4), along a face normal.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BRANCH_RADIUS: f64 = 30.738 * INCH;
    /// Each face's two branches sit this far either side of the face centre.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BRANCH_HALF_SPACING: f64 = 6.469 * INCH;
    /// Branch tip heights above the carpet. L2/L3 pipes point 35 deg up toward the robot; L4 is a
    /// vertical post.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const L2_TIP_HEIGHT: f64 = 31.875 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const L3_TIP_HEIGHT: f64 = 47.625 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const L4_TIP_HEIGHT: f64 = 72.0 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BRANCH_PITCH_DEG: f64 = 35.0;
    /// L1 trough: front lip height and how far it stands out from the face.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const TROUGH_HEIGHT: f64 = 18.0 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const TROUGH_TOP_HEIGHT: f64 = 25.5 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const TROUGH_DEPTH: f64 = 6.0 * INCH;
    /// Algae rest between the branches of each face: low (L2-L3) and high (L3-L4) centres.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const ALGAE_RADIAL_POSITION: f64 = 0.83;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const LOW_ALGAE_HEIGHT: f64 = 0.95;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const HIGH_ALGAE_HEIGHT: f64 = 1.35;

    /// The six faces, by the outward normal's field angle (blue reef): AB faces the blue driver
    /// station (180 deg), then counter-clockwise seen from above: KL (120), IJ (60), GH (0, facing
    /// the barge), EF (-60), CD (-120). The first letter of each pair is the branch on the
    /// robot's left when it faces the reef.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const FACES: i32 = 6;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const FACE_NORMAL_DEG: [f64; FACES as usize] = [180.0, 240.0, 300.0, 0.0, 60.0, 120.0];
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const FACE_NAMES: [&str; FACES as usize] = ["AB", "CD", "EF", "GH", "IJ", "KL"];
    /// Which faces hold their algae high (L3-L4): AB, EF and IJ.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const HIGH_ALGAE: [bool; FACES as usize] = [true, false, true, false, true, false];

    /// This alliance's reef centre.
    pub fn center(red: bool) -> Translation2d {
        let blue = Translation2d::new(CENTER_X, CENTER_Y);
        if red {
            flip_rotational(blue)
        } else {
            blue
        }
    }
    /// Outward face normal angle (rad) for face `face` of this alliance's reef.
    pub fn face_normal(face: i32, red: bool) -> f64 {
        let a = FACE_NORMAL_DEG[face as usize] * std::f64::consts::PI / 180.0;
        if red {
            a + std::f64::consts::PI
        } else {
            a
        }
    }
}

pub mod station {
    use super::INCH;

    // Blue coral stations: the right one (as the blue drivers see it) in the y = 0 corner, the
    // left one in the y = 8.052 corner. Each face runs between two points on the walls; robots
    // load facing it.
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIGHT_FACE_AX: f64 = 0.0;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIGHT_FACE_AY: f64 = 1.312;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIGHT_FACE_BX: f64 = 1.703;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIGHT_FACE_BY: f64 = 0.0;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const LEFT_FACE_AX: f64 = 0.0;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const LEFT_FACE_AY: f64 = 6.740;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const LEFT_FACE_BX: f64 = 1.703;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const LEFT_FACE_BY: f64 = 8.052;
    /// Coral leaves the chute at this height (bottom of the opening).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const CHUTE_HEIGHT: f64 = 37.5 * INCH;
}

pub mod processor {
    use super::INCH;

    /// Blue processor opening on the y = 0 wall (robots face -y to score).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BLUE_X: f64 = 5.988;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BLUE_Y: f64 = 0.0;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const OPENING_BOTTOM: f64 = 7.0 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const OPENING_TOP: f64 = 27.0 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const OPENING_HALF_WIDTH: f64 = 14.0 * INCH;
}

pub mod barge {
    use super::{FIELD_LENGTH, FIELD_WIDTH};

    /// Centre line of the barge (the nets hang over it).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const NET_X: f64 = FIELD_LENGTH / 2.0;
    // Welded field CAD, GE-25216 (outer tubes) and GE-25228 (sagging net).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BLUE_NET_MIN_Y: f64 = FIELD_WIDTH / 2.0 + 0.165;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const BLUE_NET_MAX_Y: f64 = FIELD_WIDTH / 2.0 + 3.822;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIM_HALF_WIDTH: f64 = 0.508;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIM_HEIGHT: f64 = 2.224;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const RIM_RADIUS: f64 = 0.015;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const NET_BOTTOM_HEIGHT: f64 = 1.908;
}

pub mod staged {
    use super::INCH;

    /// Blue staged pieces ("lollipops": a coral standing up, an algae on top).
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const X: f64 = 48.0 * INCH;
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const Y: [f64; 3] = [5.855, 4.026, 2.197];
    // TODO(integration): re-export from mayhem_game::games::reefscape2025
    pub const ALGAE_HEIGHT: f64 = 0.51;
}

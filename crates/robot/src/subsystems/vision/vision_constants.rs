//! `subsystems/vision/VisionConstants.h` + `VisionConstants.cpp` (namespace `vision`).
//!
//! Units: metres and radians (the C++ `_in` and `_deg` literals converted as WPILib's units
//! library does: inches times 0.0254, degrees times pi / 180).

use crate::platform::apriltag::{AprilTagField, AprilTagFieldLayout};
use std::sync::LazyLock;
use wpimath::{Rotation3d, Transform3d, Translation3d};

const INCH: f64 = 0.0254;
const fn deg(d: f64) -> f64 {
    d * std::f64::consts::PI / 180.0
}

/// Immutable data, so one copy for every thread (not robot state).
static LAYOUT: LazyLock<AprilTagFieldLayout> =
    LazyLock::new(|| AprilTagFieldLayout::load_field(AprilTagField::K2025ReefscapeWelded));

/// The 2025 REEFSCAPE welded field. Loaded once on first use.
pub fn april_tag_layout() -> &'static AprilTagFieldLayout {
    &LAYOUT
}

/// Cameras. NOT IN THE CAD (00. Main Unconstrained has no camera mounts): these are the front
/// corners of the frame, 8 in up, looking 30 deg outward and 15 deg up so the reef tags are in
/// view while lining up. Set them to the real mounts (PhotonVision camera names and
/// robot-to-camera transforms) before trusting vision on the robot.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    /// The camera's name in PhotonVision.
    pub name: &'static str,
    pub robot_to_camera: Transform3d,
}

pub static ROBOT_TO_FRONT_LEFT_CAM: LazyLock<Transform3d> = LazyLock::new(|| {
    Transform3d::new(
        Translation3d::new(11.0 * INCH, 11.0 * INCH, 8.0 * INCH),
        Rotation3d::new(deg(0.0), deg(-15.0), deg(30.0)),
    )
});
pub static ROBOT_TO_FRONT_RIGHT_CAM: LazyLock<Transform3d> = LazyLock::new(|| {
    Transform3d::new(
        Translation3d::new(11.0 * INCH, -11.0 * INCH, 8.0 * INCH),
        Rotation3d::new(deg(0.0), deg(-15.0), deg(-30.0)),
    )
});
pub static CAMERAS: LazyLock<[Camera; 2]> = LazyLock::new(|| {
    [
        Camera {
            name: "frontLeft",
            robot_to_camera: *ROBOT_TO_FRONT_LEFT_CAM,
        },
        Camera {
            name: "frontRight",
            robot_to_camera: *ROBOT_TO_FRONT_RIGHT_CAM,
        },
    ]
});

pub const MAX_AMBIGUITY: f64 = 0.3;
pub const MAX_Z_ERROR: f64 = 0.75;

/// Pose standard deviations for one tag at 1 m (m, rad); scaled by distance^2 / tag count.
pub const LINEAR_STD_DEV_BASELINE: f64 = 0.02;
pub const ANGULAR_STD_DEV_BASELINE: f64 = 0.99;
/// Per camera, to trust some more than others.
pub const CAMERA_STD_DEV_FACTORS: [f64; 2] = [1.0, 1.0];

/// Tags that are not on a reef (stations, processors, barge); observations using any of them are
/// trusted 1.3x less. Reef tags are 6-11 (red) and 17-22 (blue).
pub const NON_REEF: [i16; 10] = [1, 2, 3, 4, 5, 12, 13, 14, 15, 16];

/// The simulated cameras (VisionIOSim).
pub mod sim {
    use super::deg;

    /// (rad)
    pub const HORIZONTAL_FOV: f64 = deg(80.0);
    pub const VERTICAL_FOV: f64 = deg(64.0);
    /// (m)
    pub const MAX_RANGE: f64 = 6.0;
    /// Tags seen more than this far off their facing direction are not detected (rad).
    pub const MAX_VIEW_ANGLE: f64 = deg(70.0);
    pub const SINGLE_TAG_AMBIGUITY: f64 = 0.05;
}

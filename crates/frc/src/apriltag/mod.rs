//! `frc::AprilTagFieldLayout`: where the field's AprilTags are.
//!
//! Only the field this robot uses is bundled (`AprilTagField::K2025ReefscapeWelded`), as a table
//! generated from WPILib's JSON resource.

mod reefscape_welded;

use std::collections::BTreeMap;

use wpimath::{Pose3d, Quaternion, Rotation3d, Translation3d};

/// `frc::AprilTagField`: the bundled layouts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AprilTagField {
    /// 2025 Reefscape, welded field.
    K2025ReefscapeWelded,
}

/// `AprilTagFieldLayout::OriginPosition`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum OriginPosition {
    BlueAllianceWallRightSide,
    RedAllianceWallRightSide,
}

/// `frc::AprilTag` (`ID` is `id`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AprilTag {
    pub id: i32,
    pub pose: Pose3d,
}

/// `frc::AprilTagFieldLayout`.
#[derive(Clone, Debug, PartialEq)]
pub struct AprilTagFieldLayout {
    apriltags: BTreeMap<i32, AprilTag>,
    field_length: f64,
    field_width: f64,
    origin: Pose3d,
}

impl AprilTagFieldLayout {
    /// `AprilTagFieldLayout(apriltags, fieldLength, fieldWidth)`.
    pub fn new(apriltags: Vec<AprilTag>, field_length: f64, field_width: f64) -> Self {
        AprilTagFieldLayout {
            apriltags: apriltags.into_iter().map(|t| (t.id, t)).collect(),
            field_length,
            field_width,
            origin: Pose3d::default(),
        }
    }

    /// `LoadField(field)`.
    pub fn load_field(field: AprilTagField) -> Self {
        match field {
            AprilTagField::K2025ReefscapeWelded => {
                let tags = reefscape_welded::REEFSCAPE_WELDED_TAGS
                    .iter()
                    .map(|&(id, t, q)| AprilTag {
                        id,
                        pose: Pose3d::new(
                            Translation3d::new(t[0], t[1], t[2]),
                            // Rotation3d(Quaternion) normalizes, as the JSON reader's does.
                            Rotation3d::from_quaternion(Quaternion::new(q[0], q[1], q[2], q[3])),
                        ),
                    })
                    .collect();
                Self::new(
                    tags,
                    reefscape_welded::REEFSCAPE_WELDED_LENGTH,
                    reefscape_welded::REEFSCAPE_WELDED_WIDTH,
                )
            }
        }
    }

    /// `GetFieldLength` (m).
    pub fn get_field_length(&self) -> f64 {
        self.field_length
    }

    /// `GetFieldWidth` (m).
    pub fn get_field_width(&self) -> f64 {
        self.field_width
    }

    /// `GetTags`: in ID order.
    pub fn get_tags(&self) -> Vec<AprilTag> {
        self.apriltags.values().copied().collect()
    }

    /// `SetOrigin(OriginPosition)`.
    pub fn set_origin(&mut self, origin: OriginPosition) {
        match origin {
            OriginPosition::BlueAllianceWallRightSide => self.set_origin_pose(Pose3d::default()),
            OriginPosition::RedAllianceWallRightSide => self.set_origin_pose(Pose3d::new(
                Translation3d::new(self.field_length, self.field_width, 0.0),
                Rotation3d::new(0.0, 0.0, std::f64::consts::PI),
            )),
        }
    }

    /// `SetOrigin(Pose3d)`.
    pub fn set_origin_pose(&mut self, origin: Pose3d) {
        self.origin = origin;
    }

    /// `GetOrigin`.
    pub fn get_origin(&self) -> Pose3d {
        self.origin
    }

    /// `GetTagPose(ID)`: relative to the origin; None for an unknown tag.
    pub fn get_tag_pose(&self, id: i32) -> Option<Pose3d> {
        self.apriltags
            .get(&id)
            .map(|t| t.pose.relative_to(&self.origin))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reefscape_welded_has_22_tags_on_a_17_5_by_8_field() {
        let l = AprilTagFieldLayout::load_field(AprilTagField::K2025ReefscapeWelded);
        assert_eq!(l.get_tags().len(), 22);
        assert_eq!(l.get_field_length(), 17.548);
        assert_eq!(l.get_field_width(), 8.052);
        let t1 = l.get_tag_pose(1).unwrap();
        assert_eq!(t1.translation.x, 16.697198);
        assert!(l.get_tag_pose(23).is_none());
    }
}

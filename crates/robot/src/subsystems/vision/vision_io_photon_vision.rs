//! `subsystems/vision/VisionIOPhotonVision.h` + `.cpp`: IO implementation for real PhotonVision
//! hardware (the camera is read through [`PhotonCamera`], this port's NetworkTables reader for
//! PhotonVision; see `photon_camera.rs` for why it is not photonlib).

use wpimath::{Pose3d, Transform3d};

use super::photon_camera::PhotonCamera;
use super::vision_constants;
use super::vision_io::{PoseObservation, VisionIO, VisionInputs};

/// C++ `frc::Transform3d::operator+`: `Transform3d{Pose3d{}, Pose3d{}.TransformBy(a).TransformBy(b)}`.
fn compose(a: &Transform3d, b: &Transform3d) -> Transform3d {
    let origin = Pose3d::default();
    Transform3d::between(&origin, &origin.transform_by(a).transform_by(b))
}

/// IO implementation for real PhotonVision hardware.
pub struct VisionIOPhotonVision {
    camera: PhotonCamera,
    robot_to_camera: Transform3d,
}

impl VisionIOPhotonVision {
    /// `name`: the configured name of the camera. `robot_to_camera`: the 3D position of the
    /// camera relative to the robot.
    pub fn new(name: &str, robot_to_camera: Transform3d) -> Self {
        VisionIOPhotonVision {
            camera: PhotonCamera::new(name),
            robot_to_camera,
        }
    }
}

impl VisionIO for VisionIOPhotonVision {
    fn update_inputs(&mut self, inputs: &mut VisionInputs) {
        inputs.connected = self.camera.is_connected();
        inputs.pose_observations.clear();
        inputs.tag_ids.clear();
        let camera_to_robot = self.robot_to_camera.inverse();

        // Read new camera observations
        for result in self.camera.get_all_unread_results() {
            let targets = result.get_targets();
            if let Some(multitag_result) = result.multi_tag_result() {
                // Multitag result

                // Calculate robot pose
                let field_to_camera = multitag_result.estimated_pose.best;
                let field_to_robot = compose(&field_to_camera, &camera_to_robot);
                let robot_pose = Pose3d::new(field_to_robot.translation, field_to_robot.rotation);

                // Calculate average tag distance
                let mut total_tag_distance = 0.0;
                for target in targets {
                    total_tag_distance += target.get_best_camera_to_target().translation.norm();
                }

                // Add tag IDs
                for &id in &multitag_result.fiducial_ids_used {
                    if !inputs.tag_ids.contains(&i32::from(id)) {
                        inputs.tag_ids.push(i32::from(id));
                    }
                }

                inputs.pose_observations.push(PoseObservation {
                    timestamp: result.get_timestamp(),
                    pose: robot_pose,
                    ambiguity: multitag_result.estimated_pose.ambiguity,
                    tag_count: multitag_result.fiducial_ids_used.len() as i32,
                    average_tag_distance: total_tag_distance / targets.len() as f64,
                    tag_ids: multitag_result.fiducial_ids_used.clone(),
                });
            } else if !targets.is_empty() {
                // Single tag result
                let target = &targets[0];
                let tag_pose =
                    vision_constants::april_tag_layout().get_tag_pose(target.get_fiducial_id());
                if let Some(tag_pose) = tag_pose {
                    let field_to_target = Transform3d::new(tag_pose.translation, tag_pose.rotation);
                    let camera_to_target = target.get_best_camera_to_target();
                    let field_to_camera = compose(&field_to_target, &camera_to_target.inverse());
                    let field_to_robot = compose(&field_to_camera, &camera_to_robot);
                    let robot_pose =
                        Pose3d::new(field_to_robot.translation, field_to_robot.rotation);

                    let id = target.get_fiducial_id() as i16;
                    if !inputs.tag_ids.contains(&i32::from(id)) {
                        inputs.tag_ids.push(i32::from(id));
                    }

                    inputs.pose_observations.push(PoseObservation {
                        timestamp: result.get_timestamp(),
                        pose: robot_pose,
                        ambiguity: target.get_pose_ambiguity(),
                        tag_count: 1,
                        average_tag_distance: camera_to_target.translation.norm(),
                        tag_ids: vec![id],
                    });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wpimath::{Rotation3d, Translation3d};

    #[test]
    fn compose_matches_wpilib_transform_addition() {
        // Transform3d{1,0,0, yaw 90} + Transform3d{1,0,0, 0} = {1,1,0, yaw 90}.
        let a = Transform3d::new(
            Translation3d::new(1.0, 0.0, 0.0),
            Rotation3d::new(0.0, 0.0, std::f64::consts::FRAC_PI_2),
        );
        let b = Transform3d::new(Translation3d::new(1.0, 0.0, 0.0), Rotation3d::default());
        let c = compose(&a, &b);
        assert!((c.translation.x - 1.0).abs() < 1e-12);
        assert!((c.translation.y - 1.0).abs() < 1e-12);
        assert!((c.rotation.z() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        // And a transform plus its inverse is nothing.
        let none = compose(&a, &a.inverse());
        assert!(none.translation.norm() < 1e-12);
    }
}

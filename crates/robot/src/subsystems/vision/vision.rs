//! `subsystems/vision/Vision.h` + `Vision.cpp`.

use super::vision_constants::{
    april_tag_layout, ANGULAR_STD_DEV_BASELINE, CAMERA_STD_DEV_FACTORS, LINEAR_STD_DEV_BASELINE,
    MAX_AMBIGUITY, MAX_Z_ERROR, NON_REEF,
};
use super::vision_io::{PoseObservation, VisionIO, VisionInputs};
use crate::platform::logging::{LogValue, LoggedTracer, Output};
use crate::platform::{Alert, AlertType};
use wpimath::{Pose2d, Pose3d};

/// Where accepted observations go (C++ `Vision::VisionConsumer`): the robot pose, its timestamp
/// (s, FPGA timebase) and the standard deviations (x m, y m, heading rad).
///
/// Rust shape: the C++ class stores the consumer (a lambda capturing the drivetrain); here
/// [`Vision::periodic`] is handed it each loop, so the drivetrain needs no shared ownership.
pub type VisionConsumer<'c> = dyn FnMut(&Pose2d, f64, &[f64; 3]) + 'c;

struct Camera {
    io: Box<dyn VisionIO>,
    inputs: VisionInputs,
    disconnected_alert: Alert,
    connected_log: LogValue<bool>,
    tag_ids_log: LogValue<Vec<i64>>,
    poses_log: LogValue<Vec<Pose3d>>,
    timestamps_log: LogValue<Vec<f64>>,
    ambiguity_log: LogValue<Vec<f64>>,
    accepted_log: Output<Vec<Pose3d>>,
    rejected_log: Output<Vec<Pose3d>>,
}

impl Camera {
    fn new(index: usize, io: Box<dyn VisionIO>) -> Self {
        Camera {
            io,
            inputs: VisionInputs::default(),
            disconnected_alert: Alert::new(
                &format!("Vision camera {index} is disconnected."),
                AlertType::Warning,
            ),
            connected_log: LogValue::new(&format!("Vision/Camera{index}/connected")),
            tag_ids_log: LogValue::new(&format!("Vision/Camera{index}/tagIds")),
            poses_log: LogValue::new(&format!("Vision/Camera{index}/poseObservations/pose")),
            timestamps_log: LogValue::new(&format!(
                "Vision/Camera{index}/poseObservations/timestamp"
            )),
            ambiguity_log: LogValue::new(&format!(
                "Vision/Camera{index}/poseObservations/ambiguity"
            )),
            accepted_log: Output::new(&format!("Vision/Camera{index}/RobotPosesAccepted")),
            rejected_log: Output::new(&format!("Vision/Camera{index}/RobotPosesRejected")),
        }
    }
}

/// The observation used a tag that is not on a reef.
fn uses_non_reef_tag(o: &PoseObservation) -> bool {
    o.tag_ids.iter().any(|id| NON_REEF.contains(id))
}

/// Filters camera pose observations and feeds the accepted ones to the pose estimator.
pub struct Vision {
    cameras: Vec<Camera>,
    accepted_total: i32,
    rejected_total: i32,
}

impl Vision {
    pub fn new(io: Vec<Box<dyn VisionIO>>) -> Self {
        Vision {
            cameras: io
                .into_iter()
                .enumerate()
                .map(|(i, io)| Camera::new(i, io))
                .collect(),
            accepted_total: 0,
            rejected_total: 0,
        }
    }

    /// Call once per loop, before anything reads the pose.
    pub fn periodic(&mut self, consumer: &mut VisionConsumer<'_>) {
        let layout = april_tag_layout();
        let field_length = layout.get_field_length();
        let field_width = layout.get_field_width();

        for (camera_index, cam) in self.cameras.iter_mut().enumerate() {
            cam.io.update_inputs(&mut cam.inputs);

            cam.connected_log.set(cam.inputs.connected);
            cam.tag_ids_log.set(
                cam.inputs
                    .tag_ids
                    .iter()
                    .map(|&id| i64::from(id))
                    .collect::<Vec<i64>>(),
            );
            let observations = &cam.inputs.pose_observations;
            cam.poses_log
                .set(observations.iter().map(|o| o.pose).collect::<Vec<Pose3d>>());
            cam.timestamps_log.set(
                observations
                    .iter()
                    .map(|o| o.timestamp)
                    .collect::<Vec<f64>>(),
            );
            cam.ambiguity_log.set(
                observations
                    .iter()
                    .map(|o| o.ambiguity)
                    .collect::<Vec<f64>>(),
            );

            cam.disconnected_alert.set(!cam.inputs.connected);

            let mut accepted: Vec<Pose3d> = Vec::new();
            let mut rejected: Vec<Pose3d> = Vec::new();
            for observation in &cam.inputs.pose_observations {
                // Rejected: no tags, one ambiguous tag, off the carpet, or off the field.
                let p = &observation.pose;
                let reject_pose = observation.tag_count == 0
                    || (observation.tag_count == 1 && observation.ambiguity > MAX_AMBIGUITY)
                    || p.z().abs() > MAX_Z_ERROR
                    || p.x() < 0.0
                    || p.x() > field_length
                    || p.y() < 0.0
                    || p.y() > field_width;

                if reject_pose {
                    rejected.push(observation.pose);
                    self.rejected_total += 1;
                    continue;
                }
                accepted.push(observation.pose);
                self.accepted_total += 1;

                // Trust falls with the square of the distance and rises with the tag count.
                let mut std_dev_factor =
                    observation.average_tag_distance.powf(2.0) / f64::from(observation.tag_count);
                if uses_non_reef_tag(observation) {
                    std_dev_factor *= 1.3;
                }
                let mut linear_std_dev = LINEAR_STD_DEV_BASELINE * std_dev_factor;
                let mut angular_std_dev = ANGULAR_STD_DEV_BASELINE * std_dev_factor;
                if camera_index < CAMERA_STD_DEV_FACTORS.len() {
                    linear_std_dev *= CAMERA_STD_DEV_FACTORS[camera_index];
                    angular_std_dev *= CAMERA_STD_DEV_FACTORS[camera_index];
                }

                consumer(
                    &observation.pose.to_pose2d(),
                    observation.timestamp,
                    &[linear_std_dev, linear_std_dev, angular_std_dev],
                );
            }
            cam.accepted_log.set(accepted);
            cam.rejected_log.set(rejected);
        }
        LoggedTracer::record("Vision");
    }

    pub fn accepted_count(&self) -> i32 {
        self.accepted_total
    }
    pub fn rejected_count(&self) -> i32 {
        self.rejected_total
    }
    pub fn all_cameras_connected(&self) -> bool {
        self.cameras.iter().all(|cam| cam.inputs.connected)
    }
    pub fn inputs(&self, camera: usize) -> &VisionInputs {
        &self.cameras[camera].inputs
    }
}

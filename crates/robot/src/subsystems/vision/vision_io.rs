//! `subsystems/vision/VisionIO.h`: what one camera reports.

use wpimath::Pose3d;

/// One robot pose a camera measured, for the pose estimator.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoseObservation {
    /// (s, FPGA timebase)
    pub timestamp: f64,
    pub pose: Pose3d,
    pub ambiguity: f64,
    pub tag_count: i32,
    /// (m)
    pub average_tag_distance: f64,
    pub tag_ids: Vec<i16>,
}

/// What one camera reports each loop.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VisionInputs {
    pub connected: bool,
    pub pose_observations: Vec<PoseObservation>,
    pub tag_ids: Vec<i32>,
}

/// One camera: PhotonVision on the robot (VisionIOPhotonVision), or simulated (VisionIOSim).
pub trait VisionIO {
    /// Fills `inputs` (vectors are cleared and refilled, so their capacity is reused).
    fn update_inputs(&mut self, inputs: &mut VisionInputs);
}

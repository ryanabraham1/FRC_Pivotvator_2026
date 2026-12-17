//! `src/main/include/subsystems/vision`: the camera filter, its IO interface and the PhotonVision
//! cameras (the simulated cameras are in `crate::sim`).

pub mod photon_camera;
#[allow(clippy::module_inception)] // (C++ subsystems/vision/Vision.h)
pub mod vision;
pub mod vision_constants;
pub mod vision_io;
pub mod vision_io_photon_vision;

//! `src/main/include/subsystems/vision`: the camera filter and its IO interface (the PhotonVision
//! and simulated cameras are ported with the hardware and the sim world).

#[allow(clippy::module_inception)] // (C++ subsystems/vision/Vision.h)
pub mod vision;
pub mod vision_constants;
pub mod vision_io;

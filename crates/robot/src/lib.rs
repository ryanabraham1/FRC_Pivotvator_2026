//! The FRC 3256 Pivotvator 2026 robot program, ported from the C++ in `src/main` (the spec).
//!
//! The module tree mirrors the C++ directory layout: `src/main/include/subsystems/arm/ArmKinematics.h`
//! is [`subsystems::arm::arm_kinematics`]. WPILib unit types are plain `f64` in SI units (metres,
//! radians, seconds), as the C++ `.value()` calls already assumed; Phoenix rotations stay
//! rotations. See `crates/PORTING.md`.

pub mod alliance;
pub mod auto_align;
pub mod commands;
pub mod cpp;
pub mod driver_controls;
pub mod field_constants;
pub mod platform;
pub mod sim;
pub mod subsystems;
pub mod utils;

pub use subsystems::arm::arm_kinematics::{ArmState, Payload, Point};
pub use subsystems::arm::arm_setpoints::Setpoint;
pub use utils::edge_detector::EdgeDetector;
#[cfg(not(feature = "roborio"))]
pub mod harness;
pub mod program;
pub mod robot_container;

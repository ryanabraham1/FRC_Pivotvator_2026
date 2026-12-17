//! `src/main/include/subsystems/arm`: the pivotvator (pivot, elevator, wrist).
//!
//! The C++ namespace `arm` spans `ArmKinematics.h` and `ArmComponents.h`; their items are
//! re-exported here so `arm::wrist(&a)` reads as the C++ `arm::Wrist(a)` does.

pub mod arm_components;
pub mod arm_kinematics;
pub mod arm_reach;
pub mod arm_setpoints;
pub mod elevator_constants;
pub mod joint;
pub mod joint_io;
pub mod joint_io_talon_fx;
pub mod joint_spec;
pub mod pivot_constants;
pub mod wrist_constants;

pub use arm_components::*;
pub use arm_kinematics::*;

//! `frc::RobotBase`: what kind of robot this program is running on.

use crate::hal::{self, RuntimeType};

/// `RobotBase::IsReal()`: running on a roboRIO (built with the `roborio` feature).
pub const fn is_real() -> bool {
    cfg!(feature = "roborio")
}

/// `RobotBase::IsSimulation()`.
pub const fn is_simulation() -> bool {
    !is_real()
}

/// `RobotBase::GetRuntimeType()`.
pub fn get_runtime_type() -> RuntimeType {
    hal::get_runtime_type()
}

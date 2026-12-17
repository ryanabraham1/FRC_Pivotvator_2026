//! The robot framework (WPILib 2026's `frc::`, `nt::` and the robot's own `logging::`) in Rust.
//!
//! Two backends behind the same API:
//!
//! * **Simulation** (default): a pure-Rust HAL with a stepped FPGA clock, a simulated Driver
//!   Station and joysticks ([`sim`]), and NetworkTables as an in-process store tests can read
//!   ([`nt`]). All of it is thread-local, so each test thread runs its own robot.
//! * **roboRIO** (feature `roborio`): the same framework over WPILib's HAL and ntcore C APIs
//!   (`extern "C"`, linked from `WPILIB_ROBORIO_LIB_DIR`; see `tools/rust/README-roborio.md`).
//!
//! Names follow crates/PORTING.md: `frc::DriverStation::IsAutonomousEnabled()` is
//! [`driver_station::is_autonomous_enabled`], `frc::sim::DriverStationSim::SetEnabled` is
//! [`sim::DriverStationSim::set_enabled`], units are plain SI `f64`s.

pub mod alert;
pub mod apriltag;
pub mod data_log_manager;
pub mod driver_station;
pub mod errors;
pub mod filesystem;
pub mod hal;
pub mod logging;
pub mod nt;
pub mod robot_base;
pub mod robot_controller;
#[cfg(not(feature = "roborio"))]
pub mod sim;
pub mod smart_dashboard;
pub mod timed_robot;
pub mod timer;
pub mod watchdog;
pub mod xbox_controller;

pub use alert::{Alert, AlertType};
pub use apriltag::{AprilTag, AprilTagField, AprilTagFieldLayout};
pub use driver_station::{Alliance, MatchType};
pub use errors::{report_error, report_warning};
pub use robot_controller::CANStatus;
pub use smart_dashboard::{
    Color8Bit, Field2d, FieldObject2d, Mechanism2d, MechanismLigament2d, MechanismRoot2d, Sendable,
    SendableBuilder,
};
pub use timed_robot::{start_robot, Mode, TimedRobot, TimedRobotBase};
pub use timer::Timer;
pub use xbox_controller::{GenericHID, RumbleType, XboxController};

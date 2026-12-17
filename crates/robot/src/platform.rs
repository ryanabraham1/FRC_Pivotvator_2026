//! The WPILib framework (`frc`, `frc::logging`) and Phoenix 6 (`phoenix6`) items the robot's
//! decision logic names, re-exported from those crates.
//!
//! This began as a stand-in so the logic could be ported before the framework crates existed;
//! everything in this crate still reaches these items through `crate::platform::...`, so the
//! mapping lives in one place:
//!
//! | here | from |
//! | --- | --- |
//! | `timer` | `frc::timer` (`frc::Timer`'s static functions) |
//! | `driver_station` | `frc::driver_station` (`frc::DriverStation`) |
//! | `XboxController` | `frc::XboxController` |
//! | `Alert`, `AlertType` | `frc::Alert`, `frc::Alert::AlertType` |
//! | `report_warning` | `frc::report_warning` (`FRC_ReportWarning`) |
//! | `FieldObject2d` | `frc::FieldObject2d` (`Field2d::GetObject`) |
//! | `apriltag` | `frc::apriltag` (`frc::AprilTagFieldLayout`) |
//! | `logging` | `frc::logging` (the robot's `logging/Logger.h`, `LoggedTracer.h`) |
//! | `phoenix6::configs`, `phoenix6::swerve` | the `phoenix6` crate |
//!
//! Tests drive the simulated Driver Station, controllers and clock through `frc::sim`
//! (`DriverStationSim`, `XboxControllerSim`, `step_timing`), as the C++ tests do.

pub use frc::apriltag;
pub use frc::driver_station;
pub use frc::logging;
pub use frc::timer;
pub use frc::{report_warning, Alert, AlertType, FieldObject2d, XboxController};

/// The `phoenix6` crate's items this crate names.
pub mod phoenix6 {
    pub use ::phoenix6::configs;
    pub use ::phoenix6::swerve;
}

//! Optional WPILib adapter (`mayhem/wpilib.hpp`).
//!
//! TODO(frc): `DriveToPose`, the command-based wrapper of [`crate::PoseDriver`] (Initialize
//! starts it at the FPGA time, Execute updates it, End cancels it, finished when not running),
//! needs the `frc` crate's command framework and timer; port it when that crate lands. Robots
//! that run their own loop use [`crate::PoseDriver`] directly.

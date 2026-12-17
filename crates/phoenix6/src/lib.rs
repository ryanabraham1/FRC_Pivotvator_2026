//! CTRE Phoenix 6 (v26.3.0) for the Rust robot: configs, control requests, devices (TalonFX,
//! CANcoder, CANrange, Pigeon2), status signals and the swerve drivetrain API.
//!
//! Names follow the C++ API (`ctre::phoenix6::configs::TalonFXConfiguration` →
//! `phoenix6::configs::TalonFXConfiguration`, `GetPosition(false)` → `get_position(false)`,
//! `WithKP` → `with_k_p`). Values are plain `f64` in Phoenix's own units (rotations, rotations per
//! second, volts, amps, seconds; degrees where Phoenix uses degrees).
//!
//! Two backends:
//! - **sim** (default): every device lives in a thread-local registry keyed by (CAN bus, device
//!   kind, CAN ID). Robot code configures devices and sends control requests as on the robot; the
//!   simulator reads what each device was told and writes its sensor values through
//!   [`sim`]. Each test thread has its own registry.
//! - **roborio** (feature `roborio`): the same calls also go to CTRE's C++ Phoenix 6 through a
//!   small `extern "C"` shim (`src/shim/phoenix_shim.cpp`, compiled by `build.rs`).
//!
//! `configs`, `signals`, `controls`, the status codes and the status signal getters are generated
//! from the Phoenix 6 v26.3.0 headers, so every default matches the C++.

pub mod configs;
mod configs_apply;
pub mod controls;
pub mod signals;

pub mod can_bus;
pub mod hardware;
pub mod signal_logger;
pub mod sim;
pub mod status_code;
pub mod status_signal;
pub mod swerve;
pub mod utils;

mod backend;
#[cfg(feature = "roborio")]
mod ffi;
#[cfg(feature = "roborio")]
#[allow(clippy::all)]
mod ffi_types;

pub use can_bus::CANBus;
pub use configs_apply::Configuration;
pub use controls::ControlRequest;
pub use hardware::{
    CANcoder, CANrange, Configurator, DeviceConfigs, DeviceKey, DeviceKind, ParentDevice, Pigeon2,
    TalonFX,
};
pub use signal_logger::SignalLogger;
pub use status_code::StatusCode;
pub use status_signal::{BaseStatusSignal, SignalValue, StatusSignal, Timestamp};

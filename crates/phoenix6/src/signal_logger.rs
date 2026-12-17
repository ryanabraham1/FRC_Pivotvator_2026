//! `ctre::phoenix6::SignalLogger`: Phoenix's hoot logger.
//!
//! In simulation nothing is written (the robot's own wpilog is the record); the calls are
//! recorded per thread so tests can check them ([`SignalLogger::sim_events`]). On the roboRIO
//! they go to Phoenix.

use std::cell::RefCell;

use crate::status_code::StatusCode;

/// One SignalLogger call (simulation record).
#[derive(Clone, Debug, PartialEq)]
pub enum SignalLoggerEvent {
    SetPath(String),
    Start,
    Stop,
    EnableAutoLogging(bool),
    WriteString(String, String),
    WriteDouble(String, f64, String),
    WriteBoolean(String, bool),
    WriteInteger(String, i64, String),
}

thread_local! {
    static EVENTS: RefCell<Vec<SignalLoggerEvent>> = const { RefCell::new(Vec::new()) };
}

fn record(e: SignalLoggerEvent) -> StatusCode {
    #[cfg(feature = "roborio")]
    {
        let s = crate::ffi::signal_logger(&e);
        EVENTS.with(|v| v.borrow_mut().push(e));
        s
    }
    #[cfg(not(feature = "roborio"))]
    {
        EVENTS.with(|v| v.borrow_mut().push(e));
        StatusCode::OK
    }
}

/// Static class for controlling the Phoenix 6 signal logger.
///
/// This logs all the signals from the CAN buses into .hoot files. Each file name starts with
/// the CANivore serial number or "rio" for the roboRIO CAN bus, followed by the timestamp. In
/// the header of a hoot file, the CANivore name and firmware version are logged in plain text.
///
/// During an FRC match, the log file will be renamed to include the event name, match type,
/// and match number at the start of the file name.
///
/// If auto-logging is enabled, logging starts when the robot is enabled and stops when the
/// robot is disabled (FRC: logging starts when connected to the FMS).
pub struct SignalLogger;

impl SignalLogger {
    /// Sets the destination for logging, restarting the logger if the path changed.
    pub fn set_path(path: &str) -> StatusCode {
        record(SignalLoggerEvent::SetPath(path.to_string()))
    }

    /// Starts logging status signals. Starts regardless of auto logging status.
    pub fn start() -> StatusCode {
        record(SignalLoggerEvent::Start)
    }

    /// Stops logging status signals. Stops regardless of auto logging status.
    pub fn stop() -> StatusCode {
        record(SignalLoggerEvent::Stop)
    }

    /// Enables or disables auto logging. Auto logging is only supported on the roboRIO.
    pub fn enable_auto_logging(enable: bool) -> StatusCode {
        record(SignalLoggerEvent::EnableAutoLogging(enable))
    }

    /// Writes the string to the log file under `name`.
    pub fn write_string(name: &str, value: &str) -> StatusCode {
        record(SignalLoggerEvent::WriteString(
            name.to_string(),
            value.to_string(),
        ))
    }

    /// Writes the double to the log file under `name`, with `units`.
    pub fn write_double(name: &str, value: f64, units: &str) -> StatusCode {
        record(SignalLoggerEvent::WriteDouble(
            name.to_string(),
            value,
            units.to_string(),
        ))
    }

    /// Writes the boolean to the log file under `name`.
    pub fn write_boolean(name: &str, value: bool) -> StatusCode {
        record(SignalLoggerEvent::WriteBoolean(name.to_string(), value))
    }

    /// Writes the integer to the log file under `name`, with `units`.
    pub fn write_integer(name: &str, value: i64, units: &str) -> StatusCode {
        record(SignalLoggerEvent::WriteInteger(
            name.to_string(),
            value,
            units.to_string(),
        ))
    }

    /// The calls made on this thread (simulation record, oldest first).
    pub fn sim_events() -> Vec<SignalLoggerEvent> {
        EVENTS.with(|v| v.borrow().clone())
    }

    /// Forgets the recorded calls (this thread).
    pub fn sim_clear_events() {
        EVENTS.with(|v| v.borrow_mut().clear());
    }
}

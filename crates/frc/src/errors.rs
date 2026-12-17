//! `frc/Errors.h`: reporting errors and warnings to the Driver Station console
//! (`FRC_ReportError`, `FRC_ReportWarning`).
//!
//! The C++ also sends a stack trace and the calling function's name as the location; this port
//! sends the location the caller gives (often empty) and no stack trace.

use crate::hal;

/// `frc::err`: error codes (negative).
pub mod err {
    /// `err::Error`: a generic error.
    pub const ERROR: i32 = -111;
    /// `err::InvalidParameter`.
    pub const INVALID_PARAMETER: i32 = -100;
    /// `err::IncompatibleMode`.
    pub const INCOMPATIBLE_MODE: i32 = -9;
}

/// `frc::warn`: warning codes (positive).
pub mod warn {
    /// `warn::Warning`: a generic warning.
    pub const WARNING: i32 = 16;
}

/// `frc::GetErrorMessage`: the text that prefixes a reported message.
pub fn get_error_message(code: i32) -> &'static str {
    match code {
        err::ERROR => "Error",
        err::INVALID_PARAMETER => "Invalid parameter value",
        err::INCOMPATIBLE_MODE => "The object is in an incompatible mode",
        warn::WARNING => "Warning",
        _ => "",
    }
}

/// `frc::ReportError(status, ...)` / `FRC_ReportError`: sends "<code message>: <message>" to the
/// Driver Station (an error if `status` < 0, else a warning). Status 0 reports nothing.
pub fn report_error(status: i32, location: &str, message: &str) {
    if status == 0 {
        return;
    }
    let details = format!("{}: {}", get_error_message(status), message);
    hal::send_error(status < 0, status, &details, location, "", true);
}

/// `FRC_ReportWarning(message)`: a warning on the Driver Station console.
pub fn report_warning(message: &str) {
    report_error(warn::WARNING, "", message);
}

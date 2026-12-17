//! `ctre::phoenix::StatusCode`: status codes reported by APIs, including OK, warnings, and errors.

mod codes;

/// Status codes reported by APIs, including OK, warnings, and errors.
///
/// Negative values are errors, positive values are warnings, 0 is OK. The named codes are
/// associated constants (`StatusCode::OK`, `StatusCode::RX_TIMEOUT`, ...).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct StatusCode(pub i32);

impl StatusCode {
    /// The integer value of the code.
    pub const fn value(self) -> i32 {
        self.0
    }

    /// True if this code is an error.
    pub const fn is_error(self) -> bool {
        self.0 < 0
    }

    /// True if this code is a warning.
    pub const fn is_warning(self) -> bool {
        self.0 > 0
    }

    /// True if this code is OK.
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }
}

impl From<i32> for StatusCode {
    fn from(value: i32) -> Self {
        Self(value)
    }
}

impl std::fmt::Display for StatusCode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.get_name())
    }
}

#[cfg(test)]
mod tests {
    use super::StatusCode;

    #[test]
    fn names_and_classes() {
        assert_eq!(StatusCode::OK.get_name(), "OK");
        assert!(StatusCode::OK.is_ok());
        assert_eq!(StatusCode::ECU_IS_NOT_PRESENT.value(), -102);
        assert_eq!(StatusCode::ECU_IS_NOT_PRESENT.get_name(), "EcuIsNotPresent");
        assert!(StatusCode::RX_TIMEOUT.is_error());
        assert_eq!(StatusCode::RX_TIMEOUT.get_name(), "RxTimeout");
        assert_eq!(StatusCode(123456).get_name(), "Unknown");
    }
}

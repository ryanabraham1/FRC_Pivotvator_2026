//! frc/MathUtil.h

use std::f64::consts::PI;

/// frc::InputModulus: wraps `input` into [min, max).
pub fn input_modulus(input: f64, min: f64, max: f64) -> f64 {
    let modulus = max - min;
    // Wrap input if it's above the maximum input
    let num_max = ((input - min) / modulus).trunc();
    let mut input = input - num_max * modulus;
    // Wrap input if it's below the minimum input
    let num_min = ((input - max) / modulus).trunc();
    input -= num_min * modulus;
    input
}

/// frc::AngleModulus: wraps an angle (rad) into [-pi, pi).
pub fn angle_modulus(angle: f64) -> f64 {
    input_modulus(angle, -PI, PI)
}

/// frc::ApplyDeadband with the default max magnitude of 1.
pub fn apply_deadband(value: f64, deadband: f64) -> f64 {
    apply_deadband_max(value, deadband, 1.0)
}

/// frc::ApplyDeadband(value, deadband, maxMagnitude).
pub fn apply_deadband_max(value: f64, deadband: f64, max_magnitude: f64) -> f64 {
    let magnitude = value.abs();
    if magnitude < deadband {
        return 0.0;
    }
    if max_magnitude.is_infinite() {
        if value > 0.0 {
            value - deadband
        } else {
            value + deadband
        }
    } else if value > 0.0 {
        // Map deadband to 0 and map max to max with a linear relationship.
        max_magnitude * (value - deadband) / (max_magnitude - deadband)
    } else {
        max_magnitude * (value + deadband) / (max_magnitude - deadband)
    }
}

/// frc::IsNear.
pub fn is_near(expected: f64, actual: f64, tolerance: f64) -> bool {
    (expected - actual).abs() < tolerance
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angle_modulus_wraps() {
        assert!((angle_modulus(3.0 * PI / 2.0) + PI / 2.0).abs() < 1e-12);
        assert!((angle_modulus(-3.0 * PI / 2.0) - PI / 2.0).abs() < 1e-12);
        assert!((angle_modulus(PI) - PI).abs() < 1e-12); // WPILib: InputModulus keeps max itself
    }

    #[test]
    fn deadband() {
        assert_eq!(apply_deadband(0.05, 0.1), 0.0);
        assert!((apply_deadband(1.0, 0.1) - 1.0).abs() < 1e-12);
        assert!((apply_deadband(-0.55, 0.1) + 0.5).abs() < 1e-12);
    }
}

//! mayhem::sim DC motor model. Port of `mayhem/sim/motor.hpp`.
//!
//! Linear brushed-DC equivalent of a brushless motor, like WPILib's frc::DCMotor:
//!   V = I R + w / Kv,   torque = Kt I.
//! R = V / Istall, Kt = Tstall / Istall, Kv = wfree / (V - R Ifree).
//! At free speed this model still draws Ifree, i.e. Kt * Ifree of torque goes into internal
//! friction. friction_torque() returns that value; TalonFx subtracts it (smoothly signed) from
//! the shaft torque it returns, so an unloaded motor settles at the published free speed.
//!
//! Units: SI. Speeds in rad/s at the motor shaft, torque in N*m, current in A.

/// kPi (3.14159265358979323846, the same double as `std::f64::consts::PI`).
pub const PI: f64 = std::f64::consts::PI;
pub const RPM_TO_RAD_PER_SEC: f64 = 2.0 * PI / 60.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DcMotor {
    pub nominal_voltage: f64,
    /// N*m
    pub stall_torque: f64,
    /// A
    pub stall_current: f64,
    /// A
    pub free_current: f64,
    /// rad/s
    pub free_speed: f64,
}

impl Default for DcMotor {
    fn default() -> Self {
        Self {
            nominal_voltage: 12.0,
            stall_torque: 0.0,
            stall_current: 0.0,
            free_current: 0.0,
            free_speed: 0.0,
        }
    }
}

impl DcMotor {
    pub const fn new(
        nominal_voltage: f64,
        stall_torque: f64,
        stall_current: f64,
        free_current: f64,
        free_speed: f64,
    ) -> Self {
        Self {
            nominal_voltage,
            stall_torque,
            stall_current,
            free_current,
            free_speed,
        }
    }
    /// Winding resistance (ohm).
    pub fn r(&self) -> f64 {
        self.nominal_voltage / self.stall_current
    }
    /// Torque constant (N*m/A).
    pub fn kt(&self) -> f64 {
        self.stall_torque / self.stall_current
    }
    /// Velocity constant (rad/s per V).
    pub fn kv(&self) -> f64 {
        self.free_speed / (self.nominal_voltage - self.r() * self.free_current)
    }
    /// Winding current at a shaft speed (rad/s) with the given applied voltage.
    pub fn current(&self, speed_rad_per_sec: f64, volts: f64) -> f64 {
        volts / self.r() - speed_rad_per_sec / (self.kv() * self.r())
    }
    /// Electromagnetic torque for a winding current.
    pub fn torque(&self, current: f64) -> f64 {
        self.kt() * current
    }
    /// Internal friction torque (Kt * free current), the torque lost at free speed.
    pub fn friction_torque(&self) -> f64 {
        self.kt() * self.free_current
    }
    /// Back-EMF damping dT/dw at fixed voltage (N*m per rad/s, positive).
    pub fn damping(&self) -> f64 {
        self.kt() / (self.kv() * self.r())
    }
    /// N identical motors geared together.
    pub fn with_count(&self, n: i32) -> DcMotor {
        let n = n as f64;
        DcMotor::new(
            self.nominal_voltage,
            self.stall_torque * n,
            self.stall_current * n,
            self.free_current * n,
            self.free_speed,
        )
    }

    // Published 12 V curves. Values are the vendors' tables, as also used by WPILib's DCMotor
    // where it has them.
    // WCP Kraken X60 motor performance (docs.wcproducts.com, Kraken X60 > Motor Performance):
    // trapezoidal 6000 RPM, 7.09 N*m, 366 A, 2 A free; FOC 5800 RPM, 9.37 N*m, 483 A, 2 A.
    pub fn kraken_x60() -> DcMotor {
        DcMotor::new(12.0, 7.09, 366.0, 2.0, 6000.0 * RPM_TO_RAD_PER_SEC)
    }
    pub fn kraken_x60_foc() -> DcMotor {
        DcMotor::new(12.0, 9.37, 483.0, 2.0, 5800.0 * RPM_TO_RAD_PER_SEC)
    }
    // WCP Kraken X44 motor performance (current table): trapezoidal 7758 RPM, 4.11 N*m, 279 A,
    // 3 A free; FOC 7368 RPM, 5.01 N*m, 329 A, 3 A. (An earlier preliminary table listed
    // 7530 RPM, 4.05 N*m, 275 A.)
    pub fn kraken_x44() -> DcMotor {
        DcMotor::new(12.0, 4.11, 279.0, 3.0, 7758.0 * RPM_TO_RAD_PER_SEC)
    }
    pub fn kraken_x44_foc() -> DcMotor {
        DcMotor::new(12.0, 5.01, 329.0, 3.0, 7368.0 * RPM_TO_RAD_PER_SEC)
    }
    // CTRE Falcon 500 (CTRE / VEX published curve): trapezoidal 6380 RPM, 4.69 N*m, 257 A,
    // 1.5 A free; FOC 6080 RPM, 5.84 N*m, 304 A, 1.5 A (WPILib DCMotor::Falcon500FOC).
    pub fn falcon500() -> DcMotor {
        DcMotor::new(12.0, 4.69, 257.0, 1.5, 6380.0 * RPM_TO_RAD_PER_SEC)
    }
    pub fn falcon500_foc() -> DcMotor {
        DcMotor::new(12.0, 5.84, 304.0, 1.5, 6080.0 * RPM_TO_RAD_PER_SEC)
    }
    // REV NEO (REV-21-1650 datasheet / WPILib): 5676 RPM, 2.6 N*m, 105 A, 1.8 A free.
    pub fn neo() -> DcMotor {
        DcMotor::new(12.0, 2.6, 105.0, 1.8, 5676.0 * RPM_TO_RAD_PER_SEC)
    }
    // REV NEO Vortex (REV-21-1652 datasheet / WPILib): 6784 RPM, 3.6 N*m, 211 A, 3.6 A free.
    pub fn neo_vortex() -> DcMotor {
        DcMotor::new(12.0, 3.6, 211.0, 3.6, 6784.0 * RPM_TO_RAD_PER_SEC)
    }
    // REV NEO 550 (REV-21-1651 datasheet / WPILib): 11000 RPM, 0.97 N*m, 100 A, 1.4 A free.
    pub fn neo550() -> DcMotor {
        DcMotor::new(12.0, 0.97, 100.0, 1.4, 11000.0 * RPM_TO_RAD_PER_SEC)
    }
    // CTRE Minion (store page, values marked preliminary): trapezoidal 7384 RPM, 3.1 N*m,
    // ~200 A stall. CTRE lists no free current; 1.4 A is assumed (similar-size motors).
    pub fn minion() -> DcMotor {
        DcMotor::new(12.0, 3.1, 200.0, 1.4, 7384.0 * RPM_TO_RAD_PER_SEC)
    }
    // CTRE Minion with FOC (Talon FXS): 7000 RPM, 3.1 N*m, ~200 A (preliminary).
    pub fn minion_foc() -> DcMotor {
        DcMotor::new(12.0, 3.1, 200.0, 1.4, 7000.0 * RPM_TO_RAD_PER_SEC)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kraken_constants_and_free_speed_balance() {
        let m = DcMotor::kraken_x60();
        assert!((m.r() - 12.0 / 366.0).abs() < 1e-15);
        assert!((m.kt() - 7.09 / 366.0).abs() < 1e-15);
        // At free speed and 12 V the winding draws the free current.
        assert!((m.current(m.free_speed, 12.0) - m.free_current).abs() < 1e-9);
        assert!((m.torque(m.free_current) - m.friction_torque()).abs() < 1e-15);
        let two = m.with_count(2);
        assert_eq!(two.stall_torque, 2.0 * 7.09);
        assert_eq!(two.free_speed, m.free_speed);
        assert!((m.damping() - m.kt() / (m.kv() * m.r())).abs() < 1e-15);
    }
}

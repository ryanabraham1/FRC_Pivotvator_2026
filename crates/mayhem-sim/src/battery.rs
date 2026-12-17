//! mayhem::sim battery: Thevenin source (open-circuit voltage + internal and wiring resistance).
//! Port of `mayhem/sim/battery.hpp`.
//!
//! step() takes the total signed current this step (every device's supply_current(),
//! regeneration negative, plus a fixed load for the roboRIO/radio/etc.). voltage() is the battery
//! terminal voltage; bus_voltage() is what to hand the devices: the terminal voltage low-passed
//! with bus_time_constant (default 5 ms, standing in for wiring inductance and controller bus
//! capacitance).
//!
//! Why filtered: devices see the bus from the previous step, and a motor whose output is clamped
//! to the bus draws more supply current when the bus drops. With several such motors that
//! explicit loop has a gain above 1 (dI/dV x battery resistance), so an unfiltered bus swings
//! between ~12 V and ~4 V every millisecond and can trap a flywheel. The low-pass keeps the loop
//! stable (stable while dt/(tau+dt) < 2/(1+gain)); set_bus_time_constant(0) disables it.
//! Defaults: a fresh FRC SLA battery (12.6 V open circuit, ~15 mOhm) with ~8 mOhm of main breaker,
//! PDH and wire.

use crate::cpp;

#[derive(Clone, Debug, PartialEq)]
pub struct Battery {
    ocv: f64,
    r_int: f64,
    r_wire: f64,
    voltage: f64,
    bus: f64,
    bus_tau: f64,
    current: f64,
    base_load: f64,
    used_amp_hours: f64,
    brownout_volts: f64,
}

impl Default for Battery {
    fn default() -> Self {
        Self::new(12.6, 0.015, 0.008)
    }
}

impl Battery {
    /// (C++ defaults: 12.6 V, 0.015 ohm, 0.008 ohm.)
    pub fn new(
        open_circuit_volts: f64,
        internal_resistance_ohms: f64,
        wiring_resistance_ohms: f64,
    ) -> Self {
        Self {
            ocv: open_circuit_volts,
            r_int: internal_resistance_ohms,
            r_wire: wiring_resistance_ohms,
            voltage: open_circuit_volts,
            bus: open_circuit_volts,
            bus_tau: 0.005,
            current: 0.0,
            base_load: 2.0,
            used_amp_hours: 0.0,
            brownout_volts: 6.75,
        }
    }

    /// Total signed current (A) this step, assuming a 1 ms step; returns bus_voltage().
    /// Regenerated (negative) current raises the voltage.
    pub fn step(&mut self, total_current_amps: f64) -> f64 {
        self.step_dt(total_current_amps, 0.001)
    }
    /// Step with a time step, also integrating the charge drawn (amp-hours); returns bus_voltage().
    pub fn step_dt(&mut self, total_current_amps: f64, dt: f64) -> f64 {
        self.current = total_current_amps + self.base_load;
        self.voltage = cpp::max(0.0, self.ocv - self.current * (self.r_int + self.r_wire));
        let alpha = if self.bus_tau > 0.0 {
            dt / (self.bus_tau + dt)
        } else {
            1.0
        };
        self.bus += alpha * (self.voltage - self.bus);
        self.used_amp_hours += self.current * dt / 3600.0;
        self.bus
    }
    /// Battery terminal voltage after this step's current.
    pub fn voltage(&self) -> f64 {
        self.voltage
    }
    /// Low-passed bus voltage: pass this to TalonFx::step / SwerveSim::step.
    pub fn bus_voltage(&self) -> f64 {
        self.bus
    }
    /// Bus filter time constant (s); 0 = unfiltered (devices see voltage() directly).
    pub fn set_bus_time_constant(&mut self, seconds: f64) {
        self.bus_tau = cpp::max(0.0, seconds);
    }
    pub fn bus_time_constant(&self) -> f64 {
        self.bus_tau
    }
    pub fn total_current(&self) -> f64 {
        self.current
    }
    pub fn used_amp_hours(&self) -> f64 {
        self.used_amp_hours
    }
    /// roboRIO 2 brownout: below 6.75 V by default (RobotController::SetBrownoutVoltage).
    pub fn brownout(&self) -> bool {
        self.voltage < self.brownout_volts
    }
    pub fn set_brownout_voltage(&mut self, volts: f64) {
        self.brownout_volts = volts;
    }
    /// Constant extra load (A): roboRIO, radio, sensors, LEDs. Default 2 A.
    pub fn set_base_load(&mut self, amps: f64) {
        self.base_load = amps;
    }
    pub fn set_open_circuit_voltage(&mut self, volts: f64) {
        self.ocv = volts;
        self.bus = cpp::min(self.bus, volts);
    }
    pub fn open_circuit_voltage(&self) -> f64 {
        self.ocv
    }
    pub fn resistance(&self) -> f64 {
        self.r_int + self.r_wire
    }
}

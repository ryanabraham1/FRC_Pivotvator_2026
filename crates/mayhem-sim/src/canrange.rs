//! mayhem::sim CANrange emulator. Port of `mayhem/sim/canrange.hpp`.
//!
//! A time-of-flight sensor that measures at its own rate: ShortRange100Hz samples every 10 ms,
//! the user-frequency modes at update_frequency. Each sample latches the distance set with
//! set_distance(); is_detected() follows proximity_threshold with proximity_hysteresis like the
//! device (detected below threshold - hysteresis, undetected above threshold + hysteresis).
//!
//! Step it every physics tick (1 kHz is fine) after setting the distance. A TalonFx that uses
//! it as a remote limit switch (TalonFx::attach_can_range) reads is_detected() each of its own
//! steps, so the Talon sees the detection at the CANrange's rate, as on the robot.
//!
//! Not modeled: signal strength, the field of view, ambient light and CAN latency.

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum UpdateMode {
    #[default]
    ShortRange100Hz,
    ShortRangeUserFreq,
    LongRangeUserFreq,
}

/// Defaults are Phoenix 6 (2026) factory defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CanRangeConfig {
    /// m
    pub proximity_threshold: f64,
    /// m
    pub proximity_hysteresis: f64,
    pub update_mode: UpdateMode,
    /// Hz, for the user-frequency modes
    pub update_frequency: f64,
}

impl Default for CanRangeConfig {
    fn default() -> Self {
        Self {
            proximity_threshold: 0.4,
            proximity_hysteresis: 0.01,
            update_mode: UpdateMode::ShortRange100Hz,
            update_frequency: 50.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CanRange {
    cfg: CanRangeConfig,
    truth: f64,
    measured: f64,
    // The first Step measures at once.
    elapsed: f64,
    detected: bool,
    sampled: bool,
}

impl Default for CanRange {
    fn default() -> Self {
        Self::new(CanRangeConfig::default())
    }
}

impl CanRange {
    pub const NOTHING: f64 = f64::INFINITY;

    pub fn new(config: CanRangeConfig) -> Self {
        Self {
            cfg: config,
            truth: Self::NOTHING,
            measured: Self::NOTHING,
            elapsed: f64::INFINITY,
            detected: false,
            sampled: false,
        }
    }
    pub fn configure(&mut self, config: &CanRangeConfig) {
        self.cfg = *config;
    }
    pub fn config(&self) -> &CanRangeConfig {
        &self.cfg
    }

    /// The true distance to what is in front of the sensor now (m); NOTHING (or NaN) for nothing.
    pub fn set_distance(&mut self, meters: f64) {
        self.truth = if meters.is_nan() {
            Self::NOTHING
        } else {
            meters
        };
    }

    /// Advance the sensor clock; takes a measurement when one is due. Returns true on a new sample.
    pub fn step(&mut self, dt: f64) -> bool {
        let period = self.period();
        self.elapsed += dt;
        if self.elapsed + 1e-9 < period {
            return false;
        }
        // a long dt does not queue samples
        self.elapsed = if self.elapsed >= 2.0 * period {
            0.0
        } else {
            self.elapsed - period
        };
        self.sample();
        true
    }

    /// Take a measurement now (e.g. at startup), restarting the sample period.
    pub fn sample(&mut self) {
        self.measured = self.truth;
        if self.detected {
            self.detected =
                !(self.measured > self.cfg.proximity_threshold + self.cfg.proximity_hysteresis);
        } else {
            self.detected =
                self.measured <= self.cfg.proximity_threshold - self.cfg.proximity_hysteresis;
        }
        self.sampled = true;
    }

    /// The latest measurement (m); NOTHING before the first sample or when nothing is in view.
    pub fn distance(&self) -> f64 {
        if self.sampled {
            self.measured
        } else {
            Self::NOTHING
        }
    }
    pub fn is_detected(&self) -> bool {
        self.detected
    }
    /// Seconds between measurements.
    pub fn period(&self) -> f64 {
        if self.cfg.update_mode == UpdateMode::ShortRange100Hz {
            return 0.010;
        }
        if self.cfg.update_frequency > 0.0 {
            1.0 / self.cfg.update_frequency
        } else {
            0.020
        }
    }
}

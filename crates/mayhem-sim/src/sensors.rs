//! mayhem::sim sensor measurement models: what robot code reads, not the truth. Port of
//! `mayhem/sim/sensors.hpp`.
//!
//! SampledSignal<T>: a status signal. The device samples the true value every period_s (its
//!   update frequency) and the sample reaches robot code latency_s later; robot code sees the
//!   latest arrived sample and its capture time. Use it for anything read over CAN or a network
//!   table.
//! GyroModel: a Pigeon2-style yaw. Integrates the true yaw change with a scale error, a constant
//!   bias drift and a random-walk bias (bias instability), saturates at the gyro's rate range,
//!   adds white noise per sample, then delivers it as a SampledSignal. set_yaw re-zeroes it.
//! Defaults are ideal (no error, no latency) except the 100 Hz Pigeon2 yaw update rate, so a sim
//! stays exact until you set the errors you measured (docs/SIMULATION.md, "Sensor errors").
//! Deterministic for a given seed.

use std::collections::VecDeque;

use crate::cpp;
use crate::field::Vec3;
use crate::rng::Rng;
use crate::swerve::SwerveSim;

#[derive(Clone, Debug, Default)]
pub struct SampledSignal<T: Clone + Default> {
    period: f64,
    latency: f64,
    next: f64,
    stamp: f64,
    started: bool,
    has: bool,
    value: T,
    pending: VecDeque<(f64, T)>,
}

impl<T: Clone + Default> SampledSignal<T> {
    /// (C++ defaults: 0, 0.)
    pub fn new(period_s: f64, latency_s: f64) -> Self {
        Self {
            period: period_s,
            latency: latency_s,
            next: 0.0,
            stamp: 0.0,
            started: false,
            has: false,
            value: T::default(),
            pending: VecDeque::new(),
        }
    }
    pub fn configure(&mut self, period_s: f64, latency_s: f64) {
        self.period = period_s;
        self.latency = latency_s;
    }
    pub fn period(&self) -> f64 {
        self.period
    }
    pub fn latency(&self) -> f64 {
        self.latency
    }

    /// Will update(now, ...) take a sample? (to compute expensive or noisy values only then)
    pub fn due(&self, now: f64) -> bool {
        !self.started || now + 1e-9 >= self.next
    }

    /// Call every sim step with the true value. Returns true when a new sample arrived.
    pub fn update(&mut self, now: f64, truth: &T) -> bool {
        if self.due(now) {
            self.pending.push_back((now, truth.clone()));
            self.next = if self.started && now - self.next < self.period {
                self.next + self.period
            } else {
                now + self.period
            };
            self.started = true;
        }
        let mut fresh = false;
        while let Some(front) = self.pending.front() {
            if front.0 + self.latency > now + 1e-9 {
                break;
            }
            let (stamp, value) = self.pending.pop_front().unwrap();
            self.stamp = stamp;
            self.value = value;
            self.has = true;
            fresh = true;
        }
        fresh
    }
    pub fn has_value(&self) -> bool {
        self.has
    }
    pub fn value(&self) -> &T {
        &self.value
    }
    /// Capture time of value().
    pub fn timestamp(&self) -> f64 {
        self.stamp
    }
    pub fn reset(&mut self) {
        self.pending.clear();
        self.started = false;
        self.has = false;
        self.value = T::default();
        self.stamp = 0.0;
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroParams {
    /// Pigeon2 yaw defaults to 100 Hz; Phoenix swerve odometry often sets 250 Hz
    pub update_period_s: f64,
    /// CAN delay from sample to robot code
    pub latency_s: f64,
    /// fraction: reported yaw change = (1 + scale_error) x true change
    pub scale_error: f64,
    /// constant drift while still
    pub bias_rad_per_s: f64,
    /// bias instability, rad/s per sqrt(s)
    pub bias_random_walk: f64,
    /// white noise per yaw sample, 1 sigma
    pub yaw_noise_rad: f64,
    /// white noise per rate sample, 1 sigma
    pub rate_noise_rad_per_s: f64,
    /// +-2000 deg/s range: faster spins are under-reported
    pub max_rate_rad_per_s: f64,
    pub seed: u64,
}

impl Default for GyroParams {
    fn default() -> Self {
        Self {
            update_period_s: 0.01,
            latency_s: 0.0,
            scale_error: 0.0,
            bias_rad_per_s: 0.0,
            bias_random_walk: 0.0,
            yaw_noise_rad: 0.0,
            rate_noise_rad_per_s: 0.0,
            max_rate_rad_per_s: 34.9,
            seed: 2,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GyroReading {
    /// continuous, radians (Pigeon2 GetYaw in radians)
    pub yaw: f64,
    /// body-frame roll, pitch, yaw rates, rad/s
    pub rates: Vec3,
}

#[derive(Clone, Debug)]
pub struct GyroModel {
    p: GyroParams,
    rng: Rng,
    signal: SampledSignal<GyroReading>,
    started: bool,
    last_true: f64,
    yaw: f64,
    walk: f64,
}

impl Default for GyroModel {
    fn default() -> Self {
        Self::new(GyroParams::default())
    }
}

impl GyroModel {
    pub fn new(p: GyroParams) -> Self {
        Self {
            p,
            rng: Rng::new(p.seed),
            signal: SampledSignal::new(p.update_period_s, p.latency_s),
            started: false,
            last_true: 0.0,
            yaw: 0.0,
            walk: 0.0,
        }
    }
    pub fn params(&self) -> &GyroParams {
        &self.p
    }

    /// Start from the true yaw (call once before stepping, or after a teleport). (C++ default
    /// reported_yaw: 0.)
    pub fn reset(&mut self, true_yaw: f64, reported_yaw: f64) {
        self.last_true = true_yaw;
        self.yaw = reported_yaw;
        self.started = true;
        self.signal.reset();
    }
    /// Pigeon2 SetYaw: the reported yaw becomes `reported_yaw` (the integrated error stays in the bias).
    pub fn set_yaw(&mut self, reported_yaw: f64) {
        self.yaw = reported_yaw;
    }

    /// Advance by dt to time `now` with the true continuous yaw and body rates.
    pub fn step(&mut self, now: f64, dt: f64, true_yaw: f64, true_body_rates: Vec3) {
        if !self.started {
            self.reset(true_yaw, true_yaw);
        }
        let mut d = true_yaw - self.last_true;
        self.last_true = true_yaw;
        if dt > 0.0 {
            d = cpp::clamp(
                d,
                -self.p.max_rate_rad_per_s * dt,
                self.p.max_rate_rad_per_s * dt,
            );
        }
        self.yaw += (1.0 + self.p.scale_error) * d + (self.p.bias_rad_per_s + self.walk) * dt;
        if self.p.bias_random_walk > 0.0 && dt > 0.0 {
            self.walk += self.p.bias_random_walk * dt.sqrt() * self.rng.normal(0.0, 1.0);
        }
        let mut r = GyroReading::default();
        if self.signal.due(now) {
            r.yaw = self.yaw
                + if self.p.yaw_noise_rad > 0.0 {
                    self.rng.normal(0.0, self.p.yaw_noise_rad)
                } else {
                    0.0
                };
            for k in 0..3 {
                let rate = cpp::clamp(
                    true_body_rates[k],
                    -self.p.max_rate_rad_per_s,
                    self.p.max_rate_rad_per_s,
                );
                r.rates[k] = (if k == 2 {
                    (1.0 + self.p.scale_error) * rate + self.p.bias_rad_per_s + self.walk
                } else {
                    rate
                }) + if self.p.rate_noise_rad_per_s > 0.0 {
                    self.rng.normal(0.0, self.p.rate_noise_rad_per_s)
                } else {
                    0.0
                };
            }
        }
        self.signal.update(now, &r);
    }
    /// step() from a SwerveSim's true gyro yaw and body rates.
    pub fn step_robot(&mut self, now: f64, dt: f64, robot: &SwerveSim) {
        self.step(now, dt, robot.gyro_yaw(), robot.gyro_rates());
    }

    pub fn yaw(&self) -> f64 {
        self.signal.value().yaw
    }
    pub fn rates(&self) -> Vec3 {
        self.signal.value().rates
    }
    pub fn timestamp(&self) -> f64 {
        self.signal.timestamp()
    }
    pub fn has_value(&self) -> bool {
        self.signal.has_value()
    }
    /// Current total yaw bias, rad/s (diagnostic).
    pub fn bias(&self) -> f64 {
        self.p.bias_rad_per_s + self.walk
    }
}

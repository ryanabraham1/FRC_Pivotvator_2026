//! frc::Debouncer and frc::SlewRateLimiter. Both take the current time (s) explicitly, so they
//! work on stepped simulated time and on the FPGA clock alike.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DebounceType {
    Rising,
    Falling,
    Both,
}

/// frc::Debouncer: a change counts only after it has held for `debounce_time` seconds.
#[derive(Clone, Debug)]
pub struct Debouncer {
    debounce_time: f64,
    kind: DebounceType,
    baseline: bool,
    prev_time: f64,
}

impl Debouncer {
    pub fn new(debounce_time: f64, kind: DebounceType, now: f64) -> Self {
        Self {
            debounce_time,
            kind,
            baseline: kind == DebounceType::Falling,
            prev_time: now,
        }
    }
    pub fn calculate(&mut self, input: bool, now: f64) -> bool {
        if input == self.baseline {
            self.prev_time = now;
        }
        if now - self.prev_time >= self.debounce_time {
            if self.kind != DebounceType::Both {
                return !self.baseline;
            }
            self.baseline = input;
            self.prev_time = now;
        }
        self.baseline
    }
}

/// frc::SlewRateLimiter with separate positive and negative rate limits (units/s).
#[derive(Clone, Debug)]
pub struct SlewRateLimiter {
    positive: f64,
    negative: f64,
    prev_val: f64,
    prev_time: f64,
}

impl SlewRateLimiter {
    pub fn new(rate: f64, now: f64) -> Self {
        Self {
            positive: rate,
            negative: -rate,
            prev_val: 0.0,
            prev_time: now,
        }
    }
    pub fn calculate(&mut self, input: f64, now: f64) -> f64 {
        let elapsed = now - self.prev_time;
        self.prev_val +=
            (input - self.prev_val).clamp(self.negative * elapsed, self.positive * elapsed);
        self.prev_time = now;
        self.prev_val
    }
    pub fn reset(&mut self, value: f64, now: f64) {
        self.prev_val = value;
        self.prev_time = now;
    }
    pub fn last_value(&self) -> f64 {
        self.prev_val
    }
}

//! `frc::Watchdog` and `frc::Tracer`: notice a loop that took longer than its period and print how
//! long each part took.
//!
//! WPILib's watchdog runs on a thread that fires the timeout callback the moment the period runs
//! out; this one checks when the loop ends ([`Watchdog::disable`] says whether it ran out). Both
//! measure on the FPGA clock, so a paused (stepped) simulation never overruns.

use crate::hal;

/// `frc::Tracer`: the time between epochs.
#[derive(Debug, Default)]
pub struct Tracer {
    start_time: u64,
    last_epochs_print_time: u64,
    epochs: Vec<(String, u64)>,
}

impl Tracer {
    /// A tracer starting now.
    pub fn new() -> Self {
        let mut t = Tracer::default();
        t.reset_timer();
        t
    }
    /// `ResetTimer`.
    pub fn reset_timer(&mut self) {
        self.start_time = hal::get_fpga_time();
    }
    /// `ClearEpochs`.
    pub fn clear_epochs(&mut self) {
        self.reset_timer();
        self.epochs.clear();
    }
    /// `AddEpoch(name)`: the time since the last epoch (or reset).
    pub fn add_epoch(&mut self, name: &str) {
        let current_time = hal::get_fpga_time();
        let dt = current_time.saturating_sub(self.start_time);
        if let Some(e) = self.epochs.iter_mut().find(|(n, _)| n == name) {
            e.1 = dt;
        } else {
            self.epochs.push((name.to_string(), dt));
        }
        self.start_time = current_time;
    }
    /// `PrintEpochs`: at most once a second.
    pub fn print_epochs(&mut self) {
        let now = hal::get_fpga_time();
        if now.saturating_sub(self.last_epochs_print_time) > 1_000_000 {
            self.last_epochs_print_time = now;
            let mut out = String::new();
            for (name, dt) in &self.epochs {
                out.push_str(&format!("\t{}: {:.6}s\n", name, *dt as f64 / 1e6));
            }
            if !out.is_empty() {
                crate::errors::report_warning(&out);
            }
        }
    }
}

/// `frc::Watchdog`.
#[derive(Debug)]
pub struct Watchdog {
    timeout_us: u64,
    start_time: u64,
    is_expired: bool,
    enabled: bool,
    tracer: Tracer,
}

impl Watchdog {
    /// A watchdog for `timeout` seconds.
    pub fn new(timeout: f64) -> Self {
        Watchdog {
            timeout_us: (timeout * 1e6) as u64,
            start_time: 0,
            is_expired: false,
            enabled: false,
            tracer: Tracer::new(),
        }
    }
    /// `Reset`: starts timing again.
    pub fn reset(&mut self) {
        self.enable();
    }
    /// `Enable`.
    pub fn enable(&mut self) {
        self.start_time = hal::get_fpga_time();
        self.tracer.clear_epochs();
        self.is_expired = false;
        self.enabled = true;
    }
    /// `Disable`: stops timing; true if the timeout ran out first (the C++ callback fires then).
    pub fn disable(&mut self) -> bool {
        if self.enabled {
            self.enabled = false;
            let elapsed = hal::get_fpga_time().saturating_sub(self.start_time);
            if elapsed > self.timeout_us {
                self.is_expired = true;
                return true;
            }
        }
        false
    }
    /// `IsExpired`.
    pub fn is_expired(&self) -> bool {
        self.is_expired
    }
    /// `AddEpoch`.
    pub fn add_epoch(&mut self, name: &str) {
        self.tracer.add_epoch(name);
    }
    /// `PrintEpochs`.
    pub fn print_epochs(&mut self) {
        self.tracer.print_epochs();
    }
}

//! `frc::Timer`'s static functions.

use crate::robot_controller;

/// `Timer::GetFPGATimestamp()`: the FPGA clock in seconds (the simulated clock in simulation).
pub fn get_fpga_timestamp() -> f64 {
    // FPGA returns the timestamp in microseconds (WPILib multiplies by 1e-6).
    robot_controller::get_fpga_time() as f64 * 1.0e-6
}

/// `Timer::GetMatchTime()`: seconds left in the current match period (-1 when unknown).
pub fn get_match_time() -> f64 {
    crate::driver_station::get_match_time()
}

/// `frc::Timer`: a stopwatch on the FPGA clock.
#[derive(Clone, Copy, Debug, Default)]
pub struct Timer {
    start_time: f64,
    accumulated_time: f64,
    running: bool,
}

impl Timer {
    /// A stopped timer at 0.
    pub fn new() -> Self {
        Timer::default()
    }
    /// `Get()`: seconds accumulated.
    pub fn get(&self) -> f64 {
        if self.running {
            self.accumulated_time + (get_fpga_timestamp() - self.start_time)
        } else {
            self.accumulated_time
        }
    }
    /// `Reset()`.
    pub fn reset(&mut self) {
        self.accumulated_time = 0.0;
        self.start_time = get_fpga_timestamp();
    }
    /// `Start()`.
    pub fn start(&mut self) {
        if !self.running {
            self.start_time = get_fpga_timestamp();
            self.running = true;
        }
    }
    /// `Restart()`.
    pub fn restart(&mut self) {
        if self.running {
            self.stop();
        }
        self.reset();
        self.start();
    }
    /// `Stop()`.
    pub fn stop(&mut self) {
        self.accumulated_time = self.get();
        self.running = false;
    }
    /// `HasElapsed(period)`.
    pub fn has_elapsed(&self, period: f64) -> bool {
        self.get() >= period
    }
    /// `AdvanceIfElapsed(period)`.
    pub fn advance_if_elapsed(&mut self, period: f64) -> bool {
        if self.get() >= period {
            self.start_time += period;
            true
        } else {
            false
        }
    }
    /// `IsRunning()`.
    pub fn is_running(&self) -> bool {
        self.running
    }
}

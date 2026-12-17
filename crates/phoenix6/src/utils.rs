//! `ctre::phoenix6::utils`: Phoenix's time sources.
//!
//! Phoenix timestamps status signals with its own "current time". The FPGA clock belongs to the
//! `frc` crate, which this crate does not depend on: install it once with
//! [`set_fpga_time_source`] (e.g. `phoenix6::utils::set_fpga_time_source(frc::timer::get_fpga_timestamp)`).
//! In simulation Phoenix's current time *is* the FPGA time once a source is installed (stepped
//! sim time), so [`fpga_to_current_time`] is the identity there.

use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;

thread_local! {
    static FPGA_SOURCE: RefCell<Option<Rc<dyn Fn() -> f64>>> = const { RefCell::new(None) };
    static START: Instant = Instant::now();
}

/// Installs the FPGA timestamp source (seconds) for this thread.
pub fn set_fpga_time_source(source: impl Fn() -> f64 + 'static) {
    FPGA_SOURCE.with(|s| *s.borrow_mut() = Some(Rc::new(source)));
}

/// Removes the FPGA timestamp source (this thread).
pub fn clear_fpga_time_source() {
    FPGA_SOURCE.with(|s| *s.borrow_mut() = None);
}

fn fpga_now() -> Option<f64> {
    let f = FPGA_SOURCE.with(|s| s.borrow().clone());
    f.map(|f| f())
}

/// The system time: monotonic seconds since this thread first asked. This is NOT the time
/// source used for status signals; use [`get_current_time_seconds`] for signal timing.
pub fn get_system_time_seconds() -> f64 {
    START.with(|s| s.elapsed().as_secs_f64())
}

/// The current timestamp (s): the time source used for status signals.
///
/// Simulation: the FPGA time source if one is installed, else [`get_system_time_seconds`].
pub fn get_current_time_seconds() -> f64 {
    #[cfg(feature = "roborio")]
    {
        crate::ffi::current_time_seconds()
    }
    #[cfg(not(feature = "roborio"))]
    {
        fpga_now().unwrap_or_else(get_system_time_seconds)
    }
}

/// `GetCurrentTime()` (same as [`get_current_time_seconds`]).
pub fn get_current_time() -> f64 {
    get_current_time_seconds()
}

/// Converts an FPGA timestamp to the timebase reported by [`get_current_time`]:
/// `(GetCurrentTime() - FPGA now) + fpgaTime`.
pub fn fpga_to_current_time(fpga_time: f64) -> f64 {
    let now = get_current_time();
    let fpga = fpga_now().unwrap_or(now);
    (now - fpga) + fpga_time
}

/// Converts a timestamp in the [`get_current_time`] timebase to an FPGA timestamp:
/// `(FPGA now - GetCurrentTime()) + currentTime`.
pub fn current_time_to_fpga_time(current_time: f64) -> f64 {
    let now = get_current_time();
    let fpga = fpga_now().unwrap_or(now);
    (fpga - now) + current_time
}

/// Whether this is the simulation build (no `roborio` feature).
pub const fn is_simulation() -> bool {
    !cfg!(feature = "roborio")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fpga_conversion_is_identity_in_sim_with_a_source() {
        set_fpga_time_source(|| 12.5);
        assert_eq!(get_current_time_seconds(), 12.5);
        assert_eq!(fpga_to_current_time(3.0), 3.0);
        assert_eq!(current_time_to_fpga_time(3.0), 3.0);
        clear_fpga_time_source();
    }
}

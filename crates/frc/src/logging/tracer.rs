//! `logging::LoggedTracer` (the robot's `LoggedTracer.h/.cpp`): how long each part of the robot
//! loop takes ("RealOutputs/LoggedTracer/<name>MS"). `reset()` at the start of the loop, then
//! `record("<name>")` after each part.

use std::cell::RefCell;

use super::Output;

struct TracerState {
    start_us: i64,
    // Few entries (one per subsystem), so a linear scan beats a hash map.
    entries: Vec<(String, Output<f64>)>,
}

thread_local! {
    static STATE: RefCell<TracerState> = const {
        RefCell::new(TracerState { start_us: -1, entries: Vec::new() })
    };
}

/// `logging::LoggedTracer` (static functions).
pub struct LoggedTracer;

impl LoggedTracer {
    /// Resets the clock.
    pub fn reset() {
        let now = crate::robot_controller::get_fpga_time() as i64;
        STATE.with(|s| s.borrow_mut().start_us = now);
    }

    /// Logs the time since the last `reset()` or `record()` under `epoch_name`.
    pub fn record(epoch_name: &str) {
        let now = crate::robot_controller::get_fpga_time() as i64;
        let has = STATE.with(|s| s.borrow().entries.iter().any(|(k, _)| k == epoch_name));
        if !has {
            // Created outside the borrow: making an output touches NetworkTables and the log.
            let out = Output::<f64>::new(&format!("LoggedTracer/{epoch_name}MS"));
            STATE.with(|s| s.borrow_mut().entries.push((epoch_name.to_string(), out)));
        }
        STATE.with(|s| {
            let mut s = s.borrow_mut();
            let start = s.start_us;
            let entry = s
                .entries
                .iter_mut()
                .find(|(k, _)| k == epoch_name)
                .map(|(_, e)| e)
                .expect("just added");
            entry.set((now - start) as f64 / 1000.0);
            s.start_us = now;
        });
    }
}

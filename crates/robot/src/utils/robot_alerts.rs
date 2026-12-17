//! `utils/RobotAlerts.h` + `.cpp`.
//!
//! Robot-wide dashboard alerts ("Alerts" on SmartDashboard / Elastic) for things the drive team
//! should notice before or during a match. Information only: none of them change what the robot
//! does. Device-level alerts (disconnected or hot motors, failed configs) live in phoenix_util.
//!
//! Every check counts robot loops instead of reading a clock, so the logic is deterministic.

use frc::{Alert, AlertType};

/// A resting (disabled) battery below this is worth swapping before a match.
pub const LOW_BATTERY_VOLTS: f64 = 12.0;
/// Loops a condition must hold before its alert changes (50 loops = 1 s).
pub const LOW_BATTERY_LOOPS: i32 = 50;
pub const CONTROLLER_LOOPS: i32 = 25;
pub const HIGH_CAN_UTILIZATION: f64 = 0.9;
pub const HIGH_CAN_SAMPLES: i32 = 5;
pub const LOOP_BUDGET_MS: f64 = 20.0;
pub const OVERRUN_LOOPS: i32 = 10;
pub const OVERRUN_CLEAR_LOOPS: i32 = 250;

/// `RobotAlerts::Inputs`.
#[derive(Clone, Debug, PartialEq)]
pub struct Inputs {
    pub disabled: bool,
    pub battery_volts: f64,
    pub browned_out: bool,
    /// Time spent in RobotPeriodic this loop.
    pub loop_time_ms: f64,
    pub driver_controller_connected: bool,
    /// True when the auto chooser has a routine selected (not "Nothing").
    pub auto_selected: bool,
    /// Bus utilization (0..1) when it was sampled this loop.
    pub can_utilization: Option<f64>,
}

impl Default for Inputs {
    fn default() -> Self {
        Inputs {
            disabled: true,
            battery_volts: 12.5,
            browned_out: false,
            loop_time_ms: 0.0,
            driver_controller_connected: true,
            auto_selected: true,
            can_utilization: None,
        }
    }
}

/// `RobotAlerts`.
pub struct RobotAlerts {
    low_battery: Alert,
    controller: Alert,
    brownout: Alert,
    can: Alert,
    overrun: Alert,
    no_auto: Alert,

    low_battery_count: i32,
    low_battery_active: bool,
    controller_count: i32,
    controller_active: bool,
    brownout_active: bool,
    can_count: i32,
    can_active: bool,
    overrun_count: i32,
    overrun_active: bool,
    no_auto_active: bool,
}

impl Default for RobotAlerts {
    fn default() -> Self {
        Self::new()
    }
}

impl RobotAlerts {
    pub fn new() -> Self {
        RobotAlerts {
            low_battery: Alert::new(
                "Battery is below 12.0 V while disabled; swap it before the match.",
                AlertType::Warning,
            ),
            controller: Alert::new(
                "Driver controller (port 0) is disconnected.",
                AlertType::Error,
            ),
            brownout: Alert::new("The roboRIO browned out since it booted.", AlertType::Error),
            can: Alert::new("CAN bus utilization is above 90%.", AlertType::Warning),
            overrun: Alert::new(
                "Robot loop is taking longer than 20 ms.",
                AlertType::Warning,
            ),
            no_auto: Alert::new("No autonomous routine is selected.", AlertType::Warning),
            low_battery_count: 0,
            low_battery_active: false,
            controller_count: 0,
            controller_active: false,
            brownout_active: false,
            can_count: 0,
            can_active: false,
            overrun_count: 0,
            overrun_active: false,
            no_auto_active: false,
        }
    }

    /// Counts how long `condition` has held and flips `active` after `set_loops` (or
    /// `clear_loops` to clear).
    fn debounce(
        condition: bool,
        set_loops: i32,
        clear_loops: i32,
        count: &mut i32,
        active: &mut bool,
    ) {
        // Count loops in which the condition disagrees with the current alert state.
        if condition != *active {
            *count += 1;
            if *count >= (if condition { set_loops } else { clear_loops }) {
                *active = condition;
                *count = 0;
            }
        } else {
            *count = 0;
        }
    }

    pub fn update(&mut self, inputs: &Inputs) {
        // Resting voltage only means something while disabled; keep the last verdict while enabled.
        if inputs.disabled {
            Self::debounce(
                inputs.battery_volts < LOW_BATTERY_VOLTS,
                LOW_BATTERY_LOOPS,
                LOW_BATTERY_LOOPS,
                &mut self.low_battery_count,
                &mut self.low_battery_active,
            );
        }
        self.low_battery.set(self.low_battery_active);

        Self::debounce(
            !inputs.driver_controller_connected,
            CONTROLLER_LOOPS,
            1,
            &mut self.controller_count,
            &mut self.controller_active,
        );
        self.controller.set(self.controller_active);

        // Latched: a brownout is worth knowing about for the rest of the event.
        self.brownout_active = self.brownout_active || inputs.browned_out;
        self.brownout.set(self.brownout_active);

        if let Some(can_utilization) = inputs.can_utilization {
            Self::debounce(
                can_utilization > HIGH_CAN_UTILIZATION,
                HIGH_CAN_SAMPLES,
                HIGH_CAN_SAMPLES,
                &mut self.can_count,
                &mut self.can_active,
            );
        }
        self.can.set(self.can_active);

        Self::debounce(
            inputs.loop_time_ms > LOOP_BUDGET_MS,
            OVERRUN_LOOPS,
            OVERRUN_CLEAR_LOOPS,
            &mut self.overrun_count,
            &mut self.overrun_active,
        );
        self.overrun.set(self.overrun_active);

        self.no_auto_active = inputs.disabled && !inputs.auto_selected;
        self.no_auto.set(self.no_auto_active);
    }

    pub fn low_battery(&self) -> bool {
        self.low_battery_active
    }
    pub fn driver_controller_disconnected(&self) -> bool {
        self.controller_active
    }
    pub fn browned_out(&self) -> bool {
        self.brownout_active
    }
    pub fn high_can_utilization(&self) -> bool {
        self.can_active
    }
    pub fn loop_overrun(&self) -> bool {
        self.overrun_active
    }
    pub fn no_auto_selected(&self) -> bool {
        self.no_auto_active
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn low_battery_needs_a_second_while_disabled_and_holds_while_enabled() {
        let mut alerts = RobotAlerts::new();
        let low = Inputs {
            battery_volts: 11.8,
            ..Inputs::default()
        };
        for _ in 0..LOW_BATTERY_LOOPS - 1 {
            alerts.update(&low);
        }
        assert!(!alerts.low_battery());
        alerts.update(&low);
        assert!(alerts.low_battery());
        // Enabled (voltage sags under load): the verdict is kept.
        let enabled = Inputs {
            disabled: false,
            battery_volts: 12.6,
            ..Inputs::default()
        };
        for _ in 0..2 * LOW_BATTERY_LOOPS {
            alerts.update(&enabled);
        }
        assert!(alerts.low_battery());
    }

    #[test]
    fn controller_alert_sets_after_25_loops_and_clears_at_once() {
        let mut alerts = RobotAlerts::new();
        let gone = Inputs {
            driver_controller_connected: false,
            ..Inputs::default()
        };
        for _ in 0..CONTROLLER_LOOPS {
            alerts.update(&gone);
        }
        assert!(alerts.driver_controller_disconnected());
        alerts.update(&Inputs::default());
        assert!(!alerts.driver_controller_disconnected());
    }

    #[test]
    fn brownout_latches_and_can_counts_samples_only() {
        let mut alerts = RobotAlerts::new();
        alerts.update(&Inputs {
            browned_out: true,
            ..Inputs::default()
        });
        alerts.update(&Inputs::default());
        assert!(alerts.browned_out());
        // Loops without a CAN sample do not count.
        let busy = Inputs {
            can_utilization: Some(0.95),
            ..Inputs::default()
        };
        for _ in 0..HIGH_CAN_SAMPLES - 1 {
            alerts.update(&busy);
            alerts.update(&Inputs::default());
        }
        assert!(!alerts.high_can_utilization());
        alerts.update(&busy);
        assert!(alerts.high_can_utilization());
    }

    #[test]
    fn overrun_and_no_auto() {
        let mut alerts = RobotAlerts::new();
        let slow = Inputs {
            loop_time_ms: 25.0,
            auto_selected: false,
            ..Inputs::default()
        };
        for _ in 0..OVERRUN_LOOPS {
            alerts.update(&slow);
        }
        assert!(alerts.loop_overrun() && alerts.no_auto_selected());
        for _ in 0..OVERRUN_CLEAR_LOOPS - 1 {
            alerts.update(&Inputs::default());
        }
        assert!(alerts.loop_overrun() && !alerts.no_auto_selected());
        alerts.update(&Inputs::default());
        assert!(!alerts.loop_overrun());
    }
}

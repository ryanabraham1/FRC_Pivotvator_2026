//! `utils/DriverDashboard.h` + `.cpp`.
//!
//! Plain values for the drive team's Elastic tabs (deploy/elastic_layout.json), published under
//! "SmartDashboard/Checks/..." and "SmartDashboard/Driver/...". The checks are green when good, so
//! they are the opposite of the alerts. Publishers are created once, so a loop only does sets.
//! Always published (unlike the logger's NetworkTables output, which is off while the FMS is
//! attached), so the checks still work in queue.

use frc::nt::{BooleanPublisher, DoublePublisher, NetworkTableInstance, StringPublisher};

/// `DriverDashboard::Inputs`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Inputs {
    // Pre-match checks.
    pub auto_selected: bool,
    pub auto_at_start_pose: bool,
    pub battery_ok: bool,
    pub controller_connected: bool,
    pub no_brownout: bool,
    pub can_ok: bool,
    pub devices_connected: bool,
    pub devices_cool: bool,
    pub cameras_connected: bool,
    // Teleop.
    pub ready_to_score: bool,
    pub state: String,
    pub battery_volts: f64,
    pub match_time_seconds: f64,
}

/// `DriverDashboard`.
pub struct DriverDashboard {
    auto_selected: BooleanPublisher,
    auto_at_start: BooleanPublisher,
    battery: BooleanPublisher,
    controller: BooleanPublisher,
    brownout: BooleanPublisher,
    can: BooleanPublisher,
    devices: BooleanPublisher,
    temps: BooleanPublisher,
    cameras: BooleanPublisher,
    all_good: BooleanPublisher,
    ready: BooleanPublisher,
    state: StringPublisher,
    battery_volts: DoublePublisher,
    match_time: DoublePublisher,
}

impl Default for DriverDashboard {
    fn default() -> Self {
        Self::new()
    }
}

impl DriverDashboard {
    pub fn new() -> Self {
        let table = NetworkTableInstance::get_default().get_table("SmartDashboard");
        DriverDashboard {
            auto_selected: table.get_boolean_topic("Checks/Auto Selected").publish(),
            auto_at_start: table.get_boolean_topic("Checks/At Auto Start").publish(),
            battery: table.get_boolean_topic("Checks/Battery").publish(),
            controller: table.get_boolean_topic("Checks/Controller").publish(),
            brownout: table.get_boolean_topic("Checks/No Brownout").publish(),
            can: table.get_boolean_topic("Checks/CAN Bus").publish(),
            devices: table.get_boolean_topic("Checks/Motors Connected").publish(),
            temps: table.get_boolean_topic("Checks/Motors Cool").publish(),
            cameras: table.get_boolean_topic("Checks/Cameras").publish(),
            all_good: table.get_boolean_topic("Checks/All Systems Go").publish(),
            ready: table.get_boolean_topic("Driver/Ready To Score").publish(),
            state: table.get_string_topic("Driver/State").publish(),
            battery_volts: table.get_double_topic("Driver/Battery Voltage").publish(),
            match_time: table.get_double_topic("Driver/Match Time").publish(),
        }
    }

    pub fn update(&mut self, inputs: &Inputs) {
        self.auto_selected.set(inputs.auto_selected);
        self.auto_at_start.set(inputs.auto_at_start_pose);
        self.battery.set(inputs.battery_ok);
        self.controller.set(inputs.controller_connected);
        self.brownout.set(inputs.no_brownout);
        self.can.set(inputs.can_ok);
        self.devices.set(inputs.devices_connected);
        self.temps.set(inputs.devices_cool);
        self.cameras.set(inputs.cameras_connected);
        // Everything except the start pose: that one depends on where the robot is placed, not on
        // health.
        self.all_good.set(
            inputs.auto_selected
                && inputs.battery_ok
                && inputs.controller_connected
                && inputs.no_brownout
                && inputs.can_ok
                && inputs.devices_connected
                && inputs.devices_cool
                && inputs.cameras_connected,
        );
        self.ready.set(inputs.ready_to_score);
        self.state.set(inputs.state.clone());
        self.battery_volts.set(inputs.battery_volts);
        self.match_time.set(inputs.match_time_seconds);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_systems_go_ignores_the_start_pose() {
        let mut dashboard = DriverDashboard::new();
        let mut inputs = Inputs {
            auto_selected: true,
            auto_at_start_pose: false,
            battery_ok: true,
            controller_connected: true,
            no_brownout: true,
            can_ok: true,
            devices_connected: true,
            devices_cool: true,
            cameras_connected: true,
            state: "Idle".to_string(),
            ..Inputs::default()
        };
        dashboard.update(&inputs);
        let table = NetworkTableInstance::get_default().get_table("SmartDashboard");
        let all_good = table
            .get_boolean_topic("Checks/All Systems Go")
            .subscribe(false);
        assert!(all_good.get());
        assert_eq!(
            table
                .get_string_topic("Driver/State")
                .subscribe(String::new())
                .get(),
            "Idle"
        );
        inputs.cameras_connected = false;
        dashboard.update(&inputs);
        assert!(!all_good.get());
    }
}

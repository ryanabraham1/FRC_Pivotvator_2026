use crate::{
    robot_container::RobotContainer,
    utils::{driver_dashboard as dash, phoenix_util as devices, robot_alerts as alerts},
};
use frc::{
    driver_station as ds,
    logging::{LoggedTracer, Logger, Output},
    robot_controller as rc, TimedRobot,
};
use phoenix6::signal_logger::SignalLogger as Signal;

pub struct Robot {
    pub container: RobotContainer,
    pub alerts: alerts::RobotAlerts,
    dashboard: dash::DriverDashboard,
    period: Output<f64>,
    elapsed: Output<f64>,
    battery: Output<f64>,
    brownout: Output<bool>,
    can: Output<f64>,
    build: Output<String>,
    last: u64,
    counter: u8,
}
impl Robot {
    pub fn new() -> Self {
        Self::with_log_default("logs")
    }
    pub(crate) fn with_log_default(default_dir: &str) -> Self {
        Signal::enable_auto_logging(false);
        let dir = if frc::robot_base::is_real() {
            Signal::start();
            if std::path::Path::new("/U").exists() {
                "/U/wpilogs".into()
            } else {
                "/home/lvuser/wpilogs".into()
            }
        } else {
            std::env::var("ROBOT_LOG_DIR").unwrap_or_else(|_| default_dir.into())
        };
        rc::set_brownout_voltage(4.75);
        Logger::start(if dir == "none" { "" } else { &dir });
        Self {
            period: Output::new("LoopPeriodMS"),
            elapsed: Output::new("LoopTimeMS"),
            battery: Output::new("SystemStats/BatteryVoltage"),
            brownout: Output::new("SystemStats/BrownedOut"),
            can: Output::new("SystemStats/CANBus/Utilization"),
            build: Output::new("Mayhem/Build"),
            last: 0,
            counter: 0,
            alerts: alerts::RobotAlerts::new(),
            dashboard: dash::DriverDashboard::new(),
            container: RobotContainer::new(),
        }
    }
}
impl Default for Robot {
    fn default() -> Self {
        Self::new()
    }
}
impl TimedRobot for Robot {
    fn robot_periodic(&mut self) {
        let start = rc::get_fpga_time();
        if self.last != 0 {
            self.period.set((start - self.last) as f64 / 1000.);
        }
        self.last = start;
        Logger::periodic();
        if self.build.get().is_none() {
            self.build.set(
                std::fs::read_to_string(format!(
                    "{}/mayhem-build.json",
                    frc::filesystem::get_deploy_directory()
                ))
                .unwrap_or_else(|_| "{}".into()),
            );
        }
        LoggedTracer::reset();
        let c = &mut self.container;
        c.begin_loop();
        devices::refresh_all();
        devices::update_device_alerts();
        LoggedTracer::record("Phoenix Refresh");
        c.periodic();
        let battery_volts = rc::get_battery_voltage();
        let browned_out = rc::is_browned_out();
        self.battery.set(battery_volts);
        self.brownout.set(browned_out);
        self.counter = (self.counter + 1) % 10;
        let can_utilization = (self.counter == 0).then(|| {
            let v = rc::get_can_status().percent_bus_utilization as f64;
            self.can.set(v);
            v
        });
        let auto_selected = c.auto_chooser.selected() != crate::commands::auto_chooser::NONE_NAME;
        let a = &mut self.alerts;
        a.update(&alerts::Inputs {
            disabled: ds::is_disabled(),
            battery_volts,
            browned_out,
            loop_time_ms: self.elapsed.get().copied().unwrap_or_default(),
            driver_controller_connected: c.driver_connected(),
            auto_selected,
            can_utilization,
        });
        let auto_at_start_pose = c.is_at_auto_start_pose();
        let s = &c.superstructure;
        self.dashboard.update(&dash::Inputs {
            auto_selected,
            auto_at_start_pose,
            battery_ok: !a.low_battery(),
            controller_connected: !a.driver_controller_disconnected(),
            no_brownout: !a.browned_out(),
            can_ok: !a.high_can_utilization(),
            devices_connected: devices::disconnected_device_count() == 0
                && devices::config_failure_count() == 0,
            devices_cool: devices::hot_device_count() == 0,
            cameras_connected: c.vision.all_cameras_connected(),
            ready_to_score: s.ready_to_score(),
            state: format!(
                "{} · {} · {}{}{}",
                s.goal_name(),
                s.arm_phase_name(),
                s.rollers_name(),
                if s.has_coral() { " · coral" } else { "" },
                if s.has_algae() { " · algae" } else { "" }
            ),
            battery_volts,
            match_time_seconds: ds::get_match_time(),
        });
        self.elapsed
            .set((rc::get_fpga_time() - start) as f64 / 1000.);
    }
    fn driver_station_connected(&mut self) {
        if ds::is_fms_attached() {
            Signal::write_string("MatchStatus", "MatchNotStarted");
            Signal::write_string("MatchType", &format!("{:?}", ds::get_match_type()));
            Signal::write_string("MatchNumber", &ds::get_match_number().to_string());
            Signal::write_string("EventName", &ds::get_event_name());
            Signal::write_string("ReplayNum", &ds::get_replay_number().to_string());
        }
    }
    fn autonomous_init(&mut self) {
        Signal::write_string("MatchStatus", "Auto");
    }
    fn autonomous_exit(&mut self) {
        Signal::write_string("MatchStatus", "AutoEnded");
    }
    fn teleop_init(&mut self) {
        Signal::write_string("MatchStatus", "Teleop");
    }
    fn teleop_exit(&mut self) {
        Signal::write_string("MatchStatus", "TeleopEnded");
    }
    fn test_init(&mut self) {
        self.container.superstructure.stop_all();
    }
    fn disabled_periodic(&mut self) {}
    fn autonomous_periodic(&mut self) {}
    fn teleop_periodic(&mut self) {}
    fn test_periodic(&mut self) {}
    fn simulation_periodic(&mut self) {
        crate::sim::physics_world::with(|w| w.step(0.02));
    }
}

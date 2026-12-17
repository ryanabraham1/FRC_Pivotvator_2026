//! `TimedRobotBase::loop_func`: the mode transitions of `IterativeRobotBase::LoopFunc`, driven one
//! loop at a time like the C++ test harness.

use frc::sim::DriverStationSim;
use frc::{TimedRobot, TimedRobotBase};

#[derive(Default)]
struct Recorder {
    calls: Vec<&'static str>,
}

impl TimedRobot for Recorder {
    fn driver_station_connected(&mut self) {
        self.calls.push("driver_station_connected");
    }
    fn disabled_init(&mut self) {
        self.calls.push("disabled_init");
    }
    fn autonomous_init(&mut self) {
        self.calls.push("autonomous_init");
    }
    fn teleop_init(&mut self) {
        self.calls.push("teleop_init");
    }
    fn test_init(&mut self) {
        self.calls.push("test_init");
    }
    fn robot_periodic(&mut self) {
        self.calls.push("robot_periodic");
    }
    fn simulation_periodic(&mut self) {
        self.calls.push("simulation_periodic");
    }
    fn disabled_periodic(&mut self) {
        self.calls.push("disabled_periodic");
    }
    fn autonomous_periodic(&mut self) {
        self.calls.push("autonomous_periodic");
    }
    fn teleop_periodic(&mut self) {
        self.calls.push("teleop_periodic");
    }
    fn test_periodic(&mut self) {
        self.calls.push("test_periodic");
    }
    fn disabled_exit(&mut self) {
        self.calls.push("disabled_exit");
    }
    fn autonomous_exit(&mut self) {
        self.calls.push("autonomous_exit");
    }
    fn teleop_exit(&mut self) {
        self.calls.push("teleop_exit");
    }
    fn test_exit(&mut self) {
        self.calls.push("test_exit");
    }
}

fn set_mode(enabled: bool, autonomous: bool, test: bool) {
    DriverStationSim::set_autonomous(autonomous);
    DriverStationSim::set_test(test);
    DriverStationSim::set_enabled(enabled);
    DriverStationSim::notify_new_data();
}

fn step(base: &mut TimedRobotBase, robot: &mut Recorder) -> Vec<&'static str> {
    frc::sim::step_timing_async(0.02);
    base.loop_func(robot);
    std::mem::take(&mut robot.calls)
}

#[test]
fn modes_change_with_exit_then_init() {
    frc::sim::pause_timing();
    frc::sim::restart_timing();
    DriverStationSim::reset_data();
    DriverStationSim::set_ds_attached(true);
    set_mode(false, false, false);
    let mut base = TimedRobotBase::new(TimedRobotBase::DEFAULT_PERIOD);
    let mut robot = Recorder::default();

    assert_eq!(
        step(&mut base, &mut robot),
        [
            "driver_station_connected",
            "disabled_init",
            "disabled_periodic",
            "robot_periodic",
            "simulation_periodic"
        ]
    );
    assert_eq!(
        step(&mut base, &mut robot),
        ["disabled_periodic", "robot_periodic", "simulation_periodic"]
    );

    set_mode(true, true, false);
    assert_eq!(
        step(&mut base, &mut robot),
        [
            "disabled_exit",
            "autonomous_init",
            "autonomous_periodic",
            "robot_periodic",
            "simulation_periodic"
        ]
    );

    set_mode(true, false, false);
    assert_eq!(
        step(&mut base, &mut robot)[..3],
        ["autonomous_exit", "teleop_init", "teleop_periodic"]
    );

    set_mode(true, false, true);
    assert_eq!(
        step(&mut base, &mut robot)[..3],
        ["teleop_exit", "test_init", "test_periodic"]
    );

    set_mode(false, false, true);
    assert_eq!(
        step(&mut base, &mut robot)[..3],
        ["test_exit", "disabled_init", "disabled_periodic"]
    );
}

#[test]
fn enabled_without_a_driver_station_stays_disabled() {
    frc::sim::pause_timing();
    frc::sim::restart_timing();
    DriverStationSim::reset_data();
    let mut base = TimedRobotBase::new(0.02);
    let mut robot = Recorder::default();
    DriverStationSim::set_enabled(true);
    // No NotifyNewData: the DS never attached.
    let calls = step(&mut base, &mut robot);
    assert!(!calls.contains(&"driver_station_connected"));
    assert_eq!(calls[..2], ["disabled_init", "disabled_periodic"]);
}

#[test]
fn driver_station_connected_runs_once() {
    frc::sim::pause_timing();
    frc::sim::restart_timing();
    DriverStationSim::reset_data();
    DriverStationSim::set_ds_attached(true);
    set_mode(false, false, false);
    let mut base = TimedRobotBase::new(0.02);
    let mut robot = Recorder::default();
    let mut connected = 0;
    for _ in 0..5 {
        connected += step(&mut base, &mut robot)
            .iter()
            .filter(|c| **c == "driver_station_connected")
            .count();
        DriverStationSim::notify_new_data();
    }
    assert_eq!(connected, 1);
}

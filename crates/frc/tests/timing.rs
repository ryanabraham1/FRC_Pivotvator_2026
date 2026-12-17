//! Stepped simulation time and the RoboRIO sim.

use frc::sim::{self, RoboRioSim};
use frc::{robot_controller, timer, Timer};

#[test]
fn paused_time_moves_only_when_stepped() {
    sim::pause_timing();
    sim::restart_timing();
    let t0 = timer::get_fpga_timestamp();
    std::thread::sleep(std::time::Duration::from_millis(5));
    assert_eq!(timer::get_fpga_timestamp(), t0);
    sim::step_timing(0.02);
    assert!((timer::get_fpga_timestamp() - t0 - 0.02).abs() < 1e-9);
    sim::step_timing_async(0.5);
    assert!((timer::get_fpga_timestamp() - t0 - 0.52).abs() < 1e-9);
    assert_eq!(
        robot_controller::get_fpga_time(),
        (timer::get_fpga_timestamp() * 1e6).round() as u64
    );
}

#[test]
fn timer_measures_stepped_time() {
    sim::pause_timing();
    sim::restart_timing();
    let mut t = Timer::new();
    t.start();
    sim::step_timing(0.25);
    assert!((t.get() - 0.25).abs() < 1e-9);
    assert!(t.has_elapsed(0.2));
    t.stop();
    sim::step_timing(1.0);
    assert!((t.get() - 0.25).abs() < 1e-9);
    t.reset();
    assert_eq!(t.get(), 0.0);
}

#[test]
fn roborio_sim_sets_the_battery() {
    RoboRioSim::reset_data();
    assert_eq!(robot_controller::get_battery_voltage(), 12.0);
    RoboRioSim::set_vin_voltage(11.5);
    assert_eq!(robot_controller::get_input_voltage(), 11.5);
    assert_eq!(robot_controller::get_brownout_voltage(), 6.75);
    assert!(!robot_controller::is_browned_out());
}

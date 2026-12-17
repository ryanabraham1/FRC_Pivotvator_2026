//! The simulated Driver Station: values set through `DriverStationSim` reach `driver_station`
//! only at `notify_new_data` (which, as in WPILib, also runs `DriverStation::RefreshData`).

use frc::driver_station as ds;
use frc::hal::AllianceStationId;
use frc::sim::{DriverStationSim, XboxControllerSim};
use frc::{Alliance, XboxController};

fn setup() {
    frc::sim::pause_timing();
    frc::sim::restart_timing();
    frc::nt::reset_instance(frc::nt::get_default_instance());
    DriverStationSim::reset_data();
    ds::refresh_data();
}

#[test]
fn mode_changes_wait_for_notify_and_refresh() {
    setup();
    DriverStationSim::set_ds_attached(true);
    DriverStationSim::set_autonomous(true);
    DriverStationSim::set_enabled(true);
    ds::refresh_data();
    assert!(!ds::is_enabled(), "not sent until NotifyNewData");
    DriverStationSim::notify_new_data();
    assert!(ds::is_enabled());
    assert!(ds::is_autonomous_enabled());
    assert!(!ds::is_teleop());
    assert!(ds::is_ds_attached());

    DriverStationSim::set_autonomous(false);
    DriverStationSim::notify_new_data();
    ds::refresh_data();
    assert!(ds::is_teleop_enabled());
}

#[test]
fn a_detached_driver_station_reads_disabled() {
    setup();
    DriverStationSim::set_enabled(true);
    DriverStationSim::notify_new_data(); // NotifyNewData marks the DS attached ...
    assert!(ds::is_enabled());
    DriverStationSim::set_ds_attached(false); // ... until it is detached again
    ds::refresh_data();
    assert!(!ds::is_enabled());
    assert!(!ds::is_ds_attached());
}

#[test]
fn alliance_and_location_follow_the_station() {
    setup();
    assert_eq!(ds::get_alliance(), None);
    for (id, alliance, location) in [
        (AllianceStationId::Red1, Alliance::Red, 1),
        (AllianceStationId::Red3, Alliance::Red, 3),
        (AllianceStationId::Blue2, Alliance::Blue, 2),
    ] {
        DriverStationSim::set_alliance_station_id(id);
        DriverStationSim::notify_new_data();
        ds::refresh_data();
        assert_eq!(ds::get_alliance(), Some(alliance));
        assert_eq!(ds::get_location(), Some(location));
    }
}

#[test]
fn match_info_reaches_the_robot_and_fms_info() {
    setup();
    DriverStationSim::set_event_name("TEST");
    DriverStationSim::set_game_specific_message("ABC");
    DriverStationSim::set_match_number(12);
    DriverStationSim::set_alliance_station_id(AllianceStationId::Blue1);
    DriverStationSim::notify_new_data();
    ds::refresh_data();
    assert_eq!(ds::get_event_name(), "TEST");
    assert_eq!(ds::get_game_specific_message(), "ABC");
    assert_eq!(ds::get_match_number(), 12);
    let inst = frc::nt::NetworkTableInstance::get_default();
    let table = inst.get_table("FMSInfo");
    assert_eq!(table.get_entry("EventName").get_string(""), "TEST");
    assert!(!table.get_entry("IsRedAlliance").get_boolean(true));
    assert_eq!(table.get_entry("StationNumber").get_integer(0), 1);
    assert_eq!(table.get_entry(".type").get_string(""), "FMSInfo");
}

#[test]
fn xbox_controller_sim_drives_xbox_controller() {
    setup();
    let sim = XboxControllerSim::new(0);
    let mut pad = XboxController::new(0);
    sim.notify_new_data();
    ds::refresh_data();
    assert!(ds::is_joystick_connected(0));
    assert!(!ds::is_joystick_connected(1));
    assert_eq!(pad.hid().get_button_count(), 10);
    assert_eq!(pad.hid().get_axis_count(), 6);

    sim.set_a_button(true);
    sim.set_left_y(-0.5);
    sim.set_right_trigger_axis(0.75);
    sim.set_pov(90);
    sim.notify_new_data();
    ds::refresh_data();
    assert!(pad.get_a_button());
    assert!(pad.get_a_button_pressed());
    assert!(!pad.get_a_button_pressed(), "the press edge is read once");
    assert_eq!(pad.get_left_y(), -0.5);
    assert_eq!(pad.get_right_trigger_axis(), 0.75);
    assert_eq!(pad.get_pov(), 90);
    assert!(!pad.get_b_button());

    sim.set_a_button(false);
    sim.notify_new_data();
    ds::refresh_data();
    assert!(!pad.get_a_button());
    assert!(pad.get_a_button_released());
}

#[test]
fn a_press_and_release_between_reads_still_counts() {
    setup();
    let sim = XboxControllerSim::new(1);
    let mut pad = XboxController::new(1);
    sim.set_x_button(true);
    sim.notify_new_data();
    ds::refresh_data();
    sim.set_x_button(false);
    sim.notify_new_data();
    ds::refresh_data();
    assert!(!pad.get_x_button());
    assert!(pad.get_x_button_pressed());
    assert!(pad.get_x_button_released());
}

#[test]
fn refreshed_data_listeners_run_on_every_refresh() {
    use std::cell::Cell;
    use std::rc::Rc;
    setup();
    let count = Rc::new(Cell::new(0));
    let c = count.clone();
    let id = ds::add_refreshed_data_listener(Box::new(move || c.set(c.get() + 1)));
    ds::refresh_data();
    ds::refresh_data();
    ds::remove_refreshed_data_listener(id);
    ds::refresh_data();
    assert_eq!(count.get(), 2);
}

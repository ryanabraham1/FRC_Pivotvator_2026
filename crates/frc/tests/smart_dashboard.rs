//! SmartDashboard values and Sendables, Field2d, Mechanism2d and Alerts.

use std::cell::RefCell;
use std::rc::Rc;

use frc::nt::NetworkTableInstance;
use frc::smart_dashboard as sd;
use frc::{Alert, AlertType, Field2d, Mechanism2d, Sendable, SendableBuilder};
use wpimath::{Pose2d, Rotation2d, Translation2d};

fn setup() -> NetworkTableInstance {
    frc::sim::pause_timing();
    frc::sim::restart_timing();
    frc::nt::reset_instance(frc::nt::get_default_instance());
    NetworkTableInstance::get_default()
}

/// The shape of `frc::SendableChooser<std::string>`: the dashboard writes "selected".
struct Chooser {
    options: Vec<String>,
    selected: Rc<RefCell<String>>,
}

impl Sendable for Chooser {
    fn init_sendable(&self, builder: &mut SendableBuilder) {
        builder.set_smart_dashboard_type("String Chooser");
        builder.publish_const_integer(".instance", 0);
        builder.add_string_property("default", Some(Box::new(|| "None".to_string())), None);
        let options = self.options.clone();
        builder.add_string_array_property("options", Some(Box::new(move || options.clone())), None);
        let s = self.selected.clone();
        builder.add_string_property("active", Some(Box::new(move || s.borrow().clone())), None);
        let s = self.selected.clone();
        builder.add_string_property(
            "selected",
            None,
            Some(Box::new(move |v| *s.borrow_mut() = v)),
        );
    }
    fn sendable_id(&self) -> Option<usize> {
        Some(Rc::as_ptr(&self.selected) as usize)
    }
}

#[test]
fn values_round_trip() {
    let inst = setup();
    sd::put_number("Speed", 1.5);
    sd::put_boolean("Flag", true);
    sd::put_string("Name", "x");
    assert_eq!(sd::get_number("Speed", 0.0), 1.5);
    assert!(sd::get_boolean("Flag", false));
    assert_eq!(sd::get_string("Name", ""), "x");
    assert_eq!(sd::get_number("Missing", 7.0), 7.0);
    assert!(sd::set_default_number("Tuned", 3.0));
    assert!(!sd::set_default_number("Tuned", 4.0) || sd::get_number("Tuned", 0.0) == 3.0);
    assert_eq!(inst.get_entry("/SmartDashboard/Speed").get_double(0.0), 1.5);
}

#[test]
fn a_chooser_takes_the_dashboards_selection() {
    let inst = setup();
    let chooser = Chooser {
        options: vec!["None".into(), "Left".into()],
        selected: Rc::new(RefCell::new(String::new())),
    };
    sd::put_data("Auto", &chooser);
    let table = inst.get_table("SmartDashboard").get_sub_table("Auto");
    assert_eq!(table.get_entry(".type").get_string(""), "String Chooser");
    assert_eq!(table.get_entry(".name").get_string(""), "Auto");
    assert!(table.get_entry(".controllable").get_boolean(false));
    assert_eq!(
        table.get_entry("options").get_string_array(&[]),
        vec!["None".to_string(), "Left".to_string()]
    );

    // The dashboard picks "Left"; the robot sees it at the next UpdateValues.
    let dashboard = inst
        .get_string_topic("/SmartDashboard/Auto/selected")
        .publish();
    dashboard.set("Left".to_string());
    assert_eq!(*chooser.selected.borrow(), "");
    sd::update_values();
    assert_eq!(*chooser.selected.borrow(), "Left");
    sd::update_values();
    assert_eq!(table.get_entry("active").get_string(""), "Left");
    // Putting the same chooser again does nothing.
    sd::put_data("Auto", &chooser);
    assert!(sd::has_data("Auto"));
}

#[test]
fn field2d_publishes_poses_as_x_y_degrees() {
    let inst = setup();
    let field = Field2d::new();
    sd::put_data("Field", &field);
    field.set_robot_pose(Pose2d::new(
        Translation2d::new(1.0, 2.0),
        Rotation2d::from_degrees(90.0),
    ));
    let target = field.get_object("Target");
    target.set_poses(&[
        Pose2d::default(),
        Pose2d::new(Translation2d::new(3.0, 4.0), Rotation2d::default()),
    ]);
    sd::update_values();
    let table = inst.get_table("SmartDashboard").get_sub_table("Field");
    assert_eq!(table.get_entry(".type").get_string(""), "Field2d");
    let robot = table.get_entry("Robot").get_double_array(&[]);
    assert_eq!(robot.len(), 3);
    assert_eq!(robot[0], 1.0);
    assert_eq!(robot[1], 2.0);
    assert!((robot[2] - 90.0).abs() < 1e-9);
    assert_eq!(
        table.get_entry("Target").get_double_array(&[]),
        vec![0.0, 0.0, 0.0, 3.0, 4.0, 0.0]
    );
    assert_eq!(field.get_robot_pose().translation.x, 1.0);
}

#[test]
fn mechanism2d_publishes_its_tree() {
    let inst = setup();
    let mech = Mechanism2d::new(2.0, 3.0);
    let root = mech.get_root("base", 1.0, 0.5);
    let arm = root.append_ligament("arm", 0.75, 45.0, 6.0, frc::Color8Bit::new(255, 0, 0));
    sd::put_data("Arm", &mech);
    arm.set_angle(30.0);
    sd::update_values();
    let table = inst.get_table("SmartDashboard").get_sub_table("Arm");
    assert_eq!(table.get_entry(".type").get_string(""), "Mechanism2d");
    assert_eq!(
        table.get_entry("dims").get_double_array(&[]),
        vec![2.0, 3.0]
    );
    let base = table.get_sub_table("base");
    assert_eq!(base.get_entry("x").get_double(0.0), 1.0);
    let arm_table = base.get_sub_table("arm");
    assert_eq!(arm_table.get_entry(".type").get_string(""), "line");
    assert_eq!(arm_table.get_entry("angle").get_double(0.0), 30.0);
    assert_eq!(arm_table.get_entry("color").get_string(""), "#FF0000");
}

#[test]
fn alerts_are_listed_newest_first() {
    let inst = setup();
    let mut a = Alert::new("first", AlertType::Error);
    let mut b = Alert::new("second", AlertType::Error);
    let mut w = Alert::new("careful", AlertType::Warning);
    a.set(true);
    frc::sim::step_timing(0.1);
    b.set(true);
    w.set(true);
    sd::update_values();
    let table = inst.get_table("SmartDashboard").get_sub_table("Alerts");
    assert_eq!(table.get_entry(".type").get_string(""), "Alerts");
    assert_eq!(
        table.get_entry("errors").get_string_array(&[]),
        vec!["second".to_string(), "first".to_string()]
    );
    assert_eq!(
        table.get_entry("warnings").get_string_array(&[]),
        vec!["careful".to_string()]
    );

    b.set_text("renamed");
    a.set(false);
    drop(w);
    sd::update_values();
    assert_eq!(
        table.get_entry("errors").get_string_array(&[]),
        vec!["renamed".to_string()]
    );
    assert!(table.get_entry("warnings").get_string_array(&[]).is_empty());
    assert!(b.get());
    assert_eq!(b.get_text(), "renamed");
    assert_eq!(b.get_type(), AlertType::Error);
}

#[test]
fn a_thread_with_dashboard_data_exits_cleanly() {
    // Thread-locals are destroyed in an unspecified order at thread exit: SmartDashboard's
    // builders, NetworkTables entries and the Driver Station's FMSInfo publishers must not touch
    // the HAL or the NT store after those are gone.
    // SmartDashboard is touched first here, so it is destroyed after the HAL.
    let worker = std::thread::spawn(|| {
        let chooser = Chooser {
            options: vec!["None".into()],
            selected: Rc::new(RefCell::new(String::new())),
        };
        sd::put_data("Auto", &chooser);
        let field = Field2d::new();
        sd::put_data("Field", &field);
        sd::put_number("Speed", 1.0);
        let mut alert = Alert::new("on", AlertType::Info);
        alert.set(true);
        frc::sim::DriverStationSim::notify_new_data();
        sd::update_values();
    });
    assert!(worker.join().is_ok());
}

thread_local! {
    static HELD: RefCell<Option<frc::nt::DoublePublisher>> = const { RefCell::new(None) };
}

#[test]
fn a_publisher_dropped_after_the_hal_does_not_panic() {
    // Thread-locals are destroyed in reverse order of first use. Here the NT store is used first,
    // then the thread-local holding the publisher, then the HAL: at thread exit the HAL is gone
    // but the store is not when the publisher unpublishes (which stamps the time).
    let worker = std::thread::spawn(|| {
        let topic = NetworkTableInstance::get_default().get_double_topic("/held");
        HELD.with(|h| *h.borrow_mut() = Some(topic.publish()));
        frc::sim::pause_timing();
    });
    assert!(worker.join().is_ok());
}

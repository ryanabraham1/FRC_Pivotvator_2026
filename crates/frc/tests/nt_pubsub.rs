//! NetworkTables publish/subscribe (the local ntcore rules). Every test thread has its own
//! instance.

use frc::nt::{self, NetworkTableInstance, PubSubOptions, Value};
use wpilog::{DataLog, ParsedLog};
use wpimath::{Pose2d, Rotation2d, Translation2d};

fn setup() -> NetworkTableInstance {
    frc::sim::pause_timing();
    frc::sim::restart_timing();
    nt::reset_instance(nt::get_default_instance());
    NetworkTableInstance::get_default()
}

#[test]
fn a_subscriber_sees_the_published_value_and_its_default_before() {
    let inst = setup();
    let topic = inst.get_double_topic("/t/x");
    let sub = topic.subscribe(-1.0);
    assert_eq!(sub.get(), -1.0);
    assert!(!sub.exists());
    let publisher = topic.publish();
    assert!(sub.exists());
    assert_eq!(topic.get_topic().get_type_string(), "double");
    publisher.set(2.5);
    assert_eq!(sub.get(), 2.5);
    assert_eq!(inst.get_entry("/t/x").get_double(0.0), 2.5);
}

#[test]
fn duplicate_values_are_not_queued_again() {
    let inst = setup();
    let topic = inst.get_double_topic("/t/dup");
    let sub = topic.subscribe_with_options(
        0.0,
        PubSubOptions {
            poll_storage: 10,
            ..Default::default()
        },
    );
    let publisher = topic.publish();
    for (t, v) in [(10, 1.0), (20, 1.0), (30, 2.0), (40, 2.0), (50, 1.0)] {
        publisher.set_with_time(v, t);
    }
    let values: Vec<f64> = sub.read_queue().into_iter().map(|v| v.value).collect();
    assert_eq!(values, vec![1.0, 2.0, 1.0]);
    assert!(
        sub.read_queue().is_empty(),
        "the queue is drained by a read"
    );

    let keep = inst.get_double_topic("/t/keep");
    let sub = keep.subscribe_with_options(
        0.0,
        PubSubOptions {
            send_all: true,
            ..Default::default()
        },
    );
    let publisher = keep.publish_with_options(PubSubOptions {
        keep_duplicates: true,
        ..Default::default()
    });
    publisher.set_with_time(1.0, 10);
    publisher.set_with_time(1.0, 20);
    assert_eq!(sub.read_queue().len(), 2);
}

#[test]
fn older_values_and_wrong_types_are_ignored() {
    let inst = setup();
    let topic = inst.get_double_topic("/t/old");
    let sub = topic.subscribe(0.0);
    let publisher = topic.publish();
    publisher.set_with_time(1.0, 100);
    publisher.set_with_time(2.0, 50);
    assert_eq!(sub.get(), 1.0);
    assert_eq!(sub.get_atomic().time, 100);

    // The topic is a double: an integer publisher on it does not change it.
    let ints = inst.get_integer_topic("/t/old").publish();
    ints.set_with_time(7, 200);
    assert_eq!(sub.get(), 1.0);
    assert_eq!(topic.get_topic().get_type_string(), "double");
}

#[test]
fn set_default_does_not_overwrite_a_value() {
    let inst = setup();
    let entry = inst.get_entry("/t/def");
    assert!(entry.set_default_double(3.0));
    assert_eq!(entry.get_double(0.0), 3.0);
    assert!(entry.set_double(4.0));
    entry.set_default_double(5.0);
    assert_eq!(entry.get_double(0.0), 4.0);
    // The wrong type is refused.
    assert!(!entry.set_string("x"));
}

#[test]
fn every_value_type_round_trips() {
    let inst = setup();
    inst.get_boolean_topic("/v/b").publish().set(true);
    inst.get_integer_topic("/v/i").publish().set(-3i64);
    inst.get_string_topic("/v/s")
        .publish()
        .set("hi".to_string());
    inst.get_double_array_topic("/v/da")
        .publish()
        .set(vec![1.0, 2.0]);
    inst.get_string_array_topic("/v/sa")
        .publish()
        .set(vec!["a".to_string()]);
    // Publishers were dropped: an unretained topic loses its value.
    assert!(!inst.get_topic("/v/b").exists());

    let b = inst.get_boolean_topic("/v/b").publish();
    let i = inst.get_integer_topic("/v/i").publish();
    let s = inst.get_string_topic("/v/s").publish();
    let da = inst.get_double_array_topic("/v/da").publish();
    let ba = inst.get_boolean_array_topic("/v/ba").publish();
    b.set(true);
    i.set(-3i64);
    s.set("hi".to_string());
    da.set(vec![1.0, 2.0]);
    ba.set(vec![true, false]);
    assert!(inst.get_boolean_topic("/v/b").subscribe(false).get());
    assert_eq!(inst.get_integer_topic("/v/i").subscribe(0).get(), -3);
    assert_eq!(
        inst.get_string_topic("/v/s").subscribe(String::new()).get(),
        "hi"
    );
    assert_eq!(
        inst.get_double_array_topic("/v/da").subscribe(vec![]).get(),
        vec![1.0, 2.0]
    );
    assert_eq!(
        inst.get_entry("/v/ba").get_value().unwrap().value,
        Value::BooleanArray(vec![true, false])
    );
    assert_eq!(inst.get_topic("/v/ba").get_type_string(), "boolean[]");
}

#[test]
fn struct_topics_publish_their_schemas() {
    let inst = setup();
    let topic = inst.get_struct_topic::<Pose2d>("/s/pose");
    let publisher = topic.publish();
    let pose = Pose2d::new(Translation2d::new(1.0, 2.0), Rotation2d::from_degrees(30.0));
    publisher.set(&pose);
    let back = topic.subscribe(Pose2d::default()).get();
    assert_eq!(back.translation.x, 1.0);
    assert!((back.rotation.degrees() - 30.0).abs() < 1e-9);
    assert_eq!(inst.get_topic("/s/pose").get_type_string(), "struct:Pose2d");
    assert!(inst.has_schema("struct:Pose2d"));
    assert!(inst.get_topic("/.schema/struct:Translation2d").exists());

    let arr = inst.get_struct_array_topic::<Pose2d>("/s/poses");
    let p = arr.publish();
    p.set(&[pose, Pose2d::default()]);
    assert_eq!(arr.get_topic().get_type_string(), "struct:Pose2d[]");
}

#[test]
fn properties_are_json() {
    let inst = setup();
    let topic = inst.get_topic("/p/x");
    let _publisher = inst.get_double_topic("/p/x").publish_ex(
        "double",
        "{\"unit\":\"m\"}",
        PubSubOptions::default(),
    );
    assert_eq!(topic.get_property("unit"), "\"m\"");
    topic.set_retained(true);
    assert_eq!(topic.get_properties(), "{\"retained\":true,\"unit\":\"m\"}");
}

#[test]
fn a_data_logger_mirrors_topics_into_the_log() {
    let inst = setup();
    let log = DataLog::new_memory("");
    let early = inst.get_double_topic("/SmartDashboard/early").publish();
    early.set_with_time(1.0, 5);
    let logger = inst.start_entry_data_log(&log, "/SmartDashboard/", "NT:/SmartDashboard/");
    let late = inst.get_double_topic("/SmartDashboard/late").publish();
    late.set_with_time(2.0, 10);
    late.set_with_time(3.0, 20);
    let other = inst.get_double_topic("/Other/x").publish();
    other.set(9.0);
    NetworkTableInstance::stop_entry_data_log(logger);
    late.set_with_time(4.0, 30);

    let parsed = ParsedLog::from_bytes(log.contents()).unwrap();
    assert_eq!(parsed.doubles("NT:/SmartDashboard/early"), vec![(5, 1.0)]);
    assert_eq!(
        parsed.doubles("NT:/SmartDashboard/late"),
        vec![(10, 2.0), (20, 3.0)]
    );
    assert_eq!(
        parsed.entry("NT:/SmartDashboard/late").unwrap().metadata,
        "{\"properties\":{},\"source\":\"NT\"}"
    );
    assert!(parsed.entry("NT:/Other/x").is_none());
}

#[test]
fn reset_instance_disconnects_old_handles() {
    let inst = setup();
    let publisher = inst.get_double_topic("/r/x").publish();
    publisher.set(1.0);
    nt::reset_instance(nt::get_default_instance());
    publisher.set(2.0); // a no-op on the new instance
    assert!(!inst.get_topic("/r/x").exists());
    assert_eq!(inst.get_entry("/r/x").get_double(-1.0), -1.0);
}

#[test]
fn a_subscriber_keeps_only_its_poll_storage() {
    let inst = setup();
    let topic = inst.get_integer_topic("/q/x");
    let latest = topic.subscribe(0);
    let all = topic.subscribe_ex(
        "int",
        0,
        PubSubOptions {
            send_all: true,
            ..Default::default()
        },
    );
    let three = topic.subscribe_with_options(
        0,
        PubSubOptions {
            poll_storage: 3,
            ..Default::default()
        },
    );
    let publisher = topic.publish();
    for i in 1..=25 {
        publisher.set_with_time(i, i);
    }
    let values = |q: Vec<nt::Timestamped<i64>>| q.into_iter().map(|v| v.value).collect::<Vec<_>>();
    assert_eq!(values(latest.read_queue()), vec![25]);
    assert_eq!(values(three.read_queue()), vec![23, 24, 25]);
    assert_eq!(values(all.read_queue()), (6..=25).collect::<Vec<_>>());
}

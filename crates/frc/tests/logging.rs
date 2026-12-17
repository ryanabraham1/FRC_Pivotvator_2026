//! Ported from `LoggingTest` in src/test/cpp/UnitTest.cpp.

use frc::logging::{InputsLogger, Logger, Output};
use wpilog::DataLogReader;
use wpimath::{Pose2d, Rotation2d, Translation2d};

#[test]
fn values_reach_the_log_file_with_advantage_kit_keys() {
    let dir = std::env::temp_dir().join(format!("robot-log-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    Logger::start(dir.to_str().unwrap());
    assert!(Logger::get_log().is_some());
    {
        let mut out = Output::<f64>::new("Test/Value");
        let mut pose = Output::<Pose2d>::new("Test/Pose");
        let mut input = 0.0;
        let mut inputs = InputsLogger::<f64>::new("TestInputs");
        inputs.add_double("field", |v: &f64| *v);
        for i in 0..5 {
            out.set(i as f64 * 1.5);
            pose.set(Pose2d::new(
                Translation2d::new(1.0 * i as f64, 2.0),
                Rotation2d::default(),
            ));
            input = i as f64;
            inputs.publish(&input);
        }
        let _ = input;
        out.set(6.0);
        out.set(6.0); // unchanged values are not written again
    }
    Logger::get_log().unwrap().flush();

    let mut names = std::collections::BTreeSet::new();
    let mut ids = std::collections::HashMap::new();
    let mut value_records = 0;
    for f in std::fs::read_dir(&dir).unwrap() {
        let reader = DataLogReader::from_file(f.unwrap().path()).unwrap();
        assert!(reader.is_valid());
        for rec in reader.records() {
            if let Some(start) = rec.get_start_data() {
                names.insert(start.name.to_string());
                ids.insert(start.entry, start.name.to_string());
            } else if !rec.is_control()
                && ids.get(&rec.get_entry()).map(String::as_str) == Some("/RealOutputs/Test/Value")
            {
                value_records += 1;
            }
        }
    }
    assert!(names.contains("/RealOutputs/Test/Value"));
    assert!(names.contains("/RealOutputs/Test/Pose"));
    assert!(names.contains("/TestInputs/field"));
    assert_eq!(value_records, 5); // 0, 1.5, 3, 4.5, 6.0; the two repeated 6.0s are not written
    Logger::detach_network_tables_loggers();
    frc::data_log_manager::stop();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn outputs_publish_to_advantage_kit_topics() {
    frc::nt::reset_instance(frc::nt::get_default_instance());
    let mut out = Output::<f64>::new("Thing/Speed");
    out.set(2.0);
    assert_eq!(out.key(), "RealOutputs/Thing/Speed");
    assert_eq!(out.get(), Some(&2.0));
    let inst = frc::nt::NetworkTableInstance::get_default();
    assert_eq!(
        inst.get_entry("/AdvantageKit/RealOutputs/Thing/Speed")
            .get_double(0.0),
        2.0
    );
    Logger::set_nt_active(false);
    out.set(3.0);
    assert_eq!(
        inst.get_entry("/AdvantageKit/RealOutputs/Thing/Speed")
            .get_double(0.0),
        2.0
    );
}

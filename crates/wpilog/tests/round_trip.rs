//! Writes every value type to an in-memory log and reads it back.

use wpilog::*;
use wpimath::kinematics::SwerveModuleState;
use wpimath::{Pose2d, Pose3d, Rotation2d, Rotation3d, Translation2d, Translation3d};

fn fixed_clock(log: &DataLog, t: i64) {
    log.set_time_source(std::sync::Arc::new(move || t));
}

#[test]
fn every_scalar_and_array_type_round_trips() {
    let log = DataLog::new_memory("extra");
    fixed_clock(&log, 1000);
    let b = BooleanLogEntry::new(&log, "b");
    let i = IntegerLogEntry::new(&log, "i");
    let f = FloatLogEntry::new(&log, "f");
    let d = DoubleLogEntry::new(&log, "d");
    let s = StringLogEntry::new(&log, "s");
    let r = RawLogEntry::new(&log, "r");
    let ba = BooleanArrayLogEntry::new(&log, "ba");
    let ia = IntegerArrayLogEntry::new(&log, "ia");
    let fa = FloatArrayLogEntry::new(&log, "fa");
    let da = DoubleArrayLogEntry::new(&log, "da");
    let sa = StringArrayLogEntry::new(&log, "sa");
    b.append(true, 10);
    i.append(-42, 11);
    f.append(1.5, 12);
    d.append(std::f64::consts::PI, 13);
    s.append("héllo", 14);
    r.append(&[1, 2, 3], 15);
    ba.append(&[true, false, true], 16);
    ia.append(&[1, -2, i64::MAX], 17);
    fa.append(&[0.25, -8.0], 18);
    da.append(&[1e-9, 2.0], 19);
    sa.append(&["a", "", "ccc"], 20);
    // A record with timestamp 0 takes the log's clock.
    d.append(2.0, 0);

    let parsed = ParsedLog::from_bytes(log.contents()).expect("valid header");
    assert_eq!(parsed.extra_header, "extra");
    assert_eq!(parsed.booleans("b"), vec![(10, true)]);
    assert_eq!(parsed.integers("i"), vec![(11, -42)]);
    assert_eq!(parsed.floats("f"), vec![(12, 1.5)]);
    assert_eq!(
        parsed.doubles("d"),
        vec![(13, std::f64::consts::PI), (1000, 2.0)]
    );
    assert_eq!(parsed.strings("s"), vec![(14, "héllo".to_string())]);
    assert_eq!(parsed.values("r"), vec![(15, LogValue::Raw(vec![1, 2, 3]))]);
    assert_eq!(
        parsed.boolean_arrays("ba"),
        vec![(16, vec![true, false, true])]
    );
    assert_eq!(
        parsed.integer_arrays("ia"),
        vec![(17, vec![1, -2, i64::MAX])]
    );
    assert_eq!(
        parsed.values("fa"),
        vec![(18, LogValue::FloatArray(vec![0.25, -8.0]))]
    );
    assert_eq!(parsed.double_arrays("da"), vec![(19, vec![1e-9, 2.0])]);
    assert_eq!(
        parsed.values("sa"),
        vec![(
            20,
            LogValue::StringArray(vec!["a".into(), "".into(), "ccc".into()])
        )]
    );
    assert_eq!(parsed.entry("ia").unwrap().type_name, "int64[]");
    assert_eq!(parsed.entry("sa").unwrap().type_name, "string[]");
}

#[test]
fn update_appends_only_when_the_value_changes() {
    let log = DataLog::new_memory("");
    let mut d = DoubleLogEntry::new(&log, "d");
    let mut da = DoubleArrayLogEntry::new(&log, "da");
    let mut s = StringLogEntry::new(&log, "s");
    for (t, v) in [(1, 1.0), (2, 1.0), (3, 2.0), (4, 2.0), (5, 1.0)] {
        d.update(v, t);
        da.update(&[v, v], t);
        s.update(&v.to_string(), t);
    }
    let parsed = ParsedLog::from_bytes(log.contents()).unwrap();
    assert_eq!(parsed.doubles("d"), vec![(1, 1.0), (3, 2.0), (5, 1.0)]);
    assert_eq!(parsed.double_arrays("da").len(), 3);
    assert_eq!(parsed.strings("s").len(), 3);
    assert_eq!(d.get_last_value(), Some(1.0));
}

#[test]
fn structs_log_their_schemas_once() {
    let log = DataLog::new_memory("");
    let mut pose = StructLogEntry::<Pose2d>::new(&log, "/Pose");
    let mut states = StructArrayLogEntry::<SwerveModuleState>::new(&log, "/States");
    let mut pose3 = StructLogEntry::<Pose3d>::new(&log, "/Pose3");
    let p = Pose2d::new(Translation2d::new(1.0, 2.0), Rotation2d::from_degrees(90.0));
    pose.append(&p, 5);
    pose.update(&p, 6); // unchanged: update after append still logs once more at most
    let s = [
        SwerveModuleState {
            speed: 1.0,
            angle: Rotation2d::from_radians(0.5),
        },
        SwerveModuleState {
            speed: -2.0,
            angle: Rotation2d::from_radians(-1.0),
        },
    ];
    states.append(&s, 7);
    let p3 = Pose3d::new(
        Translation3d::new(1.0, 2.0, 3.0),
        Rotation3d::new(0.1, 0.2, 0.3),
    );
    pose3.append(&p3, 8);

    let parsed = ParsedLog::from_bytes(log.contents()).unwrap();
    assert_eq!(parsed.entry("/Pose").unwrap().type_name, "struct:Pose2d");
    assert_eq!(
        parsed.entry("/States").unwrap().type_name,
        "struct:SwerveModuleState[]"
    );
    let back = parsed.structs::<Pose2d>("/Pose");
    assert_eq!(back[0].0, 5);
    assert!((back[0].1.translation.x - 1.0).abs() < 1e-12);
    assert!((back[0].1.rotation.degrees() - 90.0).abs() < 1e-9);
    let back = parsed.struct_arrays::<SwerveModuleState>("/States");
    assert_eq!(back[0].1.len(), 2);
    assert_eq!(back[0].1[1].speed, -2.0);
    let back3 = parsed.structs::<Pose3d>("/Pose3");
    assert!((back3[0].1.translation.z - 3.0).abs() < 1e-12);

    let schemas = parsed.schemas();
    assert_eq!(
        schemas["struct:Pose2d"],
        "Translation2d translation;Rotation2d rotation"
    );
    assert_eq!(schemas["struct:Translation2d"], "double x;double y");
    assert!(schemas.contains_key("struct:Rotation2d"));
    assert!(schemas.contains_key("struct:SwerveModuleState"));
    assert!(schemas.contains_key("struct:Quaternion"));
    for name in ["/.schema/struct:Pose2d", "/.schema/struct:Rotation2d"] {
        let e = parsed.entry(name).unwrap();
        assert_eq!(e.type_name, "structschema");
        assert_eq!(e.records.len(), 1, "{name} logged once");
    }
}

#[test]
fn finish_and_metadata_are_control_records() {
    let log = DataLog::new_memory("");
    let id = log.start("x", "double", "{\"a\":1}", 1);
    log.append_double(id, 1.0, 2);
    log.set_metadata(id, "{\"a\":2}", 3);
    log.finish(id, 4);
    let reader = DataLogReader::new(log.contents());
    assert!(reader.is_valid());
    assert_eq!(reader.get_version(), VERSION);
    let records: Vec<_> = reader.records().collect();
    let start = records[0].get_start_data().unwrap();
    assert_eq!(
        (start.name, start.type_name, start.metadata),
        ("x", "double", "{\"a\":1}")
    );
    assert_eq!(records[1].get_double(), Some(1.0));
    assert_eq!(
        records[2].get_set_metadata_data().unwrap().metadata,
        "{\"a\":2}"
    );
    assert_eq!(records[3].get_finish_entry(), Some(id));
    let parsed = ParsedLog::from_bytes(log.contents()).unwrap();
    assert_eq!(parsed.entry("x").unwrap().metadata, "{\"a\":2}");
}

#[test]
fn file_logs_round_trip() {
    let dir = std::env::temp_dir().join(format!("wpilog-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let log = DataLog::new_file(&dir, "test.wpilog", 0.25, "").unwrap();
    let d = DoubleLogEntry::new(&log, "/RealOutputs/Test/Value");
    d.append(4.5, 100);
    log.flush();
    let parsed = ParsedLog::from_file(dir.join("test.wpilog")).unwrap();
    assert_eq!(parsed.last_double("/RealOutputs/Test/Value"), Some(4.5));
    log.stop();
    let _ = std::fs::remove_dir_all(&dir);
}

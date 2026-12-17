//! Reads a log written by the C++ robot (WPILib's own DataLog writer). Set `CPP_WPILOG` to the
//! file to read; the test is skipped when the file is not present.

use wpilog::*;
use wpimath::kinematics::SwerveModuleState;
use wpimath::{Pose2d, Pose3d};

const DEFAULT: &str = "/private/tmp/claude-501/-Users-ryanabraham-Downloads-FRC-Pivotvator-2026/\
2201672d-6331-4fc4-b73d-aaa576e63745/scratchpad/cpp-logs/FRC_20261217_200610.wpilog";

#[test]
fn reads_the_cpp_robot_log() {
    let path = std::env::var("CPP_WPILOG").unwrap_or_else(|_| DEFAULT.to_string());
    if !std::path::Path::new(&path).exists() {
        eprintln!("skipped: {path} not found (set CPP_WPILOG)");
        return;
    }
    let log = ParsedLog::from_file(&path).expect("read");
    let ds = log.entry("DS:enabled").expect("DS:enabled");
    assert_eq!(ds.type_name, "boolean");
    assert!(!log.booleans("DS:enabled").is_empty());
    assert_eq!(log.entry("DS:joystick0/axes").unwrap().type_name, "float[]");
    assert!(!log.values("DS:joystick0/axes").is_empty());
    assert!(!log
        .doubles("/RealOutputs/SystemStats/BatteryVoltage")
        .is_empty());
    assert_eq!(
        log.entry("NTConnection").unwrap().metadata,
        "{\"schema\":\"NTConnectionInfo\",\"source\":\"NT\"}"
    );

    let poses = log.structs::<Pose2d>("/RealOutputs/DriveState/Pose");
    assert!(poses.len() > 1000);
    for (_, p) in &poses {
        assert!(p.translation.x.is_finite() && p.translation.y.is_finite());
    }
    let states = log.struct_arrays::<SwerveModuleState>("/RealOutputs/DriveState/ModuleStates");
    assert!(states.iter().all(|(_, s)| s.len() == 4));
    assert!(!log
        .structs::<Pose3d>("/RealOutputs/Sim/RobotPose")
        .is_empty());

    // The C++ writer's schemas are the ones this crate writes.
    let schemas = log.schemas();
    for (type_string, schema) in [
        ("struct:Pose2d", <Pose2d as WpiStruct>::SCHEMA),
        ("struct:Pose3d", <Pose3d as WpiStruct>::SCHEMA),
        (
            "struct:SwerveModuleState",
            <SwerveModuleState as WpiStruct>::SCHEMA,
        ),
    ] {
        assert_eq!(schemas[type_string], schema, "{type_string}");
    }
    // The log holds several sim runs (the clock restarts for each); within a run time only
    // goes forward, and every run starts at the first 20 ms loop.
    let t: Vec<i64> = poses.iter().map(|p| p.0).collect();
    assert_eq!(t[0], 20_000);
    assert!(t.windows(2).all(|w| w[0] <= w[1] || w[1] == 20_000));
}

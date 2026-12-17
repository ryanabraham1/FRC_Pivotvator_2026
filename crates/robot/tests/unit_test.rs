//! `src/test/cpp/UnitTest.cpp`.
//!
//! `LoggingTest.ValuesReachTheLogFileWithAdvantageKitKeys` tests only the logger,
//! so it is in `crates/frc/tests/logging.rs` with the logger it tests.

use robot::subsystems::vision::vision::Vision;
use robot::subsystems::vision::vision_constants as vision;
use robot::subsystems::vision::vision_io::{PoseObservation, VisionIO, VisionInputs};
use std::cell::RefCell;
use std::rc::Rc;
use wpimath::{Pose2d, Pose3d, Rotation3d, Translation3d};

/// `EXPECT_NEAR(a, b, tol)`.
macro_rules! expect_near {
    ($a:expr, $b:expr, $tol:expr) => {{
        let (a, b, tol): (f64, f64, f64) = ($a, $b, $tol);
        assert!((a - b).abs() <= tol, "{} vs {} (tol {})", a, b, tol);
    }};
}

/// (C++ keeps a raw pointer to the IO it hands Vision; here the test shares its observations.)
struct FakeVisionIO {
    connected: bool,
    observations: Rc<RefCell<Vec<PoseObservation>>>,
}

impl VisionIO for FakeVisionIO {
    fn update_inputs(&mut self, inputs: &mut VisionInputs) {
        inputs.connected = self.connected;
        inputs.pose_observations = self.observations.borrow().clone();
        inputs.tag_ids.clear();
    }
}

fn obs(
    x: f64,
    y: f64,
    z: f64,
    ambiguity: f64,
    tags: i32,
    dist: f64,
    ids: &[i16],
) -> PoseObservation {
    PoseObservation {
        timestamp: 1.0,
        pose: Pose3d::new(Translation3d::new(x, y, z), Rotation3d::default()),
        ambiguity,
        tag_count: tags,
        average_tag_distance: dist,
        tag_ids: ids.to_vec(),
    }
}

mod vision_test {
    #[test]
    fn simulated_camera_sees_tags_in_its_field_of_view() {
        use robot::sim::vision_io_sim::VisionIOSim;
        use wpimath::Rotation2d;
        let pose = Pose2d::from_xyr(3.0, 4.03, Rotation2d::default());
        let mut sim = VisionIOSim::new(
            *vision::ROBOT_TO_FRONT_LEFT_CAM,
            Box::new(move || pose),
            0.0,
        );
        let tags = sim.visible_tags(&pose);
        assert!(!tags.is_empty());
        for id in sim.visible_tags(&Pose2d::from_xyr(
            3.0,
            4.03,
            Rotation2d::from_degrees(180.0),
        )) {
            assert!(!tags.contains(&id), "{id}");
        }
        let mut inputs = VisionInputs::default();
        sim.update_inputs(&mut inputs);
        assert_eq!(inputs.pose_observations.len(), 1);
        expect_near!(inputs.pose_observations[0].pose.x(), 3.0, 1e-9);
        assert_eq!(inputs.pose_observations[0].tag_count as usize, tags.len());
    }

    use super::*;

    struct Got {
        pose: Pose2d,
        #[allow(dead_code)]
        t: f64,
        sd: [f64; 3],
    }

    #[test]
    fn rejects_bad_observations_and_scales_std_devs() {
        let mut got: Vec<Got> = Vec::new();
        let observations = Rc::new(RefCell::new(Vec::new()));
        let io = FakeVisionIO {
            connected: true,
            observations: observations.clone(),
        };
        let mut v = Vision::new(vec![Box::new(io)]);
        *observations.borrow_mut() = vec![
            obs(2.0, 3.0, 0.0, 0.1, 2, 2.0, &[18, 21]), // good, reef tags: factor 4/2 = 2
            obs(2.0, 3.0, 0.0, 0.5, 1, 1.0, &[18]),     // single tag, ambiguous -> rejected
            obs(2.0, 3.0, 1.0, 0.0, 2, 1.0, &[18, 21]), // z error -> rejected
            obs(-1.0, 3.0, 0.0, 0.0, 2, 1.0, &[18, 21]), // off the field -> rejected
            obs(2.0, 30.0, 0.0, 0.0, 2, 1.0, &[18, 21]), // off the field -> rejected
            obs(2.0, 3.0, 0.0, 0.0, 0, 1.0, &[]),       // no tags -> rejected
            obs(5.0, 4.0, 0.0, 0.2, 1, 3.0, &[12]),     // station tag (not reef): x1.3
        ];
        v.periodic(&mut |p: &Pose2d, t: f64, sd: &[f64; 3]| {
            got.push(Got {
                pose: *p,
                t,
                sd: *sd,
            });
        });
        assert_eq!(got.len(), 2);
        assert_eq!(v.accepted_count(), 2);
        assert_eq!(v.rejected_count(), 5);
        expect_near!(got[0].sd[0], vision::LINEAR_STD_DEV_BASELINE * 2.0, 1e-12);
        expect_near!(got[0].sd[2], vision::ANGULAR_STD_DEV_BASELINE * 2.0, 1e-12);
        expect_near!(
            got[1].sd[0],
            vision::LINEAR_STD_DEV_BASELINE * 9.0 * 1.3,
            1e-12
        );
        expect_near!(got[1].pose.x(), 5.0, 1e-12);
    }
}

mod phoenix_test {
    use phoenix6::configs::TalonFXConfiguration;
    use phoenix6::hardware::{CANrange, TalonFX};
    use robot::subsystems::arm::{elevator_constants, pivot_constants, wrist_constants};
    use robot::subsystems::endeffector::end_effector_constants as end_effector;
    use robot::utils::phoenix_util;

    #[test]
    fn every_mechanism_config_applies() {
        phoenix_util::clear_registered_signals();
        let motor = TalonFX::new_default_bus(61);
        for config in [
            pivot_constants::motor_configs(),
            elevator_constants::motor_configs(),
            wrist_constants::motor_configs(),
            end_effector::coral_motor_configs(),
            end_effector::coral_leader_configs(),
            end_effector::algae_motor_configs(),
        ] {
            assert!(phoenix_util::apply(&motor, &config, "test motor"));
        }
        let range = CANrange::new_default_bus(62);
        assert!(phoenix_util::apply(
            &range,
            &end_effector::coral_range_configs(),
            "test CANrange"
        ));
        assert_eq!(phoenix_util::config_failure_count(), 0);
        // What the device holds is what was applied (to float precision: the Talon stores floats).
        let mut read = TalonFXConfiguration::new();
        assert!(motor.get_configurator().refresh(&mut read).is_ok());
        expect_near!(
            read.feedback.sensor_to_mechanism_ratio,
            end_effector::ALGAE_GEAR_RATIO,
            1e-5
        );
        phoenix_util::clear_registered_signals();
    }

    #[test]
    fn signals_are_refreshed_together() {
        phoenix_util::clear_registered_signals();
        let motor = TalonFX::new_default_bus(62);
        phoenix_util::register_signals(
            100.0,
            &[&motor.get_velocity(false), &motor.get_position(false)],
        );
        phoenix_util::watch_temperature(&motor.get_device_temp(false), "test motor");
        assert_eq!(phoenix_util::registered_signal_count(), 3);
        phoenix_util::refresh_all(); // must not panic or block
        phoenix_util::clear_registered_signals();
    }
}

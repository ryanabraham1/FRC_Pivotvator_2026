//! `src/test/cpp/UnitTest.cpp`: the parts of it that need no simulated device.
//!
//! `VisionTest.SimulatedCameraSeesTagsInItsFieldOfView` (VisionIOSim, PhotonVision's simulation),
//! the `PhoenixTest`s and `LoggingTest.ValuesReachTheLogFileWithAdvantageKitKeys` belong to the
//! crates that port those devices and the logger.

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

//! `subsystems/vision/VisionIOSim.h` + `.cpp`: simulated AprilTag camera. Each loop it finds the
//! tags of the field layout that the camera would see from the robot's pose (in front of the lens,
//! inside the field of view and range, facing the camera) and reports a pose observation the way
//! the PhotonVision IO does: a multi-tag estimate when two or more are visible, a single-tag
//! estimate otherwise.
//!
//! It replaces PhotonLib's VisionSystemSim, which is much heavier (and whose desktop libraries are
//! not available to the desktop build). Optional Gaussian noise; zero by default so simulation
//! runs are deterministic.
//!
//! Noise: `std::mt19937{3256}` and `std::normal_distribution<double>` as libc++ (the macOS
//! toolchain) implements them: Marsaglia's polar method on `uniform_real_distribution(-1, 1)`
//! (two 32-bit draws per uniform), returning the first variate and caching the second. libstdc++
//! returns the two in the other order, so a Linux C++ build draws different noise.

use frc::timer::get_fpga_timestamp;
use wpimath::{Pose2d, Pose3d, Transform3d, Translation3d};

use crate::subsystems::vision::vision_constants::{self as vision, april_tag_layout};
use crate::subsystems::vision::vision_io::{PoseObservation, VisionIO, VisionInputs};

/// `std::mt19937`.
#[derive(Clone)]
pub struct Mt19937 {
    mt: [u32; 624],
    index: usize,
}

impl Mt19937 {
    pub fn new(seed: u32) -> Self {
        let mut mt = [0u32; 624];
        mt[0] = seed;
        for i in 1..624 {
            mt[i] = 1812433253u32
                .wrapping_mul(mt[i - 1] ^ (mt[i - 1] >> 30))
                .wrapping_add(i as u32);
        }
        Self { mt, index: 624 }
    }

    fn twist(&mut self) {
        for i in 0..624 {
            let y = (self.mt[i] & 0x8000_0000) | (self.mt[(i + 1) % 624] & 0x7fff_ffff);
            let mut v = self.mt[(i + 397) % 624] ^ (y >> 1);
            if y & 1 != 0 {
                v ^= 0x9908_b0df;
            }
            self.mt[i] = v;
        }
        self.index = 0;
    }

    /// `operator()`.
    pub fn next_u32(&mut self) -> u32 {
        if self.index >= 624 {
            self.twist();
        }
        let mut y = self.mt[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^= y >> 18;
        y
    }

    /// libc++ `std::generate_canonical<double, 53>`: two draws, `(g1 + g2 * 2^32) / 2^64`.
    fn canonical(&mut self) -> f64 {
        let r = u32::MAX as f64 + 1.0;
        let mut base = r;
        let mut s = self.next_u32() as f64;
        s += self.next_u32() as f64 * base;
        base *= r;
        s / base
    }
}

/// libc++ `std::normal_distribution<double>` (one per call site, as the C++ makes one per
/// `UpdateInputs`).
struct NormalDistribution {
    mean: f64,
    stddev: f64,
    saved: Option<f64>,
}

impl NormalDistribution {
    fn new(mean: f64, stddev: f64) -> Self {
        Self {
            mean,
            stddev,
            saved: None,
        }
    }

    fn sample(&mut self, g: &mut Mt19937) -> f64 {
        let up = if let Some(v) = self.saved.take() {
            v
        } else {
            // uniform_real_distribution(-1, 1): (b - a) * canonical + a.
            let (mut u, mut v, mut s);
            loop {
                u = (1.0 - -1.0) * g.canonical() + -1.0;
                v = (1.0 - -1.0) * g.canonical() + -1.0;
                s = u * u + v * v;
                if !(s > 1.0 || s == 0.0) {
                    break;
                }
            }
            let fp = (-2.0 * s.ln() / s).sqrt();
            self.saved = Some(v * fp);
            u * fp
        };
        up * self.stddev + self.mean
    }
}

struct Tag {
    id: i32,
    pose: Pose3d,
}

pub struct VisionIOSim {
    robot_to_camera: Transform3d,
    pose_supplier: Box<dyn Fn() -> Pose2d>,
    noise: f64,
    /// Per camera, so a test's noise does not depend on what ran before it.
    rng: Mt19937,
    tags: Vec<Tag>,
    visible: Vec<i32>,
}

impl VisionIOSim {
    /// (C++ default: `linear_noise_std_dev = 0.0`.)
    pub fn new(
        robot_to_camera: Transform3d,
        pose_supplier: Box<dyn Fn() -> Pose2d>,
        linear_noise_std_dev: f64,
    ) -> Self {
        let tags = april_tag_layout()
            .get_tags()
            .into_iter()
            .map(|tag| Tag {
                id: tag.id,
                pose: tag.pose,
            })
            .collect();
        Self {
            robot_to_camera,
            pose_supplier,
            noise: linear_noise_std_dev,
            rng: Mt19937::new(3256),
            tags,
            visible: Vec::new(),
        }
    }

    /// Tags the camera would see from `robot_pose` (for tests).
    pub fn visible_tags(&mut self, robot_pose: &Pose2d) -> Vec<i32> {
        use vision::sim::*;
        self.visible.clear();
        let camera_pose = Pose3d::from_pose2d(robot_pose).transform_by(&self.robot_to_camera);
        let half_h = HORIZONTAL_FOV / 2.0;
        let half_v = VERTICAL_FOV / 2.0;
        let max_view = MAX_VIEW_ANGLE.cos();
        for tag in &self.tags {
            // Tag position in the camera frame (x forward, y left, z up)
            let rel =
                (tag.pose.translation - camera_pose.translation).rotate_by(&-camera_pose.rotation);
            let x = rel.x;
            let y = rel.y;
            let z = rel.z;
            if x <= 0.05 {
                continue;
            }
            let dist = (x * x + y * y + z * z).sqrt();
            if dist > MAX_RANGE || y.atan2(x).abs() > half_h || z.atan2(x).abs() > half_v {
                continue;
            }
            // The tag's face points along its +X axis; it must face the camera.
            let normal = Translation3d::new(1.0, 0.0, 0.0).rotate_by(&tag.pose.rotation);
            let to_camera = camera_pose.translation - tag.pose.translation;
            let cos_view =
                (normal.x * to_camera.x + normal.y * to_camera.y + normal.z * to_camera.z)
                    / to_camera.norm();
            if cos_view < max_view {
                continue;
            }
            self.visible.push(tag.id);
        }
        self.visible.clone()
    }
}

impl VisionIO for VisionIOSim {
    fn update_inputs(&mut self, inputs: &mut VisionInputs) {
        inputs.connected = true;
        inputs.pose_observations.clear();
        inputs.tag_ids.clear();
        let robot_pose = (self.pose_supplier)();
        self.visible_tags(&robot_pose);
        if self.visible.is_empty() {
            return;
        }
        let camera_pose = Pose3d::from_pose2d(&robot_pose).transform_by(&self.robot_to_camera);
        let mut total_distance = 0.0;
        for &id in &self.visible {
            inputs.tag_ids.push(id);
            total_distance += april_tag_layout()
                .get_tag_pose(id)
                .expect("visible tag is in the layout")
                .translation
                .distance(&camera_pose.translation);
        }

        let mut measured = Pose3d::from_pose2d(&robot_pose);
        if self.noise > 0.0 {
            let mut n = NormalDistribution::new(0.0, self.noise);
            let dx = n.sample(&mut self.rng);
            let dy = n.sample(&mut self.rng);
            measured = Pose3d::new(
                Translation3d::new(measured.x() + dx, measured.y() + dy, measured.z()),
                measured.rotation,
            );
        }

        let obs = PoseObservation {
            timestamp: get_fpga_timestamp(),
            pose: measured,
            ambiguity: if self.visible.len() >= 2 {
                0.0
            } else {
                vision::sim::SINGLE_TAG_AMBIGUITY
            },
            tag_count: self.visible.len() as i32,
            average_tag_distance: total_distance / self.visible.len() as f64,
            tag_ids: self.visible.iter().map(|&id| id as i16).collect(),
        };
        inputs.pose_observations.push(obs);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mt19937_matches_the_standard() {
        // [rand.predef]: the 10000th draw of a default-constructed mt19937 is 4123659995.
        let mut g = Mt19937::new(5489);
        let mut last = 0;
        for _ in 0..10000 {
            last = g.next_u32();
        }
        assert_eq!(last, 4123659995);
    }
}

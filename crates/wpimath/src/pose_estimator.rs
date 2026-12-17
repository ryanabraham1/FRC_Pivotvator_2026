//! frc::SwerveDriveOdometry and frc::SwerveDrivePoseEstimator (WPILib 2026's algorithm: a 1.5 s
//! odometry buffer, vision updates kept as (vision pose, odometry pose) pairs and applied as a
//! correction to later odometry).

use crate::geometry::{Pose2d, Rotation2d, Transform2d};
use crate::kinematics::{SwerveDriveKinematics, SwerveModulePosition};
use std::collections::BTreeMap;

#[derive(Clone, Debug)]
pub struct SwerveDriveOdometry {
    pose: Pose2d,
    gyro_offset: Rotation2d,
    previous_angle: Rotation2d,
    previous_positions: Vec<SwerveModulePosition>,
}

impl SwerveDriveOdometry {
    pub fn new(gyro: Rotation2d, positions: &[SwerveModulePosition], initial: Pose2d) -> Self {
        Self {
            pose: initial,
            gyro_offset: initial.rotation - gyro,
            previous_angle: initial.rotation,
            previous_positions: positions.to_vec(),
        }
    }
    pub fn reset_position(
        &mut self,
        gyro: Rotation2d,
        positions: &[SwerveModulePosition],
        pose: Pose2d,
    ) {
        self.pose = pose;
        self.previous_angle = pose.rotation;
        self.gyro_offset = self.pose.rotation - gyro;
        self.previous_positions = positions.to_vec();
    }
    pub fn pose(&self) -> Pose2d {
        self.pose
    }
    pub fn update(
        &mut self,
        kinematics: &SwerveDriveKinematics,
        gyro: Rotation2d,
        positions: &[SwerveModulePosition],
    ) -> Pose2d {
        let angle = gyro + self.gyro_offset;
        let mut twist = kinematics.to_twist2d(&self.previous_positions, positions);
        twist.dtheta = (angle - self.previous_angle).radians();
        let new_pose = self.pose.exp(&twist);
        self.previous_positions = positions.to_vec();
        self.previous_angle = angle;
        self.pose = Pose2d::new(new_pose.translation, angle);
        self.pose
    }
}

/// frc::TimeInterpolatableBuffer<Pose2d> (pose-exponential interpolation).
#[derive(Clone, Debug)]
struct PoseBuffer {
    history: f64,
    samples: Vec<(f64, Pose2d)>,
}

impl PoseBuffer {
    fn add(&mut self, time: f64, pose: Pose2d) {
        if self.samples.is_empty() || time > self.samples.last().unwrap().0 {
            self.samples.push((time, pose));
        } else {
            let first_after = self.samples.partition_point(|s| s.0 <= time);
            if first_after == 0 {
                self.samples.insert(0, (time, pose));
            } else if self.samples[first_after - 1].0 == time {
                self.samples[first_after - 1].1 = pose;
            } else {
                self.samples.insert(first_after, (time, pose));
            }
        }
        while time - self.samples[0].0 > self.history {
            self.samples.remove(0);
        }
    }
    fn clear(&mut self) {
        self.samples.clear();
    }
    fn sample(&self, time: f64) -> Option<Pose2d> {
        let s = &self.samples;
        if s.is_empty() {
            return None;
        }
        if time <= s[0].0 {
            return Some(s[0].1);
        }
        if time > s.last().unwrap().0 {
            return Some(s.last().unwrap().1);
        }
        if s.len() == 1 {
            return Some(s[0].1);
        }
        let upper = s.partition_point(|x| x.0 < time);
        if s[upper].0 == time {
            return Some(s[upper].1);
        }
        let lower = upper - 1;
        let t = (time - s[lower].0) / (s[upper].0 - s[lower].0);
        Some(s[lower].1.interpolate(&s[upper].1, t))
    }
}

#[derive(Clone, Copy, Debug)]
struct VisionUpdate {
    vision_pose: Pose2d,
    odometry_pose: Pose2d,
}

impl VisionUpdate {
    fn compensate(&self, pose: &Pose2d) -> Pose2d {
        let delta: Transform2d = *pose - self.odometry_pose;
        self.vision_pose + delta
    }
}

/// Totally ordered f64 key for the vision update map.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Time(f64);
impl Eq for Time {}
impl PartialOrd for Time {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Time {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&o.0)
    }
}

#[derive(Clone, Debug)]
pub struct SwerveDrivePoseEstimator {
    kinematics: SwerveDriveKinematics,
    odometry: SwerveDriveOdometry,
    q: [f64; 3],
    vision_k: [f64; 3],
    buffer: PoseBuffer,
    vision_updates: BTreeMap<Time, VisionUpdate>,
    estimate: Pose2d,
}

const BUFFER_DURATION: f64 = 1.5;

impl SwerveDrivePoseEstimator {
    pub fn new(
        kinematics: SwerveDriveKinematics,
        gyro: Rotation2d,
        positions: &[SwerveModulePosition],
        initial: Pose2d,
        state_std_devs: [f64; 3],
        vision_std_devs: [f64; 3],
    ) -> Self {
        let odometry = SwerveDriveOdometry::new(gyro, positions, initial);
        let mut e = Self {
            kinematics,
            estimate: odometry.pose(),
            odometry,
            q: state_std_devs.map(|s| s * s),
            vision_k: [0.0; 3],
            buffer: PoseBuffer {
                history: BUFFER_DURATION,
                samples: Vec::new(),
            },
            vision_updates: BTreeMap::new(),
        };
        e.set_vision_measurement_std_devs(vision_std_devs);
        e
    }

    pub fn kinematics(&self) -> &SwerveDriveKinematics {
        &self.kinematics
    }

    pub fn set_vision_measurement_std_devs(&mut self, std_devs: [f64; 3]) {
        for ((k, &q), &sd) in self.vision_k.iter_mut().zip(&self.q).zip(&std_devs) {
            let r = sd * sd;
            *k = if q == 0.0 {
                0.0
            } else {
                q / (q + (q * r).sqrt())
            };
        }
    }

    pub fn reset_position(
        &mut self,
        gyro: Rotation2d,
        positions: &[SwerveModulePosition],
        pose: Pose2d,
    ) {
        self.odometry.reset_position(gyro, positions, pose);
        self.buffer.clear();
        self.vision_updates.clear();
        self.estimate = self.odometry.pose();
    }

    pub fn estimated_position(&self) -> Pose2d {
        self.estimate
    }

    fn sample_at(&self, timestamp: f64) -> Option<Pose2d> {
        let s = &self.buffer.samples;
        if s.is_empty() {
            return None;
        }
        let t = timestamp.clamp(s[0].0, s.last().unwrap().0);
        let first = self.vision_updates.keys().next();
        if first.is_none() || t < first.unwrap().0 {
            return self.buffer.sample(t);
        }
        let (_, update) = self.vision_updates.range(..=Time(t)).next_back()?;
        self.buffer.sample(t).map(|odom| update.compensate(&odom))
    }

    fn clean_up_vision_updates(&mut self) {
        let Some(&(oldest, _)) = self.buffer.samples.first() else {
            return;
        };
        let Some(first) = self.vision_updates.keys().next() else {
            return;
        };
        if oldest < first.0 {
            return;
        }
        let newest_needed = *self
            .vision_updates
            .range(..=Time(oldest))
            .next_back()
            .unwrap()
            .0;
        self.vision_updates = self.vision_updates.split_off(&newest_needed);
    }

    pub fn add_vision_measurement(&mut self, vision_pose: Pose2d, timestamp: f64) {
        let Some(&(oldest, _)) = self.buffer.samples.first() else {
            return;
        };
        if oldest - BUFFER_DURATION > timestamp {
            return;
        }
        self.clean_up_vision_updates();
        let Some(odometry_sample) = self.buffer.sample(timestamp) else {
            return;
        };
        let Some(vision_sample) = self.sample_at(timestamp) else {
            return;
        };
        let transform = vision_pose - vision_sample;
        let k = [
            self.vision_k[0] * transform.x(),
            self.vision_k[1] * transform.y(),
            self.vision_k[2] * transform.rotation().radians(),
        ];
        let scaled = Transform2d::from_xyr(k[0], k[1], Rotation2d::from_radians(k[2]));
        let update = VisionUpdate {
            vision_pose: vision_sample + scaled,
            odometry_pose: odometry_sample,
        };
        self.vision_updates.insert(Time(timestamp), update);
        // Remove later vision measurements.
        let later: Vec<Time> = self
            .vision_updates
            .range((
                std::ops::Bound::Excluded(Time(timestamp)),
                std::ops::Bound::Unbounded,
            ))
            .map(|(k, _)| *k)
            .collect();
        for k in later {
            self.vision_updates.remove(&k);
        }
        self.estimate = update.compensate(&self.odometry.pose());
    }

    pub fn add_vision_measurement_with_std_devs(
        &mut self,
        vision_pose: Pose2d,
        timestamp: f64,
        std_devs: [f64; 3],
    ) {
        self.set_vision_measurement_std_devs(std_devs);
        self.add_vision_measurement(vision_pose, timestamp);
    }

    pub fn update_with_time(
        &mut self,
        time: f64,
        gyro: Rotation2d,
        positions: &[SwerveModulePosition],
    ) -> Pose2d {
        let odometry_estimate = self.odometry.update(&self.kinematics, gyro, positions);
        self.buffer.add(time, odometry_estimate);
        self.estimate = match self.vision_updates.values().next_back() {
            None => odometry_estimate,
            Some(update) => update.compensate(&odometry_estimate),
        };
        self.estimate
    }
}

//! mayhem::sim AprilTag camera: what a PhotonVision-style coprocessor reports, not the truth.
//! Port of `mayhem/sim/camera.hpp` (no WPILib; the robot crate converts WPILib's field layouts).
//!
//! Each frame the camera projects the four corners of every tag in the layout through a pinhole
//! model, keeps the tags a detector would find, adds corner noise, and solves the camera pose from
//! the noisy corners the way the coprocessor does (Gauss-Newton / Levenberg-Marquardt PnP):
//! - Detection: in front of the lens, inside the image (with a margin), shortest projected edge
//!   at least min_side_px, closer than max_distance_m, viewed within max_view_angle_rad of the tag's
//!   normal, no corner hidden behind an Obstacles prism or an extra occluder (another robot), and
//!   motion blur below max_blur_px.
//! - Motion blur: each corner's image velocity (from the robot's linear and angular velocity)
//!   times the exposure. Blur adds blur/sqrt(12) of noise to that tag's corners (a uniform smear),
//!   on top of pixel_noise_px.
//! - Estimation: two or more tags give one multi-tag solution over all their corners. One tag
//!   gives two candidate solutions, as IPPE does: the tag tilted either way about the axis across
//!   the line of sight. The candidate with the lower reprojection error is reported, so a noisy,
//!   nearly frontal single tag can report the mirrored pose, as on a real robot. `ambiguity` is
//!   best/alternate reprojection error (PhotonVision's definition).
//! - Timing: frames are captured at `fps` and published latency_s (+ uniform jitter) later, each
//!   with its capture time, which is the timestamp robot code gives its pose estimator.
//!
//! The estimation error therefore grows with distance and view angle, depends on how many tags and
//! how far apart they are, and shows up while the robot spins or drives fast, from the same
//! geometry that causes it on a real camera. Deterministic for a given seed.
//!
//! Frames (WPILib conventions): field x, y on the carpet, z up. A tag's +x points out of its face.
//! The camera's x is its optical axis, y left, z up; robot_to_camera places it in the robot frame
//! (origin at the frame centre on the floor). Image u grows to the right, v downward.

use std::collections::VecDeque;

use mayhem_sim::cpp;
use mayhem_sim::field::{Obstacles, OrientedBox, Vec2, Vec3};
use mayhem_sim::rng::Rng;
use mayhem_sim::swerve::{vec, SwerveSim};

/// A position and orientation (world/parent frame).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigidPose {
    pub position: Vec3,
    pub orientation: vec::Quat,
}

/// Rigid-transform helpers (C++ namespace `mayhem::sim::rigid`).
pub mod rigid {
    use super::RigidPose;
    use mayhem_sim::field::Vec3;
    use mayhem_sim::swerve::vec::{self, Quat};

    pub fn mul(a: &Quat, b: &Quat) -> Quat {
        Quat {
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        }
    }
    pub fn conj(q: &Quat) -> Quat {
        Quat {
            w: q.w,
            x: -q.x,
            y: -q.y,
            z: -q.z,
        }
    }
    pub fn rotate(q: &Quat, v: Vec3) -> Vec3 {
        vec::mul(&vec::to_matrix(q), v)
    }
    /// a then b, b expressed in a's frame (WPILib Pose3d + Transform3d).
    pub fn compose(a: &RigidPose, b: &RigidPose) -> RigidPose {
        RigidPose {
            position: vec::add(a.position, rotate(&a.orientation, b.position)),
            orientation: mul(&a.orientation, &b.orientation),
        }
    }
    pub fn inverse(p: &RigidPose) -> RigidPose {
        let qi = conj(&p.orientation);
        RigidPose {
            position: vec::scale(rotate(&qi, p.position), -1.0),
            orientation: qi,
        }
    }
    /// World point to p's local frame.
    pub fn to_local(p: &RigidPose, x: Vec3) -> Vec3 {
        vec::mul_t(&vec::to_matrix(&p.orientation), vec::sub(x, p.position))
    }
    pub fn yaw(q: &Quat) -> f64 {
        let r = vec::to_matrix(q);
        r[3].atan2(r[0])
    }
}

/// One tag of a field layout (WPILib: the tag's +x points out of its face).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AprilTag {
    pub id: i32,
    pub pose: RigidPose,
}

/// A convex prism that blocks the camera's view (e.g. another robot's bumper box).
#[derive(Clone, Debug, PartialEq)]
pub struct Occluder {
    /// convex, any winding
    pub polygon: Vec<Vec2>,
    pub z_min: f64,
    pub z_max: f64,
}

impl Default for Occluder {
    fn default() -> Self {
        Self {
            polygon: Vec::new(),
            z_min: 0.0,
            z_max: 1.0,
        }
    }
}

/// Defaults describe a typical global-shutter coprocessor camera (1280x800, 70 degree horizontal
/// field of view, 30 fps). Noise, latency, exposure and the detection limits are starting
/// estimates: measure yours (see docs/SIMULATION.md, "AprilTag camera").
#[derive(Clone, Debug, PartialEq)]
pub struct CameraParams {
    pub name: String,
    /// camera frame: x optical axis, y left, z up
    pub robot_to_camera: RigidPose,
    pub width_px: i32,
    pub height_px: i32,
    /// 70 deg; sets fx = fy unless fx > 0
    pub horizontal_fov_rad: f64,
    /// calibrated intrinsics override the FOV (cx/cy < 0: image centre)
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub fps: f64,
    /// capture to result available on the roboRIO
    pub latency_s: f64,
    /// extra uniform 0..jitter per frame
    pub latency_jitter_s: f64,
    pub exposure_s: f64,
    /// corner noise, 1 sigma per axis
    pub pixel_noise_px: f64,
    /// a tag blurred more than this is not detected
    pub max_blur_px: f64,
    /// shortest projected tag edge a detector finds
    pub min_side_px: f64,
    /// corners this close to the image edge are not detected
    pub edge_margin_px: f64,
    pub max_distance_m: f64,
    /// 75 deg between the tag's normal and the direction to the camera
    pub max_view_angle_rad: f64,
    pub frame_drop_probability: f64,
    /// 6.5 in black square (FRC 2024-2026 tags, 36h11)
    pub tag_size_m: f64,
    pub seed: u64,
}

impl Default for CameraParams {
    fn default() -> Self {
        Self {
            name: "camera".to_string(),
            robot_to_camera: RigidPose::default(),
            width_px: 1280,
            height_px: 800,
            horizontal_fov_rad: 1.2217,
            fx: 0.0,
            fy: 0.0,
            cx: -1.0,
            cy: -1.0,
            fps: 30.0,
            latency_s: 0.030,
            latency_jitter_s: 0.005,
            exposure_s: 0.004,
            pixel_noise_px: 0.25,
            max_blur_px: 8.0,
            min_side_px: 15.0,
            edge_margin_px: 2.0,
            max_distance_m: 7.0,
            max_view_angle_rad: 1.31,
            frame_drop_probability: 0.0,
            tag_size_m: 0.1651,
            seed: 1,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TagSighting {
    pub id: i32,
    /// Noisy image corners in tag-frame order (y, z): (-,-), (+,-), (+,+), (-,+).
    pub corners: [Vec2; 4],
    pub distance_m: f64,
    pub view_angle_rad: f64,
    pub blur_px: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct CameraFrame {
    pub capture_time: f64,
    pub publish_time: f64,
    pub tags: Vec<TagSighting>,
    pub has_estimate: bool,
    pub multi_tag: bool,
    /// field-relative estimate of the robot origin
    pub robot_pose: RigidPose,
    /// one tag: the other PnP solution (equals robot_pose for multi-tag)
    pub alt_robot_pose: RigidPose,
    /// RMS over the corners used
    pub reprojection_error_px: f64,
    /// one tag: best / alternate reprojection error; 0 for multi-tag
    pub ambiguity: f64,
    pub average_tag_distance_m: f64,
    // Simulation diagnostics, never for robot code: estimate vs the true pose at capture.
    pub truth_error_m: f64,
    pub truth_yaw_error_rad: f64,
}

/// `std::remainder(x, y)`: x - n y with n the integer nearest x / y (ties to even).
fn remainder(x: f64, y: f64) -> f64 {
    let n = (x / y).round_ties_even();
    x - n * y
}

#[derive(Clone, Debug)]
pub struct AprilTagCamera {
    p: CameraParams,
    tags: Vec<AprilTag>,
    ignored: Vec<i32>,
    rng: Rng,
    enabled: bool,
    started: bool,
    next_capture: f64,
    last_publish: f64,
    pending: VecDeque<CameraFrame>,
    latest: CameraFrame,
}

impl AprilTagCamera {
    pub fn new(params: CameraParams, layout: Vec<AprilTag>) -> Self {
        let mut p = params;
        let rng = Rng::new(p.seed);
        if p.fx <= 0.0 {
            p.fx = (p.width_px as f64 / 2.0) / (p.horizontal_fov_rad / 2.0).tan();
        }
        if p.fy <= 0.0 {
            p.fy = p.fx;
        }
        if p.cx < 0.0 {
            p.cx = p.width_px as f64 / 2.0;
        }
        if p.cy < 0.0 {
            p.cy = p.height_px as f64 / 2.0;
        }
        Self {
            p,
            tags: layout,
            ignored: Vec::new(),
            rng,
            enabled: true,
            started: false,
            next_capture: 0.0,
            last_publish: -1e300,
            pending: VecDeque::new(),
            latest: CameraFrame::default(),
        }
    }

    pub fn params(&self) -> &CameraParams {
        &self.p
    }
    pub fn layout(&self) -> &[AprilTag] {
        &self.tags
    }
    /// Move the camera on the robot (a turret, a camera on an elevator).
    pub fn set_robot_to_camera(&mut self, robot_to_camera: &RigidPose) {
        self.p.robot_to_camera = *robot_to_camera;
    }
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }
    /// Tags with these ids are ignored (PhotonVision's fiducial ID filter).
    pub fn set_ignored_tags(&mut self, ids: Vec<i32>) {
        self.ignored = ids;
    }

    /// Advance to time `now` (seconds, monotonic) with the robot's true pose and velocity (world
    /// frame, of the robot origin). Captures a frame when one is due and returns the frames whose
    /// results reach the roboRIO by `now`, oldest first. Call it every sim step. (C++ defaults:
    /// no occluders, no extra occluders.)
    pub fn update(
        &mut self,
        now: f64,
        robot: &RigidPose,
        linear_velocity: Vec3,
        angular_velocity: Vec3,
        occluders: Option<&Obstacles>,
        extra: Option<&[Occluder]>,
    ) -> Vec<CameraFrame> {
        let period = if self.p.fps > 0.0 {
            1.0 / self.p.fps
        } else {
            0.0
        };
        if self.enabled && (!self.started || now + 1e-9 >= self.next_capture) {
            self.next_capture = if self.started && now - self.next_capture < period {
                self.next_capture + period
            } else {
                now + period
            };
            self.started = true;
            if !(self.p.frame_drop_probability > 0.0
                && self.rng.uniform() < self.p.frame_drop_probability)
            {
                let mut f = self.capture(
                    now,
                    robot,
                    linear_velocity,
                    angular_velocity,
                    occluders,
                    extra,
                );
                let mut publish = now
                    + self.p.latency_s
                    + if self.p.latency_jitter_s > 0.0 {
                        self.rng.uniform_range(0.0, self.p.latency_jitter_s)
                    } else {
                        0.0
                    };
                publish = cpp::max(publish, self.last_publish);
                self.last_publish = publish;
                f.publish_time = publish;
                self.pending.push_back(f);
            }
        }
        let mut out = Vec::new();
        while let Some(front) = self.pending.front() {
            if front.publish_time > now + 1e-9 {
                break;
            }
            out.push(self.pending.pop_front().unwrap());
        }
        if let Some(last) = out.last() {
            self.latest = last.clone();
        }
        out
    }

    /// Same, reading the true pose and velocity from a SwerveSim (the C++ `Update` overload).
    pub fn update_robot(
        &mut self,
        now: f64,
        robot: &SwerveSim,
        occluders: Option<&Obstacles>,
        extra: Option<&[Occluder]>,
    ) -> Vec<CameraFrame> {
        let p3 = robot.pose3();
        let pose = RigidPose {
            position: [p3.x, p3.y, p3.z],
            orientation: vec::from_euler(p3.roll, p3.pitch, p3.yaw),
        };
        let w = robot.angular_velocity();
        let v = vec::add(
            robot.linear_velocity(),
            vec::cross(w, vec::sub(pose.position, robot.center_of_mass())),
        );
        self.update(now, &pose, v, w, occluders, extra)
    }

    /// The most recently published frame (empty before the first).
    pub fn latest(&self) -> &CameraFrame {
        &self.latest
    }

    /// A robot's bumper box up to its height, to pass as an extra occluder for other cameras.
    pub fn robot_occluder(robot: &SwerveSim) -> Occluder {
        let pose = robot.pose();
        let sp = robot.params();
        let c = OrientedBox {
            cx: pose.x,
            cy: pose.y,
            yaw: pose.yaw,
            half_x: sp.bumper_length_x / 2.0,
            half_y: sp.bumper_length_y / 2.0,
        }
        .corners();
        Occluder {
            polygon: c.to_vec(),
            z_min: 0.0,
            z_max: cpp::max(robot.robot_height(), sp.bumper_top_m),
        }
    }

    /// The camera's field pose for a robot pose.
    pub fn camera_pose(&self, robot: &RigidPose) -> RigidPose {
        rigid::compose(robot, &self.p.robot_to_camera)
    }

    /// Pinhole projection of a field point; None behind the lens. (C++ returns false and leaves
    /// its `uv` out-parameter unchanged.)
    pub fn project(&self, camera: &RigidPose, point: Vec3) -> Option<Vec2> {
        let c = rigid::to_local(camera, point);
        if c[0] < 1e-6 {
            return None;
        }
        Some([
            self.p.cx - self.p.fx * c[1] / c[0],
            self.p.cy - self.p.fy * c[2] / c[0],
        ])
    }

    /// Tag corners in the field, in TagSighting order.
    pub fn corners(&self, tag: &AprilTag) -> [Vec3; 4] {
        let s = self.p.tag_size_m / 2.0;
        let yz: [Vec2; 4] = [[-s, -s], [s, -s], [s, s], [-s, s]];
        let mut out = [[0.0; 3]; 4];
        for i in 0..4 {
            out[i] = vec::add(
                tag.pose.position,
                rigid::rotate(&tag.pose.orientation, [0.0, yz[i][0], yz[i][1]]),
            );
        }
        out
    }

    fn capture(
        &mut self,
        now: f64,
        robot: &RigidPose,
        v: Vec3,
        w: Vec3,
        obstacles: Option<&Obstacles>,
        extra: Option<&[Occluder]>,
    ) -> CameraFrame {
        let mut f = CameraFrame {
            capture_time: now,
            ..CameraFrame::default()
        };
        let cam = self.camera_pose(robot);
        // Camera pose a moment later, for each corner's image velocity.
        const DT: f64 = 1e-3;
        let robot_later = RigidPose {
            position: vec::add(robot.position, vec::scale(v, DT)),
            orientation: vec::integrate(&robot.orientation, w, DT),
        };
        let cam_later = self.camera_pose(&robot_later);

        let mut world: Vec<Vec3> = Vec::new();
        let mut image: Vec<Vec2> = Vec::new();
        let mut dist_sum = 0.0;
        for ti in 0..self.tags.len() {
            let tag = self.tags[ti];
            if self.ignored.contains(&tag.id) {
                continue;
            }
            let to_cam = vec::sub(cam.position, tag.pose.position);
            let dist = vec::norm(to_cam);
            if dist > self.p.max_distance_m || dist < 1e-6 {
                continue;
            }
            let n = rigid::rotate(&tag.pose.orientation, [1.0, 0.0, 0.0]);
            let view = cpp::clamp(vec::dot(n, to_cam) / dist, -1.0, 1.0).acos();
            if view > self.p.max_view_angle_rad {
                continue;
            }
            let corners = self.corners(&tag);
            let mut s = TagSighting {
                id: tag.id,
                distance_m: dist,
                view_angle_rad: view,
                ..TagSighting::default()
            };
            let mut ok = true;
            let mut i = 0;
            while i < 4 && ok {
                let (Some(a), Some(b)) = (
                    self.project(&cam, corners[i]),
                    self.project(&cam_later, corners[i]),
                ) else {
                    ok = false;
                    break;
                };
                if a[0] < self.p.edge_margin_px
                    || a[0] > self.p.width_px as f64 - self.p.edge_margin_px
                    || a[1] < self.p.edge_margin_px
                    || a[1] > self.p.height_px as f64 - self.p.edge_margin_px
                {
                    ok = false;
                }
                s.corners[i] = a;
                s.blur_px = cpp::max(
                    s.blur_px,
                    (b[0] - a[0]).hypot(b[1] - a[1]) / DT * self.p.exposure_s,
                );
                i += 1;
            }
            if !ok || s.blur_px > self.p.max_blur_px {
                continue;
            }
            let mut min_side = 1e300;
            for i in 0..4 {
                let a = s.corners[i];
                let b = s.corners[(i + 1) % 4];
                min_side = cpp::min(min_side, (b[0] - a[0]).hypot(b[1] - a[1]));
            }
            if min_side < self.p.min_side_px {
                continue;
            }
            for c in &corners {
                if !ok {
                    break;
                }
                if Self::blocked(cam.position, *c, obstacles, extra) {
                    ok = false;
                }
            }
            if !ok {
                continue;
            }
            let sigma = self.p.pixel_noise_px.hypot(s.blur_px / 12.0f64.sqrt());
            for c in s.corners.iter_mut() {
                if sigma > 0.0 {
                    c[0] += self.rng.normal(0.0, sigma);
                    c[1] += self.rng.normal(0.0, sigma);
                }
            }
            world.extend_from_slice(&corners);
            image.extend_from_slice(&s.corners);
            dist_sum += dist;
            f.tags.push(s);
        }
        if f.tags.is_empty() {
            return f;
        }
        f.average_tag_distance_m = dist_sum / f.tags.len() as f64;
        f.multi_tag = f.tags.len() >= 2;

        let mut err = 0.0;
        let mut best = self.solve(cam, &world, &image, &mut err);
        let mut best_err = err;
        let mut alt = best;
        // (C++ declares altErr = bestErr here; it is only read inside the single-tag branch.)
        if !f.multi_tag {
            let alt_err;
            let id = f.tags[0].id;
            let tag = *self.tags.iter().find(|t| t.id == id).unwrap();
            let mirrored = Self::mirror(&cam, &tag);
            let mut e2 = 0.0;
            let other = self.solve(mirrored, &world, &image, &mut e2);
            if e2 < best_err {
                alt = best;
                alt_err = best_err;
                best = other;
                best_err = e2;
            } else {
                alt = other;
                alt_err = e2;
            }
            f.ambiguity = if alt_err > 1e-12 {
                best_err / alt_err
            } else {
                1.0
            };
        }
        let cam_to_robot = rigid::inverse(&self.p.robot_to_camera);
        f.has_estimate = true;
        f.robot_pose = rigid::compose(&best, &cam_to_robot);
        f.alt_robot_pose = rigid::compose(&alt, &cam_to_robot);
        f.reprojection_error_px = best_err;
        f.truth_error_m = vec::norm(vec::sub(f.robot_pose.position, robot.position));
        let dyaw = rigid::yaw(&f.robot_pose.orientation) - rigid::yaw(&robot.orientation);
        f.truth_yaw_error_rad = remainder(dyaw, 2.0 * std::f64::consts::PI).abs();
        f
    }

    /// Does the segment from the camera to just short of `target` cross an occluder?
    fn blocked(
        from: Vec3,
        target: Vec3,
        obstacles: Option<&Obstacles>,
        extra: Option<&[Occluder]>,
    ) -> bool {
        let d = vec::sub(target, from);
        let len = vec::norm(d);
        if len < 0.03 {
            return false;
        }
        let t_end = 1.0 - 0.02 / len; // the tag sits on its own structure's face
        let hits = |poly: &[Vec2], z_min: f64, z_max: f64| -> bool {
            let mut t0 = 0.0;
            let mut t1 = t_end;
            // keep t where num + den t >= 0
            let mut clip = |num: f64, den: f64| -> bool {
                if den.abs() < 1e-15 {
                    return num >= 0.0;
                }
                let t = -num / den;
                if den > 0.0 {
                    t0 = cpp::max(t0, t);
                } else {
                    t1 = cpp::min(t1, t);
                }
                t0 <= t1
            };
            if !clip(from[2] - z_min, d[2]) || !clip(z_max - from[2], -d[2]) {
                return false;
            }
            // Convex polygon of either winding: inside is the side of each edge the centroid is on.
            let mut c = [0.0, 0.0];
            for v in poly {
                c[0] += v[0];
                c[1] += v[1];
            }
            c[0] /= poly.len() as f64;
            c[1] /= poly.len() as f64;
            for i in 0..poly.len() {
                let a = poly[i];
                let b = poly[(i + 1) % poly.len()];
                let mut n = [a[1] - b[1], b[0] - a[0]]; // left normal
                if n[0] * (c[0] - a[0]) + n[1] * (c[1] - a[1]) < 0.0 {
                    n = [-n[0], -n[1]];
                }
                if !clip(
                    n[0] * (from[0] - a[0]) + n[1] * (from[1] - a[1]),
                    n[0] * d[0] + n[1] * d[1],
                ) {
                    return false;
                }
            }
            t0 < t1
        };
        if let Some(obstacles) = obstacles {
            let prisms = obstacles.prisms();
            for (i, pr) in prisms.iter().enumerate() {
                if !obstacles.enabled(i) {
                    continue;
                }
                let x0 = cpp::min(from[0], from[0] + d[0]);
                let x1 = cpp::max(from[0], from[0] + d[0]);
                let y0 = cpp::min(from[1], from[1] + d[1]);
                let y1 = cpp::max(from[1], from[1] + d[1]);
                if x1 < pr.min_x || x0 > pr.max_x || y1 < pr.min_y || y0 > pr.max_y {
                    continue;
                }
                if hits(&pr.vertices, pr.z_min, cpp::min(pr.z_max, 1e6)) {
                    return true;
                }
            }
        }
        if let Some(extra) = extra {
            for o in extra {
                if o.polygon.len() >= 3 && hits(&o.polygon, o.z_min, o.z_max) {
                    return true;
                }
            }
        }
        false
    }

    /// Starting pose for the second single-tag solution: the tag tilted the other way.
    fn mirror(cam: &RigidPose, tag: &AprilTag) -> RigidPose {
        let n = rigid::rotate(&tag.pose.orientation, [1.0, 0.0, 0.0]);
        let c = vec::sub(cam.position, tag.pose.position);
        let m = vec::sub(vec::scale(n, 2.0 * vec::dot(c, n)), c);
        let axis = vec::cross(c, m);
        let s = vec::norm(axis);
        if s < 1e-9 * vec::dot(c, c) {
            return *cam; // frontal: both solutions coincide
        }
        let angle = s.atan2(vec::dot(c, m));
        let w = vec::scale(axis, angle / s);
        RigidPose {
            position: vec::add(tag.pose.position, m),
            orientation: vec::integrate(&cam.orientation, w, 1.0),
        }
    }

    fn residuals(&self, cam: &RigidPose, x: &[Vec3], u: &[Vec2], r: &mut Vec<f64>) -> f64 {
        r.resize(2 * x.len(), 0.0);
        let mut sum = 0.0;
        for i in 0..x.len() {
            let uv = self.project(cam, x[i]).unwrap_or([1e6, 1e6]);
            r[2 * i] = uv[0] - u[i][0];
            r[2 * i + 1] = uv[1] - u[i][1];
            sum += r[2 * i] * r[2 * i] + r[2 * i + 1] * r[2 * i + 1];
        }
        sum
    }

    fn perturb(cam: &RigidPose, d: &[f64; 6]) -> RigidPose {
        RigidPose {
            position: vec::add(cam.position, [d[0], d[1], d[2]]),
            orientation: vec::integrate(&cam.orientation, [d[3], d[4], d[5]], 1.0),
        }
    }

    /// Levenberg-Marquardt PnP from a starting camera pose; rms_px is the final RMS reprojection error.
    fn solve(&self, mut cam: RigidPose, x: &[Vec3], u: &[Vec2], rms_px: &mut f64) -> RigidPose {
        let mut r = Vec::new();
        let mut rp = Vec::new();
        let mut cost = self.residuals(&cam, x, u, &mut r);
        let mut lambda = 1e-3;
        let m = r.len();
        let mut jac = vec![[0.0f64; 6]; m];
        for _iter in 0..30 {
            const H: f64 = 1e-7;
            for k in 0..6 {
                let mut d = [0.0; 6];
                d[k] = H;
                self.residuals(&Self::perturb(&cam, &d), x, u, &mut rp);
                for i in 0..m {
                    jac[i][k] = (rp[i] - r[i]) / H;
                }
            }
            let mut a_mat = [[0.0f64; 6]; 6];
            let mut g = [0.0f64; 6];
            for i in 0..m {
                for a in 0..6 {
                    g[a] += jac[i][a] * r[i];
                    for b in 0..6 {
                        a_mat[a][b] += jac[i][a] * jac[i][b];
                    }
                }
            }
            let mut improved = false;
            // C++ sets iter = 1000 to end the outer loop once converged.
            let mut converged = false;
            let mut tries = 0;
            while tries < 8 && !improved {
                tries += 1;
                let mut mm = [[0.0f64; 7]; 6];
                for a in 0..6 {
                    for b in 0..6 {
                        mm[a][b] = a_mat[a][b]
                            + if a == b {
                                lambda * (a_mat[a][a] + 1e-12)
                            } else {
                                0.0
                            };
                    }
                    mm[a][6] = -g[a];
                }
                let mut d = [0.0; 6];
                if !Self::solve_linear(&mut mm, &mut d) {
                    lambda *= 10.0;
                    continue;
                }
                let next = Self::perturb(&cam, &d);
                let c2 = self.residuals(&next, x, u, &mut rp);
                if c2 <= cost {
                    let step = (d[0] * d[0]
                        + d[1] * d[1]
                        + d[2] * d[2]
                        + d[3] * d[3]
                        + d[4] * d[4]
                        + d[5] * d[5])
                        .sqrt();
                    let drop = cost - c2;
                    cam = next;
                    cost = c2;
                    std::mem::swap(&mut r, &mut rp);
                    lambda = cpp::max(1e-9, lambda / 10.0);
                    improved = true;
                    if step < 1e-10 || drop < 1e-14 * (1.0 + cost) {
                        converged = true;
                    }
                } else {
                    lambda *= 10.0;
                }
            }
            if !improved || converged {
                break;
            }
        }
        *rms_px = if x.is_empty() {
            0.0
        } else {
            (cost / x.len() as f64).sqrt()
        };
        cam
    }

    #[allow(clippy::needless_range_loop)] // row/column elimination, as in C++
    fn solve_linear(m: &mut [[f64; 7]; 6], x: &mut [f64; 6]) -> bool {
        for c in 0..6 {
            let mut piv = c;
            for rr in c + 1..6 {
                if m[rr][c].abs() > m[piv][c].abs() {
                    piv = rr;
                }
            }
            if m[piv][c].abs() < 1e-300 {
                return false;
            }
            if piv != c {
                m.swap(c, piv);
            }
            for rr in c + 1..6 {
                let f = m[rr][c] / m[c][c];
                for k in c..7 {
                    m[rr][k] -= f * m[c][k];
                }
            }
        }
        for c in (0..6).rev() {
            let mut s = m[c][6];
            for k in c + 1..6 {
                s -= m[c][k] * x[k];
            }
            x[c] = s / m[c][c];
        }
        true
    }
}

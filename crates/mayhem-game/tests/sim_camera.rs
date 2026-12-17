//! The AprilTag camera: projection, detection limits, occlusion, motion blur, latency, noise growing
//! with distance, single-tag ambiguity and determinism. Port of the camera half of
//! build/mayhem-tools/lib-cpp/tests/sim_sensors_test.cpp, with the same numbers.

use std::cell::Cell;

use mayhem_game::camera::{
    AprilTag, AprilTagCamera, CameraFrame, CameraParams, Occluder, RigidPose,
};
use mayhem_sim::field::{Obstacles, Vec2, Vec3};
use mayhem_sim::swerve::vec;
use mayhem_sim::PI;

const DT: f64 = 0.001;

/// A tag at (x, y, z) facing yaw (its +x direction).
fn tag(id: i32, x: f64, y: f64, z: f64, yaw: f64) -> AprilTag {
    AprilTag {
        id,
        pose: RigidPose {
            position: [x, y, z],
            orientation: vec::from_euler(0.0, 0.0, yaw),
        },
    }
}

fn robot_at(x: f64, y: f64, yaw: f64) -> RigidPose {
    RigidPose {
        position: [x, y, 0.0],
        orientation: vec::from_euler(0.0, 0.0, yaw),
    }
}

fn ideal() -> CameraParams {
    CameraParams {
        robot_to_camera: RigidPose {
            position: [0.2, 0.0, 0.5],
            ..RigidPose::default()
        }, // forward-facing, 0.5 m up
        pixel_noise_px: 0.0,
        latency_s: 0.0,
        latency_jitter_s: 0.0,
        ..CameraParams::default()
    }
}

thread_local! {
    // C++ keeps a function-local static; each Rust test runs on its own thread.
    static SNAP_T: Cell<f64> = const { Cell::new(0.0) };
}

/// First frame captured from a still robot (latency 0 publishes it immediately).
fn snap(
    cam: &mut AprilTagCamera,
    robot: &RigidPose,
    obs: Option<&Obstacles>,
    v: Vec3,
    w: Vec3,
) -> CameraFrame {
    let t = SNAP_T.with(|t| {
        t.set(t.get() + 10.0); // a fresh capture each call
        t.get()
    });
    let frames = cam.update(t, robot, v, w, obs, None);
    frames.last().cloned().unwrap_or_default()
}

fn snap_still(cam: &mut AprilTagCamera, robot: &RigidPose) -> CameraFrame {
    snap(cam, robot, None, [0.0; 3], [0.0; 3])
}

#[test]
fn projection() {
    let cam = AprilTagCamera::new(ideal(), vec![tag(1, 3.2, 0.0, 0.5, PI)]);
    let c = cam.camera_pose(&robot_at(0.0, 0.0, 0.0));
    let uv = cam
        .project(&c, [3.2, 0.0, 0.5])
        .expect("point ahead projects");
    assert!((uv[0] - 640.0).abs() <= 1e-9, "centre u {}", uv[0]);
    assert!((uv[1] - 400.0).abs() <= 1e-9, "centre v {}", uv[1]);
    let uv = cam.project(&c, [3.2, 0.3, 0.5]).unwrap();
    assert!(
        uv[0] < 640.0,
        "a point to the left is left in the image: u {:.1}",
        uv[0]
    );
    let uv = cam.project(&c, [3.2, 0.0, 0.8]).unwrap();
    assert!(
        uv[1] < 400.0,
        "a point above is up in the image: v {:.1}",
        uv[1]
    );
    assert!(
        cam.project(&c, [-1.0, 0.0, 0.5]).is_none(),
        "behind the lens: no projection"
    );
}

#[test]
fn exact_without_noise() {
    let mut cam = AprilTagCamera::new(
        ideal(),
        vec![
            tag(1, 4.0, 0.5, 0.6, PI),
            tag(2, 4.0, -0.6, 0.3, PI),
            tag(3, 4.5, 1.5, 0.9, PI - 0.4),
        ],
    );
    let robot = robot_at(0.7, 0.2, 0.15);
    let f = snap_still(&mut cam, &robot);
    println!(
        "ideal camera: {} tags, multi {}, error {:.2e} m, yaw {:.2e} rad, reproj {:.2e} px",
        f.tags.len(),
        f.multi_tag,
        f.truth_error_m,
        f.truth_yaw_error_rad,
        f.reprojection_error_px
    );
    assert!(
        f.tags.len() == 3 && f.multi_tag && f.has_estimate,
        "three tags seen: {}",
        f.tags.len()
    );
    assert!(
        f.truth_error_m < 1e-6 && f.truth_yaw_error_rad < 1e-6,
        "noise-free PnP recovers the pose: {:.2e} m",
        f.truth_error_m
    );

    // One tag, seen obliquely: the right solution has zero error, the mirrored one does not.
    let mut one = AprilTagCamera::new(ideal(), vec![tag(1, 3.0, 1.0, 0.5, PI + 0.6)]);
    let g = snap_still(&mut one, &robot_at(0.0, 0.0, 0.3));
    println!(
        "ideal single tag: error {:.2e} m, ambiguity {:.3}, alternate off by {:.3} m",
        g.truth_error_m,
        g.ambiguity,
        vec::norm(vec::sub(g.alt_robot_pose.position, g.robot_pose.position))
    );
    assert!(
        g.has_estimate && !g.multi_tag && g.truth_error_m < 1e-6,
        "single tag exact: {:.2e}",
        g.truth_error_m
    );
    assert!(
        g.ambiguity < 0.05,
        "noise-free oblique view is unambiguous: {:.3}",
        g.ambiguity
    );
}

#[test]
fn detection_limits() {
    let mut cam = AprilTagCamera::new(
        ideal(),
        vec![
            tag(1, 3.0, 0.0, 0.5, PI),        // ahead, facing the robot
            tag(2, 3.0, 2.0, 0.5, 0.0),       // ahead but facing away
            tag(3, -3.0, 0.0, 0.5, 0.0),      // behind the robot
            tag(4, 9.0, 0.0, 0.5, PI),        // too far (7 m limit)
            tag(5, 2.0, 3.0, 0.5, -PI / 2.0), // outside the field of view
        ],
    );
    let f = snap_still(&mut cam, &robot_at(0.0, 0.0, 0.0));
    let ids: Vec<i32> = f.tags.iter().map(|t| t.id).collect();
    println!("detection limits: sees {} tag(s)", ids.len());
    assert!(
        ids == [1],
        "only the facing, in-view, in-range tag is seen: {ids:?}"
    );

    // Grazing angle beyond 75 degrees: not detected.
    let mut graze = AprilTagCamera::new(ideal(), vec![tag(1, 3.0, 0.0, 0.5, PI + 1.4)]);
    assert!(
        snap_still(&mut graze, &robot_at(0.0, 0.0, 0.0))
            .tags
            .is_empty(),
        "a tag viewed edge-on is not detected"
    );
    // Small in the image: a 6.5 in tag at 6.5 m is ~23 px; a 15 px minimum still sees it, 30 px does not.
    let small = CameraParams {
        min_side_px: 30.0,
        ..ideal()
    };
    let mut far = AprilTagCamera::new(small, vec![tag(1, 6.7, 0.0, 0.5, PI)]);
    assert!(
        snap_still(&mut far, &robot_at(0.0, 0.0, 0.0))
            .tags
            .is_empty(),
        "tags smaller than min_side_px are not detected"
    );
    // Ignored ids.
    let mut filt = AprilTagCamera::new(
        ideal(),
        vec![tag(1, 3.0, 0.0, 0.5, PI), tag(2, 3.0, 0.6, 0.5, PI)],
    );
    filt.set_ignored_tags(vec![2]);
    assert!(
        snap_still(&mut filt, &robot_at(0.0, 0.0, 0.0)).tags.len() == 1,
        "ignored tags are skipped"
    );
}

#[test]
fn occlusion() {
    let mut cam = AprilTagCamera::new(ideal(), vec![tag(1, 4.0, 0.0, 0.5, PI)]);
    let still = [0.0; 3];
    let mut obs = Obstacles::new();
    obs.add_box("blocker", 2.0, 0.0, 0.0, 0.3, 0.3, 0.0, 1.0);
    assert!(
        snap(&mut cam, &robot_at(0.0, 0.0, 0.0), Some(&obs), still, still)
            .tags
            .is_empty(),
        "a prism between camera and tag hides it"
    );
    let mut low = Obstacles::new();
    low.add_box("low", 2.0, 0.0, 0.0, 0.3, 0.3, 0.0, 0.2); // below the line of sight
    assert!(
        snap(&mut cam, &robot_at(0.0, 0.0, 0.0), Some(&low), still, still)
            .tags
            .len()
            == 1,
        "a low prism does not"
    );
    let mut behind = Obstacles::new();
    behind.add_box("mount", 4.15, 0.0, 0.0, 0.3, 1.0, 0.0, 1.0); // the structure the tag is mounted on
    assert!(
        snap(
            &mut cam,
            &robot_at(0.0, 0.0, 0.0),
            Some(&behind),
            still,
            still
        )
        .tags
        .len()
            == 1,
        "a tag on its own structure's face is visible"
    );
    // Another robot in the way.
    let polygon: Vec<Vec2> = vec![[1.6, -0.4], [2.4, -0.4], [2.4, 0.4], [1.6, 0.4]];
    let robots = vec![Occluder {
        polygon,
        z_min: 0.0,
        z_max: 0.9,
    }];
    let frames = cam.update(
        1000.0,
        &robot_at(0.0, 0.0, 0.0),
        still,
        still,
        None,
        Some(&robots),
    );
    assert!(
        frames.last().is_some_and(|f| f.tags.is_empty()),
        "another robot hides it"
    );
}

#[test]
fn motion_blur() {
    let mut cam = AprilTagCamera::new(
        ideal(),
        vec![tag(1, 3.0, 0.0, 0.5, PI), tag(2, 3.0, 0.8, 0.5, PI)],
    );
    let still = snap_still(&mut cam, &robot_at(0.0, 0.0, 0.0));
    let slow = snap(
        &mut cam,
        &robot_at(0.0, 0.0, 0.0),
        None,
        [0.0; 3],
        [0.0, 0.0, 1.0],
    );
    let fast = snap(
        &mut cam,
        &robot_at(0.0, 0.0, 0.0),
        None,
        [0.0; 3],
        [0.0, 0.0, 8.0],
    );
    let blur_slow = slow.tags.first().map_or(-1.0, |t| t.blur_px);
    println!(
        "motion blur (4 ms exposure): still {:.2} px, 1 rad/s {:.2} px ({} tags), 8 rad/s {} tags",
        still.tags[0].blur_px,
        blur_slow,
        slow.tags.len(),
        fast.tags.len()
    );
    // Yaw rate w moves the image by about fx * w * exposure pixels.
    assert!(
        (blur_slow - 914.0 * 1.0 * 0.004).abs() <= 0.6,
        "blur at 1 rad/s ~ fx w t_exp: {blur_slow}"
    );
    assert!(still.tags[0].blur_px < 1e-6, "no blur standing still");
    assert!(
        fast.tags.is_empty(),
        "spinning at 8 rad/s blurs the tags out"
    );
}

#[test]
fn latency_and_rate() {
    let p = CameraParams {
        fps: 25.0,
        latency_s: 0.035,
        ..ideal()
    };
    let mut cam = AprilTagCamera::new(p, vec![tag(1, 3.0, 0.0, 0.5, PI)]);
    let mut frames = 0;
    let (mut first_capture, mut first_publish, mut max_age) = (-1.0, -1.0, 0.0f64);
    for k in 0..=1000 {
        let t = k as f64 * DT;
        for f in cam.update(t, &robot_at(0.0, 0.0, 0.0), [0.0; 3], [0.0; 3], None, None) {
            if first_capture < 0.0 {
                first_capture = f.capture_time;
                first_publish = t;
            }
            max_age = max_age.max(t - f.capture_time);
            frames += 1;
        }
    }
    println!(
        "timing: {frames} frames in 1 s at 25 fps, first captured {first_capture:.3} s and published {first_publish:.3} s"
    );
    assert!(frames == 25 || frames == 24, "25 fps: {frames} frames");
    assert!(
        ((first_publish - first_capture) - 0.035).abs() <= 1.5e-3,
        "published latency_s after capture"
    );
    assert!(
        max_age < 0.0365,
        "never later than the latency: {max_age:.4}"
    );
}

#[derive(Default)]
struct Stats {
    mean_error: f64,
    mean_ambiguity: f64,
    flipped: f64,
    n: i32,
}

fn sample(tags: &[AprilTag], robot: &RigidPose, frames: i32, noise: f64, seed: u64) -> Stats {
    let p = CameraParams {
        pixel_noise_px: noise,
        seed,
        ..ideal()
    };
    let mut cam = AprilTagCamera::new(p, tags.to_vec());
    let mut s = Stats::default();
    for i in 0..frames {
        let out = cam.update(i as f64 * 0.04, robot, [0.0; 3], [0.0; 3], None, None);
        for f in &out {
            if !f.has_estimate {
                continue;
            }
            s.mean_error += f.truth_error_m;
            s.mean_ambiguity += f.ambiguity;
            // Flipped: the reported solution is farther from the truth than the alternate one.
            if !f.multi_tag
                && vec::norm(vec::sub(f.alt_robot_pose.position, robot.position)) < f.truth_error_m
            {
                s.flipped += 1.0;
            }
            s.n += 1;
        }
    }
    if s.n != 0 {
        s.mean_error /= s.n as f64;
        s.mean_ambiguity /= s.n as f64;
        s.flipped /= s.n as f64;
    }
    s
}

#[test]
#[allow(clippy::approx_constant)] // 0.5236 is the C++ test's literal, kept for the same numbers
fn noise_grows_with_distance() {
    // Two coplanar tags 0.7 m apart. Coplanar targets far away barely constrain the camera's orbit
    // about them (tilt changes foreshortening only to second order), so the error grows fast.
    let pair = [tag(1, 0.0, 0.35, 0.5, PI), tag(2, 0.0, -0.35, 0.5, PI)];
    let near_s = sample(&pair, &robot_at(-1.5, 0.0, 0.0), 200, 0.5, 7);
    let far_s = sample(&pair, &robot_at(-5.0, 0.0, 0.0), 200, 0.5, 7);
    // The same two tags on faces 60 degrees apart (like adjacent reef faces): not coplanar.
    let corner = [
        tag(1, 0.0, 0.35, 0.5, PI - 0.5236),
        tag(2, 0.0, -0.35, 0.5, PI + 0.5236),
    ];
    let corner_s = sample(&corner, &robot_at(-5.0, 0.0, 0.0), 200, 0.5, 7);
    println!(
        "two tags, 0.5 px noise: mean error {:.1} mm at 1.5 m, {:.1} mm at 5 m (ratio {:.1}); on faces 60 deg apart at 5 m {:.1} mm",
        near_s.mean_error * 1e3,
        far_s.mean_error * 1e3,
        far_s.mean_error / near_s.mean_error,
        corner_s.mean_error * 1e3
    );
    assert!(
        near_s.n == 200 && far_s.n == 200 && corner_s.n == 200,
        "all frames estimated"
    );
    assert!(
        near_s.mean_error < 0.02,
        "close multi-tag error is centimetres or less: {:.4}",
        near_s.mean_error
    );
    assert!(
        far_s.mean_error > 4.0 * near_s.mean_error,
        "error grows faster than distance: {:.4} vs {:.4}",
        far_s.mean_error,
        near_s.mean_error
    );
    assert!(
        corner_s.mean_error < 0.5 * far_s.mean_error,
        "non-coplanar tags constrain the pose better: {:.4} vs {:.4}",
        corner_s.mean_error,
        far_s.mean_error
    );
}

#[test]
fn single_tag_ambiguity() {
    // The sign of a single tag's tilt shows only in perspective (its near edge looks longer than
    // its far edge), so viewed nearly frontally the two PnP solutions fit about equally well.
    let one = [tag(1, 0.0, 0.0, 0.5, PI)];
    let frontal = sample(&one, &robot_at(-2.5, 0.1, 0.0), 300, 0.5, 7);
    let oblique = sample(
        &one,
        &robot_at(-2.5 * 0.7f64.cos(), 2.5 * 0.7f64.sin(), -0.7),
        300,
        0.5,
        7,
    );
    // Far away even an oblique view is ambiguous: the perspective cue is ~0.7 px on a 30 px tag.
    let far_oblique = sample(
        &one,
        &robot_at(-4.5 * 0.7f64.cos(), 4.5 * 0.7f64.sin(), -0.7),
        300,
        0.5,
        7,
    );
    println!(
        "single tag, 0.5 px: at 2.5 m frontal ambiguity {:.2} ({:.0}% flipped), 40 deg off {:.2} ({:.0}%); 4.5 m 40 deg off {:.2} ({:.0}%)",
        frontal.mean_ambiguity,
        frontal.flipped * 100.0,
        oblique.mean_ambiguity,
        oblique.flipped * 100.0,
        far_oblique.mean_ambiguity,
        far_oblique.flipped * 100.0
    );
    assert!(
        frontal.mean_ambiguity > 0.5,
        "frontal single tag is ambiguous: {:.2}",
        frontal.mean_ambiguity
    );
    assert!(
        frontal.flipped > 0.1,
        "frontal frames often report the mirrored pose: {:.3}",
        frontal.flipped
    );
    assert!(
        oblique.mean_ambiguity < 0.5 * frontal.mean_ambiguity,
        "a close oblique view is unambiguous: {:.2}",
        oblique.mean_ambiguity
    );
    assert!(
        oblique.flipped < 0.01,
        "a close oblique view does not flip: {:.3}",
        oblique.flipped
    );
    assert!(far_oblique.flipped > oblique.flipped, "far away it can");
}

#[test]
fn determinism() {
    let run = || {
        let p = CameraParams {
            robot_to_camera: RigidPose {
                position: [0.2, 0.0, 0.5],
                orientation: vec::from_euler(0.0, -0.2, 0.0),
            },
            ..CameraParams::default()
        };
        let mut cam = AprilTagCamera::new(
            p,
            vec![tag(1, 4.0, 0.5, 0.6, PI), tag(2, 4.0, -0.6, 0.3, PI)],
        );
        let mut out: Vec<f64> = Vec::new();
        for k in 0..2000 {
            let t = k as f64 * DT;
            let robot = RigidPose {
                position: [0.5 * t, 0.2 * t.sin(), 0.0],
                orientation: vec::from_euler(0.0, 0.0, 0.3 * (2.0 * t).sin()),
            };
            for f in cam.update(
                t,
                &robot,
                [0.5, 0.2 * t.cos(), 0.0],
                [0.0, 0.0, 0.6 * (2.0 * t).cos()],
                None,
                None,
            ) {
                out.extend_from_slice(&[
                    f.publish_time,
                    f.robot_pose.position[0],
                    f.robot_pose.position[1],
                    f.ambiguity,
                ]);
            }
        }
        out
    };
    let a = run();
    let b = run();
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<u64>>();
    assert!(
        !a.is_empty() && a.len() == b.len() && bits(&a) == bits(&b),
        "identical camera runs give bit-identical frames"
    );
}

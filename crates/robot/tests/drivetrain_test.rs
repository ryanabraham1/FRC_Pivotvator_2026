//! The drivetrain's own math (anti-tip slew, keep-outs, DriveToPose, StopBrake) on a fake
//! simulated drivetrain: the state is whatever the test sets, and every request is recorded.

use std::cell::{Ref, RefCell};
use std::f64::consts::FRAC_PI_2;
use std::rc::Rc;

use phoenix6::swerve::{SwerveDriveState, SwerveRequest};
use robot::cpp;
use robot::subsystems::anti_tip;
use robot::subsystems::swerve::drivetrain::{Drivetrain, KeepOut, SimDrivetrain};
use robot::subsystems::swerve::generated::tuner_constants;
use robot::subsystems::swerve::swerve_constants::align;
use wpimath::{ChassisSpeeds, Pose2d, Rotation2d, Translation2d};

macro_rules! expect_near {
    ($a:expr, $b:expr, $tol:expr) => {{
        let (a, b, tol): (f64, f64, f64) = ($a, $b, $tol);
        assert!((a - b).abs() <= tol, "{} vs {} (tol {})", a, b, tol);
    }};
}

#[derive(Default)]
struct Shared {
    state: RefCell<SwerveDriveState>,
    requests: RefCell<Vec<SwerveRequest>>,
}

struct FakeSim(Rc<Shared>);

impl SimDrivetrain for FakeSim {
    fn set_control(&mut self, request: &SwerveRequest) {
        self.0.requests.borrow_mut().push(request.clone());
    }
    fn state(&self) -> Ref<'_, SwerveDriveState> {
        self.0.state.borrow()
    }
    fn reset_pose(&mut self, pose: &Pose2d) {
        self.0.state.borrow_mut().pose = *pose;
    }
    fn seed_field_centric(&mut self, _rotation: Rotation2d) {}
    fn add_vision_measurement(&mut self, _p: Pose2d, _t: f64, _s: Option<[f64; 3]>) {}
}

fn drivetrain() -> (Drivetrain, Rc<Shared>) {
    let shared = Rc::new(Shared::default());
    let s = shared.clone();
    let dt = Drivetrain::new_with_sim(
        &tuner_constants::drivetrain_constants(),
        &tuner_constants::MODULES,
        move |_| Box::new(FakeSim(s)),
    );
    (dt, shared)
}

/// The robot at `pose`, moving at `field` speeds (the state holds robot-relative speeds).
fn set_state(dt: &Drivetrain, shared: &Shared, pose: Pose2d, field: ChassisSpeeds) {
    {
        let mut st = shared.state.borrow_mut();
        st.pose = pose;
        st.speeds = ChassisSpeeds::from_field_relative(field, pose.rotation());
    }
    dt.invalidate_state_cache();
}

fn last_field_speeds(shared: &Shared) -> ChassisSpeeds {
    match shared.requests.borrow().last() {
        Some(SwerveRequest::ApplyFieldSpeeds(r)) => r.speeds,
        other => panic!("expected ApplyFieldSpeeds, got {other:?}"),
    }
}

fn pose(x: f64, y: f64, yaw: f64) -> Pose2d {
    Pose2d::new(Translation2d::new(x, y), Rotation2d::from_radians(yaw))
}

#[test]
fn limit_for_tip_slews_from_rest_at_the_anti_tip_acceleration() {
    let (mut dt, shared) = drivetrain();
    set_state(&dt, &shared, pose(2.0, 2.0, 0.0), ChassisSpeeds::default());
    let out = dt.limit_for_tip(&ChassisSpeeds::new(3.0, 0.0, 1.0));
    let accel = anti_tip::max_drive_accel(&dt.tip_state().mass, 1.0, 0.0, false, 0.0);
    expect_near!(out.vx, accel * 0.02, 1e-12);
    expect_near!(out.vy, 0.0, 1e-12);
    expect_near!(out.omega, 1.0, 0.0);
    // The next loop continues the ramp from the last command (the wheels have not moved yet).
    let out2 = dt.limit_for_tip(&ChassisSpeeds::new(3.0, 0.0, 1.0));
    expect_near!(out2.vx, 2.0 * accel * 0.02, 1e-12);
}

#[test]
fn limit_for_tip_uses_the_robot_frame_direction() {
    // Facing +y, a field +x change is a sideways (robot -y) acceleration.
    let (mut dt, shared) = drivetrain();
    set_state(
        &dt,
        &shared,
        pose(2.0, 2.0, FRAC_PI_2),
        ChassisSpeeds::default(),
    );
    let out = dt.limit_for_tip(&ChassisSpeeds::new(3.0, 0.0, 0.0));
    let yaw = FRAC_PI_2;
    let accel = anti_tip::max_drive_accel(&dt.tip_state().mass, yaw.cos(), -yaw.sin(), false, 0.0);
    expect_near!(out.vx, accel * 0.02, 1e-12);
}

#[test]
fn limit_for_tip_passes_small_changes() {
    let (mut dt, shared) = drivetrain();
    set_state(
        &dt,
        &shared,
        pose(2.0, 2.0, 0.0),
        ChassisSpeeds::new(1.0, 0.5, 0.0),
    );
    let out = dt.limit_for_tip(&ChassisSpeeds::new(1.01, 0.5, 0.2));
    assert_eq!(out, ChassisSpeeds::new(1.01, 0.5, 0.2));
}

#[test]
fn keep_out_caps_the_speed_toward_the_face_by_the_room_left() {
    let (mut dt, shared) = drivetrain();
    // Moving toward the face (outward normal +x) at 0.5 m/s, 0.3 m from it.
    set_state(
        &dt,
        &shared,
        pose(2.0, 2.0, 0.0),
        ChassisSpeeds::new(-0.5, 0.0, 0.0),
    );
    dt.set_reef_keep_out(KeepOut {
        active: true,
        nx: 1.0,
        ny: 0.0,
        gap: 0.3,
        lo: 0.0,
        hi: 1e9,
        plan_for_goal: false,
    });
    let mass = dt.tip_state().mass;
    let brake_in = cpp::min(
        4.5,
        0.7 * anti_tip::max_drive_accel(&mass, 1.0, 0.0, false, 0.0),
    );
    let room_in = 0.3 - 0.0 - 0.005 - 0.5 * 0.06;
    let max_in = (2.0 * brake_in * room_in).sqrt();
    assert!(max_in < 2.0);
    let out = dt.limit_for_tip(&ChassisSpeeds::new(-2.0, 0.3, 0.0));
    // The keep-out made the command (-max_in, 0.3); the slew then moves toward it from the
    // measured (-0.5, 0).
    let (dvx, dvy) = (-max_in + 0.5, 0.3);
    let dv = dvx.hypot(dvy);
    let accel = anti_tip::max_drive_accel(&mass, dvx / dv, dvy / dv, false, 0.0);
    let step = accel * 0.02;
    let (ex, ey) = if dv <= step {
        (-max_in, 0.3)
    } else {
        (-0.5 + dvx * step / dv, dvy * step / dv)
    };
    expect_near!(out.vx, ex, 1e-12);
    expect_near!(out.vy, ey, 1e-12);
    assert!(out.vx >= -max_in);
}

#[test]
fn an_inactive_keep_out_changes_nothing() {
    let (mut dt, shared) = drivetrain();
    set_state(
        &dt,
        &shared,
        pose(2.0, 2.0, 0.0),
        ChassisSpeeds::new(-2.0, 0.0, 0.0),
    );
    dt.set_reef_keep_out(KeepOut {
        active: false,
        gap: 0.01,
        lo: 0.0,
        ..KeepOut::default()
    });
    let out = dt.limit_for_tip(&ChassisSpeeds::new(-2.0, 0.0, 0.0));
    assert_eq!(out, ChassisSpeeds::new(-2.0, 0.0, 0.0));
}

#[test]
fn drive_to_pose_never_goes_faster_than_it_can_stop() {
    let (mut dt, shared) = drivetrain();
    let distance: f64 = 0.4;
    let mass = dt.tip_state().mass;
    // Braking is away from the target (-x here).
    let brake = cpp::min(
        align::BRAKE_ACCEL,
        0.7 * anti_tip::max_drive_accel(&mass, -1.0, 0.0, false, 0.0),
    );
    let speed = cpp::min(
        cpp::min(align::MAX_SPEED, align::TRANSLATION_KP * distance),
        (2.0 * brake * distance).sqrt(),
    );
    // Already moving at that speed, so the anti-tip slew passes it through.
    set_state(
        &dt,
        &shared,
        pose(1.0, 1.0, 0.0),
        ChassisSpeeds::new(speed, 0.0, 0.0),
    );
    let target = pose(1.0 + distance, 1.0, 0.1);
    let done = dt.drive_to_pose(&target, align::MAX_SPEED, align::MAX_OMEGA, 0.025, 0.03);
    assert!(!done);
    let sent = last_field_speeds(&shared);
    expect_near!(sent.vx, speed, 1e-12);
    expect_near!(sent.vy, 0.0, 1e-12);
    expect_near!(sent.omega, align::ROTATION_KP * 0.1, 1e-12);
}

#[test]
fn drive_to_pose_reports_arrival_within_tolerance() {
    let (mut dt, shared) = drivetrain();
    set_state(&dt, &shared, pose(3.0, 3.0, 0.5), ChassisSpeeds::default());
    let target = pose(3.01, 3.0, 0.52);
    assert!(dt.drive_to_pose(&target, align::MAX_SPEED, align::MAX_OMEGA, 0.025, 0.03));
    assert!(!dt.drive_to_pose(&target, align::MAX_SPEED, align::MAX_OMEGA, 0.005, 0.03));
}

#[test]
fn stop_brake_is_a_share_of_the_anti_tip_limit_against_travel() {
    let (mut dt, shared) = drivetrain();
    set_state(&dt, &shared, pose(1.0, 1.0, 0.0), ChassisSpeeds::default());
    // On the point: the cap.
    expect_near!(
        dt.stop_brake(&Translation2d::new(1.0, 1.0)),
        0.75 * 3.0,
        0.0
    );
    // Stopping at +x: braking toward -x.
    let mass = dt.tip_state().mass;
    let expected = 0.75
        * cpp::min(
            cpp::min(3.0, anti_tip::max_drive_accel(&mass, -1.0, 0.0, false, 0.0)),
            anti_tip::max_drive_accel(&dt.tip_state().goal_mass, -1.0, 0.0, false, 0.0),
        );
    expect_near!(
        dt.stop_brake(&Translation2d::new(3.0, 1.0)),
        expected,
        1e-12
    );
}

#[test]
fn apply_mayhem_speeds_sends_the_limited_field_speeds() {
    let (mut dt, shared) = drivetrain();
    set_state(
        &dt,
        &shared,
        pose(2.0, 2.0, 0.0),
        ChassisSpeeds::new(1.0, 0.0, 0.0),
    );
    dt.apply_mayhem_speeds(ChassisSpeeds::new(1.0, 0.0, 0.5));
    assert_eq!(
        last_field_speeds(&shared),
        ChassisSpeeds::new(1.0, 0.0, 0.5)
    );
}

#[test]
fn reset_pose_goes_to_the_simulated_drivetrain_and_refreshes_the_state() {
    let (mut dt, _shared) = drivetrain();
    let p = pose(4.0, 5.0, 1.0);
    dt.reset_pose(&p);
    assert_eq!(dt.state().pose, p);
}

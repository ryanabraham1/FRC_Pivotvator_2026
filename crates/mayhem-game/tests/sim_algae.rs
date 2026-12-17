//! Ball pieces (2025 algae) in CylinderPieces: carpet bounce and roll, resting in a reef cradle of
//! static capsule pipes (stable, asleep, survives scrapes, comes off when lifted out), riding a
//! standing coral and falling when it tips, landing on a lying coral, a force-limited pinch,
//! bumper pushes, contact reports, the intake query, and determinism. Port of Mayhem's
//! `tests/sim_algae_test.cpp` (same numbers).

use std::cell::RefCell;
use std::rc::Rc;

use mayhem_game::cylinder_pieces::*;
use mayhem_sim::cpp;
use mayhem_sim::swerve::vec;
use mayhem_sim::swerve_requests::*;
use mayhem_sim::talonfx::{SlotGains, StaticSign, TalonFxConfig};
use mayhem_sim::*;

/// Reference robot for the sim tests (Mayhem's `tests/sim_robot.hpp`), with the drivetrain shared
/// as `Rc<RefCell<SwerveSim>>` so a `CylinderPieces` can hold it (`AddRobot(&rig.sim)`).
mod rig {
    use super::*;

    pub fn reference_params(frame_clearance: f64) -> SwerveParams {
        let a = 0.2627;
        SwerveParams {
            mass_kg: 68.0,
            moi_kg_m2: 5.5,
            cg_height_m: 0.18,
            module_positions: vec![[a, a], [a, -a], [-a, a], [-a, -a]], // FL, FR, BL, BR
            wheel_radius: 0.0508,
            drive_gearing: 5.902777777777778,
            steer_gearing: 18.75,
            coupling_ratio: 3.125,
            drive_motor: DcMotor::kraken_x60(),
            drive_motor_foc: DcMotor::kraken_x60_foc(),
            wheel_inertia: 0.004,
            steer_inertia: 0.004,
            bumper_length_x: 0.84,
            bumper_length_y: 0.84,
            frame_clearance_m: frame_clearance,
            ..SwerveParams::default()
        }
    }
    fn steer_gains() -> SlotGains {
        SlotGains {
            k_p: 100.0,
            k_d: 0.5,
            k_s: 0.1,
            k_v: 2.33,
            static_sign: StaticSign::ClosedLoopSign,
            ..Default::default()
        }
    }
    fn drive_gains() -> SlotGains {
        SlotGains {
            k_p: 0.1,
            k_v: 0.124,
            ..Default::default()
        }
    }

    /// A robot plus the Phoenix request emulator, stepped like a 50 Hz robot loop over 1 ms physics.
    pub struct Rig {
        pub sim: Rc<RefCell<SwerveSim>>,
        pub requests: SwerveRequestEmulator,
        pub time: f64,
    }

    impl Rig {
        pub fn new() -> Self {
            let p = reference_params(0.041);
            let mut sim = SwerveSim::new(p.clone());
            let requests = SwerveRequestEmulator::new(DrivetrainConstants::from(&p, 5.23));
            configure_like_phoenix(
                &mut sim,
                requests.constants(),
                &steer_gains(),
                &drive_gains(),
                120.0,
                TalonFxConfig::default(),
                TalonFxConfig::default(),
            );
            Self {
                sim: Rc::new(RefCell::new(sim)),
                requests,
                time: 0.0,
            }
        }
        pub fn set_pose(&self, x: f64, y: f64, yaw: f64) {
            self.sim.borrow_mut().set_pose(x, y, yaw, None);
        }
        /// Run `seconds` with `request` re-applied every 20 ms; on_ms is called after every 1 ms step.
        pub fn run(
            &mut self,
            request: &SwerveRequest,
            seconds: f64,
            terrain: Option<&Terrain>,
            obstacles: Option<&Obstacles>,
            mut on_ms: impl FnMut(),
        ) {
            let loops = (seconds / 0.02 + 0.5) as i32;
            for _ in 0..loops {
                let params = SwerveRequestEmulator::params_from(
                    &self.sim.borrow(),
                    self.time,
                    0.0,
                    1.0 / 250.0,
                );
                self.requests
                    .apply(request, &mut self.sim.borrow_mut(), params);
                for _ in 0..20 {
                    self.sim.borrow_mut().step(0.001, 12.5, terrain, obstacles);
                    self.time += 0.001;
                    on_ms();
                }
            }
        }
    }

    pub fn drive(vx: f64, vy: f64, omega: f64) -> SwerveRequest {
        FieldCentric {
            velocity_x: vx,
            velocity_y: vy,
            rotational_rate: omega,
            drive_request_type: DriveRequestType::Velocity,
            forward_perspective: ForwardPerspective::BlueAlliance,
            ..Default::default()
        }
        .into()
    }
}
use rig::*;

macro_rules! near {
    ($a:expr, $b:expr, $tol:expr, $what:expr) => {{
        let (a, b, tol): (f64, f64, f64) = ($a, $b, $tol);
        assert!(
            (a - b).abs() <= tol,
            "{}: {} vs {} (tol {})",
            $what,
            a,
            b,
            tol
        );
    }};
}

const DT: f64 = 0.001;
const ZERO: Vec3 = [0.0, 0.0, 0.0];

fn run(pieces: &mut CylinderPieces, seconds: f64) {
    let steps = (seconds / DT + 0.5) as i32;
    for _ in 0..steps {
        pieces.step(DT, None, None);
    }
}

fn at(p: &CylinderPieces, i: i32) -> Cylinder {
    p.pieces()[i as usize]
}

/// One reef face's two branches as static capsules (radius 0.021 m), face normal +x, face centre
/// at y = 0, reef centre at the origin: (r, z) pipe ends from the 2025 field.
fn add_reef_face(pieces: &mut CylinderPieces) {
    // {r0, z0, r1, z1}
    let pipes: [[f64; 4]; 5] = [
        [0.537, 0.46, 0.537, 1.45],
        [0.537, 0.625, 0.776, 0.795],
        [0.537, 1.03, 0.776, 1.20],
        [0.537, 1.38, 0.78, 1.58],
        [0.78, 1.58, 0.78, 1.83],
    ];
    for y in [-0.164, 0.164] {
        for q in &pipes {
            let c = MechanismCollider {
                name: "reef pipe".into(),
                shape: ColliderShape::Capsule,
                robot_frame: false,
                radius: 0.021,
                a: [q[0], y, q[1]],
                b: [q[2], y, q[3]],
                friction: 0.6,
                restitution: 0.3,
                stiffness: 0.0,
                ..Default::default()
            };
            pieces.add_collider(c);
        }
    }
}

#[test]
fn floor_bounce_and_roll() {
    let mut pieces = CylinderPieces::default();
    let r = pieces.params().sphere.radius;
    let e = pieces.params().sphere.floor_restitution;
    let b = pieces.spawn_ball([0.0, 0.0, 1.0], ZERO, ZERO);
    assert!(
        at(&pieces, b).state == CylinderState::Flying && pieces.is_ball(b),
        "spawned in the air: a flying ball"
    );
    let mut apex: f64 = 0.0;
    let mut up = false;
    for _ in 0..1500 {
        pieces.step(DT, None, None);
        if at(&pieces, b).velocity[2] > 0.0 {
            up = true;
        }
        if up {
            apex = cpp::max(apex, at(&pieces, b).position[2]);
        }
    }
    let expected = r + e * e * (1.0 - r);
    println!(
        "algae dropped from 1 m: rebound apex {:.3} m (e^2 h + r = {:.3} m)",
        apex, expected
    );
    near!(apex, expected, 0.01, "bounce matches the restitution");

    // Rolled at 2 m/s on carpet: rolls (no sliding) and slows by rolling resistance.
    let mut roll = CylinderPieces::default();
    let c = roll.spawn_ball_on_floor(0.0, 0.0);
    roll.get(c).velocity = [2.0, 0.0, 0.0];
    roll.get(c).angular_velocity = [0.0, 2.0 / r, 0.0];
    run(&mut roll, 1.0);
    let big_b = at(&roll, c);
    let slip = big_b.velocity[0] - big_b.angular_velocity[1] * r;
    println!(
        "algae rolled at 2 m/s: {:.2} m/s after 1 s (slip {:.4} m/s), on the floor at z {:.4}",
        big_b.velocity[0], slip, big_b.position[2]
    );
    assert!(
        big_b.velocity[0] > 1.0 && big_b.velocity[0] < 2.0,
        "rolling resistance slows it, not friction: {:.3}",
        big_b.velocity[0]
    );
    assert!(slip.abs() < 0.01, "rolls without slipping: {:.4}", slip);
    near!(big_b.position[2], r, 1e-3, "on the carpet");
}

struct CradleResult {
    start: Vec3,
    end: Vec3,
    asleep: bool,
    state: CylinderState,
}

/// Settle a low reef algae, then run `disturb` (per step, after settling) and settle again.
fn cradle(
    mut disturb: impl FnMut(&mut CylinderPieces, i32, Vec3),
    disturb_seconds: f64,
) -> CradleResult {
    let mut pieces = CylinderPieces::default();
    add_reef_face(&mut pieces);
    let b = pieces.spawn_ball([0.76, 0.0, 0.95], ZERO, ZERO);
    run(&mut pieces, 1.0);
    let mut out = CradleResult {
        start: ZERO,
        end: ZERO,
        asleep: false,
        state: CylinderState::Removed,
    };
    out.start = at(&pieces, b).position;
    out.asleep = at(&pieces, b).asleep;
    let steps = (disturb_seconds / DT) as i32;
    for k in 0..steps {
        disturb(&mut pieces, k, out.start);
        pieces.step(DT, None, None);
    }
    run(&mut pieces, 2.0);
    out.end = at(&pieces, b).position;
    out.state = at(&pieces, b).state;
    out
}

/// A 2 cm-thick vertical plate sweeping across the face (along y) at 0.5 m/s, overlapping the ball by `depth`.
fn scrape(depth: f64) -> impl FnMut(&mut CylinderPieces, i32, Vec3) {
    let mut plate = -1;
    move |pieces: &mut CylinderPieces, k: i32, ball: Vec3| {
        if k == 0 {
            let outer = ball[0] + pieces.params().sphere.radius;
            let p = MechanismCollider {
                robot_frame: false,
                outline: vec![
                    [outer - depth, ball[2] - 0.25],
                    [outer + 0.4, ball[2] - 0.25],
                    [outer + 0.4, ball[2] + 0.25],
                    [outer - depth, ball[2] + 0.25],
                ],
                width: 0.02,
                position: [0.0, -0.6, 0.0],
                velocity: [0.0, 0.5, 0.0],
                max_force: 300.0,
                ..Default::default()
            };
            plate = pieces.add_collider(p);
        }
        let p = pieces.collider(plate);
        p.position[1] += 0.5 * DT;
        if p.position[1] > 0.6 {
            p.enabled = false;
        }
    }
}

/// A plate under the ball's outer half rising `lift` at 0.5 m/s, holding 0.2 s, then dropping away.
fn lift(lift: f64) -> impl FnMut(&mut CylinderPieces, i32, Vec3) {
    let mut plate = -1;
    let mut z0 = 0.0;
    move |pieces: &mut CylinderPieces, k: i32, ball: Vec3| {
        if k == 0 {
            z0 = ball[2] - pieces.params().sphere.radius - 0.002;
            let p = MechanismCollider {
                robot_frame: false,
                outline: vec![[0.60, -0.03], [1.0, -0.03], [1.0, 0.0], [0.60, 0.0]],
                width: 0.25, // fits between the branches
                position: [0.0, 0.0, z0],
                max_force: 300.0,
                ..Default::default()
            };
            plate = pieces.add_collider(p);
        }
        let p = pieces.collider(plate);
        let t = k as f64 * DT;
        let rise = lift / 0.5;
        if t < rise {
            p.velocity = [0.0, 0.0, 0.5];
            p.position[2] = z0 + 0.5 * (t + DT);
        } else if t < rise + 0.2 {
            p.velocity = [0.0, 0.0, 0.0];
        } else {
            p.velocity = [0.0, 0.0, -0.5];
            p.position[2] -= 0.5 * DT;
            if p.position[2] < z0 - 0.3 {
                p.enabled = false;
            }
        }
    }
}

#[test]
fn reef_cradle() {
    let still = cradle(|_, _, _| {}, 0.0);
    println!(
        "reef algae settles at r {:.3} m, z {:.3} m (y {:.4}), asleep {}",
        still.start[0], still.start[2], still.start[1], still.asleep
    );
    assert!(still.asleep, "the cradled algae sleeps");
    assert!(
        still.start[2] > 0.85 && still.start[2] < 1.0 && still.start[1].abs() < 1e-3,
        "between the L2 and L3 arms"
    );
    assert!(
        vec::norm(vec::sub(still.end, still.start)) < 1e-3,
        "stays put: moved {:.4} m",
        vec::norm(vec::sub(still.end, still.start))
    );

    {
        let mut high = CylinderPieces::default();
        add_reef_face(&mut high);
        let b = high.spawn_ball([0.76, 0.0, 1.35], ZERO, ZERO);
        run(&mut high, 3.0);
        let h = at(&high, b);
        println!(
            "high reef algae (L3-L4) settles at r {:.3} m, z {:.3} m, asleep {}",
            h.position[0], h.position[2], h.asleep
        );
        assert!(
            h.asleep && h.position[2] > 1.25 && h.position[2] < 1.45,
            "the high algae rests between the L3 and L4 arms"
        );
    }
    for depth in [0.01, 0.06] {
        let s = cradle(scrape(depth), 2.6);
        let moved = vec::norm(vec::sub(s.end, s.start));
        println!(
            "plate scraping across the face {:.0} cm deep (300 N): algae moved {:.4} m",
            depth * 100.0,
            moved
        );
        assert!(moved < 0.01, "a scrape leaves it wedged: {:.4} m", moved);
    }
    let small = cradle(lift(0.01), 1.0);
    let mid = cradle(lift(0.06), 1.0);
    let big = cradle(lift(0.12), 1.0);
    println!(
        "lifted from below: 1 cm -> back at r {:.3} z {:.3}; 6 cm -> r {:.3} z {:.3}; 12 cm -> off at ({:.2}, {:.2}, {:.3})",
        small.end[0], small.end[2], mid.end[0], mid.end[2], big.end[0], big.end[1], big.end[2]
    );
    assert!(
        vec::norm(vec::sub(small.end, small.start)) < 0.01,
        "a 1 cm bump: it settles back"
    );
    assert!(
        big.end[2] < CylinderParams::default().sphere.radius + 0.01 && big.end[0] > 0.9,
        "lifted 12 cm it rolls out and falls to the carpet"
    );
    let _ = (small.state, mid.state, big.state);
}

#[test]
fn rides_standing_coral() {
    let mut pieces = CylinderPieces::default();
    let p = *pieces.params();
    let coral = pieces.spawn_standing(2.0, 2.0, 0.0);
    let ball = pieces.spawn_ball([2.0, 2.0, p.length + p.sphere.radius], ZERO, ZERO);
    run(&mut pieces, 1.5);
    let on = at(&pieces, ball).position;
    println!(
        "algae staged on a standing coral: centre z {:.4} m (expected {:.4}), coral state {:?}, both asleep {} {}",
        on[2],
        p.length + p.sphere.radius,
        at(&pieces, coral).state,
        at(&pieces, ball).asleep,
        at(&pieces, coral).asleep
    );
    near!(
        on[2],
        p.length + p.sphere.radius,
        2e-3,
        "rests on the coral's top"
    );
    assert!(
        at(&pieces, coral).state == CylinderState::Standing,
        "the coral stays standing under it"
    );
    assert!(at(&pieces, ball).asleep, "sleeps there");
    // Knock the coral over: a push near its base.
    pieces.apply_impulse(coral, [2.0 - p.radius, 2.0, 0.04], [0.9, 0.0, 0.0]);
    run(&mut pieces, 3.0);
    let big_b = at(&pieces, ball);
    println!(
        "coral knocked over: coral state {:?}, algae falls to z {:.3} at ({:.2}, {:.2})",
        at(&pieces, coral).state,
        big_b.position[2],
        big_b.position[0],
        big_b.position[1]
    );
    assert!(
        at(&pieces, coral).state == CylinderState::Lying,
        "the coral lies down"
    );
    assert!(
        big_b.position[2] < p.length,
        "the algae comes down with it: z {:.3}",
        big_b.position[2]
    );
}

#[test]
fn lands_on_lying_coral() {
    let mut pieces = CylinderPieces::default();
    let p = *pieces.params();
    let coral = pieces.spawn_lying(1.0, 1.0, 0.0); // axis along x
    let ball = pieces.spawn_ball([1.05, 1.0, 1.0], ZERO, ZERO);
    let mut max_coral_speed: f64 = 0.0;
    for _ in 0..4000 {
        pieces.step(DT, None, None);
        max_coral_speed = cpp::max(max_coral_speed, vec::norm(at(&pieces, coral).velocity));
    }
    let big_b = at(&pieces, ball);
    println!(
        "algae dropped on a lying coral: ends at ({:.2}, {:.2}, {:.3}); the coral moved up to {:.2} m/s",
        big_b.position[0], big_b.position[1], big_b.position[2], max_coral_speed
    );
    assert!(max_coral_speed > 0.05, "the impact moves the coral");
    assert!(
        big_b.position[2] > p.sphere.radius - 1e-3
            && big_b.position[2] < 2.0 * p.radius + p.sphere.radius + 1e-3,
        "it ends on the coral or the carpet beside it"
    );
    assert!(
        at(&pieces, coral).state != CylinderState::Removed && big_b.state != CylinderState::Removed,
        "nothing explodes"
    );
}

#[test]
fn pinched_by_force_limited_plate() {
    let mut pieces = CylinderPieces::default();
    let mut rig = Rig::new();
    rig.set_pose(1.0, 2.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let r = pieces.params().sphere.radius;
    let ball = pieces.spawn_ball_on_floor(1.0 + 0.42 + r + 0.05, 2.0);
    let cx = 0.42 + r + 0.05;
    let plate = MechanismCollider {
        robot,
        max_force: 150.0,
        outline: vec![
            [cx - 0.15, 0.0],
            [cx + 0.15, 0.0],
            [cx + 0.15, 0.02],
            [cx - 0.15, 0.02],
        ],
        width: 0.3,
        position: [0.0, 0.0, 2.0 * r + 0.03],
        ..Default::default()
    };
    let pl = pieces.add_collider(plate);
    let mut max_j: f64 = 0.0;
    let mut max_speed: f64 = 0.0;
    let mut max_tilt: f64 = 0.0;
    let mut reported = false;
    let sim = rig.sim.clone();
    rig.run(&drive(0.0, 0.0, 0.0), 0.8, None, None, || {
        let col = pieces.collider(pl);
        let moving = col.position[2] > r; // presses down to the ball's centre
        col.velocity = [0.0, 0.0, if moving { -1.0 } else { 0.0 }];
        col.position[2] = cpp::max(r, col.position[2] - if moving { DT } else { 0.0 });
        pieces.step(DT, None, None);
        max_j = cpp::max(max_j, vec::norm(pieces.last_robot_impulse(robot)));
        max_speed = cpp::max(max_speed, vec::norm(at(&pieces, ball).velocity));
        let p3 = sim.borrow().pose3();
        max_tilt = cpp::max_of(&[max_tilt, p3.roll.abs(), p3.pitch.abs()]);
        for c in pieces.last_contacts_with(CylinderContactSource::Collider, pl) {
            reported = reported || (c.piece == ball && c.robot == robot && c.limited);
        }
    });
    println!(
        "algae pinched into the carpet by a 150 N plate: max robot impulse {:.4} N s/step, ball {:.2} m/s, tilt {:.2} deg",
        max_j,
        max_speed,
        max_tilt * 180.0 / PI
    );
    assert!(
        max_j <= 150.0 * DT * (1.0 + 1e-9),
        "robot impulse within maxForce dt: {:.4}",
        max_j
    );
    assert!(
        max_speed < 3.0,
        "squeezed, not launched: {:.2} m/s",
        max_speed
    );
    assert!(max_tilt < 0.02, "the robot does not tip");
    assert!(
        reported,
        "the contact report names the plate, the ball and the robot, marked limited"
    );
}

#[test]
fn bumper_and_intake() {
    let mut pieces = CylinderPieces::default();
    let mut rig = Rig::new();
    rig.set_pose(1.0, 2.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let r = pieces.params().sphere.radius;
    let ball = pieces.spawn_ball_on_floor(2.2, 2.0);
    pieces.spawn_ball_on_floor(4.0, 3.5);
    let near = pieces.near_balls([2.2 - r - 0.03, 1.8, r], [2.2 - r - 0.03, 2.2, r], 0.05);
    println!(
        "intake query: {} ball(s) within 5 cm, nearest {} at {:.4} m",
        near.len(),
        if near.is_empty() { -1 } else { near[0].index },
        if near.is_empty() {
            0.0
        } else {
            near[0].distance
        }
    );
    assert!(
        near.len() == 1 && near[0].index == ball && (near[0].distance - 0.03).abs() < 1e-9,
        "only the ball in front, 3 cm away"
    );
    assert!(
        pieces
            .near([2.2 - r - 0.03, 1.8, r], [2.2 - r - 0.03, 2.2, r], 0.05)
            .is_empty(),
        "the coral query skips balls"
    );
    let mut impulse = 0.0;
    rig.run(&drive(1.0, 0.0, 0.0), 1.5, None, None, || {
        pieces.step(DT, None, None);
        impulse += pieces.last_robot_impulse(robot)[0].abs();
    });
    let front = rig.sim.borrow().pose().x + 0.42;
    println!(
        "bumper at 1 m/s: ball at x {:.2} (robot front {:.2}), impulse on the robot {:.3} N s",
        at(&pieces, ball).position[0],
        front,
        impulse
    );
    assert!(
        at(&pieces, ball).position[0] > front + r - 0.01,
        "pushed ahead of the bumper"
    );
    assert!(impulse > 0.3, "the robot feels it");
    assert!(
        pieces.ball_positions(true).len() == 2 && pieces.poses(true).is_empty(),
        "logging: two ball positions, no coral poses"
    );
}

fn mixed(mut trace: Option<&mut Vec<f64>>) -> f64 {
    let mut pieces = CylinderPieces::default();
    add_reef_face(&mut pieces);
    let mut rig = Rig::new();
    rig.set_pose(2.0, 0.0, PI);
    pieces.add_robot(Some(rig.sim.clone()));
    pieces.spawn_ball([0.76, 0.0, 0.95], ZERO, ZERO);
    for i in 0..6 {
        pieces.spawn_lying(
            1.2 + 0.3 * i as f64,
            0.4 * (i % 3) as f64 - 0.4,
            0.5 * i as f64,
        );
    }
    pieces.spawn_standing(1.6, -0.9, 0.0);
    let top = pieces.params().length + pieces.params().sphere.radius;
    pieces.spawn_ball([1.6, -0.9, top], ZERO, ZERO);
    pieces.spawn_ball([2.5, 0.6, 0.6], ZERO, ZERO);
    rig.run(&drive(-0.8, 0.2, 0.3), 2.0, None, None, || {
        pieces.step(DT, None, None);
        if let Some(trace) = trace.as_deref_mut() {
            for c in pieces.pieces() {
                trace.extend_from_slice(&[
                    c.position[0],
                    c.position[1],
                    c.position[2],
                    c.velocity[0],
                ]);
            }
        }
    });
    0.0
}

#[test]
fn determinism() {
    let mut a = Vec::new();
    let mut b = Vec::new();
    mixed(Some(&mut a));
    mixed(Some(&mut b));
    assert!(
        !a.is_empty()
            && a.len() == b.len()
            && a.iter().zip(&b).all(|(x, y)| x.to_bits() == y.to_bits()),
        "identical mixed coral/algae runs are bit-identical"
    );
}

//! Cylinder game pieces (2025 coral): resting stably, tipping when pushed high, sliding when
//! pushed low, rolling across the axis vs sliding along it, a bumper pushing one, walls and
//! prisms stopping them, stacking, the intake query and hold/release, 20 pieces under a time
//! budget, and determinism. Port of Mayhem's `tests/sim_cylinders_test.cpp` (same numbers; the
//! time budget is printed, not asserted).

// Jaw indices mirror the C++ loops.
#![allow(clippy::needless_range_loop)]

use std::cell::RefCell;
use std::rc::Rc;

use mayhem_game::cylinder_pieces::*;
use mayhem_sim::cpp;
use mayhem_sim::swerve::vec::{self, Quat};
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

fn run(pieces: &mut CylinderPieces, seconds: f64, obstacles: Option<&Obstacles>) {
    let steps = (seconds / DT + 0.5) as i32;
    for _ in 0..steps {
        pieces.step(DT, None, obstacles);
    }
}

fn at(p: &CylinderPieces, i: i32) -> Cylinder {
    p.pieces()[i as usize]
}

fn tilt(c: &Cylinder) -> f64 {
    cpp::clamp(c.axis()[2].abs(), 0.0, 1.0).acos()
}

fn pose(position: Vec3, orientation: Quat) -> CylinderPose {
    CylinderPose {
        position,
        orientation,
    }
}

#[test]
fn rests_stably() {
    let mut pieces = CylinderPieces::default();
    let s = pieces.spawn_standing(1.0, 1.0, 0.3);
    let l = pieces.spawn_lying(2.0, 1.0, 0.7);
    let s0 = at(&pieces, s).position;
    let l0 = at(&pieces, l).position;
    run(&mut pieces, 2.0, None);
    let big_s = at(&pieces, s);
    let big_l = at(&pieces, l);
    let ds = vec::norm(vec::sub(big_s.position, s0));
    let dl = vec::norm(vec::sub(big_l.position, l0));
    println!(
        "at rest 2 s: standing moved {:.2} mm (z {:.4}, tilt {:.3} deg), lying moved {:.2} mm (z {:.4}), asleep {} {}",
        ds * 1e3,
        big_s.position[2],
        tilt(&big_s) * 180.0 / PI,
        dl * 1e3,
        big_l.position[2],
        big_s.asleep,
        big_l.asleep
    );
    assert!(
        big_s.state == CylinderState::Standing && big_l.state == CylinderState::Lying,
        "states: {:?} {:?}",
        big_s.state,
        big_l.state
    );
    assert!(ds < 1e-3 && dl < 1e-3, "no drift: {} {} m", ds, dl);
    near!(
        big_s.position[2],
        pieces.params().length / 2.0,
        1e-3,
        "standing on its end"
    );
    near!(
        big_l.position[2],
        pieces.params().radius,
        1e-3,
        "lying on its side"
    );
    assert!(big_s.asleep && big_l.asleep, "pieces at rest go to sleep");
}

#[test]
fn drop_and_bounce() {
    let mut pieces = CylinderPieces::default();
    let i = pieces.spawn(
        &pose([0.0, 0.0, 1.0], vec::from_euler(0.0, 0.0, 0.4)),
        ZERO,
        ZERO,
    );
    assert!(
        at(&pieces, i).state == CylinderState::Flying,
        "spawned in the air: Flying"
    );
    let mut apex: f64 = 0.0;
    let mut hit = false;
    for _ in 0..2000 {
        pieces.step(DT, None, None);
        let c = at(&pieces, i);
        if c.velocity[2] > 0.0 {
            hit = true;
        }
        if hit {
            apex = cpp::max(apex, c.position[2]);
        }
    }
    let r = pieces.params().radius;
    let e = pieces.params().floor_restitution;
    let expected = r + e * e * (1.0 - r);
    println!(
        "dropped flat from 1 m: rebound apex {:.4} m (e^2 h + r = {:.4} m), ends {:?} at z {:.4}",
        apex,
        expected,
        at(&pieces, i).state,
        at(&pieces, i).position[2]
    );
    near!(apex, expected, 0.01, "restitution 0.2 rebound");
    assert!(
        at(&pieces, i).state == CylinderState::Lying,
        "comes to rest lying"
    );
}

/// Pushes a standing coral with a horizontal capsule at height z moving +x at 0.5 m/s for 0.6 s.
struct PushResult {
    tilt: f64,
    base_slide: f64,
    top_x: f64,
    push_tilt: f64,
    push_slide: f64,
    state: CylinderState,
}
/// C++ default: speed = 0.5.
fn push_standing(z: f64, speed: f64) -> PushResult {
    let mut pieces = CylinderPieces::default();
    let i = pieces.spawn_standing(2.0, 2.0, 0.0);
    run(&mut pieces, 0.1, None);
    let mut rod = MechanismCollider {
        name: "rod".into(),
        shape: ColliderShape::Capsule,
        robot_frame: false,
        radius: 0.02,
        ..Default::default()
    };
    let r = pieces.params().radius;
    rod.a = [0.0, -0.3, 0.0];
    rod.b = [0.0, 0.3, 0.0];
    rod.position = [2.0 - r - rod.radius - 0.005, 2.0, z];
    rod.velocity = [speed, 0.0, 0.0];
    let c = pieces.add_collider(rod);
    let mut push_tilt: f64 = 0.0;
    let mut push_slide = 0.0;
    for k in 0..2000 {
        if k < 600 {
            pieces.collider(c).position[0] += speed * DT;
        } else {
            pieces.collider(c).enabled = false;
        }
        pieces.step(DT, None, None);
        if k < 600 {
            push_tilt = cpp::max(push_tilt, tilt(&at(&pieces, i)));
            push_slide = at(&pieces, i).position[0] - 2.0;
        }
    }
    let p = at(&pieces, i);
    let a = p.axis();
    // The end nearest the floor is the base.
    let h = pieces.params().length / 2.0;
    let e0 = vec::add(p.position, vec::scale(a, h));
    let e1 = vec::sub(p.position, vec::scale(a, h));
    let base = if e0[2] < e1[2] { e0 } else { e1 };
    let top = if e0[2] < e1[2] { e1 } else { e0 };
    println!(
        "  (push at {:.2} m, {:.1} m/s: base at x {:.3}, top at x {:.3})",
        z, speed, base[0], top[0]
    );
    PushResult {
        tilt: tilt(&p),
        base_slide: (base[0] - 2.0).hypot(base[1] - 2.0),
        top_x: top[0],
        push_tilt,
        push_slide,
        state: p.state,
    }
}

#[test]
fn tipping() {
    let high = push_standing(0.27, 0.5);
    println!(
        "standing coral pushed at 0.27 m: tilt {:.1} deg, state {:?}, base moved {:.3} m, top end at x {:.3}",
        high.tilt * 180.0 / PI,
        high.state,
        high.base_slide,
        high.top_x
    );
    assert!(
        high.state == CylinderState::Lying && high.tilt > 1.4,
        "pushed at the top it falls over"
    );
    assert!(
        high.top_x > 2.1,
        "falls away from the push: top end at x {:.3}",
        high.top_x
    );
    // Pushed at the base it slides upright (a slight lean where the rod meets the lifted back rim);
    // when the push stops, carpet friction stops the base and it trips forward, as it should for
    // mu > r / h_cm (0.8 > 0.38).
    let low = push_standing(0.03, 0.5);
    println!(
        "standing coral pushed at 0.03 m: max tilt while pushed {:.1} deg, slid {:.3} m; after the push: tilt {:.1} deg, state {:?}",
        low.push_tilt * 180.0 / PI,
        low.push_slide,
        low.tilt * 180.0 / PI,
        low.state
    );
    assert!(
        low.push_tilt < 0.2,
        "pushed at the base it stays upright while pushed: {:.1} deg",
        low.push_tilt * 180.0 / PI
    );
    assert!(
        low.push_slide > 0.25,
        "and slides along: {:.3} m",
        low.push_slide
    );
    assert!(
        high.base_slide < 0.1,
        "pushed high it pivots on its base edge instead of sliding: {:.3} m",
        high.base_slide
    );
}

#[test]
fn roll_vs_slide() {
    // Lying along x. Kicked across its axis (+y) it skids, spins up and rolls; along it, it slides.
    let p = CylinderParams::default();
    let mut across = CylinderPieces::new(p);
    let mut along = CylinderPieces::new(p);
    let a = across.spawn_lying(1.0, 1.0, 0.0);
    let b = along.spawn_lying(1.0, 1.0, 0.0);
    across.get(a).velocity = [0.0, 1.0, 0.0];
    along.get(b).velocity = [1.0, 0.0, 0.0];
    let mut max_spin: f64 = 0.0;
    let mut rolling_speed = 0.0;
    for k in 0..4000 {
        across.step(DT, None, None);
        along.step(DT, None, None);
        let c = at(&across, a);
        let spin = vec::dot(c.angular_velocity, c.axis());
        if k == 300 {
            rolling_speed = c.velocity[1].abs() - spin.abs() * p.radius;
        }
        max_spin = cpp::max(max_spin, spin.abs());
    }
    let d_across = at(&across, a).position[1] - 1.0;
    let d_along = at(&along, b).position[0] - 1.0;
    let slide_closed = 1.0 / (2.0 * p.floor_friction * GRAVITY);
    println!(
        "kicked at 1 m/s: across the axis {:.3} m (max spin {:.1} rad/s, slip at 0.3 s {:.4} m/s), along the axis {:.3} m (mu g closed form {:.3} m)",
        d_across, max_spin, rolling_speed, d_along, slide_closed
    );
    near!(
        d_along,
        slide_closed,
        0.1 * slide_closed,
        "slides along its axis at mu g"
    );
    assert!(
        at(&along, b).angular_velocity[0].abs() < 0.05,
        "no roll when sliding along the axis"
    );
    assert!(
        d_across > 4.0 * d_along,
        "rolls much farther across its axis"
    );
    assert!(
        f64::abs(rolling_speed) < 0.01,
        "rolls without slipping: {:.4} m/s",
        rolling_speed
    );
    assert!(
        at(&across, a).axis()[0].abs() > 0.99,
        "keeps its heading while rolling"
    );
    // Rolling resistance stops it in a reasonable distance (the tube is hollow: about half the
    // energy is in spin).
    assert!(
        d_across < 3.0 && at(&across, a).state == CylinderState::Lying,
        "rolling resistance stops it: {:.2} m",
        d_across
    );
}

#[test]
fn bumper_pushes() {
    let mut pieces = CylinderPieces::default();
    let mut rig = Rig::new();
    rig.set_pose(1.0, 2.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let c = pieces.spawn_lying(2.0, 2.0, PI / 2.0); // across the robot's path
    let mut impulse = 0.0;
    let mut min_gap: f64 = 1.0;
    let sim = rig.sim.clone();
    rig.run(&drive(1.0, 0.0, 0.0), 2.0, None, None, || {
        pieces.step(DT, None, None);
        impulse += pieces.last_robot_impulse(robot)[0].abs();
        let front = sim.borrow().pose().x + 0.42;
        min_gap = cpp::min(
            min_gap,
            at(&pieces, c).position[0] - pieces.params().radius - front,
        );
    });
    let p = at(&pieces, c);
    let front = rig.sim.borrow().pose().x + 0.42;
    println!(
        "bumper at 1 m/s: coral at x {:.3} (robot front {:.3}), min gap {:.4} m, impulse on robot {:.3} N s, state {:?}",
        p.position[0], front, min_gap, impulse, p.state
    );
    assert!(
        p.position[0] > front + 0.04,
        "coral pushed ahead of the bumper"
    );
    assert!(
        min_gap > -0.005,
        "coral stays outside the bumper: {:.4} m",
        min_gap
    );
    assert!(
        impulse > 0.3,
        "the robot feels the coral: {:.3} N s",
        impulse
    );
    assert!(p.state == CylinderState::Lying, "still lying");
    // A robot spawned on top of a coral pushes it out without launching it.
    let mut under = CylinderPieces::default();
    let mut r2 = Rig::new();
    r2.set_pose(3.0, 3.0, 0.3);
    under.add_robot(Some(r2.sim.clone()));
    let u = under.spawn_lying(3.1, 3.0, 0.2);
    let mut fastest: f64 = 0.0;
    let brake: SwerveRequest = SwerveDriveBrake::default().into();
    r2.run(&brake, 1.0, None, None, || {
        under.step(DT, None, None);
        fastest = cpp::max(fastest, vec::norm(at(&under, u).velocity));
    });
    let pose = r2.sim.borrow().pose();
    let dx = at(&under, u).position[0] - pose.x;
    let dy = at(&under, u).position[1] - pose.y;
    let lu = pose.yaw.cos() * dx + pose.yaw.sin() * dy;
    let lv = -pose.yaw.sin() * dx + pose.yaw.cos() * dy;
    println!(
        "robot spawned on a coral: coral ends at robot-frame ({:.3}, {:.3}), fastest {:.2} m/s",
        lu, lv, fastest
    );
    assert!(
        lu.abs() > 0.42 || lv.abs() > 0.42,
        "pushed out from under the robot"
    );
    assert!(fastest < 4.0, "leaves gently: {:.2} m/s", fastest);
}

#[test]
fn walls_and_prisms() {
    let mut obstacles = Obstacles::new();
    obstacles.set_perimeter(0.0, 0.0, 3.0, 3.0, 0.0, 0.5, "perimeter");
    let mut pieces = CylinderPieces::default();
    let r = pieces.params().radius;
    // Rolling (axis along y) at 2 m/s toward the x = 3 wall.
    let c = pieces.spawn_lying(2.0, 1.5, PI / 2.0);
    pieces.get(c).velocity = [2.0, 0.0, 0.0];
    pieces.get(c).angular_velocity = [0.0, 2.0 / r, 0.0];
    let mut max_x: f64 = 0.0;
    let mut min_vx: f64 = 0.0;
    for _ in 0..3000 {
        pieces.step(DT, None, Some(&obstacles));
        max_x = cpp::max(max_x, at(&pieces, c).position[0]);
        min_vx = cpp::min(min_vx, at(&pieces, c).velocity[0]);
    }
    println!(
        "rolling into a wall at 2 m/s: max x {:.4} (wall at 3 - r = {:.4}), rebound {:.2} m/s, rests at x {:.3}",
        max_x,
        3.0 - r,
        min_vx,
        at(&pieces, c).position[0]
    );
    assert!(max_x < 3.0 - r + 0.002, "the wall stops it: {:.4}", max_x);
    assert!(
        min_vx < -0.1 && min_vx > -0.8,
        "bounces back softly: {:.2} m/s",
        min_vx
    );
    // Sliding axially into a reef-like hexagonal prism.
    let mut reef = Obstacles::new();
    let mut hex: Vec<Vec2> = Vec::new();
    for k in 0..6 {
        hex.push([
            5.0 + 0.8 * (k as f64 * PI / 3.0).cos(),
            2.0 + 0.8 * (k as f64 * PI / 3.0).sin(),
        ]);
    }
    reef.add_polygon("reef", hex, 0.0, 0.3);
    let mut hp = CylinderPieces::default();
    let s = hp.spawn_lying(3.6, 2.0, 0.0);
    hp.get(s).velocity = [3.0, 0.0, 0.0];
    let mut max_r: f64 = 0.0;
    for _ in 0..1500 {
        hp.step(DT, None, Some(&reef));
        max_r = cpp::max(max_r, at(&hp, s).position[0] + pieces.params().length / 2.0);
    }
    let corner = 5.0 - 0.8; // a vertex points at the coral
    println!(
        "sliding end-first into a hexagon's corner at x {:.3}: front end reached {:.4}, rests at {:.3}",
        corner,
        max_r,
        at(&hp, s).position[0] + pieces.params().length / 2.0
    );
    assert!(
        max_r < corner + 0.002 && max_r > corner - 0.03,
        "the prism stops it: {:.4}",
        max_r
    );
    // Dropped onto a box prism: rests on top; one hanging over the edge falls off.
    let mut table = Obstacles::new();
    table.add_box("table", 1.0, 1.0, 0.0, 0.6, 0.6, 0.0, 0.2);
    let mut tp = CylinderPieces::default();
    let on = tp.spawn(
        &pose([1.0, 1.0, 0.3], vec::from_euler(0.0, 0.0, 0.3)),
        ZERO,
        ZERO,
    );
    let off = tp.spawn(
        &pose([1.35, 0.8, 0.3], vec::from_euler(0.0, 0.0, 0.0)),
        ZERO,
        ZERO,
    ); // centre 5 cm past the edge
    run(&mut tp, 2.0, Some(&table));
    println!(
        "on a 0.2 m box: centred one at z {:.4}, overhanging one at z {:.4} (state {:?})",
        at(&tp, on).position[2],
        at(&tp, off).position[2],
        at(&tp, off).state
    );
    near!(
        at(&tp, on).position[2],
        0.2 + r,
        0.002,
        "rests on the box top"
    );
    assert!(
        at(&tp, off).position[2] < 0.15,
        "tips off the edge: z {:.3}",
        at(&tp, off).position[2]
    );
}

#[test]
fn stacking() {
    // Two lying side by side between blocks (PVC on PVC is slippery: without them the pair rolls
    // apart under the third), a third dropped onto the groove; another dropped across a fourth.
    let mut pieces = CylinderPieces::default();
    let r = pieces.params().radius;
    let mut blocks = Obstacles::new();
    blocks.add_box("left", 1.0, 1.0 - r - 0.05, 0.0, 0.5, 0.1, 0.0, 0.05);
    blocks.add_box(
        "right",
        1.0,
        1.0 + 3.0 * r + 0.05 + 0.002,
        0.0,
        0.5,
        0.1,
        0.0,
        0.05,
    );
    let b0 = pieces.spawn_lying(1.0, 1.0, 0.0);
    let b1 = pieces.spawn_lying(1.0, 1.0 + 2.0 * r + 0.002, 0.0);
    let top = pieces.spawn(
        &pose([1.0, 1.0 + r + 0.001, 0.2], vec::from_euler(0.0, 0.0, 0.0)),
        ZERO,
        ZERO,
    ); // onto the groove
    let cross = pieces.spawn(
        &pose([2.0, 1.0, 0.4], vec::from_euler(0.0, 0.0, PI / 2.0)),
        ZERO,
        ZERO,
    );
    pieces.spawn_lying(2.0, 1.0, 0.0);
    run(&mut pieces, 3.0, Some(&blocks));
    println!(
        "stacking: bottom pair at y {:.4}, {:.4}",
        at(&pieces, b0).position[1],
        at(&pieces, b1).position[1]
    );
    let groove_z = r + (4.0 * r * r - r * r).sqrt(); // resting on two touching tubes
    println!(
        "stacking: on the groove of two at z {:.4} (expected {:.4}), crosswise on one at z {:.4} (expected {:.4})",
        at(&pieces, top).position[2],
        groove_z,
        at(&pieces, cross).position[2],
        3.0 * r
    );
    near!(
        at(&pieces, top).position[2],
        groove_z,
        0.01,
        "rests on two others"
    );
    near!(
        at(&pieces, cross).position[2],
        3.0 * r,
        0.005,
        "rests crosswise on another"
    );
    let no_stack = CylinderParams {
        piece_contacts: false,
        ..Default::default()
    };
    let mut ghost = CylinderPieces::new(no_stack);
    ghost.spawn_lying(1.0, 1.0, 0.0);
    let g = ghost.spawn(
        &pose([1.0, 1.0, 0.4], vec::from_euler(0.0, 0.0, PI / 2.0)),
        ZERO,
        ZERO,
    );
    run(&mut ghost, 2.0, None);
    near!(
        at(&ghost, g).position[2],
        r,
        0.002,
        "pieceContacts off: pieces pass through each other"
    );
}

#[test]
fn intake_hook() {
    let mut pieces = CylinderPieces::default();
    let rig = Rig::new();
    rig.set_pose(1.0, 1.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let r = pieces.params().radius;
    let c = pieces.spawn_lying(1.8, 1.0, PI / 2.0);
    pieces.spawn_lying(3.0, 1.0, PI / 2.0);
    // Intake wheels: a segment across the front, 3 cm above the coral's top.
    let wa = [1.8, 0.8, 2.0 * r + 0.03];
    let wb = [1.8, 1.2, 2.0 * r + 0.03];
    let near = pieces.near(wa, wb, 0.05);
    println!(
        "intake query: {} within 5 cm, nearest {} at {:.4} m",
        near.len(),
        if near.is_empty() { -1 } else { near[0].index },
        if near.is_empty() {
            0.0
        } else {
            near[0].distance
        }
    );
    assert!(
        near.len() == 1 && near[0].index == c,
        "only the coral under the wheels"
    );
    near!(
        if near.is_empty() {
            0.0
        } else {
            near[0].distance
        },
        0.03,
        1e-4,
        "surface distance"
    );
    assert!(pieces.near(wa, wb, 0.02).is_empty(), "nothing within 2 cm");
    // Robot code takes it, carries it, lets go above the floor.
    pieces.hold(c, robot);
    assert!(
        pieces.held_count(robot) == 1
            && pieces.near(wa, wb, 2.0).len() == 1
            && pieces.near(wa, wb, 2.0)[0].index != c,
        "held pieces are not offered again"
    );
    let carried = pose([1.5, 1.0, 0.8], vec::from_euler(0.0, 0.3, 0.0));
    pieces.set_held_pose(c, &carried);
    run(&mut pieces, 0.5, None);
    near!(
        at(&pieces, c).position[2],
        0.8,
        1e-12,
        "held piece stays where the robot code put it"
    );
    assert!(
        pieces.poses(true).len() == 2 && pieces.poses(false).len() == 1,
        "Poses lists held pieces optionally"
    );
    pieces.release(c, &carried, [1.0, 0.0, 0.0], ZERO);
    assert!(
        at(&pieces, c).state == CylinderState::Flying,
        "released: Flying"
    );
    run(&mut pieces, 2.0, None);
    println!(
        "released at 0.8 m moving 1 m/s: rests at ({:.2}, {:.2}, {:.3}) state {:?}",
        at(&pieces, c).position[0],
        at(&pieces, c).position[1],
        at(&pieces, c).position[2],
        at(&pieces, c).state
    );
    assert!(
        at(&pieces, c).state == CylinderState::Lying && at(&pieces, c).position[0] > 1.6,
        "lands and settles"
    );
    // ApplyImpulse wakes and moves a sleeping piece.
    let sleeper = pieces.spawn_lying(4.0, 2.0, 0.0);
    run(&mut pieces, 1.0, None);
    assert!(at(&pieces, sleeper).asleep, "asleep before the pull");
    let point = at(&pieces, sleeper).position;
    pieces.apply_impulse(sleeper, point, [0.0, 0.3, 0.0]);
    run(&mut pieces, 0.2, None);
    assert!(
        at(&pieces, sleeper).position[1] > 2.02,
        "impulse pulls it: y {:.3}",
        at(&pieces, sleeper).position[1]
    );
}

#[test]
fn polygon_collider() {
    // An end-effector plate in front of the robot, registered in the robot frame, sweeps a coral.
    let mut pieces = CylinderPieces::default();
    let mut rig = Rig::new();
    rig.set_pose(1.0, 2.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let plate = MechanismCollider {
        name: "end effector".into(),
        robot,
        outline: vec![[0.42, 0.02], [0.62, 0.02], [0.62, 0.30], [0.42, 0.30]], // x-z, ahead of the bumper
        width: 0.4,
        ..Default::default()
    };
    pieces.add_collider(plate);
    let c = pieces.spawn_lying(2.0, 2.0, PI / 2.0);
    rig.run(&drive(0.8, 0.0, 0.0), 1.5, None, None, || {
        pieces.step(DT, None, None)
    });
    let front = rig.sim.borrow().pose().x + 0.62;
    println!(
        "end-effector plate: coral at x {:.3}, plate front at {:.3}",
        at(&pieces, c).position[0],
        front
    );
    assert!(
        at(&pieces, c).position[0] > front + pieces.params().radius - 0.005,
        "plate pushes the coral ahead of the bumper"
    );
}

#[test]
fn spinning_roller() {
    // A world-frame roller (capsule along y) resting on top of a lying coral. Spinning, its surface
    // drags the coral by friction (the collider's velocity field includes w x r); still, it doesn't.
    let run_roller = |spin: f64| {
        let mut pieces = CylinderPieces::default();
        let r = pieces.params().radius;
        let c = pieces.spawn_lying(0.0, 0.0, PI / 2.0); // axis along y
        let mut roller = MechanismCollider {
            name: "roller".into(),
            shape: ColliderShape::Capsule,
            robot_frame: false,
            radius: 0.025,
            ..Default::default()
        };
        roller.position = [0.0, 0.0, 2.0 * r + roller.radius - 0.004]; // squeezing the coral 4 mm
        roller.a = [0.0, -0.2, 0.0];
        roller.b = [0.0, 0.2, 0.0];
        roller.angular_velocity = [0.0, spin, 0.0]; // +y: the roller's underside moves toward -x
        roller.friction = 1.0;
        pieces.add_collider(roller);
        run(&mut pieces, 0.5, None);
        at(&pieces, c).position[0]
    };
    let moved = run_roller(60.0);
    let still = run_roller(0.0);
    println!(
        "spinning roller on a coral: moved it {:.3} m in 0.5 s (still roller: {:.4} m)",
        moved, still
    );
    assert!(
        moved < -0.05,
        "a spinning roller drives the coral: {:.3}",
        moved
    );
    assert!(
        still.abs() < 0.005,
        "a still roller only presses it: {:.4}",
        still
    );
}

struct PinchResult {
    /// largest |LastRobotImpulse| in one step, N*s
    max_impulse: f64,
    /// robot roll/pitch, rad
    max_tilt: f64,
    /// coral, m/s
    max_speed: f64,
    /// largest normal impulse LastContactsWith(Collider, plate) reported
    max_reported: f64,
    limited_seen: bool,
    reported_robot: bool,
    state: CylinderState,
}

/// A plate on the robot (robot frame) moves at 1 m/s through a coral's space, pinching it against
/// the carpet (standing coral ahead of the bumper) or the robot's own box top (coral lying on it).
fn pinch(on_robot_top: bool, max_force: f64, robot_max_force: f64) -> PinchResult {
    let cp = CylinderParams {
        robot_box_top_m: 0.25,
        robot_max_force,
        ..Default::default()
    };
    let mut pieces = CylinderPieces::new(cp);
    let mut rig = Rig::new();
    rig.set_pose(1.0, 2.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let r = cp.radius;
    let c = if on_robot_top {
        pieces.spawn_lying(1.0, 2.0, PI / 2.0)
    } else {
        pieces.spawn_standing(1.0 + 0.42 + 0.20, 2.0, cp.length)
    };
    if on_robot_top {
        pieces.place(
            c,
            &pose([1.0, 2.0, 0.25 + r], vec::from_euler(0.0, 0.0, PI / 2.0)),
        );
    }
    let x0 = if on_robot_top { -0.1 } else { 0.52 };
    let x1 = if on_robot_top { 0.1 } else { 0.72 };
    let z_start = if on_robot_top {
        0.25 + 2.0 * r + 0.05
    } else {
        cp.length + 0.05
    };
    let z_end = if on_robot_top { 0.25 + r } else { 0.10 };
    let plate = MechanismCollider {
        name: "end effector".into(),
        robot,
        max_force,
        outline: vec![[x0, 0.0], [x1, 0.0], [x1, 0.02], [x0, 0.02]],
        width: 0.35,
        position: [0.0, 0.0, z_start],
        ..Default::default()
    };
    let pl = pieces.add_collider(plate);
    let mut out = PinchResult {
        max_impulse: 0.0,
        max_tilt: 0.0,
        max_speed: 0.0,
        max_reported: 0.0,
        limited_seen: false,
        reported_robot: true,
        state: CylinderState::Lying,
    };
    let sim = rig.sim.clone();
    rig.run(&drive(0.0, 0.0, 0.0), 0.8, None, None, || {
        let col = pieces.collider(pl);
        let moving = col.position[2] > z_end;
        col.velocity = [0.0, 0.0, if moving { -1.0 } else { 0.0 }];
        col.position[2] = cpp::max(z_end, col.position[2] - if moving { DT } else { 0.0 });
        pieces.step(DT, None, None);
        out.max_impulse = cpp::max(out.max_impulse, vec::norm(pieces.last_robot_impulse(robot)));
        let p3 = sim.borrow().pose3();
        out.max_tilt = cpp::max_of(&[out.max_tilt, p3.roll.abs(), p3.pitch.abs()]);
        out.max_speed = cpp::max(out.max_speed, vec::norm(at(&pieces, c).velocity));
        for rep in pieces.last_contacts_with(CylinderContactSource::Collider, pl) {
            out.max_reported = cpp::max(out.max_reported, rep.normal_impulse);
            out.limited_seen = out.limited_seen || rep.limited;
            out.reported_robot = out.reported_robot && rep.robot == robot && rep.piece == c;
        }
    });
    out.state = at(&pieces, c).state;
    out
}

#[test]
fn force_limited_pinch() {
    let inf = f64::INFINITY;
    for top in [false, true] {
        let what = if top {
            "coral on the robot's box, plate from above"
        } else {
            "standing coral, plate pressing it into the carpet"
        };
        let rigid = pinch(top, inf, inf);
        let limit = 150.0;
        let robot_limit = if top { 300.0 } else { inf };
        let soft = pinch(top, limit, robot_limit);
        println!(
            "{}: rigid plate max {:.2} N s/step ({:.0} N), tilt {:.1} deg, coral {:.1} m/s; maxForce {:.0} N: max {:.3} N s/step, tilt {:.2} deg, coral {:.2} m/s, state {:?}, limited {}",
            what,
            rigid.max_impulse,
            rigid.max_impulse / DT,
            rigid.max_tilt * 180.0 / PI,
            rigid.max_speed,
            limit,
            soft.max_impulse,
            soft.max_tilt * 180.0 / PI,
            soft.max_speed,
            soft.state,
            soft.limited_seen
        );
        let bound = (limit + if top { robot_limit } else { 0.0 }) * DT * (1.0 + 1e-9);
        assert!(
            soft.max_impulse <= bound,
            "robot impulse within the force limits: {:.4} > {:.4} N s",
            soft.max_impulse,
            bound
        );
        assert!(
            soft.max_reported <= limit * DT * (1.0 + 1e-9),
            "plate's normal impulse within maxForce dt: {:.4}",
            soft.max_reported
        );
        assert!(
            soft.max_tilt < 0.02,
            "the robot does not tip: {:.3} rad",
            soft.max_tilt
        );
        assert!(
            soft.max_speed < 3.0,
            "the coral is squeezed, not launched: {:.2} m/s",
            soft.max_speed
        );
        assert!(
            soft.state != CylinderState::Removed && soft.state != CylinderState::Flying,
            "coral still on the field"
        );
        assert!(
            soft.limited_seen && soft.reported_robot,
            "contact report names the plate, the coral and the robot, marked limited"
        );
    }
}

#[test]
fn claw_on_same_robot() {
    // Two jaws on one robot close through a lying coral (across its axis) at 0.5 m/s each.
    // Returns (max impulse, max speed, gap).
    let run_claw = |max_force: f64| -> (f64, f64, f64) {
        let mut pieces = CylinderPieces::default();
        let mut rig = Rig::new();
        rig.set_pose(1.0, 2.0, 0.0);
        let robot = pieces.add_robot(Some(rig.sim.clone()));
        let c = pieces.spawn_lying(1.0 + 0.42 + 0.10, 2.0, 0.0); // axis along x, ahead of the bumper
        let mut jaw = [0i32; 2];
        for side in 0..2 {
            let j = MechanismCollider {
                name: if side != 0 { "left jaw" } else { "right jaw" }.into(),
                robot,
                max_force,
                outline: vec![[0.40, 0.0], [0.64, 0.0], [0.64, 0.12], [0.40, 0.12]],
                width: 0.02,
                position: [0.0, if side != 0 { 0.12 } else { -0.12 }, 0.0],
                ..Default::default()
            };
            jaw[side] = pieces.add_collider(j);
        }
        let mut max_impulse: f64 = 0.0;
        let mut max_speed: f64 = 0.0;
        rig.run(&drive(0.0, 0.0, 0.0), 0.6, None, None, || {
            for side in 0..2 {
                let j = pieces.collider(jaw[side]);
                let sign = if side != 0 { 1.0 } else { -1.0 };
                let y = j.position[1].abs();
                let moving = y > 0.02;
                j.velocity = [0.0, if moving { -0.5 * sign } else { 0.0 }, 0.0];
                j.position[1] = sign * cpp::max(0.02, y - if moving { 0.5 * DT } else { 0.0 });
            }
            pieces.step(DT, None, None);
            max_impulse = cpp::max(max_impulse, vec::norm(pieces.last_robot_impulse(robot)));
            max_speed = cpp::max(max_speed, vec::norm(at(&pieces, c).velocity));
        });
        let gap = 2.0 * (pieces.collider(jaw[0]).position[1].abs() - 0.01);
        (max_impulse, max_speed, gap)
    };
    let (rigid_j, rigid_v, _) = run_claw(f64::INFINITY);
    let (soft_j, soft_v, _) = run_claw(100.0);
    println!(
        "claw closing through a coral: rigid jaws max {:.2} N s/step, coral {:.1} m/s; 100 N jaws max {:.3} N s/step, coral {:.2} m/s",
        rigid_j, rigid_v, soft_j, soft_v
    );
    assert!(
        soft_j <= 2.0 * 100.0 * DT * (1.0 + 1e-9),
        "robot impulse within both jaws' limits: {:.4}",
        soft_j
    );
    assert!(
        soft_v < 3.0,
        "the coral is held or squeezed out, not launched: {:.2} m/s",
        soft_v
    );
}

/// A plate's face pushes a standing coral at height h at 0.5 m/s. `lean` (rad) tilts the face:
/// positive leans its top edge forward over the coral, negative leads with its bottom edge.
struct PlatePush {
    state: CylinderState,
    upright_slide: f64,
}
fn push_with_plate(lean: f64, h: f64) -> PlatePush {
    let mut pieces = CylinderPieces::default();
    let p = *pieces.params();
    let c = pieces.spawn_standing(2.0, 2.0, p.length);
    let s = lean.sin();
    let co = lean.cos();
    let len = 0.25;
    let mut a: Vec2 = [0.0, h];
    let mut b: Vec2 = if lean >= 0.0 {
        [-len * s, h - len * co]
    } else {
        [len * s, h + len * co]
    };
    if lean == 0.0 {
        // a 2 cm bar
        a = [0.0, h - 0.01];
        b = [0.0, h + 0.01];
    }
    let plate = MechanismCollider {
        robot_frame: false,
        friction: 0.5,
        outline: vec![a, b, [b[0] - 0.2, b[1]], [a[0] - 0.2, a[1]]],
        width: 0.3,
        position: [2.0 - p.radius - 0.05, 2.0, 0.0],
        velocity: [0.5, 0.0, 0.0],
        ..Default::default()
    };
    let id = pieces.add_collider(plate);
    let mut slide = 0.0;
    for k in 0..1500 {
        let col = pieces.collider(id);
        if k < 800 {
            col.position[0] += 0.5 * DT;
        } else {
            col.velocity = [0.0, 0.0, 0.0];
        }
        pieces.step(DT, None, None);
        if tilt(&at(&pieces, c)) < 0.2 {
            slide = at(&pieces, c).position[0] - 2.0;
        }
    }
    PlatePush {
        state: at(&pieces, c).state,
        upright_slide: slide,
    }
}

#[test]
fn plate_tips_standing_coral() {
    // A coral pushed above r / mu (7 cm for carpet at 0.8) pivots over its base edge; a bar or a
    // sloped face smaller than the coral tips it like a rod does, at the top included. (The hull
    // contact used to pick the bar's underside once the coral leaned 10 degrees and push it back
    // down onto its base, so it was carried along upright.)
    let mut tipped = 0;
    let mut cases = 0;
    for lean in [0.0, 0.35, 0.7, -0.35, -0.7] {
        for h in [0.15, 0.22, 0.28] {
            let r = push_with_plate(lean, h);
            cases += 1;
            tipped += (r.state == CylinderState::Lying) as i32;
            assert!(
                r.state == CylinderState::Lying,
                "face leaning {:.0} deg at {:.2} m tips the coral (state {:?})",
                lean * 180.0 / PI,
                h,
                r.state
            );
            assert!(
                r.upright_slide < 0.12,
                "and does not carry it along upright: {:.3} m",
                r.upright_slide
            );
        }
    }
    // Pushed at 4 cm (below r / mu) by a face pressing down on it, it slides upright.
    let low = push_with_plate(0.35, 0.04);
    println!(
        "standing coral pushed by bars and sloped faces at 0.15-0.28 m: {} of {} tip; at 0.04 m pressing down: slides {:.2} m upright",
        tipped, cases, low.upright_slide
    );
    assert!(
        low.state == CylinderState::Standing && low.upright_slide > 0.25,
        "pushed low it slides: {:.3} m",
        low.upright_slide
    );
}

/// An end effector made of `n` shapes, 0.9 m ahead of the robot's centre, comes down onto a lying coral.
struct ArmPress {
    max_force: f64,
    max_tilt: f64,
}
fn press_coral(n: i32, max_force: f64, shared: bool) -> ArmPress {
    let mut pieces = CylinderPieces::default();
    let mut rig = Rig::new();
    rig.set_pose(1.0, 2.0, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    pieces.spawn_lying(1.9, 2.0, PI / 2.0);
    let mut ids = Vec::new();
    for i in 0..n {
        let w = 0.30 / n as f64;
        let c = MechanismCollider {
            robot,
            max_force,
            force_group: if shared { 0 } else { -1 },
            outline: vec![[0.8, 0.0], [1.0, 0.0], [1.0, 0.05], [0.8, 0.05]],
            width: w,
            position: [0.0, -0.15 + w / 2.0 + i as f64 * w, 0.5],
            ..Default::default()
        };
        ids.push(pieces.add_collider(c));
    }
    let mut out = ArmPress {
        max_force: 0.0,
        max_tilt: 0.0,
    };
    let sim = rig.sim.clone();
    rig.run(&drive(0.0, 0.0, 0.0), 1.5, None, None, || {
        for &id in &ids {
            let c = pieces.collider(id);
            let moving = c.position[2] > 0.0;
            c.velocity = [0.0, 0.0, if moving { -0.5 } else { 0.0 }];
            c.position[2] = cpp::max(0.0, c.position[2] - if moving { 0.5 * DT } else { 0.0 });
        }
        pieces.step(DT, None, None);
        out.max_force = cpp::max(
            out.max_force,
            vec::norm(pieces.last_robot_impulse(robot)) / DT,
        );
        let p3 = sim.borrow().pose3();
        out.max_tilt = cpp::max_of(&[out.max_tilt, p3.roll.abs(), p3.pitch.abs()]);
    });
    out
}

#[test]
fn shared_force_budget() {
    // The 68 kg reference robot (wheels 0.26 m from its centre) is lifted at the front by a push
    // up at 0.9 m of more than m g a / (0.9 + a) = 151 N. An arm of three shapes limited to 100 N
    // each pushes with up to 300 N; sharing one budget (forceGroup) it pushes with 100 N in all.
    let each = press_coral(3, 100.0, false);
    let shared = press_coral(3, 100.0, true);
    let one = press_coral(1, 100.0, false);
    println!(
        "arm of 3 shapes at 100 N pressing a lying coral 0.9 m out: separate budgets {:.0} N on the robot, tilt {:.1} deg; shared budget {:.0} N, tilt {:.2} deg; one shape {:.0} N, tilt {:.2} deg",
        each.max_force,
        each.max_tilt * 180.0 / PI,
        shared.max_force,
        shared.max_tilt * 180.0 / PI,
        one.max_force,
        one.max_tilt * 180.0 / PI
    );
    assert!(
        each.max_force > 200.0 && each.max_tilt > 0.05,
        "separate budgets add up and lift the robot: {:.0} N, {:.3} rad",
        each.max_force,
        each.max_tilt
    );
    assert!(
        shared.max_force <= 100.0 * (1.0 + 1e-9),
        "a shared budget caps the whole arm: {:.1} N",
        shared.max_force
    );
    assert!(
        shared.max_tilt < 0.01 && one.max_tilt < 0.01,
        "below the lifting force the robot stays down: {:.4}, {:.4} rad",
        shared.max_tilt,
        one.max_tilt
    );
    assert!(
        one.max_force <= 100.0 * (1.0 + 1e-9),
        "one shape within its limit: {:.1} N",
        one.max_force
    );
    // Above the lifting force the front does come up, as far as the coral under the arm holds it.
    let strong = press_coral(1, 200.0, false);
    println!(
        "one shape at 200 N (above the 151 N lifting force): {:.0} N, tilt {:.1} deg",
        strong.max_force,
        strong.max_tilt * 180.0 / PI
    );
    assert!(
        strong.max_force <= 200.0 * (1.0 + 1e-9),
        "reaction within maxForce: {:.1} N",
        strong.max_force
    );
    assert!(
        strong.max_tilt > 0.05 && strong.max_tilt < 0.15,
        "lifts onto the coral and no further: {:.3} rad",
        strong.max_tilt
    );
}

#[test]
fn robot_frame_placement() {
    // A world-frame collider placed with SetFromRobotFrame behaves exactly like a robotFrame one.
    let run_plate = |helper: bool| -> Vec3 {
        let mut pieces = CylinderPieces::default();
        let mut rig = Rig::new();
        rig.set_pose(1.0, 2.0, 0.0);
        let robot = pieces.add_robot(Some(rig.sim.clone()));
        let c = pieces.spawn_lying(2.2, 2.1, PI / 2.0);
        let plate = MechanismCollider {
            robot,
            outline: vec![[0.42, 0.02], [0.62, 0.02], [0.62, 0.30], [0.42, 0.30]],
            width: 0.4,
            position: [0.0, 0.0, 0.01],
            velocity: [0.1, 0.0, 0.0],
            ..Default::default()
        };
        let pl = pieces.add_collider(plate);
        let sim = rig.sim.clone();
        rig.run(&drive(0.8, 0.0, 0.5), 1.5, None, None, || {
            if helper {
                pieces.collider(pl).set_from_robot_frame(
                    &sim.borrow(),
                    [0.0, 0.0, 0.01],
                    Quat::default(),
                    [0.1, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                );
            }
            pieces.step(DT, None, None);
        });
        at(&pieces, c).position
    };
    let a = run_plate(false);
    let b = run_plate(true);
    println!(
        "SetFromRobotFrame vs robotFrame: coral ends {:.6} apart",
        vec::norm(vec::sub(a, b))
    );
    assert!(
        vec::norm(vec::sub(a, b)) < 1e-9,
        "same result as a robot-frame collider"
    );
}

fn many(trace: Option<&mut Vec<f64>>) -> f64 {
    let mut obstacles = Obstacles::new();
    obstacles.set_perimeter(0.0, 0.0, 8.0, 6.0, 0.3, 0.5, "perimeter");
    let mut hex: Vec<Vec2> = Vec::new();
    for k in 0..6 {
        hex.push([
            4.0 + 0.8 * (k as f64 * PI / 3.0).cos(),
            3.0 + 0.8 * (k as f64 * PI / 3.0).sin(),
        ]);
    }
    obstacles.add_polygon("reef", hex, 0.0, 0.3);
    obstacles.add_box("station", 0.4, 0.4, PI / 4.0, 1.5, 0.3, 0.0, 1.0);
    let mut pieces = CylinderPieces::default();
    for i in 0..20 {
        let x = 1.2 + 0.35 * (i % 10) as f64;
        let y = if i < 10 { 1.3 } else { 4.7 };
        if i % 3 == 0 {
            pieces.spawn_standing(x, y, 0.0);
        } else {
            pieces.spawn(
                &pose(
                    [x, y, 0.2 + 0.05 * (i % 4) as f64],
                    vec::from_euler(0.1 * i as f64, 0.2, 0.3 * i as f64),
                ),
                [0.3 * ((i % 5) - 2) as f64, 0.0, 0.0],
                ZERO,
            );
        }
    }
    let mut rig = Rig::new();
    rig.set_pose(0.8, 1.3, 0.0);
    let robot = pieces.add_robot(Some(rig.sim.clone()));
    let plate = MechanismCollider {
        robot,
        outline: vec![[0.42, 0.02], [0.6, 0.02], [0.6, 0.3], [0.42, 0.3]],
        width: 0.4,
        ..Default::default()
    };
    pieces.add_collider(plate);
    let elevator = MechanismCollider {
        shape: ColliderShape::Capsule,
        robot,
        a: [0.1, 0.0, 0.2],
        b: [0.1, 0.0, 1.2],
        radius: 0.05,
        ..Default::default()
    };
    pieces.add_collider(elevator);
    let mut piece_time = 0.0;
    rig.run(&drive(2.0, 0.0, 0.4), 3.0, None, Some(&obstacles), || {
        let t0 = std::time::Instant::now();
        pieces.step(DT, None, Some(&obstacles));
        piece_time += t0.elapsed().as_secs_f64();
    });
    if let Some(trace) = trace {
        for c in pieces.pieces() {
            trace.extend_from_slice(&c.position);
            trace.extend_from_slice(&[
                c.orientation.w,
                c.orientation.x,
                c.orientation.y,
                c.orientation.z,
            ]);
        }
        let pose = rig.sim.borrow().pose3();
        trace.extend_from_slice(&[pose.x, pose.y, pose.yaw]);
    } else {
        let mut bad = 0;
        let mut standing = 0;
        for c in pieces.pieces() {
            for v in c.position {
                bad += (!v.is_finite()) as i32;
            }
            bad += (c.position[0] < 0.0
                || c.position[0] > 8.0
                || c.position[1] < 0.0
                || c.position[1] > 6.0) as i32;
            standing += (c.state == CylinderState::Standing) as i32;
        }
        println!(
            "20 coral + robot with plate and elevator plowing for 3 s: {:.1} us/step; {} standing; bad {}",
            piece_time / 3000.0 * 1e6,
            standing,
            bad
        );
        assert!(bad == 0, "all finite and on the field");
    }
    piece_time / 3000.0
}

#[test]
fn budget() {
    // The C++ asserts < 150 us per step in optimized builds; the port only reports it.
    let per_step = many(None);
    println!(
        "20 pieces per 1 ms step: {:.1} us (C++ budget 150 us, not asserted here)",
        per_step * 1e6
    );
}

#[test]
fn determinism() {
    let mut a = Vec::new();
    let mut b = Vec::new();
    many(Some(&mut a));
    many(Some(&mut b));
    assert!(
        a.len() == b.len() && a.iter().zip(&b).all(|(x, y)| x.to_bits() == y.to_bits()),
        "identical runs give bit-identical pieces and robot"
    );
}

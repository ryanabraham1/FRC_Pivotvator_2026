//! Game pieces: projectile range vs closed form, drag and Magnus, 500 balls at 1 kHz, robot
//! pushing and intaking, goals, determinism. Port of Mayhem's `tests/sim_pieces_test.cpp`.

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::Instant;

use mayhem_game::game_pieces::*;
use mayhem_sim::field::{Obstacles, Terrain, Vec3};
use mayhem_sim::swerve_requests::*;
use mayhem_sim::talonfx::{SlotGains, StaticSign, TalonFxConfig};
use mayhem_sim::{DcMotor, Rng, SwerveParams, SwerveSim, GRAVITY, PI};

const DT: f64 = 0.001;
/// C++ kSimOptimized (NDEBUG): timing checks only in optimized builds.
const SIM_OPTIMIZED: bool = !cfg!(debug_assertions);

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

// --- the reference robot (Mayhem's tests/sim_robot.hpp), shared with GamePieces ---------------

fn reference_params() -> SwerveParams {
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
        frame_clearance_m: 0.041,
        ..SwerveParams::default()
    }
}

/// A robot plus the Phoenix request emulator, stepped like a 50 Hz robot loop over 1 ms physics.
/// The robot is shared (`Rc<RefCell<..>>`) so GamePieces can push it (C++: `SwerveSim*`).
struct Rig {
    sim: Rc<RefCell<SwerveSim>>,
    requests: SwerveRequestEmulator,
    time: f64,
}

impl Rig {
    fn new() -> Self {
        let p = reference_params();
        let mut sim = SwerveSim::new(p.clone());
        let requests = SwerveRequestEmulator::new(DrivetrainConstants::from(&p, 5.23));
        let steer = SlotGains {
            k_p: 100.0,
            k_d: 0.5,
            k_s: 0.1,
            k_v: 2.33,
            static_sign: StaticSign::ClosedLoopSign,
            ..Default::default()
        };
        let drive = SlotGains {
            k_p: 0.1,
            k_v: 0.124,
            ..Default::default()
        };
        configure_like_phoenix(
            &mut sim,
            requests.constants(),
            &steer,
            &drive,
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
    fn set_pose(&self, x: f64, y: f64, yaw: f64) {
        self.sim.borrow_mut().set_pose(x, y, yaw, None);
    }
    /// Run `seconds` with `request` re-applied every 20 ms; on_ms is called after every 1 ms step
    /// (with the robot not borrowed, so it may step GamePieces).
    fn run_with(
        &mut self,
        request: &SwerveRequest,
        seconds: f64,
        terrain: Option<&Terrain>,
        obstacles: Option<&Obstacles>,
        mut on_ms: impl FnMut(),
    ) {
        let loops = (seconds / 0.02 + 0.5) as i32;
        for _ in 0..loops {
            {
                let mut sim = self.sim.borrow_mut();
                let params = SwerveRequestEmulator::params_from(&sim, self.time, 0.0, 1.0 / 250.0);
                self.requests.apply(request, &mut sim, params);
            }
            for _ in 0..20 {
                self.sim.borrow_mut().step(0.001, 12.5, terrain, obstacles);
                self.time += 0.001;
                on_ms();
            }
        }
    }
    fn run(
        &mut self,
        request: &SwerveRequest,
        seconds: f64,
        terrain: Option<&Terrain>,
        obstacles: Option<&Obstacles>,
    ) {
        self.run_with(request, seconds, terrain, obstacles, || {});
    }
}

fn drive(vx: f64, vy: f64, omega: f64) -> SwerveRequest {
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

// --- tests -------------------------------------------------------------------------------------

/// Horizontal distance until the ball first comes back down to its launch height.
fn range(p: BallParams, speed: f64, angle: f64, spin: Vec3) -> f64 {
    let mut pieces = GamePieces::new(p);
    let z0 = 1.0;
    let i = pieces.launch(
        [0.0, 0.0, z0],
        [speed * angle.cos(), 0.0, speed * angle.sin()],
        spin,
        -1,
    );
    let mut prev = pieces.balls()[0].position;
    for k in 0..10000 {
        pieces.step(DT, None, None);
        let x = pieces.get(i).position;
        if k > 10 && x[2] <= z0 && prev[2] > z0 {
            let t = (prev[2] - z0) / (prev[2] - x[2]); // interpolate the crossing
            return prev[0] + t * (x[0] - prev[0]);
        }
        prev = x;
    }
    -1.0
}

#[test]
fn projectiles() {
    let vacuum = BallParams {
        drag_cd: 0.0,
        magnus: 0.0,
        ..Default::default()
    };
    for angle in [30.0, 45.0, 60.0] {
        let a = angle * PI / 180.0;
        let v = 8.0;
        let closed = v * v * (2.0 * a).sin() / GRAVITY;
        let sim = range(vacuum, v, a, [0.0; 3]);
        println!("drag-free range at {angle:.0} deg, 8 m/s: {sim:.4} m (closed form {closed:.4})");
        near!(sim, closed, 1e-3, "drag-free range");
    }
    let air = BallParams::default(); // defaults: Cd 0.47, foam ball
    let with_drag = range(air, 8.0, PI / 4.0, [0.0; 3]);
    let backspin = range(air, 8.0, PI / 4.0, [0.0, -200.0, 0.0]); // backspin on a +x shot
    let topspin = range(air, 8.0, PI / 4.0, [0.0, 200.0, 0.0]);
    println!("with drag: {with_drag:.3} m; backspin: {backspin:.3} m; topspin: {topspin:.3} m");
    assert!(
        with_drag < 6.52 && with_drag > 3.0,
        "drag shortens the shot"
    );
    assert!(
        backspin > with_drag && topspin < with_drag,
        "Magnus: backspin lifts, topspin drops"
    );
}

#[test]
fn ground_and_bounce() {
    let mut pieces = GamePieces::new(BallParams::default());
    let i = pieces.spawn(0.0, 0.0, 2.0, [0.0; 3]); // dropped from 2 m
    let mut max_after_bounce: f64 = 0.0;
    let mut bounced = false;
    for _ in 0..3000 {
        pieces.step(DT, None, None);
        let b = pieces.get(i);
        if b.velocity[2] > 0.0 {
            bounced = true;
        }
        if bounced {
            max_after_bounce = max_after_bounce.max(b.position[2]);
        }
    }
    let r = pieces.params().radius;
    let e = pieces.params().restitution;
    // Drag makes the first rebound a little lower than e^2 (h - r).
    println!(
        "drop from 2 m: rebound apex {max_after_bounce:.3} m (drag-free e^2 h = {:.3} m)",
        r + e * e * (2.0 - r)
    );
    assert!(
        max_after_bounce < r + e * e * (2.0 - r) && max_after_bounce > r + 0.7 * e * e * (2.0 - r),
        "rebound height"
    );
    assert_eq!(
        pieces.get(i).state,
        PieceState::OnGround,
        "comes to rest on the ground"
    );
    // Rolling ball decelerates by rolling friction and stops.
    let j = pieces.spawn(0.0, 2.0, -1.0, [2.0, 0.0, 0.0]);
    for _ in 0..15000 {
        pieces.step(DT, None, None);
    }
    let expected = 4.0 / (2.0 * pieces.params().rolling_friction * GRAVITY);
    let xj = pieces.get(j).position[0];
    println!("rolling from 2 m/s: stopped after {xj:.2} m (rolling friction only {expected:.2} m)");
    assert!(xj < expected && xj > 0.6 * expected, "rolling distance");
    // Rolls down a ramp.
    let mut terrain = Terrain::default();
    terrain.add_ramp(5.0, 0.0, 0.0, 2.0, 1.0, 0.3, 0.0); // descends toward +x
    let mut p2 = GamePieces::new(BallParams::default());
    let k = p2.spawn(4.5, 0.0, -1.0, [0.0; 3]);
    let radius = p2.params().radius;
    p2.get_mut(k).position[2] = terrain.height(4.5, 0.0) + radius;
    for _ in 0..1000 {
        p2.step(DT, Some(&terrain), None);
    }
    // 8.5-degree slope: (5/7) g sin(theta) - rolling friction ~ 0.74 m/s^2 -> ~0.37 m in 1 s.
    near!(p2.get(k).position[0] - 4.5, 0.37, 0.05, "rolls downhill");
}

#[test]
fn many_balls() {
    let pieces = Rc::new(RefCell::new(GamePieces::new(BallParams::default())));
    let mut rng = Rng::new(7);
    for i in 0..500 {
        let x = 1.0 + 0.2 * (i % 40) as f64 + rng.uniform_range(-0.02, 0.02);
        let y = 1.0 + 0.2 * (i / 40) as f64;
        let vx = rng.uniform_range(-1.0, 1.0);
        let vy = rng.uniform_range(-1.0, 1.0);
        pieces.borrow_mut().spawn(x, y, -1.0, [vx, vy, 0.0]);
    }
    let mut obstacles = Obstacles::default();
    obstacles.set_perimeter(0.0, 0.0, 10.0, 5.0, 0.0, 0.5, "perimeter");
    let mut rig = Rig::new();
    rig.set_pose(0.6, 2.0, 0.0);
    pieces.borrow_mut().add_robot(rig.sim.clone());
    let t0 = Instant::now();
    let mut piece_time = 0.0;
    rig.run_with(&drive(2.5, 0.0, 0.0), 2.0, None, Some(&obstacles), || {
        let a = Instant::now();
        pieces.borrow_mut().step(DT, None, Some(&obstacles));
        piece_time += a.elapsed().as_secs_f64();
    });
    let total = t0.elapsed().as_secs_f64();
    println!(
        "500 balls + robot plowing through them for 2 s at 1 kHz: pieces {:.1} us/step, total {:.1} ms ({:.0}x real time)",
        piece_time / 2000.0 * 1e6,
        total * 1000.0,
        2.0 / total
    );
    if SIM_OPTIMIZED {
        assert!(
            piece_time / 2000.0 < 500e-6,
            "500 balls under 0.5 ms per 1 ms step: {:.1} us",
            piece_time / 2000.0 * 1e6
        );
    }
    // Physical sanity: all finite, none overlapping badly, none inside the robot.
    let mut bad = 0;
    let mut overlaps = 0;
    let pieces = pieces.borrow();
    let balls = pieces.balls();
    let r = pieces.params().radius;
    for i in 0..balls.len() {
        for c in balls[i].position {
            bad += (!c.is_finite()) as i32;
        }
        for j in i + 1..balls.len() {
            let d = (balls[i].position[0] - balls[j].position[0])
                .hypot(balls[i].position[1] - balls[j].position[1]);
            overlaps += (d < 2.0 * r * 0.8
                && (balls[i].position[2] - balls[j].position[2]).abs() < r)
                as i32;
        }
    }
    let rig_x = rig.sim.borrow().pose().x;
    println!(
        "after plowing: robot at x {rig_x:.2} moving {:.2} m/s; deep overlaps {overlaps}",
        rig.sim.borrow().field_velocity().vx
    );
    assert_eq!(bad, 0, "finite");
    assert!(
        overlaps < 10,
        "balls do not pile into each other: {overlaps}"
    );
    let mut empty = Rig::new();
    empty.set_pose(0.6, 2.0, 0.0);
    empty.run(&drive(2.5, 0.0, 0.0), 2.0, None, Some(&obstacles));
    let empty_x = empty.sim.borrow().pose().x;
    println!(
        "distance in 2 s: {:.3} m through balls, {:.3} m on an empty field",
        rig_x - 0.6,
        empty_x - 0.6
    );
    assert!(
        rig_x < empty_x - 0.01,
        "pushing balls costs the robot distance"
    );
}

#[test]
fn intake_and_goal() {
    let pieces = Rc::new(RefCell::new(GamePieces::new(BallParams::default())));
    let mut rig = Rig::new();
    rig.set_pose(1.0, 1.0, 0.0);
    let robot = pieces.borrow_mut().add_robot(rig.sim.clone());
    let captured = Rc::new(Cell::new(0));
    let counter = captured.clone();
    let zone = IntakeZone {
        robot,
        x_min: 0.42,
        x_max: 0.65,
        y_min: -0.3,
        y_max: 0.3,
        z_min: 0.0,
        z_max: 0.3,
        enabled: true,
        can_accept: can_accept(move |pieces| pieces.held_count(robot) < 2), // capacity 2
        on_intake: on_intake(move |_, _| counter.set(counter.get() + 1)),
        ..Default::default()
    };
    pieces.borrow_mut().add_intake(zone);
    for i in 0..3 {
        pieces
            .borrow_mut()
            .spawn(2.0 + 0.4 * i as f64, 1.0, -1.0, [0.0; 3]);
    }
    rig.run_with(&drive(1.5, 0.0, 0.0), 2.0, None, None, || {
        pieces.borrow_mut().step(DT, None, None)
    });
    let pieces_rc = pieces;
    let pieces = pieces_rc.borrow();
    println!(
        "intake: captured {}, held {}, third ball at x {:.2}",
        captured.get(),
        pieces.held_count(robot),
        pieces.get(2).position[0]
    );
    assert!(
        captured.get() == 2 && pieces.held_count(robot) == 2,
        "capacity respected"
    );
    assert!(
        pieces.get(2).state == PieceState::OnGround && pieces.get(2).position[0] > 2.8,
        "full robot pushes the third ball"
    );

    // Shoot one into a goal: falling into a 0.6 m cylinder whose top is at 1.8 m.
    let scored = Rc::new(Cell::new(-1));
    let s = scored.clone();
    let goal = GoalVolume {
        shape: Shape::Cylinder,
        cx: 4.5,
        cy: 1.0,
        radius: 0.3,
        z_min: 1.5,
        z_max: 1.8,
        on_score: on_score(move |_, ball, _| s.set(ball)),
        ..Default::default()
    };
    drop(pieces);
    pieces_rc.borrow_mut().add_goal(goal.clone());
    // Aim drag-free (the goal check is the test here, so no drag).
    let vacuum = BallParams {
        drag_cd: 0.0,
        ..Default::default()
    };
    let mut shooter = GamePieces::new(vacuum);
    shooter.add_goal(goal.clone());
    let ball = shooter.spawn(0.0, 0.0, 0.0, [0.0; 3]);
    shooter.set_held(ball, 0);
    let dx = 4.5 - 1.5;
    let vx = 4.0;
    let t = dx / vx;
    let z0 = 0.6;
    let z_target = 1.65;
    let vz = (z_target - z0 + 0.5 * GRAVITY * t * t) / t;
    shooter.launch_held(0, [1.5, 1.0, z0], [vx, 0.0, vz], [0.0; 3]);
    let s = scored.clone();
    shooter.goal(0).on_score = on_score(move |_, b, _| s.set(b));
    let mut k = 0;
    while k < 2000 && scored.get() < 0 {
        shooter.step(DT, None, None);
        k += 1;
    }
    println!(
        "shot into goal: scored ball {}, state {:?}",
        scored.get(),
        shooter.get(ball).state
    );
    assert!(
        scored.get() == ball && shooter.get(ball).state == PieceState::Scored,
        "goal scored while falling in"
    );
    // Rising through the same volume does not score.
    let mut up = GamePieces::new(vacuum);
    let wrong = Rc::new(Cell::new(-1));
    up.add_goal(goal);
    let w = wrong.clone();
    up.goal(0).on_score = on_score(move |_, b, _| w.set(b));
    up.launch([4.5, 1.0, 1.0], [0.0, 0.0, 3.0], [0.0; 3], -1);
    for _ in 0..200 {
        up.step(DT, None, None);
    }
    assert!(wrong.get() < 0, "upward pass does not score");
}

/// Regression: a robot teleported on top of game pieces settles on its wheels and the pieces
/// are pushed out from under it (pieces never hold a robot up).
#[test]
fn spawn_over_balls() {
    let mut pieces = GamePieces::new(BallParams::default());
    for i in 0..5 {
        for j in 0..5 {
            pieces.spawn(
                3.0 - 0.3 + 0.15 * i as f64,
                3.0 - 0.3 + 0.15 * j as f64,
                -1.0,
                [0.0; 3],
            );
        }
    }
    let mut rig = Rig::new();
    rig.set_pose(3.0, 3.0, 0.3);
    pieces.add_robot(rig.sim.clone());
    let (mut max_speed, mut max_tilt, mut max_z, mut max_ball_speed): (f64, f64, f64, f64) =
        (0.0, 0.0, 0.0, 0.0);
    let brake: SwerveRequest = SwerveDriveBrake::default().into();
    let sim = rig.sim.clone();
    rig.run_with(&brake, 2.0, None, None, || {
        pieces.step(DT, None, None);
        let s = sim.borrow();
        max_speed = max_speed.max(s.field_velocity().vx.hypot(s.field_velocity().vy));
        max_tilt = max_tilt.max(s.tilt_angle());
        max_z = max_z.max(s.pose3().z);
        for b in pieces.balls() {
            max_ball_speed = max_ball_speed.max(b.velocity[0].hypot(b.velocity[1]));
        }
    });
    let s = rig.sim.borrow();
    let mut load = 0.0;
    for i in 0..4 {
        load += s.module_normal_force(i);
    }
    let mut inside = 0;
    let pose = s.pose();
    for b in pieces.balls() {
        let dx = b.position[0] - pose.x;
        let dy = b.position[1] - pose.y;
        let u = pose.yaw.cos() * dx + pose.yaw.sin() * dy;
        let v = -pose.yaw.sin() * dx + pose.yaw.cos() * dy;
        inside += (u.abs() < 0.42 && v.abs() < 0.42) as i32;
    }
    println!(
        "robot spawned on 25 balls: robot max speed {max_speed:.3} m/s, max tilt {:.2} deg, max z {max_z:.4} m, wheel load {load:.0} N, \
         balls left inside {inside}, fastest ball {max_ball_speed:.2} m/s",
        max_tilt * 180.0 / PI
    );
    assert_eq!(
        inside, 0,
        "pieces pushed out from under the robot: {inside}"
    );
    assert!(
        max_speed < 0.3 && max_tilt < 0.03 && max_z < 0.01,
        "robot stays put and level"
    );
    assert!(
        load > 0.95 * 68.0 * GRAVITY,
        "robot rests on its wheels: {load:.0} N"
    );
    assert!(
        max_ball_speed < 6.0,
        "pieces leave gently: {max_ball_speed:.2}"
    );
}

/// A robot driving through 3 balls (asleep when `settle`): (held, third ball x, asleep before).
fn drive_through(p: BallParams, settle: bool) -> (i32, f64, usize) {
    let pieces = Rc::new(RefCell::new(GamePieces::new(p)));
    let mut rig = Rig::new();
    rig.set_pose(1.0, 1.0, 0.0);
    let robot = pieces.borrow_mut().add_robot(rig.sim.clone());
    let zone = IntakeZone {
        robot,
        x_min: 0.42,
        x_max: 0.65,
        y_min: -0.3,
        y_max: 0.3,
        z_min: 0.0,
        z_max: 0.3,
        enabled: true,
        can_accept: can_accept(move |pieces| pieces.held_count(robot) < 2),
        ..Default::default()
    };
    pieces.borrow_mut().add_intake(zone);
    for i in 0..3 {
        pieces
            .borrow_mut()
            .spawn(2.0 + 0.4 * i as f64, 1.0, -1.0, [0.0; 3]);
    }
    if settle {
        for _ in 0..300 {
            pieces.borrow_mut().step(DT, None, None);
        }
    }
    let asleep = pieces.borrow().asleep_count();
    rig.run_with(&drive(1.5, 0.0, 0.0), 2.0, None, None, || {
        pieces.borrow_mut().step(DT, None, None)
    });
    let pieces = pieces.borrow();
    (pieces.held_count(robot), pieces.get(2).position[0], asleep)
}

/// Sleep: resting balls cost nothing, and anything that touches one wakes it as if it never slept.
#[test]
fn sleep() {
    let sleepy = BallParams {
        sleep: true,
        sleep_speed: 0.01,
        ..Default::default()
    };
    // A field of resting balls falls asleep, and then a step costs next to nothing.
    let mut field = GamePieces::new(sleepy);
    for i in 0..20 {
        for j in 0..20 {
            field.spawn(1.0 + 0.2 * i as f64, 1.0 + 0.2 * j as f64, -1.0, [0.0; 3]);
        }
    }
    for _ in 0..300 {
        field.step(DT, None, None);
    }
    assert!(
        field.asleep_count() == 400 && field.awake_balls().is_empty(),
        "all 400 asleep: {}",
        field.asleep_count()
    );
    let start = Instant::now();
    for _ in 0..20000 {
        field.step(DT, None, None);
    }
    let seconds = start.elapsed().as_secs_f64();
    println!("sleep: 20 s of 400 resting balls in {seconds:.4} s");
    if SIM_OPTIMIZED {
        assert!(seconds < 0.02, "sleeping balls are free: {seconds:.4} s");
    }
    // A ball rolled into the corner of the grid wakes the one it hits, which moves away.
    let bowler = field.spawn(0.3, 1.0, -1.0, [2.0, 0.0, 0.0]);
    for _ in 0..500 {
        field.step(DT, None, None);
    }
    assert!(
        field.get(0).position[0] > 1.05,
        "the hit ball moved: {:.3}",
        field.get(0).position[0]
    );
    assert!(
        field.get(bowler).position[0] < 1.0,
        "the bowler bounced back: {:.3}",
        field.get(bowler).position[0]
    );

    // A robot driving through asleep balls: intake capacity and bumper pushes as when awake.
    let (awake_held, awake_x, none) = drive_through(BallParams::default(), false);
    let (held, x, asleep) = drive_through(sleepy, true);
    println!("sleep: robot through 3 sleeping balls: held {held}, third at {x:.3} (awake: {awake_held}, {awake_x:.3})");
    assert!(asleep == 3 && none == 0, "they were asleep: {asleep}");
    assert!(held == 2 && awake_held == 2, "intake takes sleeping balls");
    assert!(
        (x - awake_x).abs() < 0.05,
        "bumper pushes a sleeping ball the same: {x:.3} vs {awake_x:.3}"
    );
}

fn trace() -> Vec<f64> {
    let mut pieces = GamePieces::new(BallParams::default());
    let mut rng = Rng::new(42);
    for _ in 0..200 {
        let x = rng.uniform_range(0.5, 4.5);
        let y = rng.uniform_range(0.5, 4.5);
        let vx = rng.normal(0.0, 1.0);
        let vy = rng.normal(0.0, 1.0);
        pieces.spawn(x, y, -1.0, [vx, vy, 0.0]);
    }
    for _ in 0..20 {
        let vx = rng.normal(3.0, 1.0);
        let vy = rng.normal(0.0, 1.0);
        let vz = rng.uniform_range(2.0, 5.0);
        let wy = rng.normal(0.0, 50.0);
        pieces.launch([2.0, 2.0, 1.0], [vx, vy, vz], [0.0, wy, 0.0], -1);
    }
    let mut obstacles = Obstacles::default();
    obstacles.set_perimeter(0.0, 0.0, 5.0, 5.0, 0.0, 0.5, "perimeter");
    obstacles.add_cylinder("post", 2.5, 2.5, 0.2, 0.0, 2.0, 16);
    let mut rig = Rig::new();
    rig.set_pose(0.6, 2.5, 0.0);
    pieces.add_robot(rig.sim.clone());
    rig.run_with(&drive(2.0, 0.3, 0.5), 1.0, None, Some(&obstacles), || {
        pieces.step(DT, None, Some(&obstacles))
    });
    let mut out = Vec::new();
    for b in pieces.balls() {
        out.extend_from_slice(&b.position);
    }
    let p = rig.sim.borrow().pose3();
    out.extend_from_slice(&[p.x, p.y, p.yaw]);
    out
}

#[test]
fn determinism() {
    let a = trace();
    let b = trace();
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert!(
        a.len() == b.len() && bits(&a) == bits(&b),
        "identical seeds give bit-identical pieces and robot"
    );
    let mut r1 = Rng::new(5);
    let mut r2 = Rng::new(5);
    let mut same = true;
    for _ in 0..1000 {
        same = same && r1.normal(0.0, 1.0) == r2.normal(0.0, 1.0);
    }
    assert!(same, "Rng is reproducible");
}

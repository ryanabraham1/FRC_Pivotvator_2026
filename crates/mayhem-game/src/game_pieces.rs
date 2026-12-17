//! mayhem::sim sphere game-piece engine. Port of `mayhem/sim/game_pieces.hpp`.
//!
//! N balls, each OnGround (rolling or sliding on the terrain), Flying, Held (owned by a robot
//! or storage), Scored or Removed. Per step (1 ms):
//! - Flying: gravity, quadratic drag (Cd, frontal area), Magnus lift 0.5 rho A r Cm (spin x v),
//!   spin decay; integrated exactly for gravity (x += v dt + a dt^2 / 2).
//! - Terrain contact (Terrain::sphere_contact): bounce with restitution above a rest speed,
//!   tangential friction impulse limited by Coulomb and by the rolling condition (a sliding solid
//!   sphere loses 2/7 of its slip), then rolling on the surface with slope gravity (5/7 g sin for
//!   a solid sphere) and rolling resistance. A ball that leaves the surface flies again.
//! - Ball-ball: spatial hash (counting sort over a fixed table, ~O(N)), impulse with restitution
//!   and positional correction, deterministic order.
//! - Ball vs robot: each robot's bumper box (up to its height); the ball is pushed out with
//!   restitution relative to the robot's contact-point velocity and the reaction is applied to the
//!   robot (SwerveSim::apply_external_force, used in its next step). Intake zones (robot-relative
//!   boxes) are checked first and capture balls into Held when enabled and not full.
//! - Ball vs Obstacles: the same prisms (with their z ranges) and perimeter walls as robots.
//! - Ball vs TriangleMesh (add_mesh): panels, funnels, ramps and chutes of any shape, from either
//!   side. An impact bounces with the mesh's restitution and friction; a ball resting on a mesh
//!   rolls (a solid sphere's 5/7 of the slope's pull, Coulomb-limited) with rolling resistance.
//! - Goals: box or vertical cylinder volumes; a ball that enters one while moving along its
//!   entry direction (e.g. falling, {0, 0, -1}) is marked Scored and the goal's callback runs;
//!   season code decides what happens next (respawn, count points, remove).
//!
//! Call order per 1 ms: robots step, then GamePieces::step (its forces reach the robots' next step).
//!
//! Sleeping (BallParams::sleep, off by default), for fields with hundreds of pieces: a ball at
//! rest is skipped until something touches it (another ball, a robot, wake). Each step then costs
//! only the awake balls: they are listed once, sleeping balls wait in a spatial grid that awake
//! balls and robots look up. A ball sleeps when its whole step changed nothing, or (sleep_speed > 0)
//! when it has stayed within sleep_speed * sleep_time of one spot for sleep_time (resting in a
//! pile, on a slope or against a door, where contacts leave a micro-jitter). Then a sleeping ball
//! is only woken by a touch that would move it faster than sleep_speed; a gentler one (a neighbour
//! settling) leaves it where it is. With sleep off every ball is stepped every time, exactly as
//! before. Anything that moves a ball from outside, or changes a mesh or obstacle it rests on,
//! must wake it (wake_all).
//!
//! Rust: the C++ keeps raw pointers to the robots (`SwerveSim*`) and meshes; here they are shared
//! handles (`Rc<RefCell<..>>`), borrowed during step(). The C++ `std::function` callbacks are
//! shared closures (`Rc<RefCell<dyn FnMut>>`, so zones and goals stay copyable like the C++) that
//! also receive the GamePieces (the C++ lambdas reach it through their own captures).

use std::cell::RefCell;
use std::rc::Rc;

use mayhem_sim::cpp;
use mayhem_sim::field::{Obstacles, SurfaceContact, Terrain, Vec3};
use mayhem_sim::mechanisms::GRAVITY;
use mayhem_sim::mesh::{MeshSurface, TriangleMesh};
use mayhem_sim::motor::PI;
use mayhem_sim::swerve::{vec, SwerveSim};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BallParams {
    pub radius: f64,
    pub mass: f64,
    /// ball-floor, normal
    pub restitution: f64,
    /// ball-ball
    pub ball_restitution: f64,
    pub robot_restitution: f64,
    pub obstacle_restitution: f64,
    /// rolling decel = rolling_friction * g
    pub rolling_friction: f64,
    /// Coulomb at bounces and against walls/robots
    pub surface_friction: f64,
    /// sphere
    pub drag_cd: f64,
    /// lift slope Cm: F = 0.5 rho A r Cm (spin x v)
    pub magnus: f64,
    /// 1/s, exponential spin decay in flight
    pub spin_damping: f64,
    pub air_density: f64,
    /// 1 / (1 + I/(m r^2)); 5/7 solid, 3/5 hollow
    pub rolling_inertia_factor: f64,
    /// m/s: slower impacts do not bounce
    pub rest_speed: f64,
    /// skip balls at rest until touched (see the module docs)
    pub sleep: bool,
    /// m/s; > 0: also sleep after sleep_time moving no faster on average
    pub sleep_speed: f64,
    /// s
    pub sleep_time: f64,
}

impl Default for BallParams {
    fn default() -> Self {
        Self {
            radius: 0.075,
            mass: 0.215,
            restitution: 0.5,
            ball_restitution: 0.6,
            robot_restitution: 0.3,
            obstacle_restitution: 0.4,
            rolling_friction: 0.03,
            surface_friction: 0.5,
            drag_cd: 0.47,
            magnus: 0.5,
            spin_damping: 0.5,
            air_density: 1.225,
            rolling_inertia_factor: 5.0 / 7.0,
            rest_speed: 0.3,
            sleep: false,
            sleep_speed: 0.0,
            sleep_time: 0.25,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PieceState {
    OnGround,
    Flying,
    Held,
    Scored,
    #[default]
    Removed,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ball {
    pub position: Vec3,
    pub velocity: Vec3,
    pub spin: Vec3,
    pub state: PieceState,
    /// Held: robot index (or any storage id); -1 for none
    pub owner: i32,
    pub held_order: u64,
    /// Scored: goal index; -1 for none
    pub goal: i32,
    /// at rest and skipped (BallParams::sleep); use GamePieces::wake
    pub asleep: bool,
    /// s spent within BallParams::sleep_speed * sleep_time of `anchor`
    pub still: f64,
    pub anchor: Vec3,
}

impl Default for Ball {
    /// `Ball{}` in C++: removed, owner -1, goal -1.
    fn default() -> Self {
        Self {
            position: [0.0, 0.0, 0.0],
            velocity: [0.0, 0.0, 0.0],
            spin: [0.0, 0.0, 0.0],
            state: PieceState::Removed,
            owner: -1,
            held_order: 0,
            goal: -1,
            asleep: false,
            still: 0.0,
            anchor: [0.0, 0.0, 0.0],
        }
    }
}

/// `std::function<bool()>` canAccept: receives the GamePieces (read-only).
pub type CanAcceptFn = Rc<RefCell<dyn FnMut(&GamePieces) -> bool>>;
/// `std::function<void(int ball)>` onIntake: receives the GamePieces and the ball.
pub type OnIntakeFn = Rc<RefCell<dyn FnMut(&mut GamePieces, i32)>>;
/// `std::function<void(int ball, int goal)>` onScore: receives the GamePieces, ball and goal.
pub type OnScoreFn = Rc<RefCell<dyn FnMut(&mut GamePieces, i32, i32)>>;

/// Wrap a closure as an IntakeZone::can_accept.
pub fn can_accept(f: impl FnMut(&GamePieces) -> bool + 'static) -> Option<CanAcceptFn> {
    Some(Rc::new(RefCell::new(f)))
}
/// Wrap a closure as an IntakeZone::on_intake.
pub fn on_intake(f: impl FnMut(&mut GamePieces, i32) + 'static) -> Option<OnIntakeFn> {
    Some(Rc::new(RefCell::new(f)))
}
/// Wrap a closure as a GoalVolume::on_score.
pub fn on_score(f: impl FnMut(&mut GamePieces, i32, i32) + 'static) -> Option<OnScoreFn> {
    Some(Rc::new(RefCell::new(f)))
}

/// Robot-relative capture box: x forward, y left, z above the robot's floor reference.
#[derive(Clone)]
pub struct IntakeZone {
    pub name: String,
    pub robot: i32,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_min: f64,
    pub z_max: f64,
    pub enabled: bool,
    /// None: always accept
    pub can_accept: Option<CanAcceptFn>,
    pub on_intake: Option<OnIntakeFn>,
}

impl Default for IntakeZone {
    fn default() -> Self {
        Self {
            name: String::new(),
            robot: 0,
            x_min: 0.0,
            x_max: 0.0,
            y_min: 0.0,
            y_max: 0.0,
            z_min: 0.0,
            z_max: 0.3,
            enabled: false,
            can_accept: None,
            on_intake: None,
        }
    }
}

/// GoalVolume::Shape in C++.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Shape {
    Box,
    #[default]
    Cylinder,
}

#[derive(Clone)]
pub struct GoalVolume {
    pub name: String,
    pub shape: Shape,
    /// centre (Box rotated by yaw)
    pub cx: f64,
    pub cy: f64,
    pub yaw: f64,
    /// Box
    pub half_x: f64,
    pub half_y: f64,
    /// Cylinder
    pub radius: f64,
    pub z_min: f64,
    pub z_max: f64,
    /// required velocity direction on entry; {0,0,0}: any
    pub entry_direction: Vec3,
    /// else the ball stays Scored until season code moves it
    pub remove_on_score: bool,
    pub on_score: Option<OnScoreFn>,
}

impl Default for GoalVolume {
    fn default() -> Self {
        Self {
            name: String::new(),
            shape: Shape::Cylinder,
            cx: 0.0,
            cy: 0.0,
            yaw: 0.0,
            half_x: 0.5,
            half_y: 0.5,
            radius: 0.5,
            z_min: 0.0,
            z_max: 1.0,
            entry_direction: [0.0, 0.0, -1.0],
            remove_on_score: false,
            on_score: None,
        }
    }
}

impl GoalVolume {
    pub fn contains(&self, p: Vec3) -> bool {
        if p[2] < self.z_min || p[2] > self.z_max {
            return false;
        }
        let dx = p[0] - self.cx;
        let dy = p[1] - self.cy;
        if self.shape == Shape::Cylinder {
            return dx * dx + dy * dy <= self.radius * self.radius;
        }
        let c = self.yaw.cos();
        let s = self.yaw.sin();
        (c * dx + s * dy).abs() <= self.half_x && (-s * dx + c * dy).abs() <= self.half_y
    }
}

#[derive(Clone, Copy, Debug)]
struct Flight {
    drag: f64,
    magnus: f64,
    spin_decay: f64,
}

#[derive(Clone)]
struct RobotFrame {
    index: usize,
    robot: Rc<RefCell<SwerveSim>>,
    x: f64,
    y: f64,
    z: f64,
    c: f64,
    s: f64,
    hx: f64,
    hy: f64,
    top: f64,
    vx: f64,
    vy: f64,
    omega: f64,
}

const BUCKETS: u32 = 4096;

#[derive(Clone, Default)]
pub struct GamePieces {
    p: BallParams,
    balls: Vec<Ball>,
    prev: Vec<Vec3>,
    robots: Vec<Rc<RefCell<SwerveSim>>>,
    intakes: Vec<IntakeZone>,
    goals: Vec<GoalVolume>,
    meshes: Vec<Rc<RefCell<TriangleMesh>>>,
    held_counter: u64,
    // Spatial hash scratch.
    cell_start: Vec<u32>,
    cell_of: Vec<u32>,
    sorted: Vec<u32>,
    // Sleep: the awake list, previous velocities, and the grid of sleeping balls.
    awake: Vec<u32>,
    listed: Vec<u8>,
    prev_velocity: Vec<Vec3>,
    prev_state: Vec<PieceState>,
    bucket: Vec<Vec<u32>>,
    /// per ball: its bucket while asleep, else -1
    bucket_of: Vec<i32>,
    in_step: bool,
    visit: Vec<u32>,
    visit_stamp: u32,
    scratch: Vec<u32>,
}

fn active(b: &Ball) -> bool {
    b.state == PieceState::OnGround || b.state == PieceState::Flying
}
fn out_of_bounds(b: &Ball) -> bool {
    b.position[2] < -1.0 || b.position[0].abs() > 1e3 || b.position[1].abs() > 1e3
}
/// The spatial hash: `uint64(ix) * 73856093 ^ uint64(iy) * 19349663`, masked to the table.
fn hash(ix: i64, iy: i64, table: usize) -> u32 {
    let h = (ix as u64).wrapping_mul(73856093) ^ (iy as u64).wrapping_mul(19349663);
    (h & (table as u64 - 1)) as u32
}

impl GamePieces {
    /// (C++ default: BallParams{}.)
    pub fn new(params: BallParams) -> Self {
        Self {
            p: params,
            ..Self::default()
        }
    }
    pub fn params(&self) -> &BallParams {
        &self.p
    }

    /// New ball at rest (or moving) at (x, y, z); z below the surface is lifted onto it. (C++
    /// defaults: z -1, velocity zero.)
    pub fn spawn(&mut self, x: f64, y: f64, z: f64, velocity: Vec3) -> i32 {
        let i = self.slot();
        self.unsleep(i);
        let r = self.p.radius;
        let b = &mut self.balls[i as usize];
        *b = Ball::default();
        b.position = [x, y, if z < 0.0 { r } else { z }];
        b.velocity = velocity;
        b.state = if z < 0.0 && velocity[2] == 0.0 {
            PieceState::OnGround
        } else {
            PieceState::Flying
        };
        self.prev[i as usize] = b.position;
        i
    }
    /// Launch a ball (a Held one by index, or a new one if ball < 0) from position. (C++
    /// defaults: spin zero, ball -1.)
    pub fn launch(&mut self, position: Vec3, velocity: Vec3, spin: Vec3, ball: i32) -> i32 {
        let i = if ball >= 0 && ball < self.balls.len() as i32 {
            ball
        } else {
            self.slot()
        };
        self.unsleep(i);
        let b = &mut self.balls[i as usize];
        b.position = position;
        b.velocity = velocity;
        b.spin = spin;
        b.state = PieceState::Flying;
        b.owner = -1;
        b.goal = -1;
        self.prev[i as usize] = position;
        i
    }
    pub fn set_held(&mut self, ball: i32, owner: i32) {
        self.unsleep(ball);
        self.held_counter += 1;
        let counter = self.held_counter;
        let b = &mut self.balls[ball as usize];
        b.state = PieceState::Held;
        b.owner = owner;
        b.held_order = counter;
        b.velocity = [0.0, 0.0, 0.0];
        b.spin = [0.0, 0.0, 0.0];
    }
    /// Oldest ball held by owner (FIFO), or -1. The ball stays Held until launch/remove/spawn.
    pub fn peek_held(&self, owner: i32) -> i32 {
        let mut best: i32 = -1;
        for i in 0..self.balls.len() {
            if self.balls[i].state == PieceState::Held
                && self.balls[i].owner == owner
                && (best < 0 || self.balls[i].held_order < self.balls[best as usize].held_order)
            {
                best = i as i32;
            }
        }
        best
    }
    pub fn held_count(&self, owner: i32) -> i32 {
        let mut n = 0;
        for b in &self.balls {
            n += (b.state == PieceState::Held && b.owner == owner) as i32;
        }
        n
    }
    /// Launch the owner's oldest held ball; returns its index or -1 if none is held. (C++
    /// default: spin zero.)
    pub fn launch_held(&mut self, owner: i32, position: Vec3, velocity: Vec3, spin: Vec3) -> i32 {
        let i = self.peek_held(owner);
        if i < 0 {
            -1
        } else {
            self.launch(position, velocity, spin, i)
        }
    }
    pub fn remove(&mut self, ball: i32) {
        self.unsleep(ball);
        self.balls[ball as usize].state = PieceState::Removed;
    }
    /// Put a ball back on the field at (x, y), at rest. (C++ default: z -1.)
    pub fn place(&mut self, ball: i32, x: f64, y: f64, z: f64) {
        self.unsleep(ball);
        let r = self.p.radius;
        let b = &mut self.balls[ball as usize];
        *b = Ball::default();
        b.position = [x, y, if z < 0.0 { r } else { z }];
        b.state = if z < 0.0 {
            PieceState::OnGround
        } else {
            PieceState::Flying
        };
        self.prev[ball as usize] = b.position;
    }

    /// A robot whose bumpers and intakes the balls meet (borrowed during step()).
    pub fn add_robot(&mut self, robot: Rc<RefCell<SwerveSim>>) -> i32 {
        self.robots.push(robot);
        self.robots.len() as i32 - 1
    }
    pub fn add_intake(&mut self, zone: IntakeZone) -> i32 {
        self.intakes.push(zone);
        self.intakes.len() as i32 - 1
    }
    pub fn intake(&mut self, i: i32) -> &mut IntakeZone {
        &mut self.intakes[i as usize]
    }
    pub fn add_goal(&mut self, goal: GoalVolume) -> i32 {
        self.goals.push(goal);
        self.goals.len() as i32 - 1
    }
    pub fn goal(&mut self, i: i32) -> &mut GoalVolume {
        &mut self.goals[i as usize]
    }
    /// A mesh balls collide with (shared: it may be disabled later, e.g. a door).
    pub fn add_mesh(&mut self, mesh: Rc<RefCell<TriangleMesh>>) {
        self.meshes.push(mesh);
    }

    /// Wake a resting ball (after moving it or changing what it rests on).
    pub fn wake(&mut self, ball: i32) {
        self.unsleep(ball);
        if self.p.sleep && self.in_step && active(&self.balls[ball as usize]) {
            self.list(ball as u32);
        }
    }
    /// Wake every resting ball (after a mesh or obstacle changed, e.g. a door opened).
    pub fn wake_all(&mut self) {
        for i in 0..self.balls.len() {
            if self.balls[i].asleep {
                self.wake(i as i32);
            }
        }
    }
    pub fn asleep_count(&self) -> usize {
        self.balls.iter().filter(|b| b.asleep).count()
    }
    /// With sleep: the balls stepped in the last step (awake, on the field), in order.
    pub fn awake_balls(&self) -> &[u32] {
        &self.awake
    }
    /// Positions at the start of the last step (valid for the balls it stepped).
    pub fn previous_positions(&self) -> &[Vec3] {
        &self.prev
    }

    pub fn balls(&self) -> &[Ball] {
        &self.balls
    }
    pub fn get(&self, i: i32) -> &Ball {
        &self.balls[i as usize]
    }
    /// `Get(i)` as a mutable reference (C++ returns `Ball&`).
    pub fn get_mut(&mut self, i: i32) -> &mut Ball {
        &mut self.balls[i as usize]
    }
    pub fn count(&self, s: PieceState) -> usize {
        self.balls.iter().filter(|b| b.state == s).count()
    }
    pub fn ground_positions(&self) -> Vec<Vec3> {
        self.positions(PieceState::OnGround)
    }
    pub fn flying_positions(&self) -> Vec<Vec3> {
        self.positions(PieceState::Flying)
    }

    /// (C++ defaults: terrain and obstacles null.)
    pub fn step(&mut self, dt: f64, terrain: Option<&Terrain>, obstacles: Option<&Obstacles>) {
        if self.p.sleep {
            self.step_awake(dt, terrain, obstacles);
            return;
        }
        for i in 0..self.balls.len() {
            self.prev[i] = self.balls[i].position;
        }
        let f = self.flight_constants(dt);
        for b in self.balls.iter_mut() {
            if active(b) {
                integrate(&self.p, b, dt, &f, terrain);
            }
        }
        self.collide();
        for r in 0..self.robots.len() {
            let rf = self.frame(r);
            // Index loop: an intake callback may add balls (C++ re-reads the size each pass).
            let mut i = 0;
            while i < self.balls.len() {
                if active(&self.balls[i]) {
                    self.robot_contact(&rf, i, dt);
                }
                i += 1;
            }
        }
        if let Some(obstacles) = obstacles {
            for b in self.balls.iter_mut() {
                if active(b) {
                    static_contacts(&self.p, b, obstacles);
                }
            }
        }
        if !self.meshes.is_empty() {
            for b in self.balls.iter_mut() {
                if active(b) {
                    meshes(&self.p, &self.meshes, b, dt);
                }
            }
        }
        // Index loop: a goal's callback may add balls (C++ re-reads the size each pass).
        let mut i = 0;
        while i < self.balls.len() {
            if active(&self.balls[i]) {
                self.goals(i);
            }
            i += 1;
        }
        for b in self.balls.iter_mut() {
            if active(b) && out_of_bounds(b) {
                b.state = PieceState::Removed;
            }
        }
    }

    fn slot(&mut self) -> i32 {
        for i in 0..self.balls.len() {
            if self.balls[i].state == PieceState::Removed {
                return i as i32;
            }
        }
        self.balls.push(Ball::default());
        self.prev.push([0.0, 0.0, 0.0]);
        self.balls.len() as i32 - 1
    }
    fn positions(&self, s: PieceState) -> Vec<Vec3> {
        self.balls
            .iter()
            .filter(|b| b.state == s)
            .map(|b| b.position)
            .collect()
    }

    // --- one ball ------------------------------------------------------------------------------

    fn flight_constants(&self, dt: f64) -> Flight {
        let p = &self.p;
        let area = PI * p.radius * p.radius;
        Flight {
            drag: 0.5 * p.air_density * p.drag_cd * area / p.mass,
            magnus: 0.5 * p.air_density * area * p.radius * p.magnus / p.mass,
            spin_decay: (-p.spin_damping * dt).exp(),
        }
    }

    fn frame(&self, r: usize) -> RobotFrame {
        let robot = self.robots[r].clone();
        let (pose, vel, hx, hy, height) = {
            let s = robot.borrow();
            let rp = s.params();
            (
                s.pose3(),
                s.field_velocity(),
                rp.bumper_length_x / 2.0,
                rp.bumper_length_y / 2.0,
                s.robot_height(),
            )
        };
        RobotFrame {
            index: r,
            robot,
            x: pose.x,
            y: pose.y,
            z: pose.z,
            c: pose.yaw.cos(),
            s: pose.yaw.sin(),
            hx,
            hy,
            top: pose.z + height,
            vx: vel.vx,
            vy: vel.vy,
            omega: vel.omega,
        }
    }

    /// Ball i against robot rf: its intakes first, then its bumper box. Returns true if it touched.
    fn robot_contact(&mut self, rf: &RobotFrame, i: usize, dt: f64) -> bool {
        let (c, s, hx, hy) = (rf.c, rf.s, rf.hx, rf.hy);
        let position = self.balls[i].position;
        let dx = position[0] - rf.x;
        let dy = position[1] - rf.y;
        let u = c * dx + s * dy;
        let v = -s * dx + c * dy;
        let h = position[2] - rf.z;
        if u.abs() > hx + 1.0 || v.abs() > hy + 1.0 {
            return false;
        }
        // Intakes first.
        for k in 0..self.intakes.len() {
            let zone = &self.intakes[k];
            if zone.robot != rf.index as i32 || !zone.enabled {
                continue;
            }
            if u < zone.x_min
                || u > zone.x_max
                || v < zone.y_min
                || v > zone.y_max
                || h < zone.z_min
                || h > zone.z_max
            {
                continue;
            }
            if let Some(accept) = zone.can_accept.clone() {
                let ok = (accept.borrow_mut())(self);
                if !ok {
                    continue;
                }
            }
            let callback = self.intakes[k].on_intake.clone();
            self.set_held(i as i32, rf.index as i32);
            if let Some(f) = callback {
                (f.borrow_mut())(self, i as i32);
            }
            return true;
        }
        let p = &self.p;
        let b = &mut self.balls[i];
        if b.position[2] - p.radius > rf.top {
            return false;
        }
        // Bumper box (2D, robot frame).
        let cu = cpp::clamp(u, -hx, hx);
        let cv = cpp::clamp(v, -hy, hy);
        let mut nu = u - cu;
        let mut nv = v - cv;
        let dist = nu.hypot(nv);
        let depth;
        if dist > 1e-9 {
            if dist >= p.radius {
                return false;
            }
            depth = p.radius - dist;
            nu /= dist;
            nv /= dist;
        } else {
            // centre inside the box: leave through the nearest side
            let f = [hx - u, hx + u, hy - v, hy + v];
            let mut k = 0;
            for q in 1..4 {
                if f[q] < f[k] {
                    k = q;
                }
            }
            depth = p.radius + f[k];
            nu = if k == 0 {
                1.0
            } else if k == 1 {
                -1.0
            } else {
                0.0
            };
            nv = if k == 2 {
                1.0
            } else if k == 3 {
                -1.0
            } else {
                0.0
            };
        }
        let nx = c * nu - s * nv;
        let ny = s * nu + c * nv;
        let px = rf.x + c * cu - s * cv;
        let py = rf.y + s * cu + c * cv;
        // Robot surface velocity at the contact point.
        let rvx = rf.vx - rf.omega * (py - rf.y);
        let rvy = rf.vy + rf.omega * (px - rf.x);
        // A ball inside the robot (spawned under it, or a teleport) is pushed out at no more
        // than 3 m/s rather than jumping out in one step.
        let mv = if depth > p.radius {
            cpp::min(depth, 3.0 * dt)
        } else {
            depth
        };
        b.position[0] += nx * mv;
        b.position[1] += ny * mv;
        let vrel = (b.velocity[0] - rvx) * nx + (b.velocity[1] - rvy) * ny;
        if vrel < 0.0 {
            let dv = -(1.0 + p.robot_restitution) * vrel;
            b.velocity[0] += dv * nx;
            b.velocity[1] += dv * ny;
            let impulse = p.mass * dv;
            rf.robot.borrow_mut().apply_external_force(
                -impulse * nx / dt,
                -impulse * ny / dt,
                px,
                py,
            );
        }
        true
    }

    fn goals(&mut self, i: usize) {
        for g in 0..self.goals.len() {
            let goal = &self.goals[g];
            let b = &self.balls[i];
            if !goal.contains(b.position) || goal.contains(self.prev[i]) {
                continue;
            }
            if vec::dot(b.velocity, goal.entry_direction) < 0.0
                || (vec::norm(goal.entry_direction) > 0.0
                    && vec::dot(b.velocity, goal.entry_direction) == 0.0)
            {
                continue;
            }
            let state = if goal.remove_on_score {
                PieceState::Removed
            } else {
                PieceState::Scored
            };
            let callback = goal.on_score.clone();
            let b = &mut self.balls[i];
            b.state = state;
            b.goal = g as i32;
            if let Some(f) = callback {
                (f.borrow_mut())(self, i as i32, g as i32);
            }
            break;
        }
    }

    // --- every ball (sleep off) ----------------------------------------------------------------

    /// Counting sort of the listed (or all active) balls into `table` hash cells.
    fn build_hash(&mut self, only: Option<&[u32]>, table: usize) {
        let n = self.balls.len();
        self.cell_start.clear();
        self.cell_start.resize(table + 1, 0);
        self.cell_of.clear();
        self.cell_of.resize(n, table as u32);
        self.sorted.resize(n, 0);
        let add = |gp: &mut Self, i: usize| {
            let c = hash(
                gp.cell(gp.balls[i].position[0]),
                gp.cell(gp.balls[i].position[1]),
                table,
            );
            gp.cell_of[i] = c;
            gp.cell_start[c as usize] += 1;
        };
        match only {
            Some(list) => {
                for &i in list {
                    add(self, i as usize);
                }
            }
            None => {
                for i in 0..n {
                    if active(&self.balls[i]) {
                        add(self, i);
                    }
                }
            }
        }
        let mut sum: u32 = 0;
        for c in 0..=table {
            let k = self.cell_start[c];
            self.cell_start[c] = sum;
            sum += k;
        }
        let mut fill = self.cell_start.clone();
        for i in 0..n {
            let c = self.cell_of[i];
            if (c as usize) < table {
                self.sorted[fill[c as usize] as usize] = i as u32;
                fill[c as usize] += 1;
            }
        }
    }

    fn collide(&mut self) {
        let n = self.balls.len();
        if n < 2 {
            return;
        }
        let mut table: usize = 1;
        while table < 2 * n {
            table <<= 1;
        }
        self.build_hash(None, table);
        let min_dist = 2.0 * self.p.radius;
        let min_dist2 = min_dist * min_dist;
        for i in 0..n {
            if !active(&self.balls[i]) {
                continue;
            }
            let ix = self.cell(self.balls[i].position[0]);
            let iy = self.cell(self.balls[i].position[1]);
            let mut seen = [0u32; 9];
            let mut nseen = 0;
            for dx in -1i64..=1 {
                for dy in -1i64..=1 {
                    let c = hash(ix + dx, iy + dy, table);
                    let dup = seen[..nseen].contains(&c);
                    if dup {
                        continue;
                    }
                    seen[nseen] = c;
                    nseen += 1;
                    for s in self.cell_start[c as usize]..self.cell_start[c as usize + 1] {
                        let j = self.sorted[s as usize] as usize;
                        if j <= i {
                            continue;
                        }
                        pair_ij(&self.p, &mut self.balls, i, j, min_dist, min_dist2);
                    }
                }
            }
        }
    }

    // --- awake balls only (sleep on) -----------------------------------------------------------

    /// The cell of a coordinate: floor(v / (2 r)) (C++ CellOf, and Collide's cellX).
    fn cell(&self, v: f64) -> i64 {
        (v / (2.0 * self.p.radius)).floor() as i64
    }
    fn bucket_index(ix: i64, iy: i64) -> u32 {
        hash(ix, iy, BUCKETS as usize)
    }
    /// Out of the sleeping grid and awake.
    fn unsleep(&mut self, ball: i32) {
        if ball < 0 || ball as usize >= self.balls.len() {
            return;
        }
        let bi = ball as usize;
        let b = &mut self.balls[bi];
        b.asleep = false;
        b.still = 0.0;
        if bi < self.bucket_of.len() && self.bucket_of[bi] >= 0 {
            let list = &mut self.bucket[self.bucket_of[bi] as usize];
            if let Some(it) = list.iter().position(|&x| x == ball as u32) {
                let last = list.len() - 1;
                list[it] = list[last];
                list.pop();
            }
            self.bucket_of[bi] = -1;
        }
    }
    fn sleep(&mut self, i: u32) {
        self.unsleep(i as i32);
        let (cx, cy) = {
            let b = &mut self.balls[i as usize];
            b.asleep = true;
            b.velocity = [0.0, 0.0, 0.0];
            b.spin = [0.0, 0.0, 0.0];
            (b.position[0], b.position[1])
        };
        let k = Self::bucket_index(self.cell(cx), self.cell(cy));
        self.bucket[k as usize].push(i);
        self.bucket_of[i as usize] = k as i32;
    }
    /// Add ball i to this step's awake list (once).
    fn list(&mut self, i: u32) {
        let n = self.balls.len();
        if self.listed.len() < n {
            self.listed.resize(n, 0);
        }
        // (Rust: also grow these for a ball spawned during the step; C++ would index past them.)
        if self.prev_velocity.len() < n {
            self.prev_velocity.resize(n, [0.0; 3]);
            self.prev_state.resize(n, PieceState::Removed);
        }
        let iu = i as usize;
        if self.listed[iu] != 0 {
            return;
        }
        self.listed[iu] = 1;
        self.awake.push(i);
        self.prev_velocity[iu] = self.balls[iu].velocity;
        self.prev_state[iu] = self.balls[iu].state;
    }
    /// Sleeping balls in the grid cells overlapping [x0, x1] x [y0, y1], each once.
    fn for_sleeping(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        f: &mut dyn FnMut(&mut Self, u32),
    ) {
        if self.visit.len() < self.balls.len() {
            self.visit.resize(self.balls.len(), 0);
        }
        self.visit_stamp = self.visit_stamp.wrapping_add(1);
        if self.visit_stamp == 0 {
            self.visit.fill(0);
            self.visit_stamp = 1;
        }
        let ix0 = self.cell(x0);
        let ix1 = self.cell(x1);
        let iy0 = self.cell(y0);
        let iy1 = self.cell(y1);
        let mut scratch = std::mem::take(&mut self.scratch);
        for ix in ix0..=ix1 {
            for iy in iy0..=iy1 {
                let list = &self.bucket[Self::bucket_index(ix, iy) as usize];
                if list.is_empty() {
                    continue;
                }
                // Copy: f may wake (and so unlink) balls in this bucket.
                scratch.clear();
                scratch.extend_from_slice(list);
                for &j in scratch.iter() {
                    let ju = j as usize;
                    if !self.balls[ju].asleep || self.visit[ju] == self.visit_stamp {
                        continue;
                    }
                    self.visit[ju] = self.visit_stamp;
                    f(self, j);
                }
            }
        }
        self.scratch = scratch;
    }

    fn step_awake(&mut self, dt: f64, terrain: Option<&Terrain>, obstacles: Option<&Obstacles>) {
        let n = self.balls.len();
        if self.bucket.is_empty() {
            self.bucket.resize(BUCKETS as usize, Vec::new());
        }
        self.bucket_of.resize(n, -1);
        self.listed.clear();
        self.listed.resize(n, 0);
        self.prev_velocity.resize(n, [0.0; 3]);
        self.prev_state.resize(n, PieceState::Removed);
        self.awake.clear();
        self.in_step = true;
        for i in 0..n {
            if active(&self.balls[i]) && !self.balls[i].asleep {
                self.list(i as u32);
            }
        }
        for &i in &self.awake {
            self.prev[i as usize] = self.balls[i as usize].position;
        }
        let f = self.flight_constants(dt);
        for &i in &self.awake {
            integrate(&self.p, &mut self.balls[i as usize], dt, &f, terrain);
        }

        // Ball-ball: awake pairs through a hash of the awake balls, then each awake ball against the
        // sleeping ones around it (which wake when touched).
        let min_dist = 2.0 * self.p.radius;
        let min_dist2 = min_dist * min_dist;
        let n_awake = self.awake.len();
        if n_awake > 1 {
            let mut table: usize = 1;
            while table < 2 * n_awake {
                table <<= 1;
            }
            let listed: Vec<u32> = self.awake.clone();
            self.build_hash(Some(&listed), table);
            for &i in &listed {
                let iu = i as usize;
                let ix = self.cell(self.balls[iu].position[0]);
                let iy = self.cell(self.balls[iu].position[1]);
                let mut seen = [0u32; 9];
                let mut nseen = 0;
                for dx in -1i64..=1 {
                    for dy in -1i64..=1 {
                        let c = hash(ix + dx, iy + dy, table);
                        let dup = seen[..nseen].contains(&c);
                        if dup {
                            continue;
                        }
                        seen[nseen] = c;
                        nseen += 1;
                        for s in self.cell_start[c as usize]..self.cell_start[c as usize + 1] {
                            let j = self.sorted[s as usize];
                            if j > i {
                                pair_ij(
                                    &self.p,
                                    &mut self.balls,
                                    iu,
                                    j as usize,
                                    min_dist,
                                    min_dist2,
                                );
                            }
                        }
                    }
                }
            }
        }
        // Index loops: waking a ball appends it to `awake` (C++ re-reads awake_.size()).
        let mut q = 0;
        while q < self.awake.len() {
            let i = self.awake[q] as usize;
            q += 1;
            if !active(&self.balls[i]) {
                continue;
            }
            let p = self.balls[i].position;
            self.for_sleeping(
                p[0] - min_dist,
                p[1] - min_dist,
                p[0] + min_dist,
                p[1] + min_dist,
                &mut |gp, j| {
                    let ju = j as usize;
                    let before = gp.balls[ju].position;
                    pair_ij(&gp.p, &mut gp.balls, i, ju, min_dist, min_dist2);
                    let other = gp.balls[ju];
                    if other.position == before && other.velocity == [0.0, 0.0, 0.0] {
                        return;
                    }
                    let gentle = gp.p.sleep_speed > 0.0
                        && vec::norm(other.velocity) < gp.p.sleep_speed
                        && vec::norm(vec::sub(other.position, before)) < 0.1 * gp.p.radius;
                    if !gentle {
                        gp.wake(j as i32);
                        return;
                    }
                    // Too gentle to move it: it stays put, and the awake ball takes the whole correction.
                    gp.balls[i].position =
                        vec::sub(gp.balls[i].position, vec::sub(other.position, before));
                    gp.balls[ju].position = before;
                    gp.balls[ju].velocity = [0.0, 0.0, 0.0];
                },
            );
        }

        for r in 0..self.robots.len() {
            let rf = self.frame(r);
            let mut q = 0;
            while q < self.awake.len() {
                let i = self.awake[q] as usize;
                if active(&self.balls[i]) {
                    self.robot_contact(&rf, i, dt);
                }
                q += 1;
            }
            // Sleeping balls the bumpers or an enabled intake of this robot could reach.
            let mut reach = rf.hx.hypot(rf.hy);
            for zone in &self.intakes {
                if zone.robot == r as i32 && zone.enabled {
                    reach = cpp::max(
                        reach,
                        cpp::max(zone.x_min.abs(), zone.x_max.abs())
                            .hypot(cpp::max(zone.y_min.abs(), zone.y_max.abs())),
                    );
                }
            }
            reach += self.p.radius;
            self.for_sleeping(
                rf.x - reach,
                rf.y - reach,
                rf.x + reach,
                rf.y + reach,
                &mut |gp, j| {
                    let before = gp.balls[j as usize];
                    gp.robot_contact(&rf, j as usize, dt);
                    let after = &gp.balls[j as usize];
                    if after.state != before.state
                        || after.position != before.position
                        || after.velocity != before.velocity
                    {
                        gp.wake(j as i32);
                    }
                },
            );
        }
        let mut q = 0;
        while q < self.awake.len() {
            let i = self.awake[q] as usize;
            q += 1;
            let b = &mut self.balls[i];
            if !active(b) {
                continue;
            }
            if let Some(obstacles) = obstacles {
                static_contacts(&self.p, b, obstacles);
            }
            if !self.meshes.is_empty() {
                meshes(&self.p, &self.meshes, b, dt);
            }
        }
        let mut q = 0;
        while q < self.awake.len() {
            let i = self.awake[q] as usize;
            if active(&self.balls[i]) {
                self.goals(i);
            }
            q += 1;
        }
        for q in 0..self.awake.len() {
            let i = self.awake[q];
            let iu = i as usize;
            let b = &mut self.balls[iu];
            if !active(b) {
                continue;
            }
            if out_of_bounds(b) {
                b.state = PieceState::Removed;
                continue;
            }
            // Asleep when nothing changed, or (sleep_speed) slow and nearly still for sleep_time.
            if b.state == self.prev_state[iu]
                && b.position == self.prev[iu]
                && b.velocity == self.prev_velocity[iu]
            {
                self.sleep(i);
                continue;
            }
            if self.p.sleep_speed > 0.0 {
                if b.still == 0.0
                    || vec::norm(vec::sub(b.position, b.anchor))
                        > self.p.sleep_speed * self.p.sleep_time
                {
                    b.anchor = b.position;
                    b.still = dt;
                } else {
                    b.still += dt;
                }
                if b.still >= self.p.sleep_time {
                    self.sleep(i);
                }
            }
        }
        self.in_step = false;
    }
}

fn surface(p: &BallParams, terrain: Option<&Terrain>, x: Vec3) -> SurfaceContact {
    if let Some(t) = terrain {
        return t.sphere_contact(x[0], x[1], x[2], p.radius);
    }
    SurfaceContact {
        depth: p.radius - x[2],
        normal: [0.0, 0.0, 1.0],
        point: [x[0], x[1], 0.0],
    }
}

fn integrate(p: &BallParams, b: &mut Ball, dt: f64, f: &Flight, terrain: Option<&Terrain>) {
    let (k_drag, k_magnus, spin_decay) = (f.drag, f.magnus, f.spin_decay);
    let speed = vec::norm(b.velocity);
    let mut a = vec::add(
        [0.0, 0.0, -GRAVITY],
        vec::scale(b.velocity, -k_drag * speed),
    );
    if b.state == PieceState::Flying {
        a = vec::add(a, vec::scale(vec::cross(b.spin, b.velocity), k_magnus));
        b.spin = vec::scale(b.spin, spin_decay);
        b.position = vec::add(
            b.position,
            vec::add(vec::scale(b.velocity, dt), vec::scale(a, 0.5 * dt * dt)),
        );
        b.velocity = vec::add(b.velocity, vec::scale(a, dt));
    } else {
        // Rolling on the surface under the ball.
        let c = surface(p, terrain, b.position);
        let n = c.normal;
        let g = [0.0, 0.0, -GRAVITY];
        let a_t = vec::scale(
            vec::sub(g, vec::scale(n, vec::dot(g, n))),
            p.rolling_inertia_factor,
        );
        let v = b.velocity;
        let mut v_t = vec::sub(v, vec::scale(n, vec::dot(v, n)));
        let vt = vec::norm(v_t);
        let decel = p.rolling_friction * GRAVITY * cpp::max(0.0, n[2]);
        v_t = vec::add(v_t, vec::scale(a_t, dt));
        v_t = vec::add(v_t, vec::scale(v_t, -k_drag * vt * dt));
        let vt_new = vec::norm(v_t);
        if vt_new <= decel * dt {
            v_t = [0.0, 0.0, 0.0];
        } else {
            v_t = vec::scale(v_t, (vt_new - decel * dt) / vt_new);
        }
        b.velocity = v_t;
        b.position = vec::add(b.position, vec::scale(b.velocity, dt));
        b.spin = [0.0, 0.0, 0.0];
    }
    // Surface contact.
    let c = surface(p, terrain, b.position);
    if c.depth > 0.0 {
        b.position = vec::add(b.position, vec::scale(c.normal, c.depth));
        let vn = vec::dot(b.velocity, c.normal);
        if vn < 0.0 {
            let mut v_t = vec::sub(b.velocity, vec::scale(c.normal, vn));
            let vt = vec::norm(v_t);
            let bounce = -vn > p.rest_speed;
            let jn = if bounce {
                -(1.0 + p.restitution) * vn
            } else {
                -vn
            };
            // Friction: at most Coulomb, at most what reaches rolling.
            let dvt = cpp::min(
                p.surface_friction * jn,
                (1.0 - p.rolling_inertia_factor) * vt,
            );
            if vt > 1e-12 {
                v_t = vec::scale(v_t, (vt - dvt) / vt);
            }
            b.velocity = vec::add(
                v_t,
                vec::scale(c.normal, if bounce { -p.restitution * vn } else { 0.0 }),
            );
            if !bounce {
                b.state = PieceState::OnGround;
            }
        }
    } else if b.state == PieceState::OnGround && c.depth < -0.002 {
        b.state = PieceState::Flying; // rolled off an edge
    }
    if b.state == PieceState::OnGround && vec::dot(b.velocity, c.normal) > p.rest_speed {
        b.state = PieceState::Flying;
    }
}

fn pair(p: &BallParams, a: &mut Ball, b: &mut Ball, min_dist: f64, min_dist2: f64) {
    let mut d = vec::sub(b.position, a.position);
    let both_ground = a.state == PieceState::OnGround && b.state == PieceState::OnGround;
    if both_ground {
        d[2] = 0.0;
    }
    let dist2 = vec::dot(d, d);
    if dist2 >= min_dist2 {
        return;
    }
    let dist = dist2.sqrt();
    let n = if dist > 1e-9 {
        vec::scale(d, 1.0 / dist)
    } else {
        [1.0, 0.0, 0.0]
    };
    let vrel = vec::dot(vec::sub(b.velocity, a.velocity), n);
    if vrel < 0.0 {
        let j = -(1.0 + p.ball_restitution) * vrel / 2.0;
        a.velocity = vec::sub(a.velocity, vec::scale(n, j));
        b.velocity = vec::add(b.velocity, vec::scale(n, j));
    }
    let push = 0.5 * (min_dist - dist);
    a.position = vec::sub(a.position, vec::scale(n, push));
    b.position = vec::add(b.position, vec::scale(n, push));
}

/// Pair(balls[i], balls[j]) for i != j.
fn pair_ij(p: &BallParams, balls: &mut [Ball], i: usize, j: usize, min_dist: f64, min_dist2: f64) {
    if i < j {
        let (lo, hi) = balls.split_at_mut(j);
        pair(p, &mut lo[i], &mut hi[0], min_dist, min_dist2);
    } else {
        let (lo, hi) = balls.split_at_mut(i);
        pair(p, &mut hi[0], &mut lo[j], min_dist, min_dist2);
    }
}

/// C++ Static(): a ball against the obstacles' perimeter walls, then prisms.
fn static_contacts(p: &BallParams, b: &mut Ball, obstacles: &Obstacles) {
    let respond = |b: &mut Ball, c: SurfaceContact| {
        if c.depth <= 0.0 {
            return;
        }
        b.position = vec::add(b.position, vec::scale(c.normal, c.depth));
        let vn = vec::dot(b.velocity, c.normal);
        if vn >= 0.0 {
            return;
        }
        let mut v_t = vec::sub(b.velocity, vec::scale(c.normal, vn));
        let vt = vec::norm(v_t);
        let jn = -(1.0 + p.obstacle_restitution) * vn;
        let dvt = cpp::min(
            p.surface_friction * jn,
            (1.0 - p.rolling_inertia_factor) * vt,
        );
        if vt > 1e-12 {
            v_t = vec::scale(v_t, (vt - dvt) / vt);
        }
        b.velocity = vec::add(v_t, vec::scale(c.normal, -p.obstacle_restitution * vn));
        if b.state == PieceState::OnGround && c.normal[2] > 0.7 {
            return; // landed on a top
        }
        if c.normal[2] > 0.7 && -vn < p.rest_speed {
            b.state = PieceState::OnGround;
        }
    };
    for w in 0..obstacles.walls().len() {
        let c = obstacles.sphere_vs_wall(b.position[0], b.position[1], b.position[2], p.radius, w);
        respond(b, c);
    }
    for i in 0..obstacles.prisms().len() {
        let c = obstacles.sphere_vs_prism(b.position[0], b.position[1], b.position[2], p.radius, i);
        respond(b, c);
    }
}

/// Ball against the meshes: impacts bounce, resting contact rolls.
fn meshes(p: &BallParams, meshes: &[Rc<RefCell<TriangleMesh>>], b: &mut Ball, dt: f64) {
    let k = p.rolling_inertia_factor;
    for mesh in meshes {
        let mesh = mesh.borrow();
        if !mesh.near(&b.position, p.radius) {
            continue;
        }
        let surface: MeshSurface = *mesh.surface();
        let velocity = &mut b.velocity;
        let spin = &mut b.spin;
        mesh.for_each_contact(&mut b.position, p.radius, |position, c| {
            *position = vec::add(*position, vec::scale(c.normal, c.depth));
            let vn = vec::dot(*velocity, c.normal);
            if vn >= 0.0 {
                return;
            }
            let mut v_t = vec::sub(*velocity, vec::scale(c.normal, vn));
            let vt = vec::norm(v_t);
            if -vn > p.rest_speed {
                // Impact: restitution, and friction up to Coulomb or rolling (the slip a sphere loses).
                let jn = -(1.0 + surface.restitution) * vn;
                let dvt = cpp::min(surface.friction * jn, (1.0 - k) * vt);
                if vt > 1e-12 {
                    v_t = vec::scale(v_t, (vt - dvt) / vt);
                }
                *velocity = vec::add(v_t, vec::scale(c.normal, -surface.restitution * vn));
                return;
            }
            // Resting on the surface: it rolls. This step gravity pulled it along the surface as a
            // free body; a rolling solid sphere only gets k of that, friction takes the rest (up to
            // Coulomb: steeper than atan(mu / (1 - k)) it slides). Then rolling resistance.
            let g = [0.0, 0.0, -GRAVITY];
            let g_t = vec::sub(g, vec::scale(c.normal, vec::dot(g, c.normal)));
            let gt = vec::norm(g_t);
            if gt > 1e-12 {
                let hold = cpp::min((1.0 - k) * gt * dt, surface.friction * -vn);
                v_t = vec::sub(v_t, vec::scale(g_t, hold / gt));
            }
            let speed = vec::norm(v_t);
            let decel = p.rolling_friction * GRAVITY * cpp::max(0.0, c.normal[2]) * dt;
            v_t = if speed <= decel {
                [0.0, 0.0, 0.0]
            } else {
                vec::scale(v_t, (speed - decel) / speed)
            };
            *velocity = v_t;
            *spin = [0.0, 0.0, 0.0];
        });
    }
}

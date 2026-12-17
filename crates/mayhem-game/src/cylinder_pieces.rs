//! mayhem::sim rigid-cylinder game pieces (2025 coral and the like). A line-by-line port of
//! `mayhem/sim/cylinder_pieces.hpp` (header-only C++17, no dependencies).
//!
//! Each piece is a rigid cylinder (radius, length, mass; hollow-tube inertia) with a full 6-DOF
//! pose (position + quaternion; the cylinder's axis is its local x, as AdvantageScope's and the
//! Mayhem replay's Sim/Coral poses expect) and velocity. States: Standing (resting on an end),
//! Lying, Flying (no contact for a few ms), Held (owned by robot code; not simulated) and
//! Removed.
//!
//! Per Step (1 ms):
//! - Gravity, then contacts, then a sequential-impulse solve (Coulomb friction with a friction
//!   circle, restitution above restSpeed, speculative contacts so nothing tunnels at field
//!   speeds) and split-impulse position correction (pushing out of an overlap never adds energy;
//!   at most maxPushSpeed, e.g. a piece spawned under a robot).
//! - Carpet: the floor plane (or the Terrain's tangent plane under the piece). Contacts sit on the
//!   cylinder's real surface: the generator line nearest the floor (two points when lying) and
//!   points on each rim at 0 and +-120 degrees from it (a triangle when standing, always aligned so
//!   the lowest rim point is the pivot). So a pushed coral rolls across its axis (friction at the
//!   contact line spins it up), slides along its axis (mu * g), and a standing one tips over its
//!   base edge when the push is high enough and friction holds the base. Rolling resistance is a
//!   torque about the axis of rollingResistance * N * radius.
//! - Static obstacles: perimeter walls (below their height) and Obstacles prisms with their z
//!   range (reef base, coral stations, ...).
//! - Robots: each SwerveSim's bumper box (bumperBottomM up to robotBoxTopM or RobotHeight), moving
//!   with the robot's pose and velocity; the reaction impulse is applied to the robot
//!   (SwerveSim::ApplyExternalForce3, used in its next Step), as GamePieces does for balls.
//! - Mechanism colliders the robot code registers or updates each step: convex polygons in a
//!   frame's x-z plane extruded along its y, or capsules, with a pose and velocity in the world or
//!   relative to a robot (an end effector, an elevator). Reactions go to that robot.
//! - Piece-piece: on by default (pieceContacts). Each piece is approximated by a capsule of the
//!   same radius and overall length (rounded ends), so pieces rest on each other side-on (a coral
//!   lying across or beside others) but a coral balanced end-on on another's end is not stable.
//!
//! Convex-hull contacts (prisms, bumpers, polygon colliders) use the hull's face normals as
//! separating axes, then each edge crossed with the piece's axis and the direction from the axis to
//! each vertex, so a piece beside a convex edge parallel to its axis (a standing coral passing a
//! vertical edge) is clear of it exactly. Between an edge and a rim, a piece can still be stopped
//! up to r (sqrt 2 - 1) (about 2.4 cm for coral) early. Pieces at rest for sleepTime sleep (no
//! drift, no cost) until a robot, collider or moving piece comes near them, or the robot code
//! touches them.
//!
//! Intake hook: Near(a, b, d) returns the pieces whose surface is within d of segment a-b (the
//! intake wheels), nearest first, with their pose and velocity. The robot code applies its own
//! wheel-contact rules (ApplyImpulse to pull one in), then Hold(index), SetHeldPose each loop while
//! it carries it, and Release(index, pose, velocity) to drop or score it.
//!
//! Logging: Poses() returns every piece's pose (held ones at their SetHeldPose) for Sim/Coral as a
//! Pose3d[] (wpilib_sim.hpp: ToPoses), which AdvantageScope and the Mayhem 3D replay draw.
//!
//! Spheres (2025 algae): SpawnBall adds a rigid ball (SphereParams: radius, mass, thin-shell
//! inertia, its own friction/restitution per surface, rolling resistance) to the same solver, so
//! balls and cylinders push each other (exact sphere-cylinder distance: an algae rests on a
//! standing coral's top), rest on and bounce off capsule colliders (reef pipes), and meet the
//! floor, walls, prisms, bumpers and mechanism colliders (exact closest point on the prism, so no
//! early stop at edges) with the same force limits and contact reports. Ball indices share the
//! piece index space; the coral-specific calls (Count, HeldCount, Poses, Near) skip balls, and
//! BallPositions, BallPoses and NearBalls are their ball counterparts.
//!
//! Call order per 1 ms: robots Step, then CylinderPieces::Step (its forces reach the robots' next
//! Step). Deterministic: no randomness, fixed iteration order.
//!
//! Rust notes: C++ method names are snake_case (`Spawn` → `spawn`); C++ default arguments are
//! kept as full parameter lists (each method's doc says the C++ defaults). Overloads:
//! `Poses(bool)` → `poses`, `Poses(CylinderState)` → `poses_in_state`. The robots the C++ keeps
//! as `SwerveSim*` are `Rc<RefCell<SwerveSim>>` here (see `CylinderPieces::add_robot`).

// Index loops, `!(a < b)` and late initialization mirror the C++ line by line (and keep its NaN
// semantics), so these style lints are off for the port.
#![allow(
    clippy::needless_range_loop,
    clippy::nonminimal_bool,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::needless_late_init,
    clippy::too_many_arguments,
    clippy::excessive_precision
)]

use std::cell::RefCell;
use std::cmp::Ordering;
use std::rc::Rc;

use mayhem_sim::cpp;
use mayhem_sim::field::{geometry, Obstacles, Terrain, Vec2, Vec3};
use mayhem_sim::swerve::vec::{self, Mat3, Quat};
use mayhem_sim::swerve::{Pose3, SwerveSim};
use mayhem_sim::{GRAVITY, PI};

/// Ball pieces in a CylinderPieces world (2025 REEFSCAPE algae: a 16.25 in, 1.4 lb playground
/// ball). Friction and restitution apply to that surface type; mechanism colliders use their own.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereParams {
    pub radius: f64,
    pub mass: f64,
    /// I = inertiaFactor m r^2 (2/3 thin shell, 2/5 solid)
    pub inertia_factor: f64,
    pub floor_friction: f64,
    pub floor_restitution: f64,
    /// Rolling resistance: torque against the ball's rotation of rollingResistance * N * radius
    /// (N: normal force from below). A soft ball flattens where it is pressed, so raise it for a
    /// squashed ball; 0.04 matches a playground ball rolling on carpet.
    pub rolling_resistance: f64,
    pub obstacle_friction: f64,
    pub obstacle_restitution: f64,
    pub robot_friction: f64,
    pub robot_restitution: f64,
    /// ball-ball and ball-cylinder
    pub piece_friction: f64,
    pub piece_restitution: f64,
}

impl Default for SphereParams {
    fn default() -> Self {
        Self {
            radius: 0.20638,
            mass: 0.635,
            inertia_factor: 2.0 / 3.0,
            floor_friction: 0.8,
            floor_restitution: 0.55,
            rolling_resistance: 0.04,
            obstacle_friction: 0.6,
            obstacle_restitution: 0.5,
            robot_friction: 0.6,
            robot_restitution: 0.4,
            piece_friction: 0.5,
            piece_restitution: 0.4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderParams {
    // Shape (2025 REEFSCAPE coral: 4.5 in OD PVC, 11.875 in long, 1.5 lb).
    pub radius: f64,
    pub length: f64,
    pub mass: f64,
    /// inertia only (hollow tube); 0 = solid
    pub inner_radius: f64,
    // Carpet.
    pub floor_friction: f64,
    pub floor_restitution: f64,
    /// torque about the axis = rollingResistance * N * radius
    pub rolling_resistance: f64,
    // Field elements, robots, other pieces (mechanism colliders carry their own).
    pub obstacle_friction: f64,
    pub obstacle_restitution: f64,
    pub robot_friction: f64,
    pub robot_restitution: f64,
    pub piece_friction: f64,
    pub piece_restitution: f64,
    pub piece_contacts: bool,
    /// m/s: slower impacts do not bounce
    pub rest_speed: f64,
    /// bumper box top above the robot's floor reference; < 0: RobotHeight()
    pub robot_box_top_m: f64,
    /// Cap on the total contact force (normal plus friction, N) one robot's bumper box can put on
    /// the pieces in a step, and so on the reaction the robot feels from it. Infinite: rigid.
    pub robot_max_force: f64,
    // Solver.
    pub velocity_iterations: i32,
    pub position_iterations: i32,
    /// m, speculative contact distance (plus the step's travel)
    pub contact_margin: f64,
    pub penetration_slop: f64,
    pub correction: f64,
    pub max_push_speed: f64,
    /// rad from vertical still counted as Standing
    pub standing_angle: f64,
    pub sleep_speed: f64,
    pub sleep_angular_speed: f64,
    pub sleep_time: f64,
    /// balls added with SpawnBall
    pub sphere: SphereParams,
}

impl Default for CylinderParams {
    fn default() -> Self {
        Self {
            radius: 0.05715,
            length: 0.301625,
            mass: 0.6804,
            inner_radius: 0.0511,
            floor_friction: 0.8,
            floor_restitution: 0.2,
            rolling_resistance: 0.04,
            obstacle_friction: 0.4,
            obstacle_restitution: 0.2,
            robot_friction: 0.6,
            robot_restitution: 0.2,
            piece_friction: 0.3,
            piece_restitution: 0.2,
            piece_contacts: true,
            rest_speed: 0.15,
            robot_box_top_m: -1.0,
            robot_max_force: f64::INFINITY,
            velocity_iterations: 10,
            position_iterations: 4,
            contact_margin: 0.003,
            penetration_slop: 0.0005,
            correction: 0.2,
            max_push_speed: 3.0,
            standing_angle: 0.35,
            sleep_speed: 0.01,
            sleep_angular_speed: 0.05,
            sleep_time: 0.3,
            sphere: SphereParams::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PieceShape {
    Cylinder,
    Sphere,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CylinderState {
    Standing,
    Lying,
    Flying,
    Held,
    Removed,
}

/// Position of the centre and orientation; the cylinder's axis is the local x axis.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CylinderPose {
    pub position: Vec3,
    pub orientation: Quat,
}

impl CylinderPose {
    pub fn axis(&self) -> Vec3 {
        let r = vec::to_matrix(&self.orientation);
        [r[0], r[3], r[6]]
    }
    /// Lying on the carpet (z = radius) at (x, y) with its axis along yaw.
    pub fn lying(x: f64, y: f64, yaw: f64, radius: f64) -> CylinderPose {
        CylinderPose {
            position: [x, y, radius],
            orientation: vec::from_euler(0.0, 0.0, yaw),
        }
    }
    /// Standing on its end at (x, y) (axis +z; yaw turns it about the axis). C++ default: yaw = 0.
    pub fn standing(x: f64, y: f64, length: f64, yaw: f64) -> CylinderPose {
        CylinderPose {
            position: [x, y, length / 2.0],
            orientation: vec::from_euler(yaw, -PI / 2.0, 0.0),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    /// world frame
    pub position: Vec3,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub orientation: Quat,
    pub state: CylinderState,
    /// Held: robot index (or any storage id)
    pub owner: i32,
    pub asleep: bool,
    pub still_time: f64,
    pub steps_since_contact: i32,
    /// Sphere: a ball (SpawnBall); never Standing
    pub shape: PieceShape,
}

impl Default for Cylinder {
    fn default() -> Self {
        Self {
            position: [0.0, 0.0, 0.0],
            velocity: [0.0, 0.0, 0.0],
            angular_velocity: [0.0, 0.0, 0.0],
            orientation: Quat::default(),
            state: CylinderState::Removed,
            owner: -1,
            asleep: false,
            still_time: 0.0,
            steps_since_contact: 1000,
            shape: PieceShape::Cylinder,
        }
    }
}

impl Cylinder {
    pub fn axis(&self) -> Vec3 {
        let r = vec::to_matrix(&self.orientation);
        [r[0], r[3], r[6]]
    }
    pub fn pose(&self) -> CylinderPose {
        CylinderPose {
            position: self.position,
            orientation: self.orientation,
        }
    }
}

/// `MechanismCollider::Shape` in C++.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ColliderShape {
    Polygon,
    Capsule,
}

/// A kinematic mechanism shape. Polygon: a convex outline in the frame's x-z plane, extruded over
/// `width` along the frame's y (centred). Capsule: segment a-b in the frame, with a radius. The
/// frame's pose and velocity (of its origin) are in the world, or relative to robot `robot`'s
/// origin frame (x forward, y left, z up from the floor reference) when robotFrame is true.
#[derive(Clone, Debug, PartialEq)]
pub struct MechanismCollider {
    pub name: String,
    pub shape: ColliderShape,
    /// CylinderPieces::AddRobot index: reaction goes there; -1: none
    pub robot: i32,
    /// pose/velocity relative to the robot (needs robot >= 0)
    pub robot_frame: bool,
    pub enabled: bool,
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    /// Polygon: (x, z) points, convex, any winding
    pub outline: Vec<Vec2>,
    /// Polygon: extent along the frame's y
    pub width: f64,
    /// Capsule
    pub a: Vec3,
    pub b: Vec3,
    /// Capsule
    pub radius: f64,
    pub friction: f64,
    pub restitution: f64,
    /// Contact compliance (N/m of overlap): a piece squeezed by the collider feels a normal force
    /// of stiffness x overlap even when nothing is moving toward it, so a roller or belt pressing
    /// on a piece grips it and drives it by friction (compliant wheels squeeze a coral a few mm).
    /// 0: rigid.
    pub stiffness: f64,
    /// Cap on the total contact force (normal plus friction, N) this collider can put on all
    /// pieces in a step, like a mechanism that back-drives or current-limits: a piece pinched
    /// against the carpet, a wall or the robot is squeezed or slips instead of being pushed
    /// without limit, and the reaction on `robot` is capped the same way. Infinite (default): a
    /// rigid, unstoppable shape.
    pub max_force: f64,
    /// Colliders of one robot with the same forceGroup (>= 0) are one mechanism: they share one
    /// force budget, the smallest maxForce among them, so an arm built from several shapes
    /// (stages, end effector, wheel stacks) cannot push with several times its limit. -1: its own
    /// budget.
    pub force_group: i32,
}

impl Default for MechanismCollider {
    fn default() -> Self {
        Self {
            name: String::new(),
            shape: ColliderShape::Polygon,
            robot: -1,
            robot_frame: true,
            enabled: true,
            position: [0.0, 0.0, 0.0],
            orientation: Quat::default(),
            velocity: [0.0, 0.0, 0.0],
            angular_velocity: [0.0, 0.0, 0.0],
            outline: Vec::new(),
            width: 0.3,
            a: [0.0, 0.0, 0.0],
            b: [0.0, 0.0, 0.0],
            radius: 0.02,
            friction: 0.5,
            restitution: 0.1,
            stiffness: 3000.0,
            max_force: f64::INFINITY,
            force_group: -1,
        }
    }
}

impl MechanismCollider {
    /// Place a world-frame collider (robotFrame = false) from a pose and velocity given in robot
    /// `sim`'s frame, exactly as robotFrame = true would at the current robot state. Lets robot
    /// code keep `robot` >= 0 (for reactions) while positioning the shape itself. Call it every
    /// step. C++ defaults: frame_orientation = identity, frame_velocity = frame_angular_velocity =
    /// {0, 0, 0}.
    pub fn set_from_robot_frame(
        &mut self,
        sim: &SwerveSim,
        frame_position: Vec3,
        frame_orientation: Quat,
        frame_velocity: Vec3,
        frame_angular_velocity: Vec3,
    ) {
        self.robot_frame = false;
        let pose = sim.pose3();
        let vel = sim.field_velocity();
        let rq = vec::from_euler(pose.roll, pose.pitch, pose.yaw);
        let rr = vec::to_matrix(&rq);
        let rel = vec::mul(&rr, frame_position);
        let wr = [0.0, 0.0, vel.omega];
        self.position = vec::add([pose.x, pose.y, pose.z], rel);
        self.velocity = vec::add(
            vec::add([vel.vx, vel.vy, 0.0], vec::cross(wr, rel)),
            vec::mul(&rr, frame_velocity),
        );
        self.angular_velocity = vec::add(wr, vec::mul(&rr, frame_angular_velocity));
        let a = &rq;
        let b = &frame_orientation;
        self.orientation = Quat {
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        };
    }
}

/// What a piece touched.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CylinderContactSource {
    Floor,
    Wall,
    Prism,
    Robot,
    Collider,
    Piece,
}

/// One piece's contact with one thing in the last Step (CylinderPieces::LastContacts), summed
/// over that pair's contact points. `index`: the Obstacles wall or prism index, AddRobot index,
/// AddCollider index or other piece; -1 for the floor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderContact {
    pub piece: i32,
    pub source: CylinderContactSource,
    pub index: i32,
    /// robot that felt the reaction (bumper box or collider's robot); -1: none
    pub robot: i32,
    /// on the piece, N*s, field frame (normal plus friction)
    pub impulse: Vec3,
    /// N*s
    pub normal_impulse: f64,
    /// normal-impulse-weighted contact point
    pub point: Vec3,
    /// the collider's or bumper's maxForce capped it this step
    pub limited: bool,
}

impl Default for CylinderContact {
    fn default() -> Self {
        Self {
            piece: -1,
            source: CylinderContactSource::Floor,
            index: -1,
            robot: -1,
            impulse: [0.0, 0.0, 0.0],
            normal_impulse: 0.0,
            point: [0.0, 0.0, 0.0],
            limited: false,
        }
    }
}

/// A piece near an intake segment (CylinderPieces::Near).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderNear {
    pub index: i32,
    /// piece surface to the segment (< 0: overlapping)
    pub distance: f64,
    pub on_piece: Vec3,
    pub on_segment: Vec3,
    pub pose: CylinderPose,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub state: CylinderState,
}

impl Default for CylinderNear {
    fn default() -> Self {
        Self {
            index: -1,
            distance: 0.0,
            on_piece: [0.0, 0.0, 0.0],
            on_segment: [0.0, 0.0, 0.0],
            pose: CylinderPose::default(),
            velocity: [0.0, 0.0, 0.0],
            angular_velocity: [0.0, 0.0, 0.0],
            state: CylinderState::Removed,
        }
    }
}

/// inside: n . x <= d
#[derive(Clone, Copy, Debug)]
struct Plane {
    n: Vec3,
    d: f64,
    push: bool,
}

/// A kinematic convex shape: velocity field v + omega x (p - origin).
#[derive(Clone, Debug)]
struct Hull {
    faces: Vec<Plane>,
    lo: Vec3,
    hi: Vec3,
    origin: Vec3,
    vel: Vec3,
    omega: Vec3,
    mu: f64,
    e: f64,
    k: f64,
    robot: i32,
    moving: bool,
    src: CylinderContactSource,
    src_index: i32,
    group: i32,
    // The same shape as a right prism, for exact ball contacts: convex CCW polygon in (u, v) about
    // po, extruded along w over [wMin, wMax]. wMinPush false: the w-min face never pushes.
    po: Vec3,
    eu: Vec3,
    ev: Vec3,
    ew: Vec3,
    poly: Vec<Vec2>,
    w_min: f64,
    w_max: f64,
    w_min_push: bool,
}

impl Default for Hull {
    fn default() -> Self {
        Self {
            faces: Vec::new(),
            lo: [0.0, 0.0, 0.0],
            hi: [0.0, 0.0, 0.0],
            origin: [0.0, 0.0, 0.0],
            vel: [0.0, 0.0, 0.0],
            omega: [0.0, 0.0, 0.0],
            mu: 0.0,
            e: 0.0,
            k: 0.0,
            robot: -1,
            moving: false,
            src: CylinderContactSource::Prism,
            src_index: -1,
            group: -1,
            po: [0.0, 0.0, 0.0],
            eu: [1.0, 0.0, 0.0],
            ev: [0.0, 1.0, 0.0],
            ew: [0.0, 0.0, 1.0],
            poly: Vec::new(),
            w_min: 0.0,
            w_max: 0.0,
            w_min_push: true,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Capsule {
    a: Vec3,
    b: Vec3,
    radius: f64,
    origin: Vec3,
    vel: Vec3,
    omega: Vec3,
    mu: f64,
    e: f64,
    k: f64,
    robot: i32,
    src_index: i32,
    group: i32,
    moving: bool,
}

impl Default for Capsule {
    fn default() -> Self {
        Self {
            a: [0.0, 0.0, 0.0],
            b: [0.0, 0.0, 0.0],
            radius: 0.0,
            origin: [0.0, 0.0, 0.0],
            vel: [0.0, 0.0, 0.0],
            omega: [0.0, 0.0, 0.0],
            mu: 0.0,
            e: 0.0,
            k: 0.0,
            robot: -1,
            src_index: -1,
            group: -1,
            moving: false,
        }
    }
}

/// The surface a contact is against. C++ aggregate-initializes the leading fields and leaves
/// `k = 0, src = Floor, srcIndex = -1, group = -1`; `Surf::new` takes the leading six.
#[derive(Clone, Copy, Debug)]
struct Surf {
    origin: Vec3,
    vel: Vec3,
    omega: Vec3,
    mu: f64,
    e: f64,
    robot: i32,
    k: f64,
    src: CylinderContactSource,
    src_index: i32,
    group: i32,
}

impl Surf {
    fn new(origin: Vec3, vel: Vec3, omega: Vec3, mu: f64, e: f64, robot: i32) -> Self {
        Self {
            origin,
            vel,
            omega,
            mu,
            e,
            robot,
            k: 0.0,
            src: CylinderContactSource::Floor,
            src_index: -1,
            group: -1,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Contact {
    a: i32,
    b: i32,
    robot: i32,
    p: Vec3,
    n: Vec3,
    ra: Vec3,
    rb: Vec3,
    surface_vel: Vec3,
    t1: Vec3,
    t2: Vec3,
    depth: f64,
    mu: f64,
    target: f64,
    mass_n: f64,
    mass_t1: f64,
    mass_t2: f64,
    min_jn: f64,
    src: CylinderContactSource,
    src_index: i32,
    group: i32,
    jn: f64,
    jt1: f64,
    jt2: f64,
    jp: f64,
}

impl Default for Contact {
    fn default() -> Self {
        Self {
            a: -1,
            b: -1,
            robot: -1,
            p: [0.0, 0.0, 0.0],
            n: [0.0, 0.0, 0.0],
            ra: [0.0, 0.0, 0.0],
            rb: [0.0, 0.0, 0.0],
            surface_vel: [0.0, 0.0, 0.0],
            t1: [0.0, 0.0, 0.0],
            t2: [0.0, 0.0, 0.0],
            depth: 0.0,
            mu: 0.0,
            target: 0.0,
            mass_n: 0.0,
            mass_t1: 0.0,
            mass_t2: 0.0,
            min_jn: 0.0,
            src: CylinderContactSource::Floor,
            src_index: -1,
            group: -1,
            jn: 0.0,
            jt1: 0.0,
            jt2: 0.0,
            jp: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Surface {
    distance: f64,
    normal: Vec3,
    point: Vec3,
}

/// m/s
const GRIP_SPEED: f64 = 0.05;

/// The coral/algae world.
///
/// Robots: the C++ keeps `SwerveSim*` (`AddRobot(m_swerve.get())`, the robot's PhysicsWorld owns
/// the drivetrain and the game owns this world and calls `Step` itself), reads the pose, velocity
/// and params in `Step` and calls `ApplyExternalForce3` at its end. Here each robot is an
/// `Option<Rc<RefCell<SwerveSim>>>` (None = the C++ null pointer, skipped): `step` borrows it
/// (shared while building the bumper boxes and robot-frame colliders, mutably for the
/// reactions), so the caller must not hold a borrow of a robot across `step`.
pub struct CylinderPieces {
    p: CylinderParams,
    h: f64,
    inv_mass: f64,
    inv_ia: f64,
    inv_it: f64,
    // balls
    rs: f64,
    inv_mass_s: f64,
    inv_is: f64,
    pieces: Vec<Cylinder>,
    robots: Vec<Option<Rc<RefCell<SwerveSim>>>>,
    robot_impulse: Vec<Vec3>,
    colliders: Vec<MechanismCollider>,
    // Per-step scratch (kept to reuse capacity).
    axis: Vec<Vec3>,
    side: Vec<Vec3>,
    pv: Vec<Vec3>,
    pw: Vec<Vec3>,
    touched: Vec<u8>,
    support: Vec<f64>,
    hulls: Vec<Hull>,
    /// EdgeSeparated scratch
    hull_verts: Vec<Vec3>,
    hull_count: usize,
    capsules: Vec<Capsule>,
    contacts: Vec<Contact>,
    /// per force-limited shape: normal budget (N) and this step's total (N*s)
    group_force: Vec<f64>,
    group_sum: Vec<f64>,
    /// {robot, forceGroup, groupForce_ index or -1}
    shared_groups: Vec<[i32; 3]>,
    reports: Vec<CylinderContact>,
}

impl Default for CylinderPieces {
    fn default() -> Self {
        Self::new(CylinderParams::default())
    }
}

/// NewHull: the next hull of the pool, reset (only the fields the C++ resets: the rest keep the
/// values the slot had last step and are written by every caller that reads them).
fn new_hull(hulls: &mut Vec<Hull>, hull_count: &mut usize) -> usize {
    if *hull_count == hulls.len() {
        hulls.push(Hull::default());
    }
    let idx = *hull_count;
    *hull_count += 1;
    let h = &mut hulls[idx];
    h.faces.clear();
    h.vel = [0.0, 0.0, 0.0];
    h.omega = [0.0, 0.0, 0.0];
    h.k = 0.0;
    h.robot = -1;
    h.src = CylinderContactSource::Prism;
    h.src_index = -1;
    h.group = -1;
    h.moving = false;
    idx
}

/// A force budget shared by one collider's or bumper's contacts; -1 when unlimited.
fn new_group(group_force: &mut Vec<f64>, max_force: f64, mu: f64) -> i32 {
    if !(max_force < f64::INFINITY) {
        return -1;
    }
    // Normal budget such that normal plus friction (|j| <= sqrt(1 + mu^2) jn) stays within maxForce.
    group_force.push(cpp::max(0.0, max_force) / (1.0 + mu * mu).sqrt());
    group_force.len() as i32 - 1
}

/// A collider's force budget: its own, or the one its forceGroup shares on its robot.
fn collider_group(
    colliders: &[MechanismCollider],
    col: &MechanismCollider,
    group_force: &mut Vec<f64>,
    shared_groups: &mut Vec<[i32; 3]>,
) -> i32 {
    if col.force_group < 0 {
        return new_group(group_force, col.max_force, col.friction);
    }
    for g in shared_groups.iter() {
        if g[0] == col.robot && g[1] == col.force_group {
            return g[2];
        }
    }
    let mut budget = f64::INFINITY;
    for other in colliders {
        if other.enabled && other.robot == col.robot && other.force_group == col.force_group {
            budget = cpp::min(
                budget,
                cpp::max(0.0, other.max_force) / (1.0 + other.friction * other.friction).sqrt(),
            );
        }
    }
    let mut index = -1;
    if budget < f64::INFINITY {
        group_force.push(budget);
        index = group_force.len() as i32 - 1;
    }
    shared_groups.push([col.robot, col.force_group, index]);
    index
}

fn quat_mul(a: &Quat, b: &Quat) -> Quat {
    Quat {
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    }
}

fn simulated(c: &Cylinder) -> bool {
    c.state != CylinderState::Held && c.state != CylinderState::Removed
}
fn awake(c: &Cylinder) -> bool {
    simulated(c) && !c.asleep
}
fn overlap(alo: Vec3, ahi: Vec3, blo: Vec3, bhi: Vec3) -> bool {
    for k in 0..3 {
        if ahi[k] < blo[k] || bhi[k] < alo[k] {
            return false;
        }
    }
    true
}
fn normalize(v: Vec3) -> Vec3 {
    let l = vec::norm(v);
    if l > 1e-15 {
        vec::scale(v, 1.0 / l)
    } else {
        [1.0, 0.0, 0.0]
    }
}
fn any_perp(n: Vec3) -> Vec3 {
    normalize(vec::cross(
        n,
        if n[2].abs() < 0.9 {
            [0.0, 0.0, 1.0]
        } else {
            [1.0, 0.0, 0.0]
        },
    ))
}

/// Closest points of segments p1-q1 and p2-q2 (Ericson); s, t in [0, 1]. Returns (s, t).
fn closest_segments(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (f64, f64) {
    let d1 = vec::sub(q1, p1);
    let d2 = vec::sub(q2, p2);
    let r = vec::sub(p1, p2);
    let a = vec::dot(d1, d1);
    let e = vec::dot(d2, d2);
    let f = vec::dot(d2, r);
    if a <= 1e-15 && e <= 1e-15 {
        return (0.0, 0.0);
    }
    if a <= 1e-15 {
        return (0.0, cpp::clamp(f / e, 0.0, 1.0));
    }
    let c = vec::dot(d1, r);
    if e <= 1e-15 {
        return (cpp::clamp(-c / a, 0.0, 1.0), 0.0);
    }
    let b = vec::dot(d1, d2);
    let denom = a * e - b * b;
    let mut s = if denom > 1e-15 {
        cpp::clamp((b * f - c * e) / denom, 0.0, 1.0)
    } else {
        0.0
    };
    let mut t = (b * s + f) / e;
    if t < 0.0 {
        t = 0.0;
        s = cpp::clamp(-c / a, 0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = cpp::clamp((b - c) / a, 0.0, 1.0);
    }
    (s, t)
}

/// `std::stable_sort` with `x.distance < y.distance` (ties keep index order).
fn sort_nearest(out: &mut [CylinderNear]) {
    out.sort_by(|x, y| {
        if x.distance < y.distance {
            Ordering::Less
        } else if y.distance < x.distance {
            Ordering::Greater
        } else {
            Ordering::Equal
        }
    });
}

impl CylinderPieces {
    /// C++ default: `params = {}` (`CylinderParams::default()`).
    pub fn new(params: CylinderParams) -> Self {
        let p = params;
        let h = p.length / 2.0;
        let rr = p.radius * p.radius + p.inner_radius * p.inner_radius;
        let inv_mass = 1.0 / p.mass;
        let inv_ia = 1.0 / (p.mass * rr / 2.0);
        let inv_it = 1.0 / (p.mass * (3.0 * rr + p.length * p.length) / 12.0);
        let rs = p.sphere.radius;
        let inv_mass_s = 1.0 / p.sphere.mass;
        let inv_is = 1.0 / (p.sphere.inertia_factor * p.sphere.mass * rs * rs);
        Self {
            p,
            h,
            inv_mass,
            inv_ia,
            inv_it,
            rs,
            inv_mass_s,
            inv_is,
            pieces: Vec::new(),
            robots: Vec::new(),
            robot_impulse: Vec::new(),
            colliders: Vec::new(),
            axis: Vec::new(),
            side: Vec::new(),
            pv: Vec::new(),
            pw: Vec::new(),
            touched: Vec::new(),
            support: Vec::new(),
            hulls: Vec::new(),
            hull_verts: Vec::new(),
            hull_count: 0,
            capsules: Vec::new(),
            contacts: Vec::new(),
            group_force: Vec::new(),
            group_sum: Vec::new(),
            shared_groups: Vec::new(),
            reports: Vec::new(),
        }
    }
    pub fn params(&self) -> &CylinderParams {
        &self.p
    }

    // --- Pieces -----------------------------------------------------------------------------
    /// New piece at a pose (moving or not): touching the floor it settles, else it flies.
    /// C++ defaults: velocity = angular_velocity = {0, 0, 0}.
    pub fn spawn(&mut self, pose: &CylinderPose, velocity: Vec3, angular_velocity: Vec3) -> i32 {
        let i = self.slot();
        let mut c = Cylinder {
            position: pose.position,
            orientation: pose.orientation,
            velocity,
            angular_velocity,
            ..Cylinder::default()
        };
        c.state = self.classify(&c, true);
        c.steps_since_contact = 0;
        self.pieces[i as usize] = c;
        i
    }
    /// C++ default: yaw = 0.
    pub fn spawn_lying(&mut self, x: f64, y: f64, yaw: f64) -> i32 {
        self.spawn(
            &CylinderPose::lying(x, y, yaw, self.p.radius),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
    }
    /// C++ default: yaw = 0.
    pub fn spawn_standing(&mut self, x: f64, y: f64, yaw: f64) -> i32 {
        self.spawn(
            &CylinderPose::standing(x, y, self.p.length, yaw),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
    }
    /// Move a piece (any state but Removed) to a pose, at rest, back under physics.
    pub fn place(&mut self, i: i32, pose: &CylinderPose) {
        let shape = self.at(i).shape;
        let fresh = self.spawned(pose, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], shape);
        *self.at(i) = fresh;
    }
    /// Robot code takes the piece: no physics, no contacts until Release.
    pub fn hold(&mut self, i: i32, owner: i32) {
        let c = self.at(i);
        c.state = CylinderState::Held;
        c.owner = owner;
        c.angular_velocity = [0.0, 0.0, 0.0];
        c.velocity = c.angular_velocity;
        c.asleep = false;
    }
    /// Where a held piece is (call every loop while carrying it, so Poses() logs it there).
    pub fn set_held_pose(&mut self, i: i32, pose: &CylinderPose) {
        let c = self.at(i);
        c.position = pose.position;
        c.orientation = pose.orientation;
    }
    /// Let go of a piece (held or not) at a pose and velocity; it flies until it touches.
    /// C++ defaults: velocity = angular_velocity = {0, 0, 0}.
    pub fn release(&mut self, i: i32, pose: &CylinderPose, velocity: Vec3, angular_velocity: Vec3) {
        let shape = self.at(i).shape;
        let mut c = self.spawned(pose, velocity, angular_velocity, shape);
        c.state = CylinderState::Flying;
        c.steps_since_contact = 1000;
        *self.at(i) = c;
    }
    pub fn remove(&mut self, i: i32) {
        self.at(i).state = CylinderState::Removed;
    }
    /// Impulse (N*s, world) at a world point, e.g. intake wheels pulling a piece in. Wakes it.
    pub fn apply_impulse(&mut self, i: i32, point: Vec3, impulse: Vec3) {
        let mut c = *self.at(i);
        if !simulated(&c) {
            return;
        }
        c.asleep = false;
        c.still_time = 0.0;
        let ui = i as usize;
        c.velocity = vec::add(c.velocity, vec::scale(impulse, self.inv_mass_of(ui)));
        let r = vec::sub(point, c.position);
        c.angular_velocity = vec::add(
            c.angular_velocity,
            self.inv_inertia_of_axis(ui, c.axis(), vec::cross(r, impulse)),
        );
        self.pieces[ui] = c;
    }
    pub fn wake(&mut self, i: i32) {
        self.at(i).asleep = false;
        self.at(i).still_time = 0.0;
    }

    // --- Balls ------------------------------------------------------------------------------
    /// New ball (centre, velocity, spin); Hold, SetHeldPose, Release, Remove, ApplyImpulse, Get
    /// work as for coral. C++ defaults: velocity = angular_velocity = {0, 0, 0}.
    pub fn spawn_ball(&mut self, position: Vec3, velocity: Vec3, angular_velocity: Vec3) -> i32 {
        let i = self.slot();
        let c = self.spawned(
            &CylinderPose {
                position,
                orientation: Quat::default(),
            },
            velocity,
            angular_velocity,
            PieceShape::Sphere,
        );
        self.pieces[i as usize] = c;
        i
    }
    /// A ball resting on the carpet at (x, y).
    pub fn spawn_ball_on_floor(&mut self, x: f64, y: f64) -> i32 {
        self.spawn_ball([x, y, self.rs], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    }
    /// Release a ball at a centre and velocity (no orientation needed). C++ defaults: velocity =
    /// angular_velocity = {0, 0, 0}.
    pub fn release_ball(&mut self, i: i32, position: Vec3, velocity: Vec3, angular_velocity: Vec3) {
        let orientation = self.at(i).orientation;
        self.release(
            i,
            &CylinderPose {
                position,
                orientation,
            },
            velocity,
            angular_velocity,
        );
    }
    pub fn is_ball(&self, i: i32) -> bool {
        self.pieces[i as usize].shape == PieceShape::Sphere
    }
    pub fn ball_count(&self, s: CylinderState) -> usize {
        let mut n = 0;
        for c in &self.pieces {
            n += (c.shape == PieceShape::Sphere && c.state == s) as usize;
        }
        n
    }
    pub fn held_ball_count(&self, owner: i32) -> i32 {
        let mut n = 0;
        for c in &self.pieces {
            n += (c.shape == PieceShape::Sphere
                && c.state == CylinderState::Held
                && c.owner == owner) as i32;
        }
        n
    }
    /// Centres of all balls not Removed (held ones where SetHeldPose put them), for Sim/Algae.
    /// C++ default: include_held = true.
    pub fn ball_positions(&self, include_held: bool) -> Vec<Vec3> {
        let mut out = Vec::new();
        for c in &self.pieces {
            if c.shape == PieceShape::Sphere
                && c.state != CylinderState::Removed
                && (include_held || c.state != CylinderState::Held)
            {
                out.push(c.position);
            }
        }
        out
    }
    /// Ball poses with their rotation (a spinning ball's logo turns in AdvantageScope). C++
    /// default: include_held = true.
    pub fn ball_poses(&self, include_held: bool) -> Vec<CylinderPose> {
        let mut out = Vec::new();
        for c in &self.pieces {
            if c.shape == PieceShape::Sphere
                && c.state != CylinderState::Removed
                && (include_held || c.state != CylinderState::Held)
            {
                out.push(c.pose());
            }
        }
        out
    }
    /// Balls (not Held or Removed) whose surface is within d of segment a-b, nearest first.
    pub fn near_balls(&self, a: Vec3, b: Vec3, d: f64) -> Vec<CylinderNear> {
        let mut out = Vec::new();
        for i in 0..self.pieces.len() {
            let c = &self.pieces[i];
            if c.shape != PieceShape::Sphere || !simulated(c) {
                continue;
            }
            let e = vec::sub(b, a);
            let ee = vec::dot(e, e);
            let t = if ee > 0.0 {
                cpp::clamp(vec::dot(vec::sub(c.position, a), e) / ee, 0.0, 1.0)
            } else {
                0.0
            };
            let q = vec::add(a, vec::scale(e, t));
            let dq = vec::sub(q, c.position);
            let dist = vec::norm(dq);
            if dist - self.rs > d {
                continue;
            }
            out.push(CylinderNear {
                index: i as i32,
                distance: dist - self.rs,
                on_piece: vec::add(
                    c.position,
                    vec::scale(
                        if dist > 1e-12 {
                            vec::scale(dq, 1.0 / dist)
                        } else {
                            [0.0, 0.0, -1.0]
                        },
                        self.rs,
                    ),
                ),
                on_segment: q,
                pose: c.pose(),
                velocity: c.velocity,
                angular_velocity: c.angular_velocity,
                state: c.state,
            });
        }
        sort_nearest(&mut out);
        out
    }

    pub fn pieces(&self) -> &[Cylinder] {
        &self.pieces
    }
    pub fn get(&mut self, i: i32) -> &mut Cylinder {
        self.at(i)
    }
    pub fn count(&self, s: CylinderState) -> usize {
        let mut n = 0;
        for c in &self.pieces {
            n += (c.shape == PieceShape::Cylinder && c.state == s) as usize;
        }
        n
    }
    pub fn held_count(&self, owner: i32) -> i32 {
        let mut n = 0;
        for c in &self.pieces {
            n += (c.shape == PieceShape::Cylinder
                && c.state == CylinderState::Held
                && c.owner == owner) as i32;
        }
        n
    }

    /// Every cylinder's pose (held ones where SetHeldPose put them); Removed ones are left out.
    /// C++ default: include_held = true.
    pub fn poses(&self, include_held: bool) -> Vec<CylinderPose> {
        let mut out = Vec::new();
        for c in &self.pieces {
            if c.shape == PieceShape::Cylinder
                && c.state != CylinderState::Removed
                && (include_held || c.state != CylinderState::Held)
            {
                out.push(c.pose());
            }
        }
        out
    }
    /// `Poses(CylinderState)` in C++.
    pub fn poses_in_state(&self, state: CylinderState) -> Vec<CylinderPose> {
        let mut out = Vec::new();
        for c in &self.pieces {
            if c.shape == PieceShape::Cylinder && c.state == state {
                out.push(c.pose());
            }
        }
        out
    }

    /// Pieces (not Held or Removed) whose surface is within d of segment a-b, nearest first (ties
    /// by index). distance < 0 means the segment is inside the piece.
    pub fn near(&self, a: Vec3, b: Vec3, d: f64) -> Vec<CylinderNear> {
        let mut out = Vec::new();
        for i in 0..self.pieces.len() {
            let c = &self.pieces[i];
            if c.shape != PieceShape::Cylinder || !simulated(c) {
                continue;
            }
            let axis = c.axis();
            let mut t = 0.0;
            let s = self.segment_to_cylinder(c.position, axis, a, b, &mut t);
            if s.distance > d {
                continue;
            }
            out.push(CylinderNear {
                index: i as i32,
                distance: s.distance,
                on_piece: s.point,
                on_segment: vec::add(a, vec::scale(vec::sub(b, a), t)),
                pose: c.pose(),
                velocity: c.velocity,
                angular_velocity: c.angular_velocity,
                state: c.state,
            });
        }
        sort_nearest(&mut out);
        out
    }

    // --- Robots and mechanisms -----------------------------------------------------------
    /// `AddRobot(SwerveSim*)`: None is the C++ null pointer (no bumper box, no reactions). The
    /// world shares the robot with its owner; `step` borrows it (see the type's doc).
    pub fn add_robot(&mut self, robot: Option<Rc<RefCell<SwerveSim>>>) -> i32 {
        self.robots.push(robot);
        self.robot_impulse.push([0.0, 0.0, 0.0]);
        self.robots.len() as i32 - 1
    }
    /// Total impulse (N*s, field frame) the pieces put on robot r in the last Step.
    pub fn last_robot_impulse(&self, r: i32) -> Vec3 {
        self.robot_impulse[r as usize]
    }
    pub fn add_collider(&mut self, collider: MechanismCollider) -> i32 {
        self.colliders.push(collider);
        self.colliders.len() as i32 - 1
    }
    /// Update a collider's pose/velocity (or enable it) every step before Step.
    pub fn collider(&mut self, i: i32) -> &mut MechanismCollider {
        &mut self.colliders[i as usize]
    }
    pub fn clear_colliders(&mut self) {
        self.colliders.clear();
    }

    /// Advance dt (1 ms). terrain/obstacles may be None (flat carpet, open floor). C++ defaults:
    /// terrain = obstacles = nullptr.
    pub fn step(&mut self, dt: f64, terrain: Option<&Terrain>, obstacles: Option<&Obstacles>) {
        let n = self.pieces.len();
        self.axis.resize(n, [0.0, 0.0, 0.0]);
        self.side.resize(n, [0.0, 0.0, 0.0]);
        self.pv.clear();
        self.pv.resize(n, [0.0, 0.0, 0.0]);
        self.pw.clear();
        self.pw.resize(n, [0.0, 0.0, 0.0]);
        self.touched.clear();
        self.touched.resize(n, 0);
        self.support.clear();
        self.support.resize(n, 0.0);
        for j in self.robot_impulse.iter_mut() {
            *j = [0.0, 0.0, 0.0];
        }
        for i in 0..n {
            let r = vec::to_matrix(&self.pieces[i].orientation);
            self.axis[i] = [r[0], r[3], r[6]];
            self.side[i] = [r[1], r[4], r[7]];
        }
        self.build_shapes(obstacles);
        self.wake_near_moving();
        // Gravity.
        for c in self.pieces.iter_mut() {
            if awake(c) {
                c.velocity[2] -= GRAVITY * dt;
            }
        }
        // Contacts.
        self.contacts.clear();
        // The shapes are only read while the contacts are generated: take them out so the
        // contact code can borrow `self` mutably.
        let hulls = std::mem::take(&mut self.hulls);
        let capsules = std::mem::take(&mut self.capsules);
        for i in 0..n {
            if !awake(&self.pieces[i]) {
                continue;
            }
            let pi = i as i32;
            let m = self.margin(&self.pieces[i], dt);
            self.floor_contacts(pi, terrain, m, dt);
            if let Some(obstacles) = obstacles {
                for wi in 0..obstacles.walls().len() {
                    let w = &obstacles.walls()[wi];
                    let nrm = [w.inward[0], w.inward[1], 0.0];
                    if self.min_along(pi, [0.0, 0.0, 1.0]) > w.height {
                        continue;
                    }
                    let ball = self.ball(i);
                    let mut s = Surf::new(
                        [0.0, 0.0, 0.0],
                        [0.0, 0.0, 0.0],
                        [0.0, 0.0, 0.0],
                        if ball {
                            self.p.sphere.obstacle_friction
                        } else {
                            self.p.obstacle_friction
                        },
                        if ball {
                            self.p.sphere.obstacle_restitution
                        } else {
                            self.p.obstacle_restitution
                        },
                        -1,
                    );
                    s.k = 0.0;
                    s.src = CylinderContactSource::Wall;
                    s.src_index = wi as i32;
                    self.surface_contacts(
                        pi,
                        nrm,
                        nrm[0] * w.point[0] + nrm[1] * w.point[1],
                        None,
                        -1,
                        w.height,
                        &s,
                        m,
                        dt,
                    );
                }
            }
            for k in 0..self.hull_count {
                self.hull_contacts(pi, &hulls[k], m, dt);
            }
            for cap in &capsules {
                self.capsule_contacts(pi, cap, m, dt);
            }
        }
        self.hulls = hulls;
        self.capsules = capsules;
        if self.p.piece_contacts {
            self.piece_contacts(dt);
        }
        self.solve(dt);
        self.build_reports(dt);
        // Rolling resistance, integration, state.
        for i in 0..n {
            let mut c = self.pieces[i];
            if !awake(&c) {
                continue;
            }
            let a = self.axis[i];
            if self.support[i] > 0.0 && c.shape == PieceShape::Sphere {
                // A ball's rolling resistance opposes its whole rotation (rolling and spinning in place).
                let w = vec::norm(c.angular_velocity);
                let dw = cpp::min(
                    w,
                    self.p.sphere.rolling_resistance * self.support[i] * self.rs * self.inv_is * dt,
                );
                if w > 0.0 {
                    c.angular_velocity = vec::scale(c.angular_velocity, (w - dw) / w);
                }
            } else if self.support[i] > 0.0 {
                let wa = vec::dot(c.angular_velocity, a);
                let dw = cpp::min(
                    wa.abs(),
                    self.p.rolling_resistance * self.support[i] * self.p.radius * self.inv_ia * dt,
                );
                c.angular_velocity = vec::sub(
                    c.angular_velocity,
                    vec::scale(a, if wa > 0.0 { dw } else { -dw }),
                );
            }
            c.position = vec::add(c.position, vec::scale(vec::add(c.velocity, self.pv[i]), dt));
            c.orientation =
                vec::integrate(&c.orientation, vec::add(c.angular_velocity, self.pw[i]), dt);
            c.steps_since_contact = if self.touched[i] != 0 {
                0
            } else {
                (c.steps_since_contact + 1).min(1000)
            };
            c.state = self.classify(&c, false);
            let still = self.touched[i] != 0
                && vec::norm(c.velocity) < self.p.sleep_speed
                && vec::norm(c.angular_velocity) < self.p.sleep_angular_speed;
            c.still_time = if still { c.still_time + dt } else { 0.0 };
            if c.still_time > self.p.sleep_time {
                c.asleep = true;
                c.angular_velocity = [0.0, 0.0, 0.0];
                c.velocity = c.angular_velocity;
            }
            if c.position[2] < -1.0 || c.position[0].abs() > 1e3 || c.position[1].abs() > 1e3 {
                c.state = CylinderState::Removed;
            }
            self.pieces[i] = c;
        }
        // Reactions on robots.
        for k in &self.contacts {
            if k.robot < 0 || k.robot as usize >= self.robots.len() {
                continue;
            }
            let Some(robot) = &self.robots[k.robot as usize] else {
                continue;
            };
            let j = vec::add(
                vec::scale(k.n, k.jn),
                vec::add(vec::scale(k.t1, k.jt1), vec::scale(k.t2, k.jt2)),
            );
            if j[0] == 0.0 && j[1] == 0.0 && j[2] == 0.0 {
                continue;
            }
            let r = k.robot as usize;
            self.robot_impulse[r] = vec::sub(self.robot_impulse[r], j);
            robot.borrow_mut().apply_external_force3(
                -j[0] / dt,
                -j[1] / dt,
                -j[2] / dt,
                k.p[0],
                k.p[1],
                k.p[2],
            );
        }
    }

    pub fn last_contact_count(&self) -> usize {
        self.contacts.len()
    }
    /// What each piece touched in the last Step and with what impulse (pairs that pushed only).
    pub fn last_contacts(&self) -> &[CylinderContact] {
        &self.reports
    }
    /// The last Step's contacts with one thing, e.g. (Collider, endEffectorIndex).
    pub fn last_contacts_with(
        &self,
        source: CylinderContactSource,
        index: i32,
    ) -> Vec<CylinderContact> {
        let mut out = Vec::new();
        for r in &self.reports {
            if r.source == source && r.index == index {
                out.push(*r);
            }
        }
        out
    }

    // --- private ---------------------------------------------------------------------------
    /// `At(i)`: `pieces_.at(i)` (panics where the C++ throws std::out_of_range).
    fn at(&mut self, i: i32) -> &mut Cylinder {
        &mut self.pieces[i as usize]
    }
    fn slot(&mut self) -> i32 {
        for i in 0..self.pieces.len() {
            if self.pieces[i].state == CylinderState::Removed {
                return i as i32;
            }
        }
        self.pieces.push(Cylinder::default());
        self.pieces.len() as i32 - 1
    }
    /// C++ default: shape = Cylinder.
    fn spawned(&self, pose: &CylinderPose, v: Vec3, w: Vec3, shape: PieceShape) -> Cylinder {
        let mut c = Cylinder {
            shape,
            position: pose.position,
            orientation: pose.orientation,
            velocity: v,
            angular_velocity: w,
            ..Cylinder::default()
        };
        c.state = self.classify(&c, true);
        c.steps_since_contact = 0;
        c
    }
    /// On spawn: touching the floor (within 1 cm) counts as a contact.
    fn classify(&self, c: &Cylinder, spawn: bool) -> CylinderState {
        let a = c.axis();
        let mut touching = c.steps_since_contact <= 2;
        if c.shape == PieceShape::Sphere {
            if spawn {
                touching = c.position[2] - self.rs < 0.01;
            }
            return if touching {
                CylinderState::Lying
            } else {
                CylinderState::Flying
            };
        }
        if spawn {
            let low = c.position[2]
                - self.h * a[2].abs()
                - self.p.radius * cpp::max(0.0, 1.0 - a[2] * a[2]).sqrt();
            touching = low < 0.01;
        }
        if !touching {
            return CylinderState::Flying;
        }
        if a[2].abs() >= self.p.standing_angle.cos() {
            CylinderState::Standing
        } else {
            CylinderState::Lying
        }
    }

    fn inv_inertia(&self, a: Vec3, x: Vec3) -> Vec3 {
        vec::add(
            vec::scale(x, self.inv_it),
            vec::scale(a, (self.inv_ia - self.inv_it) * vec::dot(a, x)),
        )
    }
    fn ball(&self, i: usize) -> bool {
        self.pieces[i].shape == PieceShape::Sphere
    }
    /// `InvMass(i)` in C++.
    fn inv_mass_of(&self, i: usize) -> f64 {
        if self.ball(i) {
            self.inv_mass_s
        } else {
            self.inv_mass
        }
    }
    /// `InvInertiaOf(i, a, x)` in C++.
    fn inv_inertia_of_axis(&self, i: usize, a: Vec3, x: Vec3) -> Vec3 {
        if self.ball(i) {
            vec::scale(x, self.inv_is)
        } else {
            self.inv_inertia(a, x)
        }
    }
    /// `InvInertiaOf(i, x)` in C++: about this step's axis.
    fn inv_inertia_of(&self, i: usize, x: Vec3) -> Vec3 {
        self.inv_inertia_of_axis(i, self.axis[i], x)
    }
    fn margin(&self, c: &Cylinder, dt: f64) -> f64 {
        let reach = if c.shape == PieceShape::Sphere {
            self.rs
        } else {
            self.h + self.p.radius
        };
        self.p.contact_margin + (vec::norm(c.velocity) + vec::norm(c.angular_velocity) * reach) * dt
    }
    /// min over the piece of n . x.
    fn min_along(&self, i: i32, n: Vec3) -> f64 {
        let c = self.pieces[i as usize].position;
        if self.ball(i as usize) {
            return vec::dot(n, c) - self.rs;
        }
        let na = vec::dot(n, self.axis[i as usize]);
        vec::dot(n, c) - self.h * na.abs() - self.p.radius * cpp::max(0.0, 1.0 - na * na).sqrt()
    }
    /// `Bounds(i, margin, lo, hi)` in C++: returns (lo, hi).
    fn bounds(&self, i: i32, margin: f64) -> (Vec3, Vec3) {
        let c = self.pieces[i as usize].position;
        let a = self.axis[i as usize];
        let mut lo = [0.0; 3];
        let mut hi = [0.0; 3];
        if self.ball(i as usize) {
            for k in 0..3 {
                lo[k] = c[k] - self.rs - margin;
                hi[k] = c[k] + self.rs + margin;
            }
            return (lo, hi);
        }
        for k in 0..3 {
            let e = self.h * a[k].abs()
                + self.p.radius * cpp::max(0.0, 1.0 - a[k] * a[k]).sqrt()
                + margin;
            lo[k] = c[k] - e;
            hi[k] = c[k] + e;
        }
        (lo, hi)
    }

    // --- Shapes for this step ------------------------------------------------------------
    fn build_shapes(&mut self, obstacles: Option<&Obstacles>) {
        let Self {
            p,
            hulls,
            hull_count,
            robots,
            colliders,
            capsules,
            group_force,
            shared_groups,
            ..
        } = self;
        *hull_count = 0;
        group_force.clear();
        shared_groups.clear();
        const BIG: f64 = 1e3;
        if let Some(obstacles) = obstacles {
            for i in 0..obstacles.prisms().len() {
                if !obstacles.enabled(i) {
                    continue;
                }
                let pr = &obstacles.prisms()[i];
                let hi_ = new_hull(hulls, hull_count);
                let h = &mut hulls[hi_];
                let v = &pr.vertices;
                for k in 0..v.len() {
                    let a = v[k];
                    let b = v[(k + 1) % v.len()];
                    let ex = b[0] - a[0];
                    let ey = b[1] - a[1];
                    let len = ex.hypot(ey);
                    if len < 1e-12 {
                        continue;
                    }
                    let nrm = [ey / len, -ex / len, 0.0];
                    h.faces.push(Plane {
                        n: nrm,
                        d: nrm[0] * a[0] + nrm[1] * a[1],
                        push: true,
                    });
                }
                if pr.z_max.is_finite() {
                    h.faces.push(Plane {
                        n: [0.0, 0.0, 1.0],
                        d: pr.z_max,
                        push: true,
                    });
                }
                if pr.z_min > 0.0 {
                    h.faces.push(Plane {
                        n: [0.0, 0.0, -1.0],
                        d: -pr.z_min,
                        push: true,
                    });
                }
                h.lo = [pr.min_x, pr.min_y, pr.z_min];
                h.hi = [
                    pr.max_x,
                    pr.max_y,
                    if pr.z_max.is_finite() { pr.z_max } else { BIG },
                ];
                h.po = [0.0, 0.0, 0.0];
                h.eu = [1.0, 0.0, 0.0];
                h.ev = [0.0, 1.0, 0.0];
                h.ew = [0.0, 0.0, 1.0];
                h.poly.clone_from(v);
                h.w_min = pr.z_min;
                h.w_max = if pr.z_max.is_finite() { pr.z_max } else { BIG };
                h.w_min_push = pr.z_min > 0.0;
                h.mu = p.obstacle_friction;
                h.e = p.obstacle_restitution;
                h.src_index = i as i32;
            }
        }
        for r in 0..robots.len() {
            let Some(robot) = &robots[r] else {
                continue;
            };
            let robot = robot.borrow();
            let pose = robot.pose3();
            let vel = robot.field_velocity();
            let rp = robot.params();
            let c = pose.yaw.cos();
            let s = pose.yaw.sin();
            let hx = rp.bumper_length_x / 2.0;
            let hy = rp.bumper_length_y / 2.0;
            let bottom = pose.z + rp.bumper_bottom_m;
            let top = pose.z
                + if p.robot_box_top_m >= 0.0 {
                    p.robot_box_top_m
                } else {
                    robot.robot_height()
                };
            let hi_ = new_hull(hulls, hull_count);
            let h = &mut hulls[hi_];
            let o = [pose.x, pose.y, pose.z];
            let fx = [c, s, 0.0];
            let fy = [-s, c, 0.0];
            h.faces.push(Plane {
                n: fx,
                d: vec::dot(fx, o) + hx,
                push: true,
            });
            h.faces.push(Plane {
                n: vec::scale(fx, -1.0),
                d: -vec::dot(fx, o) + hx,
                push: true,
            });
            h.faces.push(Plane {
                n: fy,
                d: vec::dot(fy, o) + hy,
                push: true,
            });
            h.faces.push(Plane {
                n: vec::scale(fy, -1.0),
                d: -vec::dot(fy, o) + hy,
                push: true,
            });
            h.faces.push(Plane {
                n: [0.0, 0.0, 1.0],
                d: top,
                push: true,
            });
            h.faces.push(Plane {
                n: [0.0, 0.0, -1.0],
                d: -bottom,
                push: false,
            }); // a bumper never pushes a piece down
            let ex = c.abs() * hx + s.abs() * hy;
            let ey = s.abs() * hx + c.abs() * hy;
            h.lo = [pose.x - ex, pose.y - ey, bottom];
            h.hi = [pose.x + ex, pose.y + ey, top];
            h.po = o;
            h.eu = fx;
            h.ev = fy;
            h.ew = [0.0, 0.0, 1.0];
            h.poly = vec![[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]];
            h.w_min = bottom - pose.z;
            h.w_max = top - pose.z;
            h.w_min_push = false;
            h.origin = o;
            h.vel = [vel.vx, vel.vy, 0.0];
            h.omega = [0.0, 0.0, vel.omega];
            h.mu = p.robot_friction;
            h.e = p.robot_restitution;
            h.robot = r as i32;
            h.moving = true;
            h.src = CylinderContactSource::Robot;
            h.src_index = r as i32;
            h.group = new_group(group_force, p.robot_max_force, h.mu);
        }
        capsules.clear();
        for ci in 0..colliders.len() {
            let col = &colliders[ci];
            if !col.enabled {
                continue;
            }
            // Frame in the world.
            let mut origin = col.position;
            let mut v = col.velocity;
            let mut w = col.angular_velocity;
            let mut rot: Mat3 = vec::to_matrix(&col.orientation);
            let on_robot = col.robot_frame
                && col.robot >= 0
                && (col.robot as usize) < robots.len()
                && robots[col.robot as usize].is_some();
            if on_robot {
                let robot = robots[col.robot as usize].as_ref().unwrap().borrow();
                let pose = robot.pose3();
                let vel = robot.field_velocity();
                let rq = vec::from_euler(pose.roll, pose.pitch, pose.yaw);
                let rr = vec::to_matrix(&rq);
                let rel = vec::mul(&rr, col.position);
                let wr = [0.0, 0.0, vel.omega];
                origin = vec::add([pose.x, pose.y, pose.z], rel);
                v = vec::add(
                    vec::add([vel.vx, vel.vy, 0.0], vec::cross(wr, rel)),
                    vec::mul(&rr, col.velocity),
                );
                w = vec::add(wr, vec::mul(&rr, col.angular_velocity));
                rot = vec::to_matrix(&quat_mul(&rq, &col.orientation));
            }
            let to_world = |x: Vec3| vec::add(origin, vec::mul(&rot, x));
            if col.shape == ColliderShape::Capsule {
                let cap = Capsule {
                    a: to_world(col.a),
                    b: to_world(col.b),
                    radius: col.radius,
                    origin,
                    vel: v,
                    omega: w,
                    mu: col.friction,
                    e: col.restitution,
                    k: col.stiffness,
                    robot: col.robot,
                    src_index: ci as i32,
                    group: collider_group(colliders, col, group_force, shared_groups),
                    moving: vec::norm(v) > 0.0 || vec::norm(w) > 0.0,
                };
                capsules.push(cap);
                continue;
            }
            if col.outline.len() < 3 {
                continue;
            }
            let mut poly = col.outline.clone();
            geometry::make_ccw(&mut poly); // CCW in (x, z)
            let hi_ = new_hull(hulls, hull_count);
            let h = &mut hulls[hi_];
            let face = |h: &mut Hull, n_local: Vec3, d_local: f64| {
                let nw = vec::mul(&rot, n_local);
                h.faces.push(Plane {
                    n: nw,
                    d: d_local + vec::dot(nw, origin),
                    push: true,
                });
            };
            for k in 0..poly.len() {
                let a = poly[k];
                let b = poly[(k + 1) % poly.len()];
                let eu = b[0] - a[0];
                let ev = b[1] - a[1];
                let len = eu.hypot(ev);
                if len < 1e-12 {
                    continue;
                }
                let nl = [ev / len, 0.0, -eu / len];
                face(h, nl, nl[0] * a[0] + nl[2] * a[1]);
            }
            face(h, [0.0, 1.0, 0.0], col.width / 2.0);
            face(h, [0.0, -1.0, 0.0], col.width / 2.0);
            h.lo = [1e300, 1e300, 1e300];
            h.hi = [-1e300, -1e300, -1e300];
            for q in &poly {
                for y in [-col.width / 2.0, col.width / 2.0] {
                    let pw = to_world([q[0], y, q[1]]);
                    for k in 0..3 {
                        h.lo[k] = cpp::min(h.lo[k], pw[k]);
                        h.hi[k] = cpp::max(h.hi[k], pw[k]);
                    }
                }
            }
            h.po = origin;
            h.eu = [rot[0], rot[3], rot[6]]; // frame x
            h.ev = [rot[2], rot[5], rot[8]]; // frame z
            h.ew = [rot[1], rot[4], rot[7]]; // frame y (extrusion)
            h.poly = poly;
            h.w_min = -col.width / 2.0;
            h.w_max = col.width / 2.0;
            h.w_min_push = true;
            h.origin = origin;
            h.vel = v;
            h.omega = w;
            h.mu = col.friction;
            h.e = col.restitution;
            h.k = col.stiffness;
            h.robot = col.robot;
            h.moving = true;
            h.src = CylinderContactSource::Collider;
            h.src_index = ci as i32;
            h.group = collider_group(colliders, col, group_force, shared_groups);
        }
    }

    /// Sleeping pieces wake when a robot, collider or awake piece comes within a few cm.
    fn wake_near_moving(&mut self) {
        const NEAR: f64 = 0.02;
        for i in 0..self.pieces.len() {
            {
                let c = &self.pieces[i];
                if !simulated(c) || !c.asleep {
                    continue;
                }
            }
            let (lo, hi) = self.bounds(i as i32, NEAR);
            let mut wake = false;
            let mut k = 0;
            while k < self.hull_count && !wake {
                wake = self.hulls[k].moving && overlap(lo, hi, self.hulls[k].lo, self.hulls[k].hi);
                k += 1;
            }
            for cap in &self.capsules {
                if wake {
                    break;
                }
                if !cap.moving {
                    continue; // static pipes do not keep resting pieces awake
                }
                let mut clo = [0.0; 3];
                let mut chi = [0.0; 3];
                for k in 0..3 {
                    clo[k] = cpp::min(cap.a[k], cap.b[k]) - cap.radius;
                    chi[k] = cpp::max(cap.a[k], cap.b[k]) + cap.radius;
                }
                wake = overlap(lo, hi, clo, chi);
            }
            let mut j = 0;
            while j < self.pieces.len() && !wake && self.p.piece_contacts {
                if j == i || !awake(&self.pieces[j]) {
                    j += 1;
                    continue;
                }
                let (jlo, jhi) = self.bounds(j as i32, NEAR);
                wake = overlap(lo, hi, jlo, jhi);
                j += 1;
            }
            if wake {
                let c = &mut self.pieces[i];
                c.asleep = false;
                c.still_time = 0.0;
            }
        }
    }

    // --- Contact generation ----------------------------------------------------------------
    fn floor_contacts(&mut self, i: i32, terrain: Option<&Terrain>, m: f64, dt: f64) {
        let mut nrm = [0.0, 0.0, 1.0];
        let mut d = 0.0;
        if let Some(terrain) = terrain {
            if !terrain.empty() {
                let c = self.pieces[i as usize].position;
                nrm = terrain.normal(c[0], c[1]);
                d = nrm[0] * c[0] + nrm[1] * c[1] + nrm[2] * terrain.height(c[0], c[1]);
            }
        }
        if self.min_along(i, nrm) > d + m {
            return;
        }
        let ball = self.ball(i as usize);
        let s = Surf::new(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            if ball {
                self.p.sphere.floor_friction
            } else {
                self.p.floor_friction
            },
            if ball {
                self.p.sphere.floor_restitution
            } else {
                self.p.floor_restitution
            },
            -1,
        );
        self.surface_contacts(i, nrm, d, None, -1, f64::INFINITY, &s, m, dt);
    }

    /// `add` in SurfaceContacts: a contact at p if it is within the margin of the plane.
    fn add_plane_point(&mut self, i: i32, p: Vec3, n: Vec3, d: f64, s: &Surf, m: f64, dt: f64) {
        let depth = d - vec::dot(n, p);
        if depth >= -m {
            self.add_contact(i, -1, p, n, depth, s, dt);
        }
    }

    /// Contacts of piece i against the plane n . x = d (the piece on the +n side), clipped to the
    /// other faces of a hull (clip, except face `skip`) and below maxZ. Candidates: the generator
    /// line nearest the plane (clipped) and the rim points at +-120 degrees from it.
    fn surface_contacts(
        &mut self,
        i: i32,
        n: Vec3,
        d: f64,
        clip: Option<&[Plane]>,
        skip: i32,
        max_z: f64,
        s: &Surf,
        m: f64,
        dt: f64,
    ) {
        let ui = i as usize;
        if self.ball(ui) {
            // one point: the ball's lowest point along -n
            let p = vec::sub(self.pieces[ui].position, vec::scale(n, self.rs));
            let depth = d - vec::dot(n, p);
            if depth >= -m && (p[2] <= max_z || self.pieces[ui].position[2] <= max_z) {
                self.add_contact(i, -1, p, n, depth, s, dt);
            }
            return;
        }
        let c = self.pieces[ui].position;
        let a = self.axis[ui];
        let mut dir = vec::scale(vec::sub(n, vec::scale(a, vec::dot(n, a))), -1.0);
        let len = vec::norm(dir);
        dir = if len > 1e-6 {
            vec::scale(dir, 1.0 / len)
        } else {
            self.side[ui]
        };
        let inside = |p: Vec3| -> bool {
            if p[2] > max_z {
                return false;
            }
            if let Some(clip) = clip {
                for k in 0..clip.len() {
                    if k as i32 != skip && vec::dot(clip[k].n, p) > clip[k].d + m {
                        return false;
                    }
                }
            }
            true
        };
        // Generator line g(t) = base + t a, t in [-h, h], clipped by the other faces.
        let base = vec::add(c, vec::scale(dir, self.p.radius));
        let mut t0 = -self.h;
        let mut t1 = self.h;
        // keep nk . g(t) <= dk
        let clip_line = |nk: Vec3, dk: f64, t0: &mut f64, t1: &mut f64| {
            let f0 = vec::dot(nk, base) - dk;
            let fa = vec::dot(nk, a);
            if fa.abs() < 1e-12 {
                if f0 > 0.0 {
                    *t1 = *t0 - 1.0;
                }
                return;
            }
            let t = -f0 / fa;
            if fa > 0.0 {
                *t1 = cpp::min(*t1, t);
            } else {
                *t0 = cpp::max(*t0, t);
            }
        };
        if max_z.is_finite() {
            clip_line([0.0, 0.0, 1.0], max_z, &mut t0, &mut t1);
        }
        if let Some(clip) = clip {
            for k in 0..clip.len() {
                if k as i32 != skip {
                    clip_line(clip[k].n, clip[k].d + m, &mut t0, &mut t1);
                }
            }
        }
        let before = self.contacts.len();
        if t0 <= t1 {
            self.add_plane_point(i, vec::add(base, vec::scale(a, t0)), n, d, s, m, dt);
            if t1 - t0 > 1e-4 {
                self.add_plane_point(i, vec::add(base, vec::scale(a, t1)), n, d, s, m, dt);
            }
        }
        let cross = vec::cross(a, dir);
        const COS: f64 = -0.5;
        const SIN: f64 = 0.8660254037844386;
        for end in [-1.0, 1.0] {
            for sn in [-SIN, SIN] {
                let p = vec::add(
                    vec::add(c, vec::scale(a, end * self.h)),
                    vec::scale(
                        vec::add(vec::scale(dir, COS), vec::scale(cross, sn)),
                        self.p.radius,
                    ),
                );
                if inside(p) {
                    self.add_plane_point(i, p, n, d, s, m, dt);
                }
            }
        }
        if self.contacts.len() == before && clip.is_some() {
            // Clipped away entirely but overlapping (an edge against the curved side): the deepest end.
            let p0 = vec::add(base, vec::scale(a, -self.h));
            let p1 = vec::add(base, vec::scale(a, self.h));
            let p = if vec::dot(n, p0) <= vec::dot(n, p1) {
                p0
            } else {
                p1
            };
            if d - vec::dot(n, p) > 0.0 {
                self.add_contact(i, -1, p, n, d - vec::dot(n, p), s, dt);
            }
        }
    }

    /// The pushing face of `hull` that piece i is least deep behind, judged on the part of the
    /// piece inside the hull (grown by the margin m): 12 lines along its side, clipped to the hull,
    /// and so its rims. -1 when none of those samples is inside (a corner just touching).
    fn local_face(&self, i: i32, hull: &Hull, m: f64) -> i32 {
        const MAX_FACES: usize = 24;
        let faces = &hull.faces;
        if faces.len() > MAX_FACES {
            return -1;
        }
        let ui = i as usize;
        let c = self.pieces[ui].position;
        let a = self.axis[ui];
        let u = self.side[ui];
        let w = vec::cross(a, u);
        let mut depth = [f64::NEG_INFINITY; MAX_FACES];
        let mut any = false;
        let mut consider = |p: Vec3| {
            any = true;
            for k in 0..faces.len() {
                depth[k] = cpp::max(depth[k], faces[k].d - vec::dot(faces[k].n, p));
            }
        };
        for j in 0..12 {
            let angle = j as f64 * (PI / 6.0);
            let base = vec::add(
                c,
                vec::scale(
                    vec::add(vec::scale(u, angle.cos()), vec::scale(w, angle.sin())),
                    self.p.radius,
                ),
            );
            let mut t0 = -self.h;
            let mut t1 = self.h;
            let mut k = 0;
            while k < faces.len() && t0 <= t1 {
                // keep n . (base + t a) <= d + m
                let f0 = vec::dot(faces[k].n, base) - faces[k].d - m;
                let fa = vec::dot(faces[k].n, a);
                if fa.abs() < 1e-12 {
                    if f0 > 0.0 {
                        t1 = t0 - 1.0;
                    }
                    k += 1;
                    continue;
                }
                let t = -f0 / fa;
                if fa > 0.0 {
                    t1 = cpp::min(t1, t);
                } else {
                    t0 = cpp::max(t0, t);
                }
                k += 1;
            }
            if t0 > t1 {
                continue;
            }
            consider(vec::add(base, vec::scale(a, t0)));
            if t1 > t0 {
                consider(vec::add(base, vec::scale(a, t1)));
            }
        }
        if !any {
            return -1;
        }
        let mut best: i32 = -1;
        for k in 0..faces.len() {
            if faces[k].push && (best < 0 || depth[k] < depth[best as usize]) {
                best = k as i32;
            }
        }
        best
    }

    fn hull_contacts(&mut self, i: i32, hull: &Hull, m: f64, dt: f64) {
        let (lo, hi) = self.bounds(i, m);
        if !overlap(lo, hi, hull.lo, hull.hi) {
            return;
        }
        if self.ball(i as usize) {
            self.ball_hull_contact(i, hull, m, dt);
            return;
        }
        let mut best = f64::NEG_INFINITY;
        let mut best_face: i32 = -1;
        for k in 0..hull.faces.len() {
            let sep = self.min_along(i, hull.faces[k].n) - hull.faces[k].d;
            if sep > m {
                return;
            }
            if hull.faces[k].push && sep > best {
                best = sep;
                best_face = k as i32;
            }
        }
        if best_face < 0 {
            return;
        }
        if self.edge_separated(i, hull, m) {
            return;
        }
        // The face the piece is least deep behind, judged on the part of the piece inside the hull.
        // The whole-piece separation above picks the wrong face for a hull smaller than the piece: a
        // standing coral tipping away from a plate has its base behind the plate's front plane, far
        // "deeper" than it is below the plate's underside, so the underside would win and push the
        // coral back down onto its base (it was then pushed along upright instead of falling).
        let local_face = self.local_face(i, hull, m);
        if local_face >= 0 {
            best_face = local_face;
        }
        let f = hull.faces[best_face as usize];
        let s = Surf {
            origin: hull.origin,
            vel: hull.vel,
            omega: hull.omega,
            mu: hull.mu,
            e: hull.e,
            robot: hull.robot,
            k: hull.k,
            src: hull.src,
            src_index: hull.src_index,
            group: hull.group,
        };
        self.surface_contacts(
            i,
            f.n,
            f.d,
            Some(&hull.faces),
            best_face,
            f64::INFINITY,
            &s,
            m,
            dt,
        );
    }

    /// Whether piece i is clear of `hull` (by more than the margin m) along an axis the hull's face
    /// normals miss: each edge direction crossed with the piece's axis, and the direction from the
    /// piece's axis to each vertex (exact for an edge parallel to the axis). Without them a piece
    /// near a convex edge was in contact with the planes of the faces beside it: a standing coral
    /// passing 2 cm in front of a wheel stack's vertical edge was pushed at its base by a face that
    /// isn't there, and carried along upright instead of tipping over.
    fn edge_separated(&mut self, i: i32, hull: &Hull, m: f64) -> bool {
        if hull.poly.len() < 3 {
            return false;
        }
        let mut verts = std::mem::take(&mut self.hull_verts);
        verts.clear();
        for q in &hull.poly {
            for w in [hull.w_min, hull.w_max] {
                verts.push(vec::add(
                    hull.po,
                    vec::add(
                        vec::add(vec::scale(hull.eu, q[0]), vec::scale(hull.ev, q[1])),
                        vec::scale(hull.ew, w),
                    ),
                ));
            }
        }
        let result = self.edge_separated_with(i, hull, m, &verts);
        self.hull_verts = verts;
        result
    }
    fn edge_separated_with(&self, i: i32, hull: &Hull, m: f64, verts: &[Vec3]) -> bool {
        let ui = i as usize;
        let c = self.pieces[ui].position;
        let a = self.axis[ui];
        let separated = |n: Vec3| -> bool {
            let len = vec::norm(n);
            if len < 1e-9 {
                return false;
            }
            let n = vec::scale(n, 1.0 / len);
            let mut lo = f64::INFINITY;
            let mut hi = -lo;
            for v in verts {
                let d = vec::dot(n, *v);
                lo = cpp::min(lo, d);
                hi = cpp::max(hi, d);
            }
            self.min_along(i, n) - hi > m || lo + self.min_along(i, vec::scale(n, -1.0)) > m
        };
        if separated(vec::cross(a, hull.ew)) {
            return true;
        }
        for k in 0..hull.poly.len() {
            let p0 = hull.poly[k];
            let p1 = hull.poly[(k + 1) % hull.poly.len()];
            if separated(vec::cross(
                a,
                vec::add(
                    vec::scale(hull.eu, p1[0] - p0[0]),
                    vec::scale(hull.ev, p1[1] - p0[1]),
                ),
            )) {
                return true;
            }
        }
        for v in verts {
            let r = vec::sub(*v, c);
            if separated(vec::sub(r, vec::scale(a, vec::dot(r, a)))) {
                return true;
            }
        }
        false
    }

    /// A ball against a hull: the exact closest point of its right-prism form.
    fn ball_hull_contact(&mut self, i: i32, hull: &Hull, m: f64, dt: f64) {
        if hull.poly.len() < 3 {
            return;
        }
        let c = self.pieces[i as usize].position;
        let q = vec::sub(c, hull.po);
        let u = vec::dot(q, hull.eu);
        let v = vec::dot(q, hull.ev);
        let w = vec::dot(q, hull.ew);
        let mut inside = false;
        let mut en: Vec2 = [0.0, 0.0];
        let b = geometry::closest_on_boundary(&hull.poly, [u, v], &mut inside, &mut en);
        let world = |uu: f64, vv: f64, ww: f64| -> Vec3 {
            vec::add(
                hull.po,
                vec::add(
                    vec::scale(hull.eu, uu),
                    vec::add(vec::scale(hull.ev, vv), vec::scale(hull.ew, ww)),
                ),
            )
        };
        let n: Vec3;
        let point: Vec3;
        let depth: f64;
        if inside && w >= hull.w_min && w <= hull.w_max {
            // Centre inside: leave through the nearest pushing face.
            let side = (u - b[0]).hypot(v - b[1]);
            let top = hull.w_max - w;
            let bottom = if hull.w_min_push {
                w - hull.w_min
            } else {
                f64::INFINITY
            };
            if top <= side && top <= bottom {
                n = hull.ew;
                depth = self.rs + top;
                point = world(u, v, hull.w_max);
            } else if bottom <= side {
                n = vec::scale(hull.ew, -1.0);
                depth = self.rs + bottom;
                point = world(u, v, hull.w_min);
            } else {
                n = vec::add(vec::scale(hull.eu, en[0]), vec::scale(hull.ev, en[1]));
                depth = self.rs + side;
                point = world(b[0], b[1], w);
            }
        } else {
            let uu = if inside { u } else { b[0] };
            let vv = if inside { v } else { b[1] };
            let ww = cpp::clamp(w, hull.w_min, hull.w_max);
            if !hull.w_min_push && inside && w < hull.w_min {
                return; // under a bumper box: it never pushes down
            }
            point = world(uu, vv, ww);
            let d = vec::sub(c, point);
            let dist = vec::norm(d);
            depth = self.rs - dist;
            if depth < -m {
                return;
            }
            n = if dist > 1e-12 {
                vec::scale(d, 1.0 / dist)
            } else {
                hull.ew
            };
        }
        if depth < -m {
            return;
        }
        let mut s = Surf {
            origin: hull.origin,
            vel: hull.vel,
            omega: hull.omega,
            mu: hull.mu,
            e: hull.e,
            robot: hull.robot,
            k: hull.k,
            src: hull.src,
            src_index: hull.src_index,
            group: hull.group,
        };
        if hull.src == CylinderContactSource::Prism {
            s.mu = self.p.sphere.obstacle_friction;
            s.e = self.p.sphere.obstacle_restitution;
        }
        if hull.src == CylinderContactSource::Robot {
            s.mu = self.p.sphere.robot_friction;
            s.e = self.p.sphere.robot_restitution;
        }
        self.add_contact(i, -1, point, n, depth, &s, dt);
    }

    /// Signed distance from q to piece (centre c, axis a), outward normal, nearest surface point.
    fn point_to_cylinder(&self, c: Vec3, a: Vec3, q: Vec3) -> Surface {
        let rel = vec::sub(q, c);
        let u = vec::dot(rel, a);
        let radial = vec::sub(rel, vec::scale(a, u));
        let rho = vec::norm(radial);
        let e = if rho > 1e-12 {
            vec::scale(radial, 1.0 / rho)
        } else {
            any_perp(a)
        };
        let su = if u >= 0.0 { 1.0 } else { -1.0 };
        let r = self.p.radius;
        let cap_n = vec::scale(a, su);
        let h = self.h;
        if u.abs() <= h && rho <= r {
            let side = r - rho;
            let cap = h - u.abs();
            if side < cap {
                return Surface {
                    distance: -side,
                    normal: e,
                    point: vec::add(vec::add(c, vec::scale(a, u)), vec::scale(e, r)),
                };
            }
            return Surface {
                distance: -cap,
                normal: cap_n,
                point: vec::add(vec::add(c, vec::scale(a, su * h)), radial),
            };
        }
        if u.abs() <= h {
            return Surface {
                distance: rho - r,
                normal: e,
                point: vec::add(vec::add(c, vec::scale(a, u)), vec::scale(e, r)),
            };
        }
        if rho <= r {
            return Surface {
                distance: u.abs() - h,
                normal: cap_n,
                point: vec::add(vec::add(c, vec::scale(a, su * h)), radial),
            };
        }
        let rim = vec::add(vec::add(c, vec::scale(a, su * h)), vec::scale(e, r));
        let dd = vec::sub(q, rim);
        let dist = vec::norm(dd);
        Surface {
            distance: dist,
            normal: if dist > 1e-12 {
                vec::scale(dd, 1.0 / dist)
            } else {
                e
            },
            point: rim,
        }
    }
    /// Nearest point of segment p-q to the piece (golden-section search; the distance is convex).
    fn segment_to_cylinder(&self, c: Vec3, a: Vec3, p: Vec3, q: Vec3, t_best: &mut f64) -> Surface {
        let e = vec::sub(q, p);
        let f = |t: f64| {
            self.point_to_cylinder(c, a, vec::add(p, vec::scale(e, t)))
                .distance
        };
        const G: f64 = 0.6180339887498949;
        let mut lo = 0.0;
        let mut hi = 1.0;
        let mut x1 = hi - G * (hi - lo);
        let mut x2 = lo + G * (hi - lo);
        let mut f1 = f(x1);
        let mut f2 = f(x2);
        let mut k = 0;
        while k < 40 && hi - lo > 1e-6 {
            if f1 < f2 {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - G * (hi - lo);
                f1 = f(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + G * (hi - lo);
                f2 = f(x2);
            }
            k += 1;
        }
        *t_best = 0.5 * (lo + hi);
        let mut best = f(*t_best);
        for t in [0.0, 1.0] {
            let v = f(t);
            if v < best {
                best = v;
                *t_best = t;
            }
        }
        self.point_to_cylinder(c, a, vec::add(p, vec::scale(e, *t_best)))
    }

    /// `add` in CapsuleContacts.
    fn capsule_add(&mut self, i: i32, sf: &Surface, cap_radius: f64, s: &Surf, m: f64, dt: f64) {
        let depth = cap_radius - sf.distance;
        if depth < -m {
            return;
        }
        // Normal on the piece points from the capsule toward the piece: -outward normal.
        self.add_contact(i, -1, sf.point, vec::scale(sf.normal, -1.0), depth, s, dt);
    }

    fn capsule_contacts(&mut self, i: i32, cap: &Capsule, m: f64, dt: f64) {
        let ui = i as usize;
        let (lo, hi) = self.bounds(i, m + cap.radius);
        let mut clo = [0.0; 3];
        let mut chi = [0.0; 3];
        for k in 0..3 {
            clo[k] = cpp::min(cap.a[k], cap.b[k]);
            chi[k] = cpp::max(cap.a[k], cap.b[k]);
        }
        if !overlap(lo, hi, clo, chi) {
            return;
        }
        let c = self.pieces[ui].position;
        let a = self.axis[ui];
        let s = Surf {
            origin: cap.origin,
            vel: cap.vel,
            omega: cap.omega,
            mu: cap.mu,
            e: cap.e,
            robot: cap.robot,
            k: cap.k,
            src: CylinderContactSource::Collider,
            src_index: cap.src_index,
            group: cap.group,
        };
        if self.ball(ui) {
            let e = vec::sub(cap.b, cap.a);
            let ee = vec::dot(e, e);
            let t = if ee > 0.0 {
                cpp::clamp(vec::dot(vec::sub(c, cap.a), e) / ee, 0.0, 1.0)
            } else {
                0.0
            };
            let q = vec::add(cap.a, vec::scale(e, t));
            let d = vec::sub(c, q);
            let dist = vec::norm(d);
            let depth = cap.radius + self.rs - dist;
            if depth < -m {
                return;
            }
            let n = if dist > 1e-12 {
                vec::scale(d, 1.0 / dist)
            } else {
                [0.0, 0.0, 1.0]
            };
            self.add_contact(
                i,
                -1,
                vec::add(q, vec::scale(n, cap.radius)),
                n,
                depth,
                &s,
                dt,
            );
            return;
        }
        let mut t_best = 0.0;
        let best = self.segment_to_cylinder(c, a, cap.a, cap.b, &mut t_best);
        let e = vec::sub(cap.b, cap.a);
        let seg_len = vec::norm(e);
        self.capsule_add(i, &best, cap.radius, &s, m, dt);
        // A capsule lying along the piece touches along a line: also its ends.
        for t in [0.0, 1.0] {
            if (t - t_best).abs() * seg_len > 0.02 {
                let sf = self.point_to_cylinder(c, a, vec::add(cap.a, vec::scale(e, t)));
                self.capsule_add(i, &sf, cap.radius, &s, m, dt);
            }
        }
    }

    /// `add` in PieceContacts.
    fn piece_pair_add(
        &mut self,
        i: usize,
        j: usize,
        seg_a: (Vec3, Vec3),
        seg_b: (Vec3, Vec3),
        s: f64,
        t: f64,
        m: f64,
        dt: f64,
    ) {
        let (a0, a1) = seg_a;
        let (b0, b1) = seg_b;
        let pa = vec::add(a0, vec::scale(vec::sub(a1, a0), s));
        let pb = vec::add(b0, vec::scale(vec::sub(b1, b0), t));
        let d = vec::sub(pa, pb);
        let dist = vec::norm(d);
        let depth = 2.0 * self.p.radius - dist;
        if depth < -m {
            return;
        }
        let nrm = if dist > 1e-9 {
            vec::scale(d, 1.0 / dist)
        } else {
            [0.0, 0.0, 1.0]
        }; // toward A
        let p = vec::add(pb, vec::scale(nrm, 0.5 * dist));
        let mut none = Surf::new(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            self.p.piece_friction,
            self.p.piece_restitution,
            -1,
        );
        none.k = 0.0;
        none.src = CylinderContactSource::Piece;
        none.src_index = j as i32;
        self.add_contact(i as i32, j as i32, p, nrm, depth, &none, dt);
    }

    /// Piece-piece: capsules of the piece's radius and overall length.
    fn piece_contacts(&mut self, dt: f64) {
        let n = self.pieces.len();
        let hc = cpp::max(0.0, self.h - self.p.radius);
        let reach = 2.0 * (hc + self.p.radius);
        for i in 0..n {
            if !simulated(&self.pieces[i]) {
                continue;
            }
            for j in (i + 1)..n {
                if !simulated(&self.pieces[j])
                    || (!awake(&self.pieces[i]) && !awake(&self.pieces[j]))
                {
                    continue;
                }
                let a_pos = self.pieces[i].position;
                let b_pos = self.pieces[j].position;
                let m = self.margin(&self.pieces[i], dt) + self.margin(&self.pieces[j], dt);
                let dc = vec::sub(b_pos, a_pos);
                if self.ball(i) || self.ball(j) {
                    self.ball_piece_contact(i, j, m, dt);
                    continue;
                }
                if vec::dot(dc, dc) > (reach + m) * (reach + m) {
                    continue;
                }
                let ai = self.axis[i];
                let aj = self.axis[j];
                let a0 = vec::sub(a_pos, vec::scale(ai, hc));
                let a1 = vec::add(a_pos, vec::scale(ai, hc));
                let b0 = vec::sub(b_pos, vec::scale(aj, hc));
                let b1 = vec::add(b_pos, vec::scale(aj, hc));
                let (s, t) = closest_segments(a0, a1, b0, b1);
                let par = vec::dot(ai, aj).abs();
                if par > 0.95 && hc > 0.0 {
                    // Side by side: the overlap's two ends, so the pair cannot pivot on one point.
                    let proj =
                        |x: Vec3| cpp::clamp(vec::dot(vec::sub(x, a0), ai) / (2.0 * hc), 0.0, 1.0);
                    let s0 = cpp::min(proj(b0), proj(b1));
                    let s1 = cpp::max(proj(b0), proj(b1));
                    if (s1 - s0) * 2.0 * hc > 0.02 {
                        for sk in [s0, s1] {
                            let pa = vec::add(a0, vec::scale(vec::sub(a1, a0), sk));
                            let eb = vec::sub(b1, b0);
                            let tk = cpp::clamp(
                                vec::dot(vec::sub(pa, b0), eb) / vec::dot(eb, eb),
                                0.0,
                                1.0,
                            );
                            self.piece_pair_add(i, j, (a0, a1), (b0, b1), sk, tk, m, dt);
                        }
                        continue;
                    }
                }
                self.piece_pair_add(i, j, (a0, a1), (b0, b1), s, t, m, dt);
            }
        }
    }

    /// Ball-ball (centre distance) or ball-cylinder (exact point-to-cylinder distance of the centre).
    fn ball_piece_contact(&mut self, i: usize, j: usize, m: f64, dt: f64) {
        let a_pos = self.pieces[i].position;
        let b_pos = self.pieces[j].position;
        let dc = vec::sub(a_pos, b_pos);
        let ra = if self.ball(i) {
            self.rs
        } else {
            self.h + self.p.radius
        };
        let rb = if self.ball(j) {
            self.rs
        } else {
            self.h + self.p.radius
        };
        if vec::dot(dc, dc) > (ra + rb + m) * (ra + rb + m) {
            return;
        }
        let mut s = Surf::new(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            self.p.sphere.piece_friction,
            self.p.sphere.piece_restitution,
            -1,
        );
        s.k = 0.0;
        s.src = CylinderContactSource::Piece;
        s.src_index = j as i32;
        let n: Vec3;
        let p: Vec3;
        let depth: f64;
        if self.ball(i) && self.ball(j) {
            let dist = vec::norm(dc);
            depth = 2.0 * self.rs - dist;
            n = if dist > 1e-9 {
                vec::scale(dc, 1.0 / dist)
            } else {
                [0.0, 0.0, 1.0]
            }; // toward A
            p = vec::add(b_pos, vec::scale(n, self.rs));
        } else {
            let ball = if self.ball(i) { i } else { j };
            let cyl = if self.ball(i) { j } else { i };
            let sf = self.point_to_cylinder(
                self.pieces[cyl].position,
                self.axis[cyl],
                self.pieces[ball].position,
            );
            depth = self.rs - sf.distance;
            n = if ball == i {
                sf.normal
            } else {
                vec::scale(sf.normal, -1.0)
            }; // toward A
            p = sf.point;
        }
        if depth < -m {
            return;
        }
        self.add_contact(i as i32, j as i32, p, n, depth, &s, dt);
    }

    fn add_contact(&mut self, a: i32, b: i32, p: Vec3, n: Vec3, depth: f64, s: &Surf, dt: f64) {
        let mut k = Contact {
            a,
            b,
            robot: s.robot,
            p,
            n,
            depth,
            mu: s.mu,
            src: s.src,
            src_index: s.src_index,
            group: s.group,
            ..Contact::default()
        };
        if s.k > 0.0 && depth > self.p.penetration_slop {
            k.min_jn = s.k * (depth - self.p.penetration_slop) * dt;
        }
        let a_pos = self.pieces[a as usize].position;
        k.ra = vec::sub(p, a_pos);
        if b >= 0 {
            k.rb = vec::sub(p, self.pieces[b as usize].position);
        } else {
            k.surface_vel = vec::add(s.vel, vec::cross(s.omega, vec::sub(p, s.origin)));
        }
        let vr = self.relative(&k);
        let vn = vec::dot(vr, n);
        if vn < -self.p.rest_speed && depth - vn * dt > 0.0 {
            k.target = -s.e * vn;
        } else if depth < 0.0 {
            k.target = depth / dt;
        } else {
            k.target = 0.0;
        }
        let vt = vec::sub(vr, vec::scale(n, vn));
        let vtn = vec::norm(vt);
        k.t1 = if vtn > 1e-6 {
            vec::scale(vt, 1.0 / vtn)
        } else {
            any_perp(n)
        };
        k.t2 = vec::cross(n, k.t1);
        k.mass_n = 1.0 / self.effective_mass(&k, n);
        k.mass_t1 = 1.0 / self.effective_mass(&k, k.t1);
        k.mass_t2 = 1.0 / self.effective_mass(&k, k.t2);
        self.contacts.push(k);
    }
    fn saturated(&self, k: &Contact, dt: f64) -> bool {
        if k.group < 0 {
            return false;
        }
        let g = k.group as usize;
        self.group_sum[g] >= 0.999 * self.group_force[g] * dt
    }
    /// LastContacts: per (piece, thing) sums of the solved impulses.
    fn build_reports(&mut self, dt: f64) {
        self.reports.clear();
        fn entry(
            reports: &mut Vec<CylinderContact>,
            piece: i32,
            src: CylinderContactSource,
            index: i32,
            robot: i32,
        ) -> usize {
            for (n, r) in reports.iter().enumerate() {
                if r.piece == piece && r.source == src && r.index == index {
                    return n;
                }
            }
            reports.push(CylinderContact {
                piece,
                source: src,
                index,
                robot,
                ..CylinderContact::default()
            });
            reports.len() - 1
        }
        fn add(r: &mut CylinderContact, k: &Contact, jj: Vec3, limited: bool) {
            r.impulse = vec::add(r.impulse, jj);
            r.point = vec::add(vec::scale(r.point, r.normal_impulse), vec::scale(k.p, k.jn));
            r.normal_impulse += k.jn;
            r.point = vec::scale(r.point, 1.0 / r.normal_impulse);
            r.limited = r.limited || limited;
        }
        for ki in 0..self.contacts.len() {
            let k = self.contacts[ki];
            if k.jn <= 0.0 {
                continue;
            }
            let j = vec::add(
                vec::scale(k.n, k.jn),
                vec::add(vec::scale(k.t1, k.jt1), vec::scale(k.t2, k.jt2)),
            );
            let limited = self.saturated(&k, dt);
            let e = entry(&mut self.reports, k.a, k.src, k.src_index, k.robot);
            add(&mut self.reports[e], &k, j, limited);
            if k.b >= 0 {
                let e = entry(
                    &mut self.reports,
                    k.b,
                    CylinderContactSource::Piece,
                    k.a,
                    -1,
                );
                add(&mut self.reports[e], &k, vec::scale(j, -1.0), limited);
            }
        }
    }
    fn effective_mass(&self, k: &Contact, d: Vec3) -> f64 {
        let rna = vec::cross(k.ra, d);
        let a = k.a as usize;
        let mut m = self.inv_mass_of(a) + vec::dot(self.inv_inertia_of(a, rna), rna);
        if k.b >= 0 {
            let b = k.b as usize;
            let rnb = vec::cross(k.rb, d);
            m += self.inv_mass_of(b) + vec::dot(self.inv_inertia_of(b, rnb), rnb);
        }
        m
    }
    fn relative(&self, k: &Contact) -> Vec3 {
        let a = &self.pieces[k.a as usize];
        let va = vec::add(a.velocity, vec::cross(a.angular_velocity, k.ra));
        if k.b < 0 {
            return vec::sub(va, k.surface_vel);
        }
        let b = &self.pieces[k.b as usize];
        vec::sub(
            va,
            vec::add(b.velocity, vec::cross(b.angular_velocity, k.rb)),
        )
    }
    fn impulse(&mut self, k: &Contact, j: Vec3) {
        let a = k.a as usize;
        let dv = vec::scale(j, self.inv_mass_of(a));
        let dw = self.inv_inertia_of(a, vec::cross(k.ra, j));
        let pa = &mut self.pieces[a];
        pa.velocity = vec::add(pa.velocity, dv);
        pa.angular_velocity = vec::add(pa.angular_velocity, dw);
        if k.b < 0 {
            return;
        }
        let b = k.b as usize;
        let dv = vec::scale(j, self.inv_mass_of(b));
        let dw = self.inv_inertia_of(b, vec::cross(k.rb, j));
        let pb = &mut self.pieces[b];
        pb.velocity = vec::sub(pb.velocity, dv);
        pb.angular_velocity = vec::sub(pb.angular_velocity, dw);
    }
    fn pseudo_impulse(&mut self, k: &Contact, j: Vec3) {
        let a = k.a as usize;
        let dv = vec::scale(j, self.inv_mass_of(a));
        let dw = self.inv_inertia_of(a, vec::cross(k.ra, j));
        self.pv[a] = vec::add(self.pv[a], dv);
        self.pw[a] = vec::add(self.pw[a], dw);
        if k.b < 0 {
            return;
        }
        let b = k.b as usize;
        let dv = vec::scale(j, self.inv_mass_of(b));
        let dw = self.inv_inertia_of(b, vec::cross(k.rb, j));
        self.pv[b] = vec::sub(self.pv[b], dv);
        self.pw[b] = vec::sub(self.pw[b], dw);
    }

    fn solve(&mut self, dt: f64) {
        self.group_sum.clear();
        self.group_sum.resize(self.group_force.len(), 0.0);
        for _ in 0..self.p.velocity_iterations {
            for ki in 0..self.contacts.len() {
                let mut k = self.contacts[ki];
                // Normal (within the collider's or bumper's remaining force budget, if it has one).
                let vn = vec::dot(self.relative(&k), k.n);
                // The compliance floor only grips (holds a squeezed piece); it never throws one that is
                // already moving away from the shape.
                let floor_jn = if vn < GRIP_SPEED { k.min_jn } else { 0.0 };
                let mut jn = cpp::max(floor_jn, k.jn + k.mass_n * (k.target - vn));
                if k.group >= 0 {
                    let g = k.group as usize;
                    jn = cpp::min(
                        jn,
                        cpp::max(0.0, self.group_force[g] * dt - (self.group_sum[g] - k.jn)),
                    );
                    self.group_sum[g] += jn - k.jn;
                }
                let dj = jn - k.jn;
                k.jn = jn;
                if dj != 0.0 {
                    self.impulse(&k, vec::scale(k.n, dj));
                }
                // Friction (circle).
                let vr = self.relative(&k);
                let mut j1 = k.jt1 - k.mass_t1 * vec::dot(vr, k.t1);
                let mut j2 = k.jt2 - k.mass_t2 * vec::dot(vr, k.t2);
                let lim = k.mu * k.jn;
                let mag = j1.hypot(j2);
                if mag > lim {
                    let sc = if mag > 0.0 { lim / mag } else { 0.0 };
                    j1 *= sc;
                    j2 *= sc;
                }
                let d1 = j1 - k.jt1;
                let d2 = j2 - k.jt2;
                k.jt1 = j1;
                k.jt2 = j2;
                if d1 != 0.0 || d2 != 0.0 {
                    self.impulse(&k, vec::add(vec::scale(k.t1, d1), vec::scale(k.t2, d2)));
                }
                self.contacts[ki] = k;
            }
        }
        // Split-impulse position correction: pseudo velocities that move the piece but carry no energy.
        for _ in 0..self.p.position_iterations {
            for ki in 0..self.contacts.len() {
                let mut k = self.contacts[ki];
                if k.depth <= self.p.penetration_slop {
                    continue;
                }
                if self.saturated(&k, dt) {
                    continue; // a force-limited shape gives way instead of pushing the piece out
                }
                let a = k.a as usize;
                let mut vp = vec::add(self.pv[a], vec::cross(self.pw[a], k.ra));
                if k.b >= 0 {
                    let b = k.b as usize;
                    vp = vec::sub(vp, vec::add(self.pv[b], vec::cross(self.pw[b], k.rb)));
                }
                let target = cpp::min(
                    self.p.correction * (k.depth - self.p.penetration_slop) / dt,
                    self.p.max_push_speed,
                );
                let jp = cpp::max(0.0, k.jp + k.mass_n * (target - vec::dot(vp, k.n)));
                let dj = jp - k.jp;
                k.jp = jp;
                if dj != 0.0 {
                    self.pseudo_impulse(&k, vec::scale(k.n, dj));
                }
                self.contacts[ki] = k;
            }
        }
        for ki in 0..self.contacts.len() {
            let k = &self.contacts[ki];
            if k.jn <= 0.0 && k.depth < 0.0 {
                continue;
            }
            self.touched[k.a as usize] = 1;
            if k.b >= 0 {
                self.touched[k.b as usize] = 1;
            }
            // Support (normal force from below) for rolling resistance.
            if k.n[2] > 0.5 {
                self.support[k.a as usize] += k.jn / dt;
            }
            if k.b >= 0 && k.n[2] < -0.5 {
                self.support[k.b as usize] += k.jn / dt;
            }
        }
    }
}

/// WPILib-style roll/pitch/yaw of a piece (gimbal-locked when standing: prefer the quaternion).
pub fn to_pose3(p: &CylinderPose) -> Pose3 {
    let r = vec::to_matrix(&p.orientation);
    Pose3 {
        x: p.position[0],
        y: p.position[1],
        z: p.position[2],
        yaw: r[3].atan2(r[0]),
        pitch: cpp::clamp(-r[6], -1.0, 1.0).asin(),
        roll: r[7].atan2(r[8]),
    }
}

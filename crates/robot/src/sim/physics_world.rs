//! `sim/PhysicsWorld.h` + `PhysicsWorld.cpp` (coral: [`coral`], `PhysicsWorldCoral.cpp`): the
//! simulated robot on Mayhem (vendored): the drivetrain, the pivot / elevator / wrist (coupled
//! through the CAD mass model), the rollers and the battery, playing the REEFSCAPE game
//! (`mayhem_game::games::reefscape2025`: the field, every coral and algae, scoring), on simulated
//! time. This type is only what is particular to this robot: its mechanisms, and how its arm and
//! end effector meet the game's pieces and field. The robot code keeps commanding its real
//! phoenix6 devices; each loop the world reads every motor's applied control into Mayhem's TalonFX
//! emulator (configured from the same TalonFXConfiguration) and steps 20 x 1 ms.
//!
//! Exists only in simulation: created by the first [`get`], destroyed with the robot.
//!
//! # How the robot uses it (the C++ static API, thread-local here)
//!
//! | C++                                        | Rust                                          |
//! |--------------------------------------------|-----------------------------------------------|
//! | `PhysicsWorld::Get()`                      | [`get`] (an `Rc<RefCell<PhysicsWorld>>`) or [`with`] |
//! | `PhysicsWorld::Exists()` / `Destroy()`     | [`exists`] / [`destroy`]                      |
//! | `SetNextPerturbation(p)`                   | [`set_next_perturbation`]                     |
//! | `SetNextFieldEnabled(b)`                   | [`set_next_field_enabled`]                    |
//! | `PhysicsWorld::Get().Step(0.02)` (Robot::SimulationPeriodic) | `physics_world::with(\|w\| w.step(0.02))` |
//! | `[]{ return PhysicsWorld::Get().TruePose(); }` | `\|\| physics_world::with(\|w\| w.true_pose())` |
//! | `GetPerturbation().visionNoise`            | `with(\|w\| w.get_perturbation().vision_noise)` |
//!
//! Never call [`with`] or borrow the world from inside its own step (the drivetrain's control
//! tick gets the chassis passed in for that reason: [`PhysicsWorld::set_control_tick`]).
//!
//! The world records into a shared `Score` (the game's) plus the robot's own counts; read both
//! with [`PhysicsWorld::get_metrics`]. The Sim/* outputs are [`SimLogs`]
//! ([`PhysicsWorld::logs`]).

#[path = "physics_world_coral.rs"]
mod coral;

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use frc::logging::Output;
use mayhem_game::games::reefscape2025::{self as rs, Game, Match, Score};
use mayhem_game::{
    blocking, ColliderShape, CylinderPieces, MechanismBlock, MechanismBody, MechanismOverlap,
    PieceState, RigidPose,
};
use mayhem_sim::swerve::vec::Quat;
use mayhem_sim::swerve_requests::{configure_like_phoenix, DrivetrainConstants};
use mayhem_sim::talonfx::TalonFx;
use mayhem_sim::{cpp, vec, Arm, Battery, CanRange, DcMotor, Elevator, Roller, SwerveParams};
use mayhem_sim::{SurfaceContact, SwerveSim, Vec3};
use phoenix6::configs::TalonFXConfiguration;
use phoenix6::TalonFX;
use wpimath::{Pose2d, Pose3d, Rotation2d, Rotation3d, Transform3d, Translation2d, Translation3d};

use super::phoenix6_robot::{neutral_swerve, Brownout, MotorBank};
use super::phoenix_bridge::{from_phoenix_slot0, from_phoenix_talon};
use super::sim_constants as sc;
use super::wpilib_sim::{to_pose2d, to_pose3d, to_poses};
use crate::subsystems::arm::arm_components::{component_pose, Component};
use crate::subsystems::arm::arm_kinematics as arm;
use crate::subsystems::arm::arm_setpoints;
use crate::subsystems::arm::wrist_constants as wrist;
use crate::subsystems::arm::{elevator_constants as elevator, pivot_constants as pivot};
use crate::subsystems::endeffector::end_effector_constants as end_effector;
use crate::subsystems::swerve::generated::tuner_constants as tuner;

const PI: f64 = std::f64::consts::PI;
const DT: f64 = sc::PHYSICS_DT;
/// Phoenix's odometry/control thread: 250 Hz.
const TICKS_PER_CONTROL: i32 = 4;
/// A contact step with more impulse than this (N s per 1 ms, i.e. 300 N) counts as a hit.
const HIT_IMPULSE: f64 = 0.3;
const GRAVITY: f64 = 9.80665;
/// Contact slop for the sampled arm outline and the polygonal net surface.
const ARM_CONTACT_SLOP_M: f64 = 0.007;

/// The simulated mechanisms, one plant each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Mechanism {
    Pivot,
    Elevator,
    Wrist,
    CoralRollers,
    AlgaeRoller,
}

/// Perturbations of the nominal robot, for Monte Carlo runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Perturbation {
    pub mass_scale: f64,
    pub mu_scale: f64,
    pub battery_resistance_scale: f64,
    pub battery_voltage_offset: f64,
    pub start_x: f64,
    pub start_y: f64,
    pub start_yaw: f64,
    pub vision_noise: f64,
    /// Multiplies the human player's coral station delay.
    pub station_delay_scale: f64,
}

impl Default for Perturbation {
    fn default() -> Self {
        Self {
            mass_scale: 1.0,
            mu_scale: 1.0,
            battery_resistance_scale: 1.0,
            battery_voltage_offset: 0.0,
            start_x: 0.0,
            start_y: 0.0,
            start_yaw: 0.0,
            vision_noise: 0.02,
            station_delay_scale: 1.0,
        }
    }
}

/// What happened during a run, for tests, the Mayhem sim proof and Monte Carlo reports: the game's
/// record (points, what was scored, events; `reefscape2025::Score`) and the robot's.
///
/// Rust: the C++ struct derives from Score; here the Score is the `score` field (and `Metrics`
/// derefs to it), filled in by [`PhysicsWorld::get_metrics`].
#[derive(Clone, Debug, PartialEq)]
pub struct Metrics {
    pub score: Score,
    // Field names the Mayhem review probe reads: shotsFired = pieces released at a scoring pose,
    // intaked = pieces picked up, scoredOwnHub = pieces scored for our alliance.
    pub shots_fired: i32,
    pub intaked: i32,
    pub algae_missed: i32,
    pub wall_hits: i32,
    pub reef_hits: i32,
    pub obstacle_hits: i32,
    /// The end effector (or a held algae) driven into the carpet or the bumpers.
    pub arm_hits: i32,
    /// The elevator or end effector driven into a reef's branches (inside the branch tips).
    pub arm_reef_hits: i32,
    /// The arm (elevator stages, end effector, the piece it holds) driven into any other solid: a
    /// coral station, an alliance wall, a guardrail, the processor. The barge counts in
    /// obstacle_hits.
    pub arm_field_hits: i32,
    /// Reef algae the end effector knocked off the pipes instead of taking.
    pub algae_knocked_off: i32,
    /// Times the end effector (or the coral in it) was pushed into a reef algae toward the reef: it
    /// is wedged against the pipes behind it, so it stays, and a coral cannot go past it.
    pub algae_pressed: i32,
    /// Staged algae knocked off their coral (picking up a staged coral does this on purpose).
    pub staged_algae_knocked_off: i32,
    pub min_arm_clearance: f64,
    pub max_impulse: f64,
    pub worst_wall_impulse: f64,
    pub beached_seconds: f64,
    pub max_tilt_deg: f64,
    pub min_battery_volts: f64,
    pub max_total_current: f64,
    /// The furthest the end effector has been beyond the frame perimeter (m; 2025 G415: 18 in).
    pub max_reach_m: f64,
    /// Smallest margin of the CoM inside the wheels' support polygon (m; negative: tipping).
    pub min_support_margin: f64,
    pub min_support_margin_at: f64,
    /// Time with fewer than three wheels down or the CoM outside them (s).
    pub unsupported_seconds: f64,
    pub tipped_over: bool,
    pub browned_out: bool,
    pub contacts: BTreeMap<String, i32>,
}

impl Default for Metrics {
    fn default() -> Self {
        Self {
            score: Score::default(),
            shots_fired: 0,
            intaked: 0,
            algae_missed: 0,
            wall_hits: 0,
            reef_hits: 0,
            obstacle_hits: 0,
            arm_hits: 0,
            arm_reef_hits: 0,
            arm_field_hits: 0,
            algae_knocked_off: 0,
            algae_pressed: 0,
            staged_algae_knocked_off: 0,
            min_arm_clearance: 1.0,
            max_impulse: 0.0,
            worst_wall_impulse: 0.0,
            beached_seconds: 0.0,
            max_tilt_deg: 0.0,
            min_battery_volts: 99.0,
            max_total_current: 0.0,
            max_reach_m: 0.0,
            min_support_margin: 1.0,
            min_support_margin_at: 0.0,
            unsupported_seconds: 0.0,
            tipped_over: false,
            browned_out: false,
            contacts: BTreeMap::new(),
        }
    }
}

impl std::ops::Deref for Metrics {
    type Target = Score;
    fn deref(&self) -> &Score {
        &self.score
    }
}

impl std::ops::DerefMut for Metrics {
    fn deref_mut(&mut self) -> &mut Score {
        &mut self.score
    }
}

/// The Sim/* outputs (each `logging::Output`, "RealOutputs/Sim/...").
pub struct SimLogs {
    pub pose: Output<Pose3d>,
    pub components: Output<Vec<Pose3d>>,
    pub coral: Output<Vec<Pose3d>>,
    pub algae: Output<Vec<Translation3d>>,
    pub fuel: Output<Vec<Translation3d>>,
    pub flying: Output<Vec<Translation3d>>,
    pub battery: Output<f64>,
    pub current: Output<f64>,
    pub height: Output<f64>,
    pub tilt: Output<f64>,
    pub arm_torque: Output<f64>,
    pub arm_force: Output<f64>,
    pub margin: Output<f64>,
    pub beached: Output<bool>,
    pub wheel_load: Output<Vec<f64>>,
    pub contact: Output<String>,
    pub holds_coral: Output<bool>,
    pub holds_algae: Output<bool>,
    pub points: Output<f64>,
    pub auto_points: Output<f64>,
    pub coral_scored: Output<Vec<f64>>,
    pub algae_net: Output<f64>,
    pub algae_processor: Output<f64>,
    /// Shared with the game's on-points callback.
    pub last_score: Rc<RefCell<Output<String>>>,
}

impl SimLogs {
    fn new() -> Self {
        Self {
            pose: Output::new("Sim/RobotPose"),
            components: Output::new("Sim/Components"),
            coral: Output::new("Sim/Coral"),
            algae: Output::new("Sim/Algae"),
            fuel: Output::new("Sim/Fuel"),
            flying: Output::new("Sim/FlyingFuel"),
            battery: Output::new("Sim/BatteryVolts"),
            current: Output::new("Sim/TotalCurrentAmps"),
            height: Output::new("Sim/RobotHeightMeters"),
            tilt: Output::new("Sim/TiltDegrees"),
            arm_torque: Output::new("Sim/ArmReactionTorqueNm"),
            arm_force: Output::new("Sim/ArmReactionForceN"),
            margin: Output::new("Sim/SupportMargin"),
            beached: Output::new("Sim/Beached"),
            wheel_load: Output::new("Sim/WheelNormalForces"),
            contact: Output::new("Sim/Contacts"),
            holds_coral: Output::new("Sim/HoldsCoral"),
            holds_algae: Output::new("Sim/HoldsAlgae"),
            points: Output::new("Sim/Points"),
            auto_points: Output::new("Sim/AutoPoints"),
            coral_scored: Output::new("Sim/CoralScored"),
            algae_net: Output::new("Sim/AlgaeNet"),
            algae_processor: Output::new("Sim/AlgaeProcessor"),
            last_score: Rc::new(RefCell::new(Output::new("Sim/LastScore"))),
        }
    }
}

/// The drivetrain's side of the simulation, called every 4 ms of simulated time with the FPGA
/// time and the world's chassis (the C++ `std::function<void(double)>` looked the chassis up with
/// `PhysicsWorld::Get()`, which cannot be borrowed again from inside the step).
pub type ControlTick = Box<dyn FnMut(f64, &Rc<RefCell<SwerveSim>>)>;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Held {
    #[default]
    None,
    Entering,
    Seated,
    Leaving,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct HeldPiece {
    state: Held,
    /// m from seated, toward the outside
    s: f64,
}

impl HeldPiece {
    fn new(state: Held, s: f64) -> Self {
        Self { state, s }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct CoralColliders {
    elevator: i32,
    ee_body: i32,
    ee_left: i32,
    ee_right: i32,
    held: i32,
    stack_y: f64,
}

impl Default for CoralColliders {
    fn default() -> Self {
        Self {
            elevator: -1,
            ee_body: -1,
            ee_left: -1,
            ee_right: -1,
            held: -1,
            stack_y: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct FramePrev {
    pivot: f64,
    ee_angle: f64,
    wrist: arm::Point,
    held_center: Vec3,
    valid: bool,
}

// ------------------------------------------------------------------------------- the singleton

thread_local! {
    static WORLD: RefCell<Option<Rc<RefCell<PhysicsWorld>>>> = const { RefCell::new(None) };
    static NEXT_PERTURBATION: RefCell<Perturbation> = RefCell::new(Perturbation::default());
    static NEXT_FIELD: RefCell<bool> = const { RefCell::new(true) };
}

/// `PhysicsWorld::Get()`: this thread's world, made on first use.
pub fn get() -> Rc<RefCell<PhysicsWorld>> {
    if let Some(w) = WORLD.with(|w| w.borrow().clone()) {
        return w;
    }
    let world = Rc::new(RefCell::new(PhysicsWorld::new()));
    WORLD.with(|w| *w.borrow_mut() = Some(world.clone()));
    world
}

/// Runs `f` on this thread's world (made on first use). Panics if called from inside a world
/// borrow (e.g. from the control tick).
pub fn with<R>(f: impl FnOnce(&mut PhysicsWorld) -> R) -> R {
    let world = get();
    let mut w = world.borrow_mut();
    f(&mut w)
}

/// Runs `f` on this thread's world if one exists and it is not already borrowed (`Exists()`
/// followed by `Get()`, for destructors).
pub fn try_with_existing<R>(f: impl FnOnce(&mut PhysicsWorld) -> R) -> Option<R> {
    let world = WORLD.with(|w| w.borrow().clone())?;
    let mut w = world.try_borrow_mut().ok()?;
    Some(f(&mut w))
}

/// `PhysicsWorld::Exists()`.
pub fn exists() -> bool {
    WORLD.with(|w| w.borrow().is_some())
}

/// `PhysicsWorld::Destroy()`.
pub fn destroy() {
    let old = WORLD.with(|w| w.borrow_mut().take());
    drop(old);
}

/// `PhysicsWorld::SetNextPerturbation(p)`.
pub fn set_next_perturbation(p: Perturbation) {
    NEXT_PERTURBATION.with(|n| *n.borrow_mut() = p);
}

/// Whether the next world has the REEFSCAPE field (walls, reefs, stations, pieces) or is an empty
/// carpet (unit tests of robot logic). (`SetNextFieldEnabled`.)
pub fn set_next_field_enabled(enabled: bool) {
    NEXT_FIELD.with(|n| *n.borrow_mut() = enabled);
}

fn stowed_arm_com() -> arm::Point {
    arm::pivot_load(&arm_setpoints::STOW.state(), &arm::Payload::default()).com
}

fn make_swerve_params(p: &Perturbation) -> SwerveParams {
    let mut s = SwerveParams::default();
    let m = &tuner::FRONT_LEFT;
    // The chassis carries the arm at its stowed centre of mass (ArmKinematics, the CAD mass
    // model); apply_arm_load_to_chassis adds the shift as the arm moves.
    let arm_com = stowed_arm_com();
    let total = sc::robot::MASS_KG;
    let cg = (sc::robot::CG_HEIGHT_M * total
        - sc::robot::ARM_MASS_KG * sc::robot::STOWED_ARM_CG_HEIGHT_M
        + sc::robot::ARM_MASS_KG * arm_com.z)
        / total;
    s.mass_kg = total * p.mass_scale;
    s.moi_kg_m2 = sc::robot::MOI_KG_M2 * p.mass_scale;
    s.roll_moi_kg_m2 = sc::robot::ROLL_MOI_KG_M2 * p.mass_scale;
    s.pitch_moi_kg_m2 = sc::robot::PITCH_MOI_KG_M2 * p.mass_scale;
    s.cg_height_m = cg;
    s.com_x = sc::robot::ARM_MASS_KG * arm_com.x / total;
    for module in [
        &tuner::FRONT_LEFT,
        &tuner::FRONT_RIGHT,
        &tuner::BACK_LEFT,
        &tuner::BACK_RIGHT,
    ] {
        s.module_positions
            .push([module.location_x, module.location_y]);
    }
    s.wheel_radius = m.wheel_radius;
    s.drive_gearing = m.drive_motor_gear_ratio;
    s.steer_gearing = m.steer_motor_gear_ratio;
    s.coupling_ratio = m.coupling_gear_ratio;
    s.drive_motor = DcMotor::kraken_x60();
    s.drive_motor_foc = DcMotor::kraken_x60_foc();
    s.steer_motor = DcMotor::kraken_x60();
    s.steer_motor_foc = DcMotor::kraken_x60_foc();
    s.wheel_inertia = sc::swerve::WHEEL_INERTIA;
    s.steer_inertia = sc::swerve::STEER_INERTIA;
    s.mu_static = sc::swerve::MU_STATIC * p.mu_scale;
    s.mu_kinetic = sc::swerve::MU_KINETIC * p.mu_scale;
    s.slip_velocity = sc::swerve::SLIP_VELOCITY;
    s.rolling_resistance = sc::swerve::ROLLING_RESISTANCE;
    s.drive_efficiency = sc::swerve::DRIVE_EFFICIENCY;
    s.bumper_length_x = sc::robot::BUMPER_LENGTH_M;
    s.bumper_length_y = sc::robot::BUMPER_WIDTH_M;
    s.frame_length_x = sc::robot::FRAME_LENGTH_M;
    s.frame_length_y = sc::robot::FRAME_LENGTH_M;
    s.frame_clearance_m = sc::robot::FRAME_CLEARANCE_M;
    s.robot_height_m = cpp::min(
        arm::arm_top_height(&arm_setpoints::STOW.state()),
        sc::robot::COLLISION_HEIGHT_M,
    );
    s
}

/// `ToRigid` (PhysicsWorld.cpp): a WPILib pose as a Mayhem rigid pose.
fn to_rigid(p: &Pose3d) -> RigidPose {
    let q = p.rotation.quaternion();
    RigidPose {
        position: [p.x(), p.y(), p.z()],
        orientation: Quat {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        },
    }
}

/// Gap between an algae (centre e in the end-effector frame: along, up, lateral) and one row of
/// flex wheels (0 bottom, 1 top): negative when the ball presses into the wheels.
fn algae_wheel_gap(e: &Vec3, row: i32) -> f64 {
    let along = if row == 0 {
        arm::ALGAE_BOTTOM_ROLLER_ALONG_M
    } else {
        arm::ALGAE_TOP_ROLLER_ALONG_M
    };
    let up = if row == 0 {
        arm::ALGAE_BOTTOM_ROLLER_UP_M
    } else {
        arm::ALGAE_TOP_ROLLER_UP_M
    };
    let lateral = cpp::max(0.0, e[2].abs() - arm::ALGAE_WHEEL_HALF_WIDTH_M);
    (e[0] - along).hypot(e[1] - up).hypot(lateral) - arm::ALGAE_RADIUS_M - arm::ALGAE_WHEEL_RADIUS_M
}

/// True if the ball is on the open (mouth) side of the two rows, where the wheels can draw it in.
fn algae_in_mouth(e: &Vec3) -> bool {
    let mx = (arm::ALGAE_BOTTOM_ROLLER_ALONG_M + arm::ALGAE_TOP_ROLLER_ALONG_M) / 2.0;
    let mu = (arm::ALGAE_BOTTOM_ROLLER_UP_M + arm::ALGAE_TOP_ROLLER_UP_M) / 2.0;
    (e[0] - mx) * arm::ALGAE_MOUTH_ANGLE.cos() + (e[1] - mu) * arm::ALGAE_MOUTH_ANGLE.sin() > 0.0
}

// ------------------------------------------------------------------------------- PhysicsWorld

pub struct PhysicsWorld {
    perturbation: Perturbation,
    motors: MotorBank<Mechanism>,
    pivot_plant: Arm,
    elevator_plant: Elevator,
    wrist_plant: Arm,
    coral_roller: Roller,
    algae_roller: Roller,
    swerve: Rc<RefCell<SwerveSim>>,
    battery: Battery,
    brownout: Brownout,
    /// The robot's counts (its `score` is filled in by `get_metrics`; the game records into
    /// `score`).
    metrics: Metrics,
    score: Rc<RefCell<Score>>,
    /// The game: field, coral, algae, scoring. Records into `score`.
    game: Game,
    #[allow(dead_code)]
    robot_index: i32,
    control_tick: Option<ControlTick>,
    keep_pose_on_reset: bool,
    #[allow(dead_code)]
    was_beached: bool,
    was_auto: bool,
    stowed_arm_com: arm::Point,
    time: f64,

    coral: HeldPiece,
    algae: HeldPiece,
    /// The gripped algae's centre in the end-effector frame (along, up, lateral).
    algae_ee: Vec3,
    /// World velocity of the algae seat (robot and arm motion), for what the wheels push or fling.
    algae_seat_world: Vec3,
    algae_seat_velocity: Vec3,
    algae_seat_valid: bool,
    arm_touching: bool,
    // The arm's momentum and angular momentum (apply_arm_load_to_chassis).
    arm_parts_prev: [arm::Point; 5],
    ee_angle_prev: f64,
    arm_momentum: [f64; 3],
    arm_reaction: [f64; 3],
    arm_parts_valid: bool,
    last_arm_reaction_torque: f64,
    /// The arm as Mayhem's mechanism colliders (the robot model's components: the three elevator
    /// stages, the end effector, and the coral and algae it holds) against every solid of the
    /// field.
    arm_body: MechanismBody,
    held_coral_shape: i32,
    held_algae_shape: i32,
    /// The groups of solids ("reef", "coral station", ...) the arm has been blocked by, and when
    /// it last was. One contact is logged once, however often it holds the arm back while it
    /// lasts.
    arm_blocked_at: BTreeMap<String, f64>,
    coral_in_post: bool,
    /// The two coral CANranges (the coral Talon's remote hardware limits), at their 100 Hz.
    open_range: Rc<RefCell<CanRange>>,
    far_range: Rc<RefCell<CanRange>>,

    coral_robot: i32,
    coral_colliders: CoralColliders,
    frame_prev: FramePrev,
    held_coral_velocity: Vec3,
    held_coral_piece: i32,

    touching: BTreeSet<String>,

    logs: SimLogs,
}

impl PhysicsWorld {
    fn new() -> Self {
        let perturbation = NEXT_PERTURBATION.with(|n| *n.borrow());
        let next_field = NEXT_FIELD.with(|n| *n.borrow());
        let battery = Battery::new(
            sc::battery::OPEN_CIRCUIT_VOLTS + perturbation.battery_voltage_offset,
            sc::battery::INTERNAL_RESISTANCE_OHMS * perturbation.battery_resistance_scale,
            sc::battery::WIRING_RESISTANCE_OHMS,
        );
        let logs = SimLogs::new();
        use sc::mechanisms as mech;
        let stow = arm_setpoints::STOW.state();
        let none = arm::Payload::default();
        // Pivot: gearing is rotor rotations per elevator rotation; mass, CoM and inertia are set
        // from the arm's pose every step (step_mechanisms). Hard stops: the 3D-printed stow stops,
        // and the pivot's chain sprocket at 105 deg.
        let pivot_plant = Arm {
            inertia: arm::pivot_load(&stow, &none).pivot_inertia,
            gearing: pivot::GEAR_RATIO,
            mass_kg: arm::pivot_load(&stow, &none).mass,
            com_length_m: 0.5,
            min_angle: -0.005,
            max_angle: 150.0 * arm::DEG,
            hard_stop_stiffness: 0.0,
            start_angle: stow.pivot,
            viscous: mech::PIVOT_VISCOUS,
            coulomb_friction: 0.5,
            ..Arm::default()
        };
        let elevator_plant = Elevator {
            mass_kg: arm::elevator_moving_mass(0.0, 0.0),
            drum_radius: elevator::PULLEY_RADIUS_M,
            gearing: elevator::GEAR_RATIO,
            min: 0.0,
            max: arm::MAX_EXTENSION_M,
            angle_from_horizontal: 0.0,
            hard_stop_stiffness: 0.0,
            start: stow.extension,
            viscous: mech::ELEVATOR_VISCOUS,
            coulomb_friction: mech::ELEVATOR_COULOMB_N,
            ..Elevator::default()
        };
        let wrist_plant = Arm {
            inertia: arm::wrist_inertia(),
            gearing: wrist::GEAR_RATIO,
            mass_kg: arm::END_EFFECTOR_MASS_KG,
            com_length_m: arm::end_effector_com_radius(),
            min_angle: -210.0 * arm::DEG,
            max_angle: 70.0 * arm::DEG,
            hard_stop_stiffness: 0.0,
            start_angle: stow.wrist,
            viscous: mech::WRIST_VISCOUS,
            coulomb_friction: 0.05,
            ..Arm::default()
        };
        let coral_roller = Roller {
            inertia: mech::CORAL_ROLLER_INERTIA,
            gearing: end_effector::CORAL_GEAR_RATIO,
            load_torque: 0.01,
            ..Roller::default()
        };
        let algae_roller = Roller {
            inertia: mech::ALGAE_ROLLER_INERTIA,
            gearing: end_effector::ALGAE_GEAR_RATIO,
            load_torque: 0.01,
            ..Roller::default()
        };
        let stowed_arm_com = stowed_arm_com();

        let swerve = Rc::new(RefCell::new(SwerveSim::new(make_swerve_params(
            &perturbation,
        ))));
        let m = &tuner::FRONT_LEFT;
        let constants =
            DrivetrainConstants::from(&make_swerve_params(&perturbation), tuner::SPEED_AT_12_VOLTS);
        configure_like_phoenix(
            &mut swerve.borrow_mut(),
            &constants,
            &from_phoenix_slot0(&m.steer_motor_gains),
            &from_phoenix_slot0(&m.drive_motor_gains),
            m.slip_current,
            from_phoenix_talon(&m.drive_motor_initial_configs),
            from_phoenix_talon(&m.steer_motor_initial_configs),
        );

        // The game: the field (unless an empty carpet), its algae and coral, and its scoring. The
        // robot goes into both piece solvers, then its colliders, then the reef's (setup_coral).
        let score = Rc::new(RefCell::new(Score::default()));
        let mut game = Game::new(next_field, &Self::coral_params(), score.clone());
        let last_score = logs.last_score.clone();
        game.set_on_points(Some(Box::new(move |text: &str| {
            last_score.borrow_mut().set(text.to_string());
        })));
        let robot_index = game.algae_mut().add_robot(swerve.clone());

        let mut world = Self {
            perturbation,
            motors: MotorBank::default(),
            pivot_plant,
            elevator_plant,
            wrist_plant,
            coral_roller,
            algae_roller,
            swerve,
            battery,
            brownout: Brownout::default(),
            metrics: Metrics::default(),
            score,
            game,
            robot_index,
            control_tick: None,
            keep_pose_on_reset: false,
            was_beached: false,
            was_auto: false,
            stowed_arm_com,
            time: 0.0,
            coral: HeldPiece::default(),
            algae: HeldPiece::default(),
            algae_ee: [0.0, 0.0, 0.0],
            algae_seat_world: [0.0, 0.0, 0.0],
            algae_seat_velocity: [0.0, 0.0, 0.0],
            algae_seat_valid: false,
            arm_touching: false,
            arm_parts_prev: [arm::Point::default(); 5],
            ee_angle_prev: 0.0,
            arm_momentum: [0.0; 3],
            arm_reaction: [0.0; 3],
            arm_parts_valid: false,
            last_arm_reaction_torque: 0.0,
            arm_body: MechanismBody::new(),
            held_coral_shape: -1,
            held_algae_shape: -1,
            arm_blocked_at: BTreeMap::new(),
            coral_in_post: false,
            open_range: Rc::new(RefCell::new(CanRange::default())),
            far_range: Rc::new(RefCell::new(CanRange::default())),
            coral_robot: 0,
            coral_colliders: CoralColliders::default(),
            frame_prev: FramePrev::default(),
            held_coral_velocity: [0.0, 0.0, 0.0],
            held_coral_piece: -1,
            touching: BTreeSet::new(),
            logs,
        };
        world.setup_coral();
        world.setup_arm_colliders();
        if world.field_enabled() {
            world.preload_coral(); // the match preload
        }

        // Starting pose: open carpet in the blue alliance zone, facing the reef.
        world.set_true_pose(&Pose2d::new(
            Translation2d::new(3.0, 2.0),
            Rotation2d::default(),
        ));
        world.was_auto = false;
        world
    }

    /// `FieldEnabled()`.
    pub fn field_enabled(&self) -> bool {
        self.game.field_enabled()
    }

    /// `AttachMotor(mechanism, device, config, trapezoidal, foc)`.
    pub fn attach_motor(
        &mut self,
        mechanism: Mechanism,
        device: &TalonFX,
        config: &TalonFXConfiguration,
        trapezoidal: DcMotor,
        foc: DcMotor,
    ) {
        let emulator = self
            .motors
            .attach(mechanism, device, config, trapezoidal, foc);
        if mechanism == Mechanism::CoralRollers {
            // The coral Talon's remote hardware limits: forward on the far CANrange, reverse on
            // the open one.
            let mut emulator = emulator.borrow_mut();
            emulator.attach_can_range(
                end_effector::CORAL_OPEN_RANGE_ID,
                Some(self.open_range.clone()),
            );
            emulator.attach_can_range(
                end_effector::CORAL_FAR_RANGE_ID,
                Some(self.far_range.clone()),
            );
        }
    }

    /// `Motor(device)`: the emulator standing in for `device`; panics if it was never attached.
    pub fn motor(&self, device: &TalonFX) -> std::cell::Ref<'_, TalonFx> {
        self.motors.motor(device)
    }

    /// Characterization: a mechanism's Motion Magic cruise / acceleration on its emulated Talons.
    pub fn set_motion_magic(&mut self, mechanism: Mechanism, cruise: f64, acceleration: f64) {
        self.motors
            .set_motion_magic(mechanism, cruise, acceleration);
    }

    /// Largest stator current of a mechanism's motors as a fraction of their limit (0..1).
    pub fn stator_fraction(&self, mechanism: Mechanism) -> f64 {
        self.motors.stator_fraction(mechanism)
    }

    pub fn tilt_degrees(&self) -> f64 {
        self.swerve.borrow().tilt_angle() * 180.0 / PI
    }

    pub fn support_margin(&self) -> f64 {
        self.swerve.borrow().support_margin()
    }

    /// `SetMechanismPosition(device, rotations)` (`TalonFX::SetPosition`).
    pub fn set_mechanism_position(&mut self, device: &TalonFX, rotations: f64) {
        self.motors.set_mechanism_position(device, rotations);
    }

    /// `Swerve()`: the simulated chassis.
    pub fn swerve(&self) -> &Rc<RefCell<SwerveSim>> {
        &self.swerve
    }

    /// The drivetrain's side of the simulation (`phoenix6_robot::DrivetrainSim::control_tick`):
    /// Phoenix applies the drivetrain's request and samples odometry on its 250 Hz thread; the
    /// world calls this every 4 ms of simulated time instead. `None`: none.
    pub fn set_control_tick(&mut self, tick: Option<ControlTick>) {
        self.control_tick = tick;
    }

    pub fn true_pose(&self) -> Pose2d {
        to_pose2d(&self.swerve.borrow().pose())
    }

    pub fn true_pose3d(&self) -> Pose3d {
        to_pose3d(&self.swerve.borrow().pose3())
    }

    pub fn set_true_pose(&mut self, pose: &Pose2d) {
        self.swerve.borrow_mut().set_pose(
            pose.x(),
            pose.y(),
            pose.rotation().radians(),
            Some(self.game.field_terrain()),
        );
    }

    pub fn on_odometry_reset(&mut self, pose: &Pose2d) {
        if self.keep_pose_on_reset {
            return;
        }
        self.set_true_pose(&Pose2d::new(
            Translation2d::new(
                pose.x() + self.perturbation.start_x,
                pose.y() + self.perturbation.start_y,
            ),
            pose.rotation() + Rotation2d::from_radians(self.perturbation.start_yaw),
        ));
    }

    pub fn keep_pose_on_reset(&mut self, keep: bool) {
        self.keep_pose_on_reset = keep;
    }

    /// The arm's true joint angles (the plants, not the encoders).
    pub fn arm_true(&mut self) -> arm::ArmState {
        arm::ArmState {
            pivot: self.pivot_plant.angle(),
            extension: self.elevator_plant.position(),
            wrist: self.wrist_plant.angle(),
        }
    }

    pub fn holds_coral(&self) -> bool {
        self.coral.state != Held::None
    }

    /// Every coral on the field (tests and traces).
    pub fn coral_pieces(&self) -> &CylinderPieces {
        self.game.coral()
    }

    /// Coral roller position (roller rotations; positive pulls in through the open end).
    pub fn coral_roller_rotations(&self) -> f64 {
        self.coral_roller.position() / (2.0 * PI)
    }

    /// What a coral CANrange (open end or far end, across the coral path) last measured (m, 100
    /// Hz): the coral's side if one is in front of it, else the far wheel stack.
    pub fn coral_range_m(&self, open_end: bool) -> f64 {
        let d = if open_end {
            self.open_range.borrow().distance()
        } else {
            self.far_range.borrow().distance()
        };
        if d.is_finite() {
            d
        } else {
            4.0
        }
    }

    /// How far the held coral is from centred along its path (m, toward the open end; tests).
    pub fn held_coral_offset(&self) -> f64 {
        self.coral.s
    }

    pub fn holds_algae(&self) -> bool {
        self.algae.state != Held::None
    }

    /// Puts an algae in the end effector (tests).
    pub fn preload_algae(&mut self) {
        self.algae = HeldPiece::new(Held::Seated, 0.0);
        self.algae_ee = [arm::ALGAE_CENTER_ALONG_M, arm::ALGAE_CENTER_UP_M, 0.0];
    }

    /// Places a loose algae on the carpet (tests).
    pub fn place_algae(&mut self, x: f64, y: f64) {
        self.game.algae_mut().spawn(x, y, -1.0, [0.0, 0.0, 0.0]);
    }

    pub fn battery_volts(&self) -> f64 {
        self.battery.bus_voltage()
    }

    /// `GetMetrics()`: the robot's counts with the game's record.
    pub fn get_metrics(&self) -> Metrics {
        let mut m = self.metrics.clone();
        m.score = self.score.borrow().clone();
        m
    }

    pub fn get_perturbation(&self) -> &Perturbation {
        &self.perturbation
    }

    pub fn sim_seconds(&self) -> f64 {
        self.time
    }

    /// Branch occupancy for an alliance: [face][left?0:1][level L2..L4 = 0..2].
    pub fn branch_scored(&self, red: bool, face: i32, left: bool, level: i32) -> bool {
        self.game.branch_scored(red, face, left, level)
    }

    /// Loose algae in flight: x, y, z, vx, vy, vz each (tests).
    pub fn get_algae_balls_for_test(&self) -> Vec<[f64; 6]> {
        let mut out = Vec::new();
        for b in self.game.algae().balls() {
            if b.state == PieceState::Flying {
                out.push([
                    b.position[0],
                    b.position[1],
                    b.position[2],
                    b.velocity[0],
                    b.velocity[1],
                    b.velocity[2],
                ]);
            }
        }
        out
    }

    /// The Sim/* outputs (tests).
    pub fn logs(&self) -> &SimLogs {
        &self.logs
    }

    fn we_are_red() -> bool {
        frc::driver_station::get_alliance().unwrap_or(frc::Alliance::Blue) == frc::Alliance::Red
    }

    /// World point of a robot-frame arm point (x forward, z up) at the robot's true pose.
    fn arm_point_world(&self, p: arm::Point) -> Vec3 {
        let pose = self.swerve.borrow().pose3();
        // Robot frame (x forward, y 0, z up) to world, with the chassis' pitch and roll.
        let robot = to_pose3d(&pose);
        let world = robot
            .transform_by(&Transform3d::new(
                Translation3d::new(p.x, 0.0, p.z),
                Rotation3d::default(),
            ))
            .translation;
        [world.x, world.y, world.z]
    }

    /// End-effector frame (along, up, lateral) to world at the robot's true pose.
    fn ee_to_world(&self, a: &arm::ArmState, e: &Vec3) -> Vec3 {
        let p = arm::end_effector_point(a, e[0], e[1]);
        let robot = to_pose3d(&self.swerve.borrow().pose3());
        let world = robot
            .transform_by(&Transform3d::new(
                Translation3d::new(p.x, e[2], p.z),
                Rotation3d::default(),
            ))
            .translation;
        [world.x, world.y, world.z]
    }

    /// World to end-effector frame (along, up, lateral) at the robot's true pose.
    fn world_to_ee(&self, a: &arm::ArmState, w: &Vec3) -> Vec3 {
        let robot = to_pose3d(&self.swerve.borrow().pose3());
        let rel =
            (Translation3d::new(w[0], w[1], w[2]) - robot.translation).rotate_by(&-robot.rotation);
        let wrist = arm::wrist(a);
        let b = arm::end_effector_angle(a);
        let dx = rel.x - wrist.x;
        let dz = rel.z - wrist.z;
        [
            dx * b.cos() + dz * b.sin(),
            -dx * b.sin() + dz * b.cos(),
            rel.y,
        ]
    }

    #[allow(dead_code)]
    fn end_effector_direction_world(&mut self) -> Vec3 {
        let a = self.arm_true();
        let b = arm::end_effector_angle(&a);
        let yaw = self.swerve.borrow().pose3().yaw;
        [b.cos() * yaw.cos(), b.cos() * yaw.sin(), b.sin()]
    }

    // --------------------------------------------------------------------------------------

    /// One robot loop of physics (20 x 1 ms). Called from Robot's `simulation_periodic`.
    pub fn step(&mut self, loop_seconds: f64) {
        let steps = std::cmp::max(1, (loop_seconds / DT).round() as i32);
        let start = frc::timer::get_fpga_timestamp();
        self.motors.read_controls();
        let enabled = frc::driver_station::is_enabled();
        let autonomous = frc::driver_station::is_autonomous_enabled();
        if self.was_auto && !autonomous {
            // Leave: the robot's bumpers fully off the starting line at the end of auto.
            let x = self.true_pose().x();
            self.game
                .assess_leave(x, sc::robot::BUMPER_LENGTH_M, Self::we_are_red());
        }
        self.was_auto = autonomous;
        for k in 0..steps {
            let bus = self.battery.bus_voltage();
            // roboRIO brownout (Robot sets the threshold to 4.75 V): outputs off until it
            // recovers.
            self.metrics.browned_out |= self.brownout.update(bus);
            if k % TICKS_PER_CONTROL == 0 {
                if let Some(tick) = &mut self.control_tick {
                    tick(start + k as f64 * DT, &self.swerve);
                }
            }
            if self.brownout.active() || !enabled {
                neutral_swerve(&mut self.swerve.borrow_mut());
                self.motors.neutral();
            }
            // The coral CANranges measure at 100 Hz (ShortRange100Hz); the Talon's limits and the
            // code see their latest sample.
            let open = self.coral_range_now(true);
            self.open_range.borrow_mut().set_distance(open);
            let far = self.coral_range_now(false);
            self.far_range.borrow_mut().set_distance(far);
            self.open_range.borrow_mut().step(DT);
            self.far_range.borrow_mut().step(DT);
            let arm_before = self.arm_true();
            let pose_before = self.swerve.borrow().pose3();
            let overlap_before = self.arm_overlap(&arm_before);
            self.step_mechanisms(DT, bus);
            let arm_now = self.arm_true();
            let overlap_arm = self.arm_overlap(&arm_now);
            let arm_block = blocking(&overlap_before, &overlap_arm, ARM_CONTACT_SLOP_M);
            if arm_block.blocked {
                // Reject the joint motion into a solid. Motion away from a contact can still
                // proceed.
                self.pivot_plant.set_state(arm_before.pivot, 0.0);
                self.elevator_plant.set_state(arm_before.extension, 0.0);
                self.wrist_plant.set_state(arm_before.wrist, 0.0);
            }
            self.apply_arm_load_to_chassis();
            // The robot's collision box (pieces, other robots, overhead structures) is the chassis
            // and the folded arm; a raised arm is a thin frame, not a solid block, so it does not
            // push pieces.
            let arm_now = self.arm_true();
            self.swerve.borrow_mut().set_robot_height(cpp::min(
                arm::arm_top_height(&arm_now),
                sc::robot::COLLISION_HEIGHT_M,
            ));
            self.swerve.borrow_mut().step(
                DT,
                bus,
                Some(self.game.field_terrain()),
                Some(self.game.field_obstacles()),
            );
            let arm_now = self.arm_true();
            let overlap_drive = self.arm_overlap(&arm_now);
            let overlap_at_rest = if arm_block.blocked {
                &overlap_before
            } else {
                &overlap_arm
            };
            let drive_block = blocking(overlap_at_rest, &overlap_drive, ARM_CONTACT_SLOP_M);
            if drive_block.blocked {
                // Inelastic contact: the chassis slides along the solid. It is pushed back out
                // along the contact's horizontal normal by what this step added, and loses its
                // speed into the solid; its speed along the surface and its turning stay. A
                // contact from above (or one the push does not clear) puts it back at the previous
                // admissible position. The drivetrain's encoders are kept, as on a real robot
                // pinned against something.
                let c = &drive_block.contact;
                let excess =
                    c.depth - cpp::max(ARM_CONTACT_SLOP_M, overlap_at_rest.group_depth(&c.group));
                let horizontal = c.normal[0].hypot(c.normal[1]);
                let mut slid = false;
                if horizontal > 0.5 {
                    let nx = c.normal[0] / horizontal;
                    let ny = c.normal[1] / horizontal;
                    let push = excess / horizontal + 1e-4;
                    let now = self.swerve.borrow().pose3();
                    let v = self.swerve.borrow().field_velocity();
                    self.swerve.borrow_mut().set_pose(
                        now.x + nx * push,
                        now.y + ny * push,
                        now.yaw,
                        Some(self.game.field_terrain()),
                    );
                    let into = cpp::min(0.0, v.vx * nx + v.vy * ny);
                    self.swerve.borrow_mut().set_velocity(
                        v.vx - into * nx,
                        v.vy - into * ny,
                        v.omega,
                    );
                    let arm_now = self.arm_true();
                    let overlap_slid = self.arm_overlap(&arm_now);
                    slid = !blocking(overlap_at_rest, &overlap_slid, ARM_CONTACT_SLOP_M).blocked;
                }
                if !slid {
                    self.swerve.borrow_mut().set_pose(
                        pose_before.x,
                        pose_before.y,
                        pose_before.yaw,
                        Some(self.game.field_terrain()),
                    );
                }
            }
            self.record_arm_field_contact(&arm_block, &drive_block);
            self.step_game(DT);
            let current = self
                .motors
                .add_supply_current(self.swerve.borrow().total_supply_current());
            self.battery.step_dt(current, DT);
            self.metrics.max_total_current = cpp::max(self.metrics.max_total_current, current);
            self.update_metrics(DT);
            self.time += DT;
        }
        #[cfg(not(feature = "roborio"))]
        frc::sim::RoboRioSim::set_vin_voltage(self.battery.bus_voltage());
        self.publish();
    }

    fn step_mechanisms(&mut self, dt: f64, bus: f64) {
        // The arm's plants are coupled through its pose: the pivot carries the elevator and the end
        // effector (inertia and CoM from the CAD mass model), the elevator lifts against gravity
        // along the pivot's angle, and the wrist's gravity depends on the end effector's angle in
        // the world.
        let a = self.arm_true();
        let pitch = self.swerve.borrow().pose3().pitch; // WPILib: positive is nose down
        let payload = self.held_payload();
        let load = arm::pivot_load(&a, &payload);
        let dx = load.com.x - arm::PIVOT_X;
        let dz = load.com.z - arm::PIVOT_Z;
        self.pivot_plant.inertia = load.pivot_inertia;
        self.pivot_plant.mass_kg = load.mass;
        self.pivot_plant.com_length_m = dx.hypot(dz);
        self.pivot_plant
            .set_pitch_offset(dz.atan2(dx) - a.pivot - pitch);
        self.elevator_plant.mass_kg = arm::elevator_moving_mass(a.extension, payload.mass);
        self.elevator_plant.angle_from_horizontal = a.pivot;
        self.elevator_plant.set_pitch_offset(-pitch);
        let wrist_load = arm::wrist_load(&payload);
        self.wrist_plant.inertia = wrist_load.inertia;
        self.wrist_plant.mass_kg = wrist_load.mass;
        self.wrist_plant.com_length_m = wrist_load.radius;
        self.wrist_plant
            .set_pitch_offset(a.pivot + wrist_load.angle - pitch);

        // Rollers: a seated piece squeezed by rollers pulling in stalls them; a sliding piece
        // barely loads them.
        use sc::mechanisms as mech;
        let load_for = |piece: &HeldPiece, volts: f64| {
            if piece.state == Held::Seated && volts >= 0.0 {
                return mech::SEATED_LOAD_TORQUE;
            }
            if piece.state == Held::None {
                0.01
            } else {
                mech::SLIDING_LOAD_TORQUE
            }
        };
        // A coral never stalls the coral wheels: nothing stops it inside, it runs through.
        self.coral_roller
            .set_load_torque(if self.coral.state == Held::None {
                0.01
            } else {
                mech::SLIDING_LOAD_TORQUE
            });
        let algae_load = load_for(
            &self.algae,
            self.motors.leader_voltage(Mechanism::AlgaeRoller),
        );
        self.algae_roller.set_load_torque(algae_load);

        self.motors
            .step(Mechanism::Pivot, &mut self.pivot_plant, dt, bus);
        self.motors
            .step(Mechanism::Elevator, &mut self.elevator_plant, dt, bus);
        self.motors
            .step(Mechanism::Wrist, &mut self.wrist_plant, dt, bus);
        self.motors
            .step(Mechanism::CoralRollers, &mut self.coral_roller, dt, bus);
        self.motors
            .step(Mechanism::AlgaeRoller, &mut self.algae_roller, dt, bus);
    }

    /// What the end effector holds, as a payload on the arm.
    fn held_payload(&self) -> arm::Payload {
        arm::held_payload(
            self.coral.state != Held::None,
            self.algae.state != Held::None,
            self.coral.s,
        )
    }

    fn apply_arm_load_to_chassis(&mut self) {
        // The chassis model carries the arm at its stowed CoM. On top of that, every 1 ms:
        //  1. the arm's weight (and a held piece's) moves with it: its weight acts at the arm's CoM
        //     now, not the stowed one, and the chassis must also accelerate it there (the robot's
        //     own acceleration);
        //  2. accelerating the arm itself pushes back on the chassis through the pivot: the change
        //     of the arm's momentum (a force at the pivot) and of its angular momentum about the
        //     pivot (a torque, which the pivot motors react into the frame).
        let a = self.arm_true();
        let payload = self.held_payload();
        let load = arm::pivot_load(&a, &payload);
        let at = self.arm_point_world(load.com);
        let stowed = self.arm_point_world(self.stowed_arm_com);
        let arm_mass = sc::robot::ARM_MASS_KG * self.perturbation.mass_scale;
        let m = arm_mass + payload.mass;
        let accel = self.swerve.borrow().acceleration();
        // The arm moved from its stowed CoM to `at`; the held piece is extra mass.
        self.swerve.borrow_mut().apply_external_force3(
            -m * accel[0],
            -m * accel[1],
            -m * GRAVITY,
            at[0],
            at[1],
            at[2],
        );
        self.swerve.borrow_mut().apply_external_force3(
            arm_mass * accel[0],
            arm_mass * accel[1],
            arm_mass * GRAVITY,
            stowed[0],
            stowed[1],
            stowed[2],
        );

        // 2. Momentum and angular momentum (about the pivot, robot x-z plane) of the arm's parts.
        let parts = arm::parts(&a, &payload);
        let mut px = 0.0;
        let mut pz = 0.0;
        let mut h = 0.0;
        for i in 0..parts.at.len() {
            let vx = if self.arm_parts_valid {
                (parts.at[i].x - self.arm_parts_prev[i].x) / DT
            } else {
                0.0
            };
            let vz = if self.arm_parts_valid {
                (parts.at[i].z - self.arm_parts_prev[i].z) / DT
            } else {
                0.0
            };
            let mi = parts.mass[i]
                * if i < 4 {
                    self.perturbation.mass_scale
                } else {
                    1.0
                };
            px += mi * vx;
            pz += mi * vz;
            // r x v, y component (robot y is left): z vx - x vz about the pivot.
            h += mi * ((parts.at[i].z - arm::PIVOT_Z) * vx - (parts.at[i].x - arm::PIVOT_X) * vz);
            self.arm_parts_prev[i] = parts.at[i];
        }
        // The end effector's own spin.
        let ee_angle = arm::end_effector_angle(&a);
        h -= arm::END_EFFECTOR_OWN_INERTIA
            * if self.arm_parts_valid {
                (ee_angle - self.ee_angle_prev) / DT
            } else {
                0.0
            };
        self.ee_angle_prev = ee_angle;
        // Rates of change through the structure's compliance: the belts, chain and tubes stretch,
        // so a step in a part's speed (stage 1 picked up by the carriage at its hardstop) reaches
        // the chassis over tens of ms, not in one 1 ms step. A 30 ms first-order lag.
        const ALPHA: f64 = DT / 0.030;
        let mut fx = 0.0;
        let mut fz = 0.0;
        let mut ty = 0.0;
        if self.arm_parts_valid {
            fx = (px - self.arm_momentum[0]) / DT;
            fz = (pz - self.arm_momentum[1]) / DT;
            ty = (h - self.arm_momentum[2]) / DT;
        }
        self.arm_reaction[0] += ALPHA * (fx - self.arm_reaction[0]);
        self.arm_reaction[1] += ALPHA * (fz - self.arm_reaction[1]);
        self.arm_reaction[2] += ALPHA * (ty - self.arm_reaction[2]);
        self.arm_momentum = [px, pz, h];
        self.arm_parts_valid = true;
        // The arm needs +F (and +T about the pivot) to accelerate; the chassis gets the opposite.
        let yaw = self.swerve.borrow().pose3().yaw;
        let cy = yaw.cos();
        let sy = yaw.sin();
        let pivot = self.arm_point_world(arm::Point {
            x: arm::PIVOT_X,
            z: arm::PIVOT_Z,
        });
        let rfx = -self.arm_reaction[0];
        let rfz = -self.arm_reaction[1];
        let rty = -self.arm_reaction[2];
        let mut swerve = self.swerve.borrow_mut();
        swerve.apply_external_force3(rfx * cy, rfx * sy, rfz, pivot[0], pivot[1], pivot[2]);
        // The torque about the robot's y axis as a couple of forces along its x axis, 0.5 m apart:
        // a force F along x at height +h gives z F about y.
        const HALF: f64 = 0.25;
        let f = rty / (2.0 * HALF);
        swerve.apply_external_force3(f * cy, f * sy, 0.0, pivot[0], pivot[1], pivot[2] + HALF);
        swerve.apply_external_force3(-f * cy, -f * sy, 0.0, pivot[0], pivot[1], pivot[2] - HALF);
        drop(swerve);
        self.last_arm_reaction_torque = rty;
    }

    // --------------------------------------------------------------------------------- the game

    fn step_game(&mut self, dt: f64) {
        self.game.set_match(Match {
            time: self.time,
            autonomous: frc::driver_station::is_autonomous(),
            red: Self::we_are_red(),
        });
        self.step_coral(dt);
        self.game.step_coral_physics(dt);
        self.step_algae(dt);
        self.check_held_algae_barge_contact();
        self.game.step_algae_and_net(dt);
    }

    fn check_held_algae_barge_contact(&mut self) {
        if self.algae.state == Held::None
            || (self.swerve.borrow().pose3().x - rs::barge::NET_X).abs() > 2.0
        {
            return;
        }
        let a = self.arm_true();
        let center = self.ee_to_world(&a, &self.algae_ee);
        let mut deepest = SurfaceContact::default();
        let obstacles = self.game.field_obstacles();
        for i in 0..obstacles.prisms().len() {
            if !obstacles.prisms()[i].name.starts_with(rs::BARGE_PREFIX) {
                continue;
            }
            let contact =
                obstacles.sphere_vs_prism(center[0], center[1], center[2], sc::algae::RADIUS_M, i);
            if contact.depth > deepest.depth {
                deepest = contact;
            }
        }
        if deepest.depth <= 0.0 {
            return;
        }
        // Field contact strips the ball from the compliant rollers. Start it on the field side of
        // the contact with its seat velocity reflected by the surface, rather than launching it
        // through.
        let at = vec::add(center, vec::scale(deepest.normal, deepest.depth));
        let vn = cpp::min(0.0, vec::dot(self.algae_seat_velocity, deepest.normal));
        let restitution = self.game.algae().params().obstacle_restitution;
        let velocity = vec::sub(
            self.algae_seat_velocity,
            vec::scale(deepest.normal, (1.0 + restitution) * vn),
        );
        self.game
            .algae_mut()
            .launch(at, velocity, [0.0, 0.0, 0.0], -1);
        self.algae = HeldPiece::default();
        self.metrics.obstacle_hits += 1;
        let message = format!("held algae hit the barge at t={:.2} s", self.time);
        self.score.borrow_mut().hits.push(message);
    }

    fn coral_direction_world(&mut self) -> Vec3 {
        let a = self.arm_true();
        let e = arm::coral_exit_angle(&a);
        let yaw = self.swerve.borrow().pose3().yaw;
        [e.cos() * yaw.cos(), e.cos() * yaw.sin(), e.sin()]
    }

    fn held_coral_center(&mut self) -> Vec3 {
        // Seated, the coral's open-side end is at the end effector's opening; pushed out by s.
        let a = self.arm_true();
        let tip = self.arm_point_world(arm::coral_tip(&a));
        let d = self.coral_direction_world();
        let back = arm::CORAL_LENGTH_M / 2.0 - self.coral.s;
        [
            tip[0] - d[0] * back,
            tip[1] - d[1] * back,
            tip[2] - d[2] * back,
        ]
    }

    fn setup_arm_colliders(&mut self) {
        // The components of the AdvantageScope model (tools/sim/advantagescope/
        // Robot_Pivotvator2025.joints.json), in its order; shapes in each component's frame (x
        // along the elevator or the end effector, y left, z up from it at the CAD pose).
        const NAMES: [&str; 4] = [
            "Elevator fixed stage",
            "Elevator stage 1",
            "Carriage",
            "End effector",
        ];
        for name in NAMES {
            self.arm_body.add_component(name);
        }
        // Each elevator stage: the tubes 0.07-0.21 m below the elevator line, 0.24 m wide, from
        // the stage's origin to the wrist (and 4 cm past it), from the CAD. Together they reach
        // from the pivot to the carriage's end at any extension.
        for c in [
            Component::FixedStage,
            Component::Stage1,
            Component::Carriage,
        ] {
            self.arm_body.add_shape(
                c as i32,
                ColliderShape::box_shape(
                    [0.0, -0.12, -0.21],
                    [arm::WRIST_ALONG_M + 0.04, 0.12, -0.07],
                    [0.025, 0.12, 0.07],
                    0.0,
                ),
            );
        }
        // The end effector's CAD outline on both plates and in the middle. In the middle, the
        // coral path's open channel lets an L4 post through.
        let mut outline: Vec<Vec3> = Vec::new();
        let mut channel: Vec<Vec3> = Vec::new();
        let hull = &arm::END_EFFECTOR_HULL;
        for i in 0..hull.len() {
            let p = &hull[i];
            let q = &hull[(i + 1) % hull.len()];
            for k in 0..4 {
                let along = cpp::lerp(p[0], q[0], k as f64 / 4.0);
                let up = cpp::lerp(p[1], q[1], k as f64 / 4.0);
                for across in [-0.12, 0.0, 0.12] {
                    let open = across == 0.0 && along > 0.06 && along < 0.20;
                    if open {
                        channel.push([along, across, up]);
                    } else {
                        outline.push([along, across, up]);
                    }
                }
            }
        }
        let ee = Component::EndEffector as i32;
        let mut plates = ColliderShape::hull(outline, 0.0);
        plates.name = "end effector".to_string();
        self.arm_body.add_shape(ee, plates);
        let mut open = ColliderShape::hull(channel, 0.0);
        open.name = "end effector channel".to_string();
        open.passes = rs::mechanism::OPEN_CHANNEL;
        self.arm_body.add_shape(ee, open);
        // What it holds (placed each step).
        self.held_coral_shape = self.arm_body.add_shape(
            ee,
            rs::mechanism::held_coral(&[0.0, 0.0, 0.0], &[0.0, 0.0, 0.0]),
        );
        self.held_algae_shape = self
            .arm_body
            .add_shape(ee, rs::mechanism::held_algae(&[0.0, 0.0, 0.0]));
    }

    fn arm_overlap(&mut self, a: &arm::ArmState) -> MechanismOverlap {
        if !self.field_enabled() {
            return MechanismOverlap::default();
        }
        // The held coral along its path (s toward the open end) and the gripped algae, in the end
        // effector's frame (along, left, up).
        let coral = self.coral.state != Held::None;
        if coral {
            let up = arm::CORAL_CENTER_UP_M - self.coral.s;
            let half = arm::CORAL_LENGTH_M / 2.0;
            self.arm_body.set_shape(
                self.held_coral_shape,
                rs::mechanism::held_coral(
                    &[arm::CORAL_CENTER_ALONG_M, 0.0, up - half],
                    &[arm::CORAL_CENTER_ALONG_M, 0.0, up + half],
                ),
            );
        }
        self.arm_body
            .set_shape_enabled(self.held_coral_shape, coral);
        let algae = self.algae.state != Held::None;
        if algae {
            self.arm_body.set_shape(
                self.held_algae_shape,
                rs::mechanism::held_algae(&[self.algae_ee[0], self.algae_ee[2], self.algae_ee[1]]),
            );
        }
        self.arm_body
            .set_shape_enabled(self.held_algae_shape, algae);
        // The component poses the robot model logs (Sim/Components), on the robot's true pose.
        let mut poses = Vec::new();
        for c in [
            Component::FixedStage,
            Component::Stage1,
            Component::Carriage,
            Component::EndEffector,
        ] {
            poses.push(to_rigid(&component_pose(a, c)));
        }
        let pose3 = self.swerve.borrow().pose3();
        self.arm_body.set_poses_pose3(&pose3, &poses);
        self.arm_body.overlap(self.game.mechanism_solids())
    }

    fn record_arm_field_contact(&mut self, arm_block: &MechanismBlock, drive: &MechanismBlock) {
        // A contact the arm is held against blocks it on and off (each step that would go deeper);
        // it is one contact until the arm has been clear of that group for this long.
        const SAME_CONTACT_S: f64 = 0.5;
        for block in [arm_block, drive] {
            for c in &block.contacts {
                let prev = self.arm_blocked_at.get(&c.group).copied();
                let known = matches!(prev, Some(t) if self.time - t < SAME_CONTACT_S);
                self.arm_blocked_at.insert(c.group.clone(), self.time);
                if known {
                    continue;
                }
                // Once per contact: the reef and the barge in their own counts, everything else in
                // one.
                if c.group == rs::mechanism::REEF {
                    self.metrics.arm_reef_hits += 1;
                } else if c.group == rs::mechanism::BARGE {
                    self.metrics.obstacle_hits += 1;
                } else {
                    self.metrics.arm_field_hits += 1;
                }
                let part = if c.shape_name.is_empty() {
                    c.component_name.clone()
                } else {
                    c.shape_name.clone()
                };
                let message = format!(
                    "arm blocked by {} at t={:.2} s ({} on {}, {:.0} mm at {:.2}, {:.2}, {:.2})",
                    c.group,
                    self.time,
                    part,
                    c.solid_name,
                    c.depth * 1000.0,
                    c.point[0],
                    c.point[1],
                    c.point[2]
                );
                self.score.borrow_mut().hits.push(message);
            }
        }
    }

    fn coral_range_now(&self, open_end: bool) -> f64 {
        const TO_CORAL_M: f64 = 0.03;
        const TO_FAR_WHEELS_M: f64 = 0.16;
        if self.coral.state == Held::None {
            return TO_FAR_WHEELS_M;
        }
        // Along the path from the centre (toward the open end): where this CANrange looks, and
        // the coral's extent.
        let half = arm::CORAL_LENGTH_M / 2.0;
        let at = if open_end {
            half - end_effector::CORAL_RANGE_INSET_M
        } else {
            -half + end_effector::CORAL_RANGE_INSET_M
        };
        if (at - self.coral.s).abs() <= half {
            TO_CORAL_M
        } else {
            TO_FAR_WHEELS_M
        }
    }

    fn step_algae(&mut self, dt: f64) {
        let a = self.arm_true();
        // Positive: the wheels' surfaces move toward the seat (pulling in).
        let surface = self.algae_roller.velocity() * arm::ALGAE_WHEEL_RADIUS_M;
        let seat_ee: Vec3 = [arm::ALGAE_CENTER_ALONG_M, arm::ALGAE_CENTER_UP_M, 0.0];
        let seat_world = self.ee_to_world(&a, &seat_ee);
        self.algae_seat_velocity = if self.algae_seat_valid {
            [
                (seat_world[0] - self.algae_seat_world[0]) / dt,
                (seat_world[1] - self.algae_seat_world[1]) / dt,
                (seat_world[2] - self.algae_seat_world[2]) / dt,
            ]
        } else {
            [0.0, 0.0, 0.0]
        };
        self.algae_seat_world = seat_world;
        self.algae_seat_valid = true;
        let pose = self.swerve.borrow().pose3();
        // Only pieces within reach of the end effector need the frame transform.
        const REACH: f64 = 2.0;
        let nearby = |x: f64, y: f64| (x - pose.x).hypot(y - pose.y) < REACH;
        let touching = |e: &Vec3| algae_wheel_gap(e, 0) <= 0.0 || algae_wheel_gap(e, 1) <= 0.0;

        if self.algae.state == Held::None {
            let pulling = surface >= sc::algae::GRIP_SURFACE_SPEED;
            // An algae resting on the reef: drawn in only when the spinning wheels touch it from
            // the mouth side; any other wheel contact knocks it off the pipes.
            for fi in 0..self.game.reef_and_staged_algae().len() {
                let f = self.game.reef_and_staged_algae()[fi];
                if !f.present || !nearby(f.x, f.y) {
                    continue;
                }
                let e = self.world_to_ee(&a, &[f.x, f.y, f.z]);
                // Gripped: the spinning wheels touch it through the mouth.
                if pulling && algae_in_mouth(&e) && touching(&e) {
                    self.game.reef_and_staged_algae_mut()[fi].present = false;
                    self.algae = HeldPiece::new(Held::Entering, 0.0);
                    self.algae_ee = e;
                    self.metrics.intaked += 1;
                    return;
                }
                // Knocked off: wedged between two pipes, it only comes off when the end effector
                // really shoves into it (wheels or its body, its CAD outline across the plates,
                // which outside the mouth is solid); a scrape leaves it where it is.
                let side_out = cpp::max(0.0, e[2].abs() - arm::ALGAE_WHEEL_HALF_WIDTH_M);
                let reach = if side_out < arm::ALGAE_RADIUS_M {
                    (arm::ALGAE_RADIUS_M * arm::ALGAE_RADIUS_M - side_out * side_out).sqrt()
                } else {
                    -1.0
                };
                let shoved = algae_wheel_gap(&e, 0) < -sc::algae::DISLODGE_DEPTH_M
                    || algae_wheel_gap(&e, 1) < -sc::algae::DISLODGE_DEPTH_M
                    || (!algae_in_mouth(&e)
                        && arm::end_effector_hull_distance(e[0], e[1])
                            < reach - sc::algae::DISLODGE_DEPTH_M);
                if !shoved {
                    self.game.reef_and_staged_algae_mut()[fi].pressed = false;
                    continue;
                }
                // A reef algae rests on its two branches against the pipes behind it: it comes off
                // when the end effector's push is out from the reef or upward (a sweep down the
                // reef's face, a pull, a lift). Pushed toward the reef it only presses into the
                // pipes, and stays.
                let staged = f.z < 0.8;
                if !staged {
                    let centre = rs::reef::center(
                        (f.x - rs::reef::center(true)[0]).abs()
                            < (f.x - rs::reef::center(false)[0]).abs(),
                    );
                    let nx = f.x - centre[0];
                    let ny = f.y - centre[1];
                    let n = cpp::max(nx.hypot(ny), 1e-6);
                    let outward =
                        (self.algae_seat_velocity[0] * nx + self.algae_seat_velocity[1] * ny) / n;
                    if outward < sc::algae::DISLODGE_OUT_SPEED
                        && self.algae_seat_velocity[2] < sc::algae::DISLODGE_OUT_SPEED
                    {
                        if !f.pressed {
                            self.game.reef_and_staged_algae_mut()[fi].pressed = true;
                            self.metrics.algae_pressed += 1;
                            let text = format!(
                                "end effector pushed into a reef algae toward the reef at t={:.2} s (it stays)",
                                self.time
                            );
                            self.score.borrow_mut().hits.push(text);
                        }
                        continue;
                    }
                }
                let seat_velocity = self.algae_seat_velocity;
                self.game.release_fixed_algae(fi, &seat_velocity);
                // (Reef algae sit between the pipes, 0.95 / 1.35 m; staged ones on a coral,
                // 0.51 m.)
                let text = format!(
                    "{} algae knocked off by the end effector at t={:.2} s ({})",
                    if staged { "staged" } else { "reef" },
                    self.time,
                    if touching(&e) && algae_in_mouth(&e) {
                        "wheels not pulling"
                    } else {
                        "hit from outside the mouth"
                    }
                );
                self.score.borrow_mut().hits.push(text);
                if staged {
                    self.metrics.staged_algae_knocked_off += 1;
                } else {
                    self.metrics.algae_knocked_off += 1;
                }
            }
            // Loose algae (carpet or air): drawn in the same way; otherwise the wheels shove it.
            let count = self.game.algae().balls().len();
            for i in 0..count {
                let b = self.game.algae().balls()[i];
                if (b.state != PieceState::OnGround && b.state != PieceState::Flying)
                    || !nearby(b.position[0], b.position[1])
                {
                    continue;
                }
                let e = self.world_to_ee(&a, &b.position);
                if !touching(&e) {
                    continue;
                }
                if pulling && algae_in_mouth(&e) {
                    self.game.algae_mut().remove(i as i32);
                    self.algae = HeldPiece::new(Held::Entering, 0.0);
                    self.algae_ee = e;
                    self.metrics.intaked += 1;
                    return;
                }
                // Push it out of the deeper row along the contact normal, matching the end
                // effector's speed.
                let row = if algae_wheel_gap(&e, 0) < algae_wheel_gap(&e, 1) {
                    0
                } else {
                    1
                };
                let gap = algae_wheel_gap(&e, row);
                let wheel = self.ee_to_world(
                    &a,
                    &[
                        if row == 0 {
                            arm::ALGAE_BOTTOM_ROLLER_ALONG_M
                        } else {
                            arm::ALGAE_TOP_ROLLER_ALONG_M
                        },
                        if row == 0 {
                            arm::ALGAE_BOTTOM_ROLLER_UP_M
                        } else {
                            arm::ALGAE_TOP_ROLLER_UP_M
                        },
                        cpp::clamp(
                            e[2],
                            -arm::ALGAE_WHEEL_HALF_WIDTH_M,
                            arm::ALGAE_WHEEL_HALF_WIDTH_M,
                        ),
                    ],
                );
                let mut n = [
                    b.position[0] - wheel[0],
                    b.position[1] - wheel[1],
                    b.position[2] - wheel[2],
                ];
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                if len < 1e-6 {
                    continue;
                }
                n = [n[0] / len, n[1] / len, n[2] / len];
                let seat_velocity = self.algae_seat_velocity;
                let ball = self.game.algae_mut().get_mut(i as i32);
                for (k, component) in n.iter().enumerate() {
                    ball.position[k] -= component * gap;
                }
                let v_rel = (ball.velocity[0] - seat_velocity[0]) * n[0]
                    + (ball.velocity[1] - seat_velocity[1]) * n[1]
                    + (ball.velocity[2] - seat_velocity[2]) * n[2];
                if v_rel < 0.0 {
                    for (k, component) in n.iter().enumerate() {
                        ball.velocity[k] -= (1.0 + sc::algae::RESTITUTION) * v_rel * component;
                    }
                    ball.state = PieceState::Flying;
                }
            }
            return;
        }

        // Gripped: the wheels move the ball. Squeezed between both rows it goes at the wheels'
        // surface speed; rolled against one row, at half of it.
        let g0 = algae_wheel_gap(&self.algae_ee, 0);
        let g1 = algae_wheel_gap(&self.algae_ee, 1);
        let both = g0 <= 1e-3 && g1 <= 1e-3;
        let speed = surface.abs() * if both { 1.0 } else { 0.5 };
        if surface >= 0.0 {
            let dx = seat_ee[0] - self.algae_ee[0];
            let du = seat_ee[1] - self.algae_ee[1];
            let remaining = dx.hypot(du);
            if remaining <= speed * dt || remaining < 1e-4 {
                self.algae_ee = [seat_ee[0], seat_ee[1], self.algae_ee[2]];
                self.algae = HeldPiece::new(Held::Seated, 0.0);
            } else {
                self.algae_ee[0] += dx / remaining * speed * dt;
                self.algae_ee[1] += du / remaining * speed * dt;
                self.algae = HeldPiece::new(Held::Entering, remaining);
                // Touching one row with the wheels stopped: nothing holds it, it drops out.
                if !both && surface < sc::algae::GRIP_SURFACE_SPEED {
                    self.release_algae();
                }
            }
            return;
        }
        // Wheels reversed: out through the mouth until it clears both rows.
        self.algae_ee[0] += arm::ALGAE_MOUTH_ANGLE.cos() * speed * dt;
        self.algae_ee[1] += arm::ALGAE_MOUTH_ANGLE.sin() * speed * dt;
        self.algae = HeldPiece::new(Held::Leaving, 0.0);
        if algae_wheel_gap(&self.algae_ee, 0) > 0.0 && algae_wheel_gap(&self.algae_ee, 1) > 0.0 {
            self.release_algae();
        }
    }

    fn release_algae(&mut self) {
        let a = self.arm_true();
        let at = self.ee_to_world(&a, &self.algae_ee);
        // It leaves through the mouth at the wheels' surface speed (if they are pushing it out),
        // plus the end effector's own velocity (the robot driving and the arm swinging).
        let m = arm::algae_mouth_angle(&a);
        let yaw = self.swerve.borrow().pose3().yaw;
        let dir = [m.cos() * yaw.cos(), m.cos() * yaw.sin(), m.sin()];
        let surface = self.algae_roller.velocity() * arm::ALGAE_WHEEL_RADIUS_M;
        let speed = if surface < 0.0 {
            -surface * sc::algae::LAUNCH_SPEED_RATIO
        } else {
            0.0
        };
        let v = [
            dir[0] * speed + self.algae_seat_velocity[0],
            dir[1] * speed + self.algae_seat_velocity[1],
            dir[2] * speed + self.algae_seat_velocity[2],
        ];
        self.game
            .algae_mut()
            .spawn(at[0], at[1], cpp::max(at[2], sc::algae::RADIUS_M), v);
        self.algae = HeldPiece::default();
        if speed > 0.0 {
            self.metrics.shots_fired += 1;
        }
    }

    fn update_metrics(&mut self, dt: f64) {
        let mut now = BTreeSet::new();
        let contacts: Vec<(String, f64)> = self
            .swerve
            .borrow()
            .contacts()
            .iter()
            .map(|e| (e.name.to_string(), e.impulse))
            .collect();
        for (name, impulse) in contacts {
            self.metrics.max_impulse = cpp::max(self.metrics.max_impulse, impulse);
            if impulse < HIT_IMPULSE {
                continue;
            }
            now.insert(name.clone());
            if self.touching.contains(&name) {
                continue;
            }
            *self.metrics.contacts.entry(name.clone()).or_insert(0) += 1;
            {
                let p = self.swerve.borrow().pose3();
                let v = self.swerve.borrow().field_velocity();
                let text = format!(
                    "{} at t={:.2} s, robot ({:.2}, {:.2}, {:.0} deg) at {:.2} m/s",
                    name,
                    self.time,
                    p.x,
                    p.y,
                    p.yaw * 180.0 / PI,
                    v.vx.hypot(v.vy)
                );
                self.score.borrow_mut().hits.push(text);
            }
            if name.starts_with(rs::PERIMETER_NAME) {
                self.metrics.wall_hits += 1;
                self.metrics.worst_wall_impulse =
                    cpp::max(self.metrics.worst_wall_impulse, impulse);
            } else if name.starts_with(rs::REEF_PREFIX) {
                self.metrics.reef_hits += 1;
                self.metrics.obstacle_hits += 1;
            } else {
                self.metrics.obstacle_hits += 1;
            }
        }
        self.touching = now;
        // The end effector against the carpet or the bumpers (the wheels give a centimetre).
        let a = self.arm_true();
        let arm_clear = arm::end_effector_clearance(&a, self.holds_algae());
        self.metrics.min_arm_clearance = cpp::min(self.metrics.min_arm_clearance, arm_clear);
        let arm_touching = arm_clear < -0.01;
        if arm_touching && !self.arm_touching {
            self.metrics.arm_hits += 1;
            let a = self.arm_true();
            let text = format!(
                "end effector into the carpet/bumpers at t={:.2} s ({:.0} mm; pivot {:.1} deg, extension {:.3} m, wrist {:.1} deg)",
                self.time,
                arm_clear * 1000.0,
                a.pivot / arm::DEG,
                a.extension,
                a.wrist / arm::DEG
            );
            self.score.borrow_mut().hits.push(text);
        }
        self.arm_touching = arm_touching;
        let beached = self.swerve.borrow().beached();
        if beached {
            self.metrics.beached_seconds += dt;
        }
        self.was_beached = beached;
        {
            // A wheel lifting (driven onto a coral, the arm's reaction, a bump): the first time it
            // tilts past 3 deg, say where and what it is touching.
            let tilt = self.swerve.borrow().tilt_angle() * 180.0 / PI;
            if tilt > 3.0 && self.metrics.max_tilt_deg <= 3.0 {
                let pose = self.swerve.borrow().pose3();
                let mut nearest = 1e9;
                for c in self.game.coral().pieces() {
                    if c.state != mayhem_game::CylinderState::Held
                        && c.state != mayhem_game::CylinderState::Removed
                    {
                        nearest = cpp::min(
                            nearest,
                            (c.position[0] - pose.x).hypot(c.position[1] - pose.y),
                        );
                    }
                }
                let text = format!(
                    "robot tilted {:.1} deg at t={:.2} s at ({:.2}, {:.2}); nearest loose coral {:.2} m from its centre",
                    tilt, self.time, pose.x, pose.y, nearest
                );
                self.score.borrow_mut().hits.push(text);
            }
            self.metrics.max_tilt_deg = cpp::max(self.metrics.max_tilt_deg, tilt);
            let a = self.arm_true();
            self.metrics.max_reach_m =
                cpp::max(self.metrics.max_reach_m, arm::reach_beyond_frame(&a));
        }
        let tipped_over = self.swerve.borrow().tipped_over();
        if !self.metrics.tipped_over && tipped_over {
            let text = format!("tipped over at t={:.2} s", self.time);
            self.score.borrow_mut().hits.push(text);
        }
        self.metrics.tipped_over |= tipped_over;
        let margin = self.swerve.borrow().support_margin();
        if margin < 0.0 {
            self.metrics.unsupported_seconds += dt;
        }
        if margin < self.metrics.min_support_margin {
            self.metrics.min_support_margin = margin;
            self.metrics.min_support_margin_at = self.time;
        }
        self.metrics.min_battery_volts =
            cpp::min(self.metrics.min_battery_volts, self.battery.bus_voltage());
    }

    fn publish(&mut self) {
        let a = self.arm_true();
        let pose = self.true_pose3d();
        self.logs.pose.set(pose);
        self.logs.components.set(vec![
            component_pose(&a, Component::FixedStage),
            component_pose(&a, Component::Stage1),
            component_pose(&a, Component::Carriage),
            component_pose(&a, Component::EndEffector),
        ]);
        // Coral: every piece (loose, held, on a branch), as the rigid bodies the sim moves.
        let coral = to_poses(&self.game.coral().poses(true));
        self.logs.coral.set(coral.clone());
        let mut coral_points = Vec::new();
        for p in &coral {
            coral_points.push(p.translation);
        }
        self.logs.fuel.set(coral_points);
        // Algae: on the reefs and staged, loose (carpet and air), and in the end effector.
        let mut algae = Vec::new();
        for f in self.game.reef_and_staged_algae() {
            if f.present {
                algae.push(Translation3d::new(f.x, f.y, f.z));
            }
        }
        for p in self.game.algae().ground_positions() {
            algae.push(Translation3d::new(p[0], p[1], p[2]));
        }
        let mut flying = Vec::new();
        for p in self.game.algae().flying_positions() {
            flying.push(Translation3d::new(p[0], p[1], p[2]));
            algae.push(*flying.last().unwrap());
        }
        if self.algae.state != Held::None {
            let seat = self.ee_to_world(&a, &self.algae_ee);
            algae.push(Translation3d::new(seat[0], seat[1], seat[2]));
        }
        self.logs.algae.set(algae);
        self.logs.flying.set(flying);
        self.logs.battery.set(self.battery.bus_voltage());
        self.logs.current.set(self.battery.total_current());
        self.logs.height.set(arm::arm_top_height(&a));
        self.logs.arm_torque.set(self.last_arm_reaction_torque);
        self.logs
            .arm_force
            .set(self.arm_reaction[0].hypot(self.arm_reaction[1]));
        let swerve = self.swerve.borrow();
        self.logs.tilt.set(swerve.tilt_angle() * 180.0 / PI);
        self.logs.margin.set(swerve.support_margin());
        self.logs.beached.set(swerve.beached());
        let mut loads = Vec::new();
        for i in 0..swerve.module_count() {
            loads.push(swerve.module_normal_force(i));
        }
        self.logs.wheel_load.set(loads);
        let mut contacts = String::new();
        for e in swerve.contacts() {
            if e.impulse >= HIT_IMPULSE {
                contacts += &e.name;
                contacts += " ";
            }
        }
        drop(swerve);
        for (group, when) in &self.arm_blocked_at {
            if self.time - when < 0.1 {
                contacts += "arm:";
                contacts += group;
                contacts += " ";
            }
        }
        self.logs.contact.set(contacts);
        self.logs.holds_coral.set(self.holds_coral());
        self.logs.holds_algae.set(self.holds_algae());
        let score = self.score.borrow();
        self.logs.points.set(score.points as f64);
        self.logs.auto_points.set(score.auto_points as f64);
        self.logs.coral_scored.set(vec![
            score.coral_scored[0] as f64,
            score.coral_scored[1] as f64,
            score.coral_scored[2] as f64,
            score.coral_scored[3] as f64,
        ]);
        self.logs.algae_net.set(score.algae_net as f64);
        self.logs.algae_processor.set(score.algae_processor as f64);
    }
}

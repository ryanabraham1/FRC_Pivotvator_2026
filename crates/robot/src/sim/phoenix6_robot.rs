//! `mayhem/sim/phoenix6_robot.hpp`: the mayhem::sim Phoenix 6 robot harness: the parts of a
//! simulated robot every Phoenix robot writes the same way, so a robot project keeps only its own
//! mechanisms and its game.
//!
//! [`MotorBank`]: the robot's real TalonFX objects, each on a TalonFx emulator configured from the
//! same TalonFXConfiguration, grouped by the mechanism (plant) they drive.
//!
//! ```text
//! let mut motors = MotorBank::<Mechanism>::default();
//! motors.attach(Mechanism::Pivot, &talon, &config, DcMotor::kraken_x60(), DcMotor::kraken_x60_foc());
//! // each robot loop:  motors.read_controls();
//! // each 1 ms step:   if disabled { motors.neutral() }  motors.step(Mechanism::Pivot, &mut plant, dt, bus);
//! ```
//!
//! `read_controls` resolves Follower / StrictFollower leaders, and runs DynamicMotionMagicVoltage
//! (which `from_applied` does not take) as Motion Magic with the request's cruise and
//! acceleration.
//!
//! [`DrivetrainSim`]: Phoenix's SwerveDrivetrain runs its requests and odometry on a 250 Hz thread
//! that reads status signals on the wall clock, which cannot follow stepped time. In simulation
//! the drivetrain hands its requests here instead; call `control_tick` every 4 ms of simulated
//! time. It updates a WPILib pose estimator from the simulated modules and gyro (Phoenix's default
//! standard deviations), then applies the current request with SwerveRequestEmulator.
//!
//! Rust: the C++ finds an attached motor by the TalonFX object's address; here by its phoenix6
//! device key (bus, kind, CAN ID), which every handle to the same device shares. Emulators live in
//! `Rc<RefCell<..>>` because a follower's emulator holds its leader's.

use std::cell::{Ref, RefCell};
use std::rc::Rc;

use mayhem_sim::swerve_requests::{self as sw, ControlParameters, SwerveRequestEmulator};
use mayhem_sim::talonfx::{self as mt, TalonFx};
use mayhem_sim::{cpp, Arm, DcMotor, Elevator, Flywheel, Roller, SwerveSim};
use phoenix6::configs::TalonFXConfiguration;
use phoenix6::controls::ControlRequest as PhoenixRequest;
use phoenix6::hardware::DeviceKey;
use phoenix6::swerve::{SwerveDriveState, SwerveModuleConstants, SwerveRequest};
use phoenix6::TalonFX;
use wpimath::{
    Pose2d, Rotation2d, SwerveDriveKinematics, SwerveDrivePoseEstimator, SwerveModulePosition,
    SwerveModuleState, Translation2d,
};

use super::phoenix_bridge::{from_applied, from_phoenix_talon, from_request};
use super::wpilib_sim::to_pose2d;

// ----------------------------------------------------------------------------------- MotorBank

/// What `MotorBank::step` needs from a plant (`Arm`, `Elevator`, `Flywheel`, `Roller`: the C++
/// template's duck typing).
pub trait Plant {
    fn rotor_position(&mut self) -> f64;
    fn rotor_velocity(&self) -> f64;
    fn step(&mut self, dt: f64, rotor_torque: f64, rotor_damping: f64);
}

macro_rules! plant {
    ($($t:ty),*) => {$(
        impl Plant for $t {
            fn rotor_position(&mut self) -> f64 {
                <$t>::rotor_position(self)
            }
            fn rotor_velocity(&self) -> f64 {
                <$t>::rotor_velocity(self)
            }
            fn step(&mut self, dt: f64, rotor_torque: f64, rotor_damping: f64) {
                <$t>::step(self, dt, rotor_torque, rotor_damping)
            }
        }
    )*};
}
plant!(Arm, Elevator, Flywheel, Roller);

/// One simulated motor (`MotorBank::Entry`).
pub struct Entry<M> {
    pub device: TalonFX,
    pub key: DeviceKey,
    pub id: i32,
    pub mechanism: M,
    pub emulator: Rc<RefCell<TalonFx>>,
    pub follower: bool,
}

/// The robot's real TalonFX objects, each on a TalonFx emulator (`MotorBank<Mechanism>`).
pub struct MotorBank<M> {
    entries: Vec<Entry<M>>,
}

impl<M> Default for MotorBank<M> {
    fn default() -> Self {
        Self {
            entries: Vec::new(),
        }
    }
}

impl<M: Copy + PartialEq> MotorBank<M> {
    /// Simulates `device` (configured like the real one) as part of `mechanism`.
    pub fn attach(
        &mut self,
        mechanism: M,
        device: &TalonFX,
        config: &TalonFXConfiguration,
        trapezoidal: DcMotor,
        foc: DcMotor,
    ) -> Rc<RefCell<TalonFx>> {
        let emulator = Rc::new(RefCell::new(TalonFx::with_curves(
            trapezoidal,
            foc,
            from_phoenix_talon(config),
        )));
        self.entries.push(Entry {
            device: device.clone(),
            key: device.get_device_key(),
            id: device.get_device_id(),
            mechanism,
            emulator: emulator.clone(),
            follower: false,
        });
        emulator
    }

    /// `Find(device)`.
    pub fn find(&self, device: &TalonFX) -> Option<&Entry<M>> {
        let key = device.get_device_key();
        self.entries.iter().find(|m| m.key == key)
    }

    /// The emulator standing in for `device`; panics if it was never attached.
    pub fn motor(&self, device: &TalonFX) -> Ref<'_, TalonFx> {
        match self.find(device) {
            Some(m) => m.emulator.borrow(),
            None => panic!("MotorBank: motor was never attached"),
        }
    }

    /// `TalonFX::SetPosition` (a config call, not a control request).
    pub fn set_mechanism_position(&mut self, device: &TalonFX, rotations: f64) {
        if let Some(m) = self.find(device) {
            m.emulator.borrow_mut().set_mechanism_position(rotations);
        }
    }

    /// Reads every motor's applied control into its emulator (once per robot loop).
    pub fn read_controls(&mut self) {
        for i in 0..self.entries.len() {
            let Some(applied) = self.entries[i].device.get_applied_control() else {
                continue;
            };
            let mut request = from_applied(&applied);
            // Dynamic Motion Magic (the profile in the request): its cruise and acceleration into
            // the emulated Talon's profile, then plain Motion Magic to the position.
            if let PhoenixRequest::DynamicMotionMagicVoltage(dyn_) = &applied {
                let mut emulator = self.entries[i].emulator.borrow_mut();
                let mut cfg = *emulator.config();
                cfg.mm_cruise_velocity = dyn_.velocity;
                cfg.mm_acceleration = dyn_.acceleration;
                emulator.configure(&cfg);
                request = Some(mt::ControlRequest::MotionMagicVoltage(
                    mt::MotionMagicVoltage {
                        position: dyn_.position,
                        feed_forward: dyn_.feed_forward,
                        slot: dyn_.slot,
                        enable_foc: dyn_.enable_foc,
                        ..Default::default()
                    },
                ));
            }
            let Some(request) = request else {
                continue;
            };
            let leader_id = match &request {
                mt::ControlRequest::Follower(f) => f.leader_id,
                mt::ControlRequest::StrictFollower(s) => s.leader_id,
                _ => -1,
            };
            self.entries[i].follower = leader_id >= 0;
            if self.entries[i].follower {
                for j in 0..self.entries.len() {
                    if self.entries[j].id == leader_id && j != i {
                        let leader = self.entries[j].emulator.clone();
                        self.entries[i]
                            .emulator
                            .borrow_mut()
                            .set_leader(Some(leader));
                    }
                }
            }
            self.entries[i].emulator.borrow_mut().set_control(request);
        }
    }

    /// Every motor to neutral (a disabled or browned-out robot), whatever it was last told.
    pub fn neutral(&mut self) {
        for m in &self.entries {
            m.emulator.borrow_mut().set_control(mt::NeutralOut);
        }
    }

    /// One physics step of `plant` (Arm, Elevator, Flywheel, Roller...) driven by every motor of
    /// `mechanism`: leaders first, so a follower copies its leader's output from this step.
    pub fn step(&mut self, mechanism: M, plant: &mut impl Plant, dt: f64, bus: f64) {
        let mut torque = 0.0;
        let mut damping = 0.0;
        let position = plant.rotor_position();
        let velocity = plant.rotor_velocity();
        for followers in [false, true] {
            for m in &self.entries {
                if m.mechanism == mechanism && m.follower == followers {
                    let mut emulator = m.emulator.borrow_mut();
                    torque += emulator.step(dt, bus, position, velocity);
                    damping += emulator.rotor_damping();
                }
            }
        }
        plant.step(dt, torque, damping);
    }

    /// `current` plus every motor's supply current, added in attach order (signed: regen).
    pub fn add_supply_current(&self, mut current: f64) -> f64 {
        for m in &self.entries {
            current += m.emulator.borrow().supply_current();
        }
        current
    }

    /// The motor voltage of the mechanism's leader (its first non-follower), or 0.
    pub fn leader_voltage(&self, mechanism: M) -> f64 {
        for m in &self.entries {
            if m.mechanism == mechanism && !m.follower {
                return m.emulator.borrow().motor_voltage();
            }
        }
        0.0
    }

    /// Characterization: a mechanism's Motion Magic cruise / acceleration on its emulated Talons.
    pub fn set_motion_magic(&mut self, mechanism: M, cruise: f64, acceleration: f64) {
        for m in &self.entries {
            if m.mechanism == mechanism {
                let mut emulator = m.emulator.borrow_mut();
                let mut cfg = *emulator.config();
                cfg.mm_cruise_velocity = cruise;
                cfg.mm_acceleration = acceleration;
                emulator.configure(&cfg);
            }
        }
    }

    /// Largest stator current of a mechanism's motors as a fraction of their limit (0..1).
    pub fn stator_fraction(&self, mechanism: M) -> f64 {
        let mut worst = 0.0;
        for m in &self.entries {
            if m.mechanism == mechanism {
                let emulator = m.emulator.borrow();
                let cfg = emulator.config();
                let limit = if cfg.stator_limit_enable {
                    cfg.stator_limit
                } else {
                    1e9
                };
                worst = cpp::max(worst, emulator.stator_current().abs() / limit);
            }
        }
        worst
    }

    /// `Entries()`.
    pub fn entries(&self) -> &[Entry<M>] {
        &self.entries
    }
}

/// Sets every swerve module's motors to neutral (disabled or browned out).
pub fn neutral_swerve(swerve: &mut SwerveSim) {
    for i in 0..swerve.module_count() {
        swerve.drive_motor_mut(i).set_control(mt::NeutralOut);
        swerve.steer_motor_mut(i).set_control(mt::NeutralOut);
    }
}

/// roboRIO brownout: motor outputs are disabled below the threshold until the bus recovers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Brownout {
    volts: f64,
    hysteresis: f64,
    active: bool,
    ever: bool,
}

impl Default for Brownout {
    /// C++ defaults: 4.75 V, 0.5 V hysteresis.
    fn default() -> Self {
        Self::new(4.75, 0.5)
    }
}

impl Brownout {
    pub fn new(volts: f64, hysteresis: f64) -> Self {
        Self {
            volts,
            hysteresis,
            active: false,
            ever: false,
        }
    }
    /// Updates from the bus voltage; true while browned out.
    pub fn update(&mut self, bus: f64) -> bool {
        if bus < self.volts {
            self.active = true;
            self.ever = true;
        } else if bus > self.volts + self.hysteresis {
            self.active = false;
        }
        self.active
    }
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn ever(&self) -> bool {
        self.ever
    }
}

/// The drivetrain constants Phoenix's generated TunerConstants describe: module positions,
/// gearing, wheel radius and speed at 12 V, from the four SwerveModuleConstants.
pub fn drivetrain_constants_from(
    modules: [&SwerveModuleConstants; 4],
    speed_at_12_volts: f64,
    enable_foc: bool,
    drive_motor: DcMotor,
) -> sw::DrivetrainConstants {
    let mut c = sw::DrivetrainConstants::default();
    for m in modules {
        c.module_positions.push([m.location_x, m.location_y]);
    }
    let m = modules[0];
    c.speed_at_12_volts = speed_at_12_volts;
    c.drive_gearing = m.drive_motor_gear_ratio;
    c.steer_gearing = m.steer_motor_gear_ratio;
    c.coupling_ratio = m.coupling_gear_ratio;
    c.wheel_radius = m.wheel_radius;
    c.enable_foc = enable_foc;
    c.drive_motor = drive_motor;
    c
}

// ------------------------------------------------------------------------------- DrivetrainSim

/// `ODOMETRY_PERIOD` (s): Phoenix's 250 Hz odometry thread.
const ODOMETRY_PERIOD: f64 = 1.0 / 250.0;

/// The simulated chassis, looked up on every use (the world may be rebuilt).
pub type SwerveLookup = Box<dyn Fn() -> Rc<RefCell<SwerveSim>>>;

type ResetCallback = Box<dyn Fn(&Pose2d)>;

/// Phoenix's drivetrain on simulated time (`mayhem::sim::phoenix6::DrivetrainSim`).
///
/// Rust: the control tick runs inside the world's step, where the world cannot be looked up
/// again, so the world passes its chassis to [`DrivetrainSim::control_tick_with`];
/// [`DrivetrainSim::control_tick`] looks it up like the C++.
pub struct DrivetrainSim {
    swerve: SwerveLookup,
    operator_forward: Box<dyn Fn() -> Rotation2d>,
    on_reset: Option<ResetCallback>,
    kinematics: SwerveDriveKinematics,
    estimator: SwerveDrivePoseEstimator,
    emulator: SwerveRequestEmulator,
    request: sw::SwerveRequest,
    state: SwerveDriveState,
}

impl DrivetrainSim {
    /// `swerve`: the simulated chassis (looked up on every use: the world may be rebuilt).
    /// `operator_forward`: Phoenix's operator forward direction (field-centric requests).
    /// `on_reset`: called by `reset_pose` with the reset pose (a sim that places the robot there).
    pub fn new(
        swerve: SwerveLookup,
        constants: &sw::DrivetrainConstants,
        operator_forward: Box<dyn Fn() -> Rotation2d>,
        on_reset: Option<ResetCallback>,
    ) -> Self {
        let kinematics = SwerveDriveKinematics::new(&[
            Self::location(constants, 0),
            Self::location(constants, 1),
            Self::location(constants, 2),
            Self::location(constants, 3),
        ]);
        let chassis = swerve();
        let (gyro, positions, pose) = {
            let s = chassis.borrow();
            (Self::gyro(&s), Self::positions(&s), to_pose2d(&s.pose()))
        };
        let estimator = SwerveDrivePoseEstimator::new(
            kinematics.clone(),
            gyro,
            &positions,
            pose,
            [0.1, 0.1, 0.1],
            [0.9, 0.9, 0.9],
        );
        let mut sim = Self {
            swerve,
            operator_forward,
            on_reset,
            kinematics,
            estimator,
            emulator: SwerveRequestEmulator::new(constants.clone()),
            request: sw::SwerveRequest::Idle(sw::Idle),
            state: SwerveDriveState::default(),
        };
        sim.state
            .module_states
            .resize(4, SwerveModuleState::default());
        sim.state
            .module_targets
            .resize(4, SwerveModuleState::default());
        sim.state
            .module_positions
            .resize(4, SwerveModulePosition::default());
        sim.update_state(&chassis.borrow(), 0.0);
        sim
    }

    /// The request Phoenix would re-apply every 4 ms (converted now; requests are plain data).
    pub fn set_control(&mut self, request: &SwerveRequest) {
        if let Some(converted) = from_request(request) {
            self.request = converted;
        }
    }

    /// Every 4 ms of simulated time: odometry from the modules and gyro, then the request.
    pub fn control_tick(&mut self, fpga_seconds: f64) {
        let chassis = (self.swerve)();
        self.control_tick_with(fpga_seconds, &chassis);
    }

    /// [`Self::control_tick`] on `chassis` (the world's, passed in from its step).
    pub fn control_tick_with(&mut self, fpga_seconds: f64, chassis: &Rc<RefCell<SwerveSim>>) {
        {
            let s = chassis.borrow();
            self.estimator
                .update_with_time(fpga_seconds, Self::gyro(&s), &Self::positions(&s));
            self.update_state(&s, fpga_seconds);
        }
        let params = ControlParameters {
            pose_x: self.state.pose.x(),
            pose_y: self.state.pose.y(),
            heading: self.state.pose.rotation().radians(),
            operator_forward_direction: (self.operator_forward)().radians(),
            timestamp: fpga_seconds,
            update_period: ODOMETRY_PERIOD,
            current_speeds: sw::ChassisSpeeds {
                vx: self.state.speeds.vx,
                vy: self.state.speeds.vy,
                omega: self.state.speeds.omega,
            },
        };
        self.emulator
            .apply(&self.request, &mut chassis.borrow_mut(), params);
    }

    /// `State()`.
    pub fn state(&self) -> &SwerveDriveState {
        &self.state
    }

    /// `ResetPose(pose)`.
    pub fn reset_pose(&mut self, pose: &Pose2d) {
        if let Some(on_reset) = &self.on_reset {
            on_reset(pose);
        }
        let chassis = (self.swerve)();
        let s = chassis.borrow();
        self.estimator
            .reset_position(Self::gyro(&s), &Self::positions(&s), *pose);
        self.state.pose = *pose;
    }

    /// Phoenix: the robot's heading becomes the operator's forward direction plus `rotation`.
    pub fn seed_field_centric(&mut self, rotation: Rotation2d) {
        let pose = Pose2d::new(
            self.estimator.estimated_position().translation(),
            (self.operator_forward)() + rotation,
        );
        let chassis = (self.swerve)();
        let s = chassis.borrow();
        self.estimator
            .reset_position(Self::gyro(&s), &Self::positions(&s), pose);
        self.state.pose = pose;
    }

    /// `AddVisionMeasurement(pose, fpgaSeconds, stdDevs)`.
    pub fn add_vision_measurement(
        &mut self,
        pose: Pose2d,
        fpga_seconds: f64,
        std_devs: Option<[f64; 3]>,
    ) {
        match std_devs {
            Some(d) => self.estimator.add_vision_measurement_with_std_devs(
                pose,
                fpga_seconds,
                [d[0], d[1], d[2]],
            ),
            None => self.estimator.add_vision_measurement(pose, fpga_seconds),
        }
        self.state.pose = self.estimator.estimated_position();
    }

    fn location(c: &sw::DrivetrainConstants, i: usize) -> Translation2d {
        Translation2d::new(c.module_positions[i][0], c.module_positions[i][1])
    }

    fn gyro(swerve: &SwerveSim) -> Rotation2d {
        Rotation2d::from_radians(swerve.gyro_yaw())
    }

    fn positions(swerve: &SwerveSim) -> [SwerveModulePosition; 4] {
        let mut out = [SwerveModulePosition::default(); 4];
        for (i, o) in out.iter_mut().enumerate() {
            *o = SwerveModulePosition {
                distance: swerve.module_drive_position(i),
                angle: Rotation2d::from_radians(swerve.module_steer_angle(i)),
            };
        }
        out
    }

    fn update_state(&mut self, swerve: &SwerveSim, fpga_seconds: f64) {
        let mut states = [SwerveModuleState::default(); 4];
        for (i, st) in states.iter_mut().enumerate() {
            *st = SwerveModuleState {
                speed: swerve.module_drive_velocity(i),
                angle: Rotation2d::from_radians(swerve.module_steer_angle(i)),
            };
            self.state.module_states[i] = *st;
        }
        let positions = Self::positions(swerve);
        for (i, p) in positions.iter().enumerate() {
            self.state.module_positions[i] = *p;
        }
        let targets = self.emulator.target_states();
        for (i, target) in targets.iter().take(4).enumerate() {
            self.state.module_targets[i] = SwerveModuleState {
                speed: target.speed,
                angle: Rotation2d::from_radians(target.angle),
            };
        }
        self.state.pose = self.estimator.estimated_position();
        self.state.speeds = self.kinematics.to_chassis_speeds(&states);
        self.state.raw_heading = Self::gyro(swerve);
        self.state.timestamp = fpga_seconds;
        self.state.odometry_period = ODOMETRY_PERIOD;
        self.state.successful_daqs += 1;
    }
}

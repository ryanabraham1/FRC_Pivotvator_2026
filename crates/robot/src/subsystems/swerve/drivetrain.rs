//! `subsystems/swerve/Drivetrain.h` + `Drivetrain.cpp` (class `subsystems::Drivetrain`): the
//! Phoenix 6 swerve drivetrain. Each loop RobotContainer picks one control (driver, auto-align or
//! the auto) and calls exactly one drive method. Every command goes through the anti-tip and reef
//! keep-out limits.
//!
//! `SwerveDrivetrain::GetState()` copies the whole state under a lock, and the robot code reads
//! the pose many times per loop, so [`Drivetrain::state`] keeps one copy per loop (refreshed after
//! [`Drivetrain::invalidate_state_cache`], called at the start of each loop, and after anything
//! that moves the pose estimate).
//!
//! The C++ class derives from `TunerSwerveDrivetrain`; here it owns a
//! `phoenix6::swerve::SwerveDrivetrain` (CTRE's drivetrain through the shim on the roboRIO) and
//! forwards the base class's methods it uses. In simulation the requests, state and pose resets go
//! to the simulated drivetrain instead ([`SimDrivetrain`], `crate::sim::drivetrain_sim`), as the
//! C++ does with `m_sim`.
//!
//! Units: m, m/s, rad, rad/s, s (plain `f64`, as the C++ `.value()` calls).

use std::cell::{Cell, Ref, RefCell};
use std::rc::{Rc, Weak};

use frc::logging::{LoggedTracer, Output};
use frc::{driver_station, smart_dashboard, Sendable, SendableBuilder};
use phoenix6::swerve::requests::{ApplyFieldSpeeds, ForwardPerspectiveValue, Idle};
use phoenix6::swerve::{
    DriveRequestType, SwerveDriveState, SwerveDrivetrain, SwerveDrivetrainConstants,
    SwerveModuleConstants, SwerveRequest,
};
use wpimath::{
    angle_modulus, ChassisSpeeds, Pose2d, Rotation2d, SwerveModulePosition, SwerveModuleState,
    Translation2d,
};

use super::drive_api::DriveApi;
pub use super::drive_api::{KeepOut, TipState};
use super::swerve_constants;
use crate::alliance;
use crate::cpp;
use crate::subsystems::anti_tip::{self, MassState};
use crate::utils::phoenix_util;

const MODULE_NAMES: [&str; 4] = ["Front Left", "Front Right", "Back Left", "Back Right"];

/// Stopping on a path's end point: the share of the anti-tip limit used to brake and its cap
/// (m/s^2).
const STOP_BRAKE_SHARE: f64 = 0.75;
const STOP_BRAKE_MAX: f64 = 3.0;

/// A keep-out plans its stops with at most this braking (m/s^2), and at most 0.7 of what the
/// anti-tip model allows in that direction (a little under the align's BRAKE_ACCEL, so the
/// keep-out, not the align, sets the last bit of a reef or station approach).
const KEEP_OUT_MAX_BRAKE: f64 = 4.5;

/// What the drivetrain needs from the simulated drivetrain (`sim::DrivetrainSim`: Mayhem's
/// Phoenix drivetrain on the physics engine, applying the request every 4 ms of simulated time,
/// since Phoenix's odometry thread cannot follow stepped time).
pub trait SimDrivetrain {
    /// `SetControl(request)`.
    fn set_control(&mut self, request: &SwerveRequest);
    /// `State()`: the simulated drivetrain's state (pose estimate, speeds, modules). The physics
    /// world updates it while it steps, so it is borrowed: never hold the `Ref` across a call
    /// that steps the physics world.
    fn state(&self) -> Ref<'_, SwerveDriveState>;
    /// `ResetPose(pose)`: also places the simulated robot there.
    fn reset_pose(&mut self, pose: &Pose2d);
    /// `SeedFieldCentric(rotation)`.
    fn seed_field_centric(&mut self, rotation: Rotation2d);
    /// `AddVisionMeasurement(pose, timestamp (FPGA s), std devs)`.
    fn add_vision_measurement(
        &mut self,
        pose: Pose2d,
        fpga_seconds: f64,
        std_devs: Option<[f64; 3]>,
    );
}

/// Simulation only: the drivetrain on the physics engine (see `sim/DrivetrainSim.h`).
#[cfg(not(feature = "roborio"))]
impl SimDrivetrain for crate::sim::drivetrain_sim::DrivetrainSim {
    fn set_control(&mut self, request: &SwerveRequest) {
        crate::sim::drivetrain_sim::DrivetrainSim::set_control(self, request)
    }
    fn state(&self) -> Ref<'_, SwerveDriveState> {
        crate::sim::drivetrain_sim::DrivetrainSim::state(self)
    }
    fn reset_pose(&mut self, pose: &Pose2d) {
        crate::sim::drivetrain_sim::DrivetrainSim::reset_pose(self, pose)
    }
    fn seed_field_centric(&mut self, rotation: Rotation2d) {
        crate::sim::drivetrain_sim::DrivetrainSim::seed_field_centric(self, rotation)
    }
    fn add_vision_measurement(
        &mut self,
        pose: Pose2d,
        fpga_seconds: f64,
        std_devs: Option<[f64; 3]>,
    ) {
        crate::sim::drivetrain_sim::DrivetrainSim::add_vision_measurement(
            self,
            pose,
            fpga_seconds,
            std_devs,
        )
    }
}

/// What the drivetrain and the dashboard widget share: Phoenix's drivetrain, the simulated one,
/// and the per-loop state cache.
struct Shared {
    swerve: SwerveDrivetrain,
    sim: RefCell<Option<Box<dyn SimDrivetrain>>>,
    state: RefCell<SwerveDriveState>,
    state_valid: Cell<bool>,
}

impl Shared {
    fn state(&self) -> Ref<'_, SwerveDriveState> {
        if !self.state_valid.get() {
            let fresh = match self.sim.borrow().as_ref() {
                Some(sim) => sim.state().clone(),
                None => self.swerve.get_state(),
            };
            *self.state.borrow_mut() = fresh;
            self.state_valid.set(true);
        }
        self.state.borrow()
    }

    fn field_relative_speeds(&self) -> ChassisSpeeds {
        let st = self.state();
        ChassisSpeeds::from_robot_relative(st.speeds, st.pose.rotation())
    }
}

/// Elastic's "SwerveDrive" widget: each module's angle and speed, and the robot's heading.
/// SmartDashboard keeps the widget for the life of the program, so there is one (per thread
/// here), reading the drivetrain that exists now (tests make one robot after another).
#[derive(Clone)]
struct SwerveWidget {
    drive: Rc<RefCell<Weak<Shared>>>,
}

thread_local! {
    static SWERVE_WIDGET: RefCell<Option<SwerveWidget>> = const { RefCell::new(None) };
}

impl SwerveWidget {
    fn get() -> SwerveWidget {
        if let Some(w) = SWERVE_WIDGET.with(|w| w.borrow().clone()) {
            return w;
        }
        let w = SwerveWidget {
            drive: Rc::new(RefCell::new(Weak::new())),
        };
        SWERVE_WIDGET.with(|s| *s.borrow_mut() = Some(w.clone()));
        smart_dashboard::put_data("Swerve", &w);
        w
    }

    fn module(drive: &RefCell<Weak<Shared>>, i: usize) -> SwerveModuleState {
        let Some(d) = drive.borrow().upgrade() else {
            return SwerveModuleState::default();
        };
        let st = d.state();
        if i >= st.module_states.len() {
            return SwerveModuleState::default();
        }
        st.module_states[i]
    }
}

impl Sendable for SwerveWidget {
    fn init_sendable(&self, builder: &mut SendableBuilder) {
        builder.set_smart_dashboard_type("SwerveDrive");
        for (i, name) in MODULE_NAMES.iter().enumerate() {
            let d = self.drive.clone();
            builder.add_double_property(
                &format!("{name} Angle"),
                Some(Box::new(move || {
                    SwerveWidget::module(&d, i).angle.radians()
                })),
                None,
            );
            let d = self.drive.clone();
            builder.add_double_property(
                &format!("{name} Velocity"),
                Some(Box::new(move || SwerveWidget::module(&d, i).speed)),
                None,
            );
        }
        let d = self.drive.clone();
        builder.add_double_property(
            "Robot Angle",
            Some(Box::new(move || match d.borrow().upgrade() {
                Some(drive) => drive.state().pose.rotation().radians(),
                None => 0.0,
            })),
            None,
        );
    }

    fn sendable_id(&self) -> Option<usize> {
        Some(Rc::as_ptr(&self.drive) as usize)
    }
}

/// The Phoenix 6 swerve drivetrain (see the module docs).
pub struct Drivetrain {
    shared: Rc<Shared>,
    shut_down: bool,
    /// The operator perspective has been set from the alliance at least once.
    perspective_set: bool,
    /// A drive method that aims ran since the last periodic() (logged as AutoAlign/Running).
    aligning: bool,

    tip: TipState,
    reef_keep_out: KeepOut,
    station_keep_out: KeepOut,
    /// The anti-tip slew's last command (field frame, m/s).
    tip_command: [f64; 2],
    tip_command_valid: bool,

    mayhem_request: ApplyFieldSpeeds,
    align_request: ApplyFieldSpeeds,
    idle_request: Idle,

    pose_log: Output<Pose2d>,
    speeds_log: Output<ChassisSpeeds>,
    module_states_log: Output<Vec<SwerveModuleState>>,
    module_targets_log: Output<Vec<SwerveModuleState>>,
    module_positions_log: Output<Vec<SwerveModulePosition>>,
    odometry_hz_log: Output<f64>,
    align_target_log: Output<Pose2d>,
    align_running_log: Output<bool>,
    align_error_log: Output<f64>,
    tip_accel_log: Output<f64>,
    reef_keep_out_in_log: Output<f64>,
    reef_keep_out_out_log: Output<f64>,
    station_keep_out_in_log: Output<f64>,
    station_keep_out_out_log: Output<f64>,
}

impl Drivetrain {
    /// The drivetrain on these constants (`TunerConstants::CreateDrivetrain()` passes the Tuner X
    /// ones). In simulation (no `roborio` feature) it runs on `sim::DrivetrainSim`.
    pub fn new(
        drivetrain_constants: &SwerveDrivetrainConstants,
        modules: &[SwerveModuleConstants],
    ) -> Self {
        #[cfg(not(feature = "roborio"))]
        {
            Self::new_with_sim(drivetrain_constants, modules, |operator_forward| {
                Box::new(crate::sim::drivetrain_sim::DrivetrainSim::new(
                    operator_forward,
                ))
            })
        }
        #[cfg(feature = "roborio")]
        {
            Self::build(drivetrain_constants, modules, None)
        }
    }

    /// The simulated drivetrain from `make_sim` (given the operator forward direction, which it
    /// reads for operator-perspective requests). `Drivetrain::new` uses `sim::DrivetrainSim`;
    /// tests can give a fake.
    pub fn new_with_sim(
        drivetrain_constants: &SwerveDrivetrainConstants,
        modules: &[SwerveModuleConstants],
        make_sim: impl FnOnce(Box<dyn Fn() -> Rotation2d>) -> Box<dyn SimDrivetrain>,
    ) -> Self {
        Self::build(drivetrain_constants, modules, Some(Box::new(make_sim)))
    }

    #[allow(clippy::type_complexity)]
    fn build(
        drivetrain_constants: &SwerveDrivetrainConstants,
        modules: &[SwerveModuleConstants],
        make_sim: Option<
            Box<dyn FnOnce(Box<dyn Fn() -> Rotation2d>) -> Box<dyn SimDrivetrain> + '_>,
        >,
    ) -> Self {
        // Phoenix converts vision timestamps from the FPGA timebase with this clock (the C++
        // Phoenix reads the FPGA clock itself).
        phoenix6::utils::set_fpga_time_source(frc::timer::get_fpga_timestamp);
        let shared = Rc::new(Shared {
            swerve: SwerveDrivetrain::new(drivetrain_constants, modules),
            sim: RefCell::new(None),
            state: RefCell::new(SwerveDriveState::default()),
            state_valid: Cell::new(false),
        });
        let mut dt = Drivetrain {
            shared,
            shut_down: false,
            perspective_set: false,
            aligning: false,
            tip: TipState::new(MassState {
                mass_kg: anti_tip::BASE_MASS_KG,
                com_x: 0.0,
                com_z: 0.14,
                pivot_inertia: 4.0,
            }),
            reef_keep_out: KeepOut::default(),
            station_keep_out: KeepOut::default(),
            tip_command: [0.0, 0.0],
            tip_command_valid: false,
            mayhem_request: ApplyFieldSpeeds::new(),
            align_request: ApplyFieldSpeeds::new()
                .with_drive_request_type(DriveRequestType::Velocity),
            idle_request: Idle::new(),
            pose_log: Output::new("DriveState/Pose"),
            speeds_log: Output::new("DriveState/Speeds"),
            module_states_log: Output::new("DriveState/ModuleStates"),
            module_targets_log: Output::new("DriveState/ModuleTargets"),
            module_positions_log: Output::new("DriveState/ModulePositions"),
            odometry_hz_log: Output::new("DriveState/OdometryFrequency"),
            align_target_log: Output::new("AutoAlign/Target"),
            align_running_log: Output::new("AutoAlign/Running"),
            align_error_log: Output::new("AutoAlign/ErrorMeters"),
            tip_accel_log: Output::new("Drivetrain/AntiTipAccelLimit"),
            reef_keep_out_in_log: Output::new("Drivetrain/ReefKeepOut/MaxIn"),
            reef_keep_out_out_log: Output::new("Drivetrain/ReefKeepOut/MaxOut"),
            station_keep_out_in_log: Output::new("Drivetrain/StationKeepOut/MaxIn"),
            station_keep_out_out_log: Output::new("Drivetrain/StationKeepOut/MaxOut"),
        };
        dt.init(make_sim);
        dt
    }

    #[allow(clippy::type_complexity)]
    fn init(
        &mut self,
        make_sim: Option<
            Box<dyn FnOnce(Box<dyn Fn() -> Rotation2d>) -> Box<dyn SimDrivetrain> + '_>,
        >,
    ) {
        self.mayhem_request = self
            .mayhem_request
            .clone()
            .with_drive_request_type(DriveRequestType::Velocity)
            .with_forward_perspective(ForwardPerspectiveValue::BlueAlliance)
            .with_desaturate_wheel_speeds(true);
        self.mayhem_request.wheel_force_feedforwards_x = vec![0.0; 4];
        self.mayhem_request.wheel_force_feedforwards_y = vec![0.0; 4];
        let swerve = &self.shared.swerve;
        let mut i = 0;
        while i < swerve.get_modules().len() && i < MODULE_NAMES.len() {
            let module = format!("Swerve {}", MODULE_NAMES[i]);
            phoenix_util::watch_device(
                swerve.get_module(i).get_drive_motor(),
                &format!("{module} drive motor"),
            );
            phoenix_util::watch_device(
                swerve.get_module(i).get_steer_motor(),
                &format!("{module} steer motor"),
            );
            phoenix_util::watch_device(
                swerve.get_module(i).get_encoder(),
                &format!("{module} CANcoder"),
            );
            i += 1;
        }
        phoenix_util::watch_device(swerve.get_pigeon2(), "Pigeon 2");
        *SwerveWidget::get().drive.borrow_mut() = Rc::downgrade(&self.shared);
        if let Some(make_sim) = make_sim {
            // The physics engine drives the simulated drivetrain on simulated time; Phoenix's
            // odometry thread and device simulation would run on the wall clock (see
            // sim/DrivetrainSim.h).
            self.shared.swerve.get_odometry_thread().stop();
            let weak = Rc::downgrade(&self.shared);
            let operator_forward: Box<dyn Fn() -> Rotation2d> = Box::new(move || {
                weak.upgrade()
                    .map(|s| s.swerve.get_operator_forward_direction())
                    .unwrap_or_default()
            });
            *self.shared.sim.borrow_mut() = Some(make_sim(operator_forward));
        }
    }

    /// Stops the odometry thread and parks the drivetrain on a request it owns. Phoenix's
    /// SetControl(request&) keeps a reference that the odometry thread re-applies at 250 Hz, so
    /// in C++ this must run before any request object owned elsewhere is destroyed. Called by
    /// ~RobotContainer and when the drivetrain is dropped.
    pub fn shutdown(&mut self) {
        if self.shut_down {
            return;
        }
        self.shut_down = true;
        let widget = SwerveWidget::get();
        let is_this = Weak::ptr_eq(&widget.drive.borrow(), &Rc::downgrade(&self.shared));
        if is_this {
            *widget.drive.borrow_mut() = Weak::new();
        }
        self.shared.swerve.get_odometry_thread().stop();
        self.set_control(self.idle_request);
        let sim = self.shared.sim.borrow_mut().take();
        drop(sim);
    }

    /// Cached drivetrain state, at most one GetState() copy per loop.
    pub fn state(&self) -> Ref<'_, SwerveDriveState> {
        self.shared.state()
    }

    pub fn invalidate_state_cache(&self) {
        self.shared.state_valid.set(false);
    }

    pub fn get_field_relative_speeds(&self) -> ChassisSpeeds {
        self.shared.field_relative_speeds()
    }

    /// Phoenix's drivetrain (the C++ base class `TunerSwerveDrivetrain`).
    pub fn swerve(&self) -> &SwerveDrivetrain {
        &self.shared.swerve
    }

    /// Whether the requests go to the simulated drivetrain.
    pub fn is_simulated(&self) -> bool {
        self.shared.sim.borrow().is_some()
    }

    /// Phoenix's SetControl. In simulation the request goes to `sim::DrivetrainSim`, which
    /// applies it every 4 ms of simulated time (Phoenix's odometry thread cannot follow stepped
    /// time).
    pub fn set_control(&self, request: impl Into<SwerveRequest>) {
        let request = request.into();
        let mut sim = self.shared.sim.borrow_mut();
        match sim.as_mut() {
            Some(sim) => sim.set_control(&request),
            None => {
                drop(sim);
                self.shared.swerve.set_control(request);
            }
        }
    }

    /// `ResetPose(pose)`.
    pub fn reset_pose(&mut self, pose: &Pose2d) {
        {
            let mut sim = self.shared.sim.borrow_mut();
            match sim.as_mut() {
                Some(sim) => sim.reset_pose(pose),
                None => self.shared.swerve.reset_pose(*pose),
            }
        }
        self.invalidate_state_cache();
    }

    /// `SeedFieldCentric(rotation)` (C++ default: `Rotation2d{}`).
    pub fn seed_field_centric(&mut self, rotation: Rotation2d) {
        {
            let mut sim = self.shared.sim.borrow_mut();
            match sim.as_mut() {
                Some(sim) => sim.seed_field_centric(rotation),
                None => self.shared.swerve.seed_field_centric(rotation),
            }
        }
        self.invalidate_state_cache();
    }

    /// Adds a vision measurement. The timestamp is in the FPGA timebase (converted here).
    pub fn add_vision_measurement(
        &mut self,
        vision_robot_pose: Pose2d,
        timestamp: f64,
        vision_measurement_std_devs: [f64; 3],
    ) {
        {
            let mut sim = self.shared.sim.borrow_mut();
            match sim.as_mut() {
                Some(sim) => sim.add_vision_measurement(
                    vision_robot_pose,
                    timestamp,
                    Some(vision_measurement_std_devs),
                ),
                None => self.shared.swerve.add_vision_measurement_with_std_devs(
                    vision_robot_pose,
                    phoenix6::utils::fpga_to_current_time(timestamp),
                    vision_measurement_std_devs,
                ),
            }
        }
        self.invalidate_state_cache();
    }

    /// `SetOperatorPerspectiveForward`.
    pub fn set_operator_perspective_forward(&mut self, field_direction: Rotation2d) {
        self.shared
            .swerve
            .set_operator_perspective_forward(field_direction);
    }

    /// `GetOperatorForwardDirection`.
    pub fn get_operator_forward_direction(&self) -> Rotation2d {
        self.shared.swerve.get_operator_forward_direction()
    }

    pub fn set_tip_state(&mut self, state: TipState) {
        self.tip = state;
    }

    /// Reef keep-out for the arm's move (Superstructure::ReefFreeGap): the robot may drive
    /// straight in while the arm moves, but never to a bumper gap the arm would reach into the
    /// reef from.
    pub fn set_reef_keep_out(&mut self, keep_out: KeepOut) {
        self.reef_keep_out = keep_out;
    }

    /// Coral station keep-out (StationClearance.h): the robot's centre stays out from the
    /// nearest station's face as far as its arm reaches toward it.
    pub fn set_station_keep_out(&mut self, keep_out: KeepOut) {
        self.station_keep_out = keep_out;
    }

    /// The anti-tip state last set.
    pub fn tip_state(&self) -> &TipState {
        &self.tip
    }

    #[allow(clippy::too_many_arguments)]
    fn limit_for_keep_out(
        shared: &Shared,
        tip: &TipState,
        k: &KeepOut,
        field: &ChassisSpeeds,
        in_log: &mut Output<f64>,
        out_log: &mut Output<f64>,
    ) -> ChassisSpeeds {
        if !k.active {
            in_log.set(-1.0);
            out_log.set(-1.0);
            return *field;
        }
        // Braking toward an end of the free stretch: within what the anti-tip slew after this
        // allows in that direction (so it can follow), with some to spare.
        let yaw = shared.state().pose.rotation().radians();
        let brake_toward = |sign: f64| {
            // braking along sign * outward normal
            let ux = sign * (k.nx * yaw.cos() + k.ny * yaw.sin());
            let uy = sign * (-k.nx * yaw.sin() + k.ny * yaw.cos());
            let now =
                anti_tip::max_drive_accel(&tip.mass, ux, uy, tip.pivot_swinging, tip.pivot_accel);
            let at_goal = if k.plan_for_goal {
                anti_tip::max_drive_accel(&tip.goal_mass, ux, uy, false, 0.0)
            } else {
                now
            };
            cpp::min(KEEP_OUT_MAX_BRAKE, 0.7 * cpp::min(now, at_goal))
        };
        let brake_in = brake_toward(1.0);
        let brake_out = brake_toward(-1.0);
        let vx = field.vx;
        let vy = field.vy;
        // Away from the face.
        let out = vx * k.nx + vy * k.ny;
        // From where the robot will be once the wheels follow the command (their velocity loops
        // lag ~60 ms), with 5 mm in hand.
        const LAG_S: f64 = 0.06;
        const SPARE_M: f64 = 0.005;
        let measured = shared.field_relative_speeds();
        let v_out = measured.vx * k.nx + measured.vy * k.ny;
        let room_in = k.gap - k.lo - SPARE_M - cpp::max(0.0, -v_out) * LAG_S;
        let room_out = k.hi - k.gap - SPARE_M - cpp::max(0.0, v_out) * LAG_S;
        let max_in = (2.0 * brake_in * cpp::max(0.0, room_in)).sqrt();
        let max_out = (2.0 * brake_out * cpp::max(0.0, room_out)).sqrt();
        in_log.set(cpp::min(max_in, 10.0));
        out_log.set(cpp::min(max_out, 10.0));
        let limited = cpp::clamp(out, -max_in, max_out);
        if limited == out {
            return *field;
        }
        let d = limited - out;
        ChassisSpeeds::new(vx + d * k.nx, vy + d * k.ny, field.omega)
    }

    /// Anti-tip: a field-relative velocity command whose change from the last command (over one
    /// 20 ms loop) stays within the acceleration the robot's balance allows in that direction.
    pub fn limit_for_tip(&mut self, requested: &ChassisSpeeds) -> ChassisSpeeds {
        const LOOP: f64 = 0.02;
        let reef = Self::limit_for_keep_out(
            &self.shared,
            &self.tip,
            &self.reef_keep_out,
            requested,
            &mut self.reef_keep_out_in_log,
            &mut self.reef_keep_out_out_log,
        );
        let field = Self::limit_for_keep_out(
            &self.shared,
            &self.tip,
            &self.station_keep_out,
            &reef,
            &mut self.station_keep_out_in_log,
            &mut self.station_keep_out_out_log,
        );
        // A slew on the command itself (from the last limited command), so the wheels' velocity
        // loops follow a ramp; re-synced to the measured velocity if they drift apart (a bump, a
        // new mode).
        let measured = self.get_field_relative_speeds();
        if !self.tip_command_valid
            || (self.tip_command[0] - measured.vx).hypot(self.tip_command[1] - measured.vy) > 0.5
        {
            self.tip_command = [measured.vx, measured.vy];
        }
        self.tip_command_valid = true;
        let dvx = field.vx - self.tip_command[0];
        let dvy = field.vy - self.tip_command[1];
        let dv = dvx.hypot(dvy);
        if dv < 1e-4 {
            self.tip_command = [field.vx, field.vy];
            return field;
        }
        // The change's direction in the robot's frame.
        let yaw = self.state().pose.rotation().radians();
        let ux = (dvx * yaw.cos() + dvy * yaw.sin()) / dv;
        let uy = (-dvx * yaw.sin() + dvy * yaw.cos()) / dv;
        let accel = anti_tip::max_drive_accel(
            &self.tip.mass,
            ux,
            uy,
            self.tip.pivot_swinging,
            self.tip.pivot_accel,
        );
        self.tip_accel_log.set(accel);
        let step = accel * LOOP;
        if dv <= step {
            self.tip_command = [field.vx, field.vy];
            return field;
        }
        let scale = step / dv;
        self.tip_command = [
            self.tip_command[0] + dvx * scale,
            self.tip_command[1] + dvy * scale,
        ];
        ChassisSpeeds::new(self.tip_command[0], self.tip_command[1], field.omega)
    }

    /// Blue-origin field speeds from Mayhem's path follower.
    pub fn apply_mayhem_speeds(&mut self, speeds: ChassisSpeeds) {
        self.mayhem_request.speeds = self.limit_for_tip(&speeds);
        self.set_control(&self.mayhem_request);
    }

    /// What the robot can brake at (m/s^2) on its way to a stop at `stop_at`: a share of the
    /// anti-tip limit for the arm's pose now and at its goal (the arm is usually rising on the way
    /// in), against the direction of travel. Mayhem's path follower brakes to this
    /// (AutoRunner::SetStopDeceleration), so the robot arrives at the limit and stops on the point
    /// instead of overshooting it.
    pub fn stop_brake(&mut self, stop_at: &Translation2d) -> f64 {
        let pose = self.state().pose;
        let ex = stop_at.x() - pose.x();
        let ey = stop_at.y() - pose.y();
        let distance = ex.hypot(ey);
        if distance < 1e-3 {
            return STOP_BRAKE_SHARE * STOP_BRAKE_MAX;
        }
        // Braking is an acceleration against the direction of travel (robot frame).
        let yaw = pose.rotation().radians();
        let ux = -(ex * yaw.cos() + ey * yaw.sin()) / distance;
        let uy = -(-ex * yaw.sin() + ey * yaw.cos()) / distance;
        // std::min({a, b, c}) (the first of equal values; never NaN-sensitive here).
        STOP_BRAKE_SHARE
            * cpp::min(
                cpp::min(
                    STOP_BRAKE_MAX,
                    anti_tip::max_drive_accel(
                        &self.tip.mass,
                        ux,
                        uy,
                        self.tip.pivot_swinging,
                        self.tip.pivot_accel,
                    ),
                ),
                anti_tip::max_drive_accel(&self.tip.goal_mass, ux, uy, false, 0.0),
            )
    }

    /// Straight to `target` (blue-origin field frame), never faster than it can stop in the
    /// distance left, with the translation speed capped at `max_speed` m/s and the turn rate at
    /// `max_omega` rad/s. Returns true once within the given tolerances (C++ defaults: 0.025 m,
    /// 0.03 rad).
    pub fn drive_to_pose(
        &mut self,
        target: &Pose2d,
        max_speed: f64,
        max_omega: f64,
        tolerance_meters: f64,
        tolerance_radians: f64,
    ) -> bool {
        self.align_target_log.set(*target);
        self.aligning = true;
        let pose = self.state().pose;
        let ex = target.x() - pose.x();
        let ey = target.y() - pose.y();
        let distance = ex.hypot(ey);
        // Proportional on distance, capped, and never faster than the robot can stop in the
        // distance left (so it arrives without bumping what it lines up on); straight at the
        // target. The stop is planned within what the anti-tip model allows for braking along the
        // way in (0.7 of it, as the reef keep-out does): hard with the arm down, gently with it up
        // or swinging.
        let mut brake = swerve_constants::align::BRAKE_ACCEL;
        if distance > 1e-6 {
            let yaw = pose.rotation().radians();
            let bx = -ex / distance; // braking: away from the target
            let by = -ey / distance;
            let ux = bx * yaw.cos() + by * yaw.sin();
            let uy = -bx * yaw.sin() + by * yaw.cos();
            brake = cpp::min(
                brake,
                0.7 * anti_tip::max_drive_accel(
                    &self.tip.mass,
                    ux,
                    uy,
                    self.tip.pivot_swinging,
                    self.tip.pivot_accel,
                ),
            );
        }
        // std::min({maxSpeed, kTranslationKP * distance, sqrt(2 * brake * distance)})
        let speed = cpp::min(
            cpp::min(
                max_speed,
                swerve_constants::align::TRANSLATION_KP * distance,
            ),
            (2.0 * brake * distance).sqrt(),
        );
        let vx = if distance > 1e-6 {
            speed * ex / distance
        } else {
            0.0
        };
        let vy = if distance > 1e-6 {
            speed * ey / distance
        } else {
            0.0
        };
        let heading_error = angle_modulus(target.rotation().radians() - pose.rotation().radians());
        let omega = cpp::clamp(
            swerve_constants::align::ROTATION_KP * heading_error,
            -max_omega,
            max_omega,
        );
        self.align_error_log.set(distance);
        let speeds = self.limit_for_tip(&ChassisSpeeds::new(vx, vy, omega));
        self.align_request = self.align_request.clone().with_speeds(speeds);
        self.set_control(&self.align_request);
        distance <= tolerance_meters && heading_error.abs() <= tolerance_radians
    }

    /// Call once per loop before any drive method: operator perspective and logging.
    pub fn periodic(&mut self) {
        // The operator perspective follows the alliance: set once as soon as it is known (also
        // after a code restart mid-match), then only while disabled, so it never flips under the
        // driver.
        if !self.perspective_set || driver_station::is_disabled() {
            if let Some(red) = alliance::red() {
                self.set_operator_perspective_forward(if red {
                    Rotation2d::from_degrees(180.0)
                } else {
                    Rotation2d::from_degrees(0.0)
                });
                self.perspective_set = true;
            }
        }
        // An aiming drive method that ran last loop and not since has been replaced by another
        // control.
        self.align_running_log.set(self.aligning);
        self.aligning = false;
        let state = self.state().clone();
        self.log_state(&state);
        LoggedTracer::record("Drivetrain");
    }

    fn log_state(&mut self, state: &SwerveDriveState) {
        self.pose_log.set(state.pose);
        self.speeds_log.set(state.speeds);
        self.module_states_log.set(state.module_states.clone());
        self.module_targets_log.set(state.module_targets.clone());
        self.module_positions_log
            .set(state.module_positions.clone());
        if state.odometry_period > 0.0 {
            self.odometry_hz_log.set(1.0 / state.odometry_period);
        }
    }
}

impl Drop for Drivetrain {
    fn drop(&mut self) {
        self.shutdown();
    }
}

impl DriveApi for Drivetrain {
    fn pose(&self) -> Pose2d {
        self.state().pose
    }
    fn get_field_relative_speeds(&self) -> ChassisSpeeds {
        Drivetrain::get_field_relative_speeds(self)
    }
    fn drive_to_pose(
        &mut self,
        target: &Pose2d,
        max_speed: f64,
        max_omega: f64,
        tolerance_meters: f64,
        tolerance_radians: f64,
    ) -> bool {
        Drivetrain::drive_to_pose(
            self,
            target,
            max_speed,
            max_omega,
            tolerance_meters,
            tolerance_radians,
        )
    }
    fn apply_mayhem_speeds(&mut self, speeds: ChassisSpeeds) {
        Drivetrain::apply_mayhem_speeds(self, speeds)
    }
    fn stop_brake(&mut self, stop_at: &Translation2d) -> f64 {
        Drivetrain::stop_brake(self, stop_at)
    }
    fn limit_for_tip(&mut self, field: &ChassisSpeeds) -> ChassisSpeeds {
        Drivetrain::limit_for_tip(self, field)
    }
    fn reset_pose(&mut self, pose: &Pose2d) {
        Drivetrain::reset_pose(self, pose)
    }
}

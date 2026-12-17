//! `ctre::phoenix6::swerve::SwerveDrivetrain<TalonFX, TalonFX, CANcoder>`, its modules and
//! `SwerveDriveState`.
//!
//! Simulation: Phoenix's odometry thread and module math do not run (they follow the wall
//! clock, not stepped sim time). The drivetrain keeps the last request it was given
//! ([`SwerveDrivetrain::get_control`]) and the state the simulator writes
//! ([`SwerveDrivetrain::sim_set_state`]); pose resets, field-centric seeds and vision
//! measurements are applied to that state where Phoenix would, and also queued for the
//! simulator ([`SwerveDrivetrain::sim_take_events`]). The module devices are created and
//! configured as Phoenix's `SwerveModule` constructor does, so [`crate::sim`] shows their
//! configs.
//!
//! roboRIO: everything goes to CTRE's `SwerveDrivetrain` in the shim.

use std::cell::RefCell;
use std::rc::Rc;

use wpimath::{
    ChassisSpeeds, Pose2d, Rotation2d, SwerveModulePosition, SwerveModuleState, Translation2d,
};

use super::constants::{SwerveDrivetrainConstants, SwerveModuleConstants};
use super::requests::SwerveRequest;
use super::SteerFeedbackType;
use crate::can_bus::CANBus;
use crate::hardware::{CANcoder, Pigeon2, TalonFX};
use crate::signals::{
    FeedbackSensorSourceValue, InvertedValue, NeutralModeValue, SensorDirectionValue,
};
use crate::status_code::StatusCode;

/// Number of times to attempt config applies (`kNumConfigAttempts`).
const NUM_CONFIG_ATTEMPTS: i32 = 2;

/// Plain-Old-Data class holding the state of the swerve drivetrain. This encapsulates most
/// data that is relevant for telemetry or decision-making from the Swerve Drive.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SwerveDriveState {
    /// The current pose of the robot
    pub pose: Pose2d,
    /// The current robot-centric velocity
    pub speeds: ChassisSpeeds,
    /// The current module states
    pub module_states: Vec<SwerveModuleState>,
    /// The target module states
    pub module_targets: Vec<SwerveModuleState>,
    /// The current module positions
    pub module_positions: Vec<SwerveModulePosition>,
    /// The raw heading of the robot, unaffected by vision updates and odometry resets
    pub raw_heading: Rotation2d,
    /// The timestamp of the state capture, in the timebase of utils::get_current_time() (s)
    pub timestamp: f64,
    /// The measured odometry update period (s)
    pub odometry_period: f64,
    /// Number of successful data acquisitions
    pub successful_daqs: i32,
    /// Number of failed data acquisitions
    pub failed_daqs: i32,
}

/// Something the drivetrain was told that the simulator may want to act on.
#[derive(Clone, Debug, PartialEq)]
pub enum SwerveSimEvent {
    /// `ResetPose(pose)` (also `ResetTranslation` / `ResetRotation`, with the full new pose).
    ResetPose(Pose2d),
    /// `SeedFieldCentric(rotation)`: the new pose (heading = operator forward + rotation).
    SeedFieldCentric(Pose2d),
    /// `AddVisionMeasurement(pose, timestamp[, std devs])`.
    AddVisionMeasurement {
        pose: Pose2d,
        timestamp: f64,
        std_devs: Option<[f64; 3]>,
    },
}

struct Inner {
    request: SwerveRequest,
    state: SwerveDriveState,
    operator_forward: Rotation2d,
    odometry_running: bool,
    odometry_frequency: f64,
    odometry_std_devs: [f64; 3],
    vision_std_devs: [f64; 3],
    events: Vec<SwerveSimEvent>,
    #[cfg(feature = "roborio")]
    ffi: *mut std::ffi::c_void,
}

#[cfg(feature = "roborio")]
impl Drop for Inner {
    fn drop(&mut self) {
        crate::ffi::swerve_free(self.ffi);
    }
}

/// Swerve Module class that encapsulates a swerve module powered by CTR Electronics devices:
/// its drive motor, steer motor and azimuth encoder.
#[derive(Clone, Debug)]
pub struct SwerveModule {
    drive_motor: TalonFX,
    steer_motor: TalonFX,
    encoder: CANcoder,
}

impl SwerveModule {
    /// The drive motor of this module.
    pub fn get_drive_motor(&self) -> &TalonFX {
        &self.drive_motor
    }

    /// The steer motor of this module.
    pub fn get_steer_motor(&self) -> &TalonFX {
        &self.steer_motor
    }

    /// The azimuth encoder of this module.
    pub fn get_encoder(&self) -> &CANcoder {
        &self.encoder
    }
}

/// The odometry thread of a drivetrain (`SwerveDrivetrain::GetOdometryThread()`).
#[derive(Clone)]
pub struct OdometryThread {
    inner: Rc<RefCell<Inner>>,
}

impl OdometryThread {
    /// Starts the odometry thread.
    pub fn start(&self) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_odometry(self.inner.borrow().ffi, true);
        self.inner.borrow_mut().odometry_running = true;
    }

    /// Stops the odometry thread.
    pub fn stop(&self) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_odometry(self.inner.borrow().ffi, false);
        self.inner.borrow_mut().odometry_running = false;
    }

    /// Whether the odometry thread is running.
    pub fn is_running(&self) -> bool {
        self.inner.borrow().odometry_running
    }
}

/// Swerve Drive class utilizing CTR Electronics' Phoenix 6 API (TalonFX drive and steer
/// motors, CANcoder azimuth encoders, a Pigeon 2).
pub struct SwerveDrivetrain {
    inner: Rc<RefCell<Inner>>,
    modules: Vec<SwerveModule>,
    pigeon2: Pigeon2,
    module_locations: Vec<Translation2d>,
}

impl SwerveDrivetrain {
    /// Constructs a CTRE SwerveDrivetrain using the specified constants. This constructs the
    /// underlying hardware devices, so users should not construct the devices themselves.
    pub fn new(
        drivetrain_constants: &SwerveDrivetrainConstants,
        modules: &[SwerveModuleConstants],
    ) -> Self {
        Self::new_with_frequency(drivetrain_constants, 0.0, modules)
    }

    /// [`Self::new`] with the frequency to run the odometry loop (Hz; 0 for the default: 250 Hz
    /// on CAN FD, 100 Hz on CAN 2.0).
    pub fn new_with_frequency(
        drivetrain_constants: &SwerveDrivetrainConstants,
        odometry_update_frequency: f64,
        modules: &[SwerveModuleConstants],
    ) -> Self {
        Self::new_with_std_devs(
            drivetrain_constants,
            odometry_update_frequency,
            [0.1, 0.1, 0.1],
            [0.9, 0.9, 0.9],
            modules,
        )
    }

    /// [`Self::new_with_frequency`] with the standard deviations of the odometry (x m, y m,
    /// heading rad) and of vision measurements.
    pub fn new_with_std_devs(
        drivetrain_constants: &SwerveDrivetrainConstants,
        odometry_update_frequency: f64,
        odometry_standard_deviation: [f64; 3],
        vision_standard_deviation: [f64; 3],
        modules: &[SwerveModuleConstants],
    ) -> Self {
        let bus = CANBus::new(&drivetrain_constants.can_bus_name);
        let frequency = if odometry_update_frequency == 0.0 {
            if bus.is_network_fd() {
                250.0
            } else {
                100.0
            }
        } else {
            odometry_update_frequency
        };
        #[cfg(feature = "roborio")]
        let ffi = crate::ffi::swerve_new(
            drivetrain_constants,
            frequency,
            odometry_standard_deviation,
            vision_standard_deviation,
            modules,
        );
        let module_objects: Vec<SwerveModule> =
            modules.iter().map(|m| create_module(m, &bus)).collect();
        let pigeon2 = Pigeon2::new(drivetrain_constants.pigeon2_id, &bus);
        if cfg!(not(feature = "roborio")) {
            if let Some(configs) = &drivetrain_constants.pigeon2_configs {
                let mut retval = StatusCode::OK;
                for _ in 0..NUM_CONFIG_ATTEMPTS {
                    retval = pigeon2.get_configurator().apply(configs);
                    if retval.is_ok() {
                        break;
                    }
                }
                if !retval.is_ok() {
                    println!(
                        "Pigeon2 ID {} failed config with error: {}",
                        pigeon2.get_device_id(),
                        retval.get_name()
                    );
                }
            }
        }
        let n = modules.len();
        let state = SwerveDriveState {
            module_states: vec![SwerveModuleState::default(); n],
            module_targets: vec![SwerveModuleState::default(); n],
            module_positions: vec![SwerveModulePosition::default(); n],
            ..SwerveDriveState::default()
        };
        let inner = Inner {
            request: SwerveRequest::default(),
            state,
            operator_forward: Rotation2d::default(),
            // do not start thread until after applying Pigeon 2 configs
            odometry_running: true,
            odometry_frequency: frequency,
            odometry_std_devs: odometry_standard_deviation,
            vision_std_devs: vision_standard_deviation,
            events: Vec::new(),
            #[cfg(feature = "roborio")]
            ffi,
        };
        Self {
            inner: Rc::new(RefCell::new(inner)),
            modules: module_objects,
            pigeon2,
            module_locations: modules
                .iter()
                .map(|m| Translation2d::new(m.location_x, m.location_y))
                .collect(),
        }
    }

    /// Applies the specified control request to this swerve drivetrain. Phoenix re-applies the
    /// request every odometry loop until another is set.
    ///
    /// The C++ overload taking an lvalue captures the request by reference (later changes to
    /// it apply); here the request is copied, so call `set_control` again after changing it.
    pub fn set_control(&self, request: impl Into<SwerveRequest>) {
        let request = request.into();
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_set_control(self.inner.borrow().ffi, &request);
        self.inner.borrow_mut().request = request;
    }

    /// The request last given to [`Self::set_control`] (Idle before the first).
    pub fn get_control(&self) -> SwerveRequest {
        self.inner.borrow().request.clone()
    }

    /// Gets the current state of the swerve drivetrain. This includes information such as the
    /// pose estimate, module states, and chassis speeds.
    pub fn get_state(&self) -> SwerveDriveState {
        #[cfg(feature = "roborio")]
        {
            let ffi = self.inner.borrow().ffi;
            crate::ffi::swerve_get_state(ffi, self.modules.len())
        }
        #[cfg(not(feature = "roborio"))]
        {
            self.inner.borrow().state.clone()
        }
    }

    /// Resets the rotation of the robot pose to the given value from the OperatorPerspective
    /// perspective. This makes the current orientation of the robot minus `rotation` the X
    /// forward for field-centric maneuvers. Equivalent to `reset_rotation(rotation +
    /// get_operator_forward_direction())` (C++ default `rotation`: 0).
    pub fn seed_field_centric(&self, rotation: Rotation2d) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_seed_field_centric(self.inner.borrow().ffi, rotation.radians());
        let mut inner = self.inner.borrow_mut();
        let pose = Pose2d::new(
            inner.state.pose.translation,
            rotation + inner.operator_forward,
        );
        inner.state.pose = pose;
        inner.events.push(SwerveSimEvent::SeedFieldCentric(pose));
    }

    /// Resets the pose of the robot. The pose should be from the BlueAlliance perspective.
    pub fn reset_pose(&self, pose: Pose2d) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_reset_pose(self.inner.borrow().ffi, pose);
        let mut inner = self.inner.borrow_mut();
        inner.state.pose = pose;
        inner.events.push(SwerveSimEvent::ResetPose(pose));
    }

    /// Resets the translation of the robot pose without affecting rotation.
    pub fn reset_translation(&self, translation: Translation2d) {
        let rotation = self.inner.borrow().state.pose.rotation;
        self.reset_pose(Pose2d::new(translation, rotation));
    }

    /// Resets the rotation of the robot pose without affecting translation.
    pub fn reset_rotation(&self, rotation: Rotation2d) {
        let translation = self.inner.borrow().state.pose.translation;
        self.reset_pose(Pose2d::new(translation, rotation));
    }

    /// Zero's this swerve drive's odometry entirely. This will zero the entire odometry, and
    /// place the robot at 0,0.
    pub fn tare_everything(&self) {
        self.reset_pose(Pose2d::default());
    }

    /// Sets the forward direction for operator-perspective field-centric requests (the
    /// direction of +X from the operator's view: 0 deg for the blue alliance, 180 deg for red).
    pub fn set_operator_perspective_forward(&self, field_direction: Rotation2d) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_set_operator_perspective_forward(
            self.inner.borrow().ffi,
            field_direction.radians(),
        );
        self.inner.borrow_mut().operator_forward = field_direction;
    }

    /// The operator forward direction set by [`Self::set_operator_perspective_forward`].
    pub fn get_operator_forward_direction(&self) -> Rotation2d {
        self.inner.borrow().operator_forward
    }

    /// Adds a vision measurement to the Kalman Filter. `timestamp` is in the timebase of
    /// `utils::get_current_time()` (convert FPGA times with `utils::fpga_to_current_time`).
    pub fn add_vision_measurement(&self, vision_robot_pose: Pose2d, timestamp: f64) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_add_vision_measurement(
            self.inner.borrow().ffi,
            vision_robot_pose,
            timestamp,
            None,
        );
        self.inner
            .borrow_mut()
            .events
            .push(SwerveSimEvent::AddVisionMeasurement {
                pose: vision_robot_pose,
                timestamp,
                std_devs: None,
            });
    }

    /// Adds a vision measurement with its standard deviations (x m, y m, heading rad).
    pub fn add_vision_measurement_with_std_devs(
        &self,
        vision_robot_pose: Pose2d,
        timestamp: f64,
        vision_measurement_std_devs: [f64; 3],
    ) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_add_vision_measurement(
            self.inner.borrow().ffi,
            vision_robot_pose,
            timestamp,
            Some(vision_measurement_std_devs),
        );
        self.inner
            .borrow_mut()
            .events
            .push(SwerveSimEvent::AddVisionMeasurement {
                pose: vision_robot_pose,
                timestamp,
                std_devs: Some(vision_measurement_std_devs),
            });
    }

    /// Sets the pose estimator's trust of global measurements.
    pub fn set_vision_measurement_std_devs(&self, std_devs: [f64; 3]) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_set_std_devs(self.inner.borrow().ffi, false, std_devs);
        self.inner.borrow_mut().vision_std_devs = std_devs;
    }

    /// Sets the pose estimator's trust in robot odometry.
    pub fn set_state_std_devs(&self, std_devs: [f64; 3]) {
        #[cfg(feature = "roborio")]
        crate::ffi::swerve_set_std_devs(self.inner.borrow().ffi, true, std_devs);
        self.inner.borrow_mut().odometry_std_devs = std_devs;
    }

    /// The standard deviations (odometry, vision) currently set.
    pub fn get_std_devs(&self) -> ([f64; 3], [f64; 3]) {
        let inner = self.inner.borrow();
        (inner.odometry_std_devs, inner.vision_std_devs)
    }

    /// The odometry thread (start/stop).
    pub fn get_odometry_thread(&self) -> OdometryThread {
        OdometryThread {
            inner: self.inner.clone(),
        }
    }

    /// The frequency the odometry loop runs at (Hz).
    pub fn get_odometry_frequency(&self) -> f64 {
        self.inner.borrow().odometry_frequency
    }

    /// Whether the drivetrain is on a CAN FD bus.
    pub fn is_on_can_fd(&self) -> bool {
        self.pigeon2.get_network().is_network_fd()
    }

    /// The module at `index` (front left, front right, back left, back right for the usual
    /// constants order).
    pub fn get_module(&self, index: usize) -> &SwerveModule {
        &self.modules[index]
    }

    /// All modules, in the order given at construction.
    pub fn get_modules(&self) -> &[SwerveModule] {
        &self.modules
    }

    /// The module locations (m) relative to the robot center.
    pub fn get_module_locations(&self) -> &[Translation2d] {
        &self.module_locations
    }

    /// The Pigeon 2 of this drivetrain.
    pub fn get_pigeon2(&self) -> &Pigeon2 {
        &self.pigeon2
    }

    /// Optimizes the bus utilization of every drivetrain device (4 Hz for the signals that
    /// cannot be disabled).
    pub fn optimize_bus_utilization(&self) -> StatusCode {
        let mut out = StatusCode::OK;
        let mut keep = |s: StatusCode| {
            if out.is_ok() {
                out = s;
            }
        };
        for m in &self.modules {
            keep(m.drive_motor.optimize_bus_utilization());
            keep(m.steer_motor.optimize_bus_utilization());
            keep(m.encoder.optimize_bus_utilization());
        }
        keep(self.pigeon2.optimize_bus_utilization());
        out
    }

    /// Configures the neutral mode to use for all modules' drive motors.
    pub fn config_neutral_mode(&self, neutral_mode: NeutralModeValue) -> StatusCode {
        let mut out = StatusCode::OK;
        for m in &self.modules {
            let configs = m
                .drive_motor
                .get_stored_configs()
                .motor_output
                .with_neutral_mode(neutral_mode);
            let s = m.drive_motor.get_configurator().apply(&configs);
            if out.is_ok() {
                out = s;
            }
        }
        out
    }

    /// Simulation: the state the simulator computed (what `get_state` returns).
    pub fn sim_set_state(&self, state: SwerveDriveState) {
        self.inner.borrow_mut().state = state;
    }

    /// Simulation: the pose resets, field-centric seeds and vision measurements since the last
    /// call (oldest first).
    pub fn sim_take_events(&self) -> Vec<SwerveSimEvent> {
        std::mem::take(&mut self.inner.borrow_mut().events)
    }
}

/// Creates a module's devices and, in simulation, applies the configs Phoenix's
/// `SwerveModule` constructor applies (TalonFX drive and steer, CANcoder encoder).
fn create_module(constants: &SwerveModuleConstants, canbus: &CANBus) -> SwerveModule {
    let module = SwerveModule {
        drive_motor: TalonFX::new(constants.drive_motor_id, canbus),
        steer_motor: TalonFX::new(constants.steer_motor_id, canbus),
        encoder: CANcoder::new(constants.encoder_id, canbus),
    };
    if cfg!(feature = "roborio") {
        // CTRE's SwerveDrivetrain in the shim configured the devices.
        return module;
    }

    let mut drive_configs = constants.drive_motor_initial_configs;
    drive_configs.motor_output.neutral_mode = NeutralModeValue::Brake;
    drive_configs.slot0 = constants.drive_motor_gains;
    drive_configs.torque_current.peak_forward_torque_current = constants.slip_current;
    drive_configs.torque_current.peak_reverse_torque_current = -constants.slip_current;
    drive_configs.current_limits.stator_current_limit = constants.slip_current;
    drive_configs.current_limits.stator_current_limit_enable = true;
    drive_configs.feedback.rotor_to_sensor_ratio = 1.0;
    drive_configs.feedback.sensor_to_mechanism_ratio = 1.0;
    drive_configs.motor_output.inverted = if constants.drive_motor_inverted {
        InvertedValue::ClockwisePositive
    } else {
        InvertedValue::CounterClockwisePositive
    };
    apply_with_retries(&module.drive_motor, &drive_configs, "Talon");

    let mut steer_configs = constants.steer_motor_initial_configs;
    steer_configs.motor_output.neutral_mode = NeutralModeValue::Brake;
    steer_configs.slot0 = constants.steer_motor_gains;
    // Modify configuration to use remote encoder setting
    steer_configs.feedback.feedback_remote_sensor_id = constants.encoder_id;
    if let Some(source) = feedback_source(constants.feedback_source) {
        steer_configs.feedback.feedback_sensor_source = source;
    }
    steer_configs.feedback.rotor_to_sensor_ratio = constants.steer_motor_gear_ratio;
    steer_configs.feedback.sensor_to_mechanism_ratio = 1.0;
    steer_configs.motion_magic.motion_magic_expo_k_v = 0.12 * constants.steer_motor_gear_ratio;
    steer_configs.motion_magic.motion_magic_expo_k_a = 1.2 / constants.steer_motor_gear_ratio;
    // Enable continuous wrap for swerve modules
    steer_configs.closed_loop_general.continuous_wrap = true;
    steer_configs.motor_output.inverted = if constants.steer_motor_inverted {
        InvertedValue::ClockwisePositive
    } else {
        InvertedValue::CounterClockwisePositive
    };
    apply_with_retries(&module.steer_motor, &steer_configs, "Talon");

    let mut encoder_configs = constants.encoder_initial_configs;
    encoder_configs.magnet_sensor.magnet_offset = constants.encoder_offset;
    encoder_configs.magnet_sensor.sensor_direction = if constants.encoder_inverted {
        SensorDirectionValue::ClockwisePositive
    } else {
        SensorDirectionValue::CounterClockwisePositive
    };
    let mut response = StatusCode::OK;
    for _ in 0..NUM_CONFIG_ATTEMPTS {
        response = module.encoder.get_configurator().apply(&encoder_configs);
        if response.is_ok() {
            break;
        }
    }
    if !response.is_ok() {
        println!(
            "CANcoder ID {} failed config with error {}",
            module.encoder.get_device_id(),
            response.get_name()
        );
    }
    module
}

fn apply_with_retries(talon: &TalonFX, configs: &crate::configs::TalonFXConfiguration, what: &str) {
    let mut response = StatusCode::OK;
    for _ in 0..NUM_CONFIG_ATTEMPTS {
        response = talon.get_configurator().apply(configs);
        if response.is_ok() {
            break;
        }
    }
    if !response.is_ok() {
        println!(
            "{what} ID {} failed config with error {}",
            talon.get_device_id(),
            response.get_name()
        );
    }
}

fn feedback_source(t: SteerFeedbackType) -> Option<FeedbackSensorSourceValue> {
    Some(match t {
        SteerFeedbackType::FusedCANcoder => FeedbackSensorSourceValue::FusedCANcoder,
        SteerFeedbackType::SyncCANcoder => FeedbackSensorSourceValue::SyncCANcoder,
        SteerFeedbackType::RemoteCANcoder => FeedbackSensorSourceValue::RemoteCANcoder,
        SteerFeedbackType::FusedCANdiPWM1 => FeedbackSensorSourceValue::FusedCANdiPWM1,
        SteerFeedbackType::FusedCANdiPWM2 => FeedbackSensorSourceValue::FusedCANdiPWM2,
        SteerFeedbackType::SyncCANdiPWM1 => FeedbackSensorSourceValue::SyncCANdiPWM1,
        SteerFeedbackType::SyncCANdiPWM2 => FeedbackSensorSourceValue::SyncCANdiPWM2,
        SteerFeedbackType::RemoteCANdiPWM1 => FeedbackSensorSourceValue::RemoteCANdiPWM1,
        SteerFeedbackType::RemoteCANdiPWM2 => FeedbackSensorSourceValue::RemoteCANdiPWM2,
        // TalonFXS only: a Talon FX keeps its feedback source.
        SteerFeedbackType::TalonFXSPulseWidth => return None,
    })
}

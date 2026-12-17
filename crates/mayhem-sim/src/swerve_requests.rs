//! mayhem::sim emulation of Phoenix 6 SwerveRequest / SwerveModule semantics. Port of
//! `mayhem/sim/swerve_requests.hpp` (C++ namespace `mayhem::sim::swerve`).
//!
//! Robot code (or the phoenix6 sim backend) fills one of the request structs below with the same
//! fields as the Phoenix request; SwerveRequestEmulator turns it into each module's drive and
//! steer ControlRequest and applies them to a SwerveSim's TalonFx emulators, reproducing:
//!
//!  Request level (FieldCentric, RobotCentric, ApplyRobotSpeeds, ApplyFieldSpeeds,
//!  FieldCentricFacingAngle, RobotCentricFacingAngle, SwerveDriveBrake, PointWheelsAt, Idle):
//!   deadband on the translation magnitude and on the rotational rate; ForwardPerspective
//!   (OperatorPerspective rotates by the operator forward direction, BlueAlliance does not);
//!   field->robot rotation by the pose heading; ChassisSpeeds::Discretize over update_period;
//!   center of rotation; inverse kinematics that keep the last heading at zero speed;
//!   desaturation to speed_at_12_volts; FacingAngle's heading PID (PhoenixPIDController with
//!   continuous input on [-pi, pi], MaxAbsRotationalRate clamp).
//!  Module level (SwerveModuleImpl::Apply):
//!   optimize against the module's current angle (flip > 90 degrees); cosine compensation
//!   (speed *= max(0, cos(target - current))); coupling correction (drive rotor velocity +=
//!   azimuth velocity * coupling_ratio); wheel force feedforward (module-direction force ->
//!   motor torque = F * wheel_radius / drive_gearing -> torque current = torque / kT -> volts =
//!   current * 12 / stall_current); drive output VelocityVoltage(rotor rot/s, slot 0) or
//!   VelocityTorqueCurrentFOC for Velocity, VoltageOut(speed / speed_at_12_volts * 12) for
//!   OpenLoopVoltage; steer output MotionMagicExpo or Position (voltage or torque-current).
//!
//! Guessed (Phoenix's .cpp is not public): the wheel force is projected on the optimized target
//! angle; open-loop drive adds the force feedforward volts; a non-zero ModuleRequest
//! UpdatePeriod adds a steer velocity feedforward (change of target angle / update_period, wrapped
//! so a 180-degree optimization flip adds none) to Position steer requests only.
//!
//! configure_like_phoenix() applies what Phoenix's SwerveModule constructor writes to the motor
//! configs (drive: brake, slip-current stator and torque-current limits, ratio 1; steer:
//! FusedCANcoder ratios, continuous wrap, MotionMagicExpo kV = 0.12 * steer ratio and kA =
//! 1.2 / steer ratio).

use crate::cpp;
use crate::field::Vec2;
use crate::motor::{DcMotor, PI};
use crate::swerve::{SwerveParams, SwerveSim};
use crate::talonfx::{
    ControlRequest, MotionMagicExpoTorqueCurrentFOC, MotionMagicExpoVoltage, Neutral,
    PositionTorqueCurrentFOC, PositionVoltage, SlotGains, TalonFxConfig, VelocityTorqueCurrentFOC,
    VelocityVoltage, VoltageOut,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DriveRequestType {
    #[default]
    OpenLoopVoltage,
    Velocity,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SteerRequestType {
    MotionMagicExpo,
    #[default]
    Position,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ClosedLoopOutputType {
    #[default]
    Voltage,
    TorqueCurrentFOC,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ForwardPerspective {
    #[default]
    OperatorPerspective,
    BlueAlliance,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TargetDirectionPerspective {
    #[default]
    UseForwardPerspective,
    BlueAlliance,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ChassisSpeeds {
    pub vx: f64,
    pub vy: f64,
    pub omega: f64,
}
/// m/s, rad
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModuleTarget {
    pub speed: f64,
    pub angle: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DrivetrainConstants {
    /// robot frame, m
    pub module_positions: Vec<[f64; 2]>,
    /// m/s (kSpeedAt12Volts; also the desaturation limit)
    pub speed_at_12_volts: f64,
    pub drive_gearing: f64,
    pub steer_gearing: f64,
    pub coupling_ratio: f64,
    pub wheel_radius: f64,
    pub drive_closed_loop_output: ClosedLoopOutputType,
    pub steer_closed_loop_output: ClosedLoopOutputType,
    pub enable_foc: bool,
    /// kT and stall current for force feedforwards
    pub drive_motor: DcMotor,
}

impl Default for DrivetrainConstants {
    fn default() -> Self {
        Self {
            module_positions: Vec::new(),
            speed_at_12_volts: 4.5,
            drive_gearing: 6.75,
            steer_gearing: 150.0 / 7.0,
            coupling_ratio: 0.0,
            wheel_radius: 0.0508,
            drive_closed_loop_output: ClosedLoopOutputType::Voltage,
            steer_closed_loop_output: ClosedLoopOutputType::Voltage,
            enable_foc: true,
            drive_motor: DcMotor::kraken_x60_foc(),
        }
    }
}

impl DrivetrainConstants {
    /// Build from a SwerveSim's params (speed_at_12_volts must still be set).
    pub fn from(p: &SwerveParams, speed_at_12_volts: f64) -> Self {
        Self {
            module_positions: p.module_positions.clone(),
            speed_at_12_volts,
            drive_gearing: p.drive_gearing,
            steer_gearing: p.steer_gearing,
            coupling_ratio: p.coupling_ratio,
            wheel_radius: p.wheel_radius,
            drive_motor: if p.drive_motor_foc.stall_current > 0.0 {
                p.drive_motor_foc
            } else {
                p.drive_motor
            },
            ..Self::default()
        }
    }
}

/// What SwerveDrivetrain passes to SwerveRequest::Apply.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlParameters {
    /// current pose (rad)
    pub pose_x: f64,
    pub pose_y: f64,
    pub heading: f64,
    /// rad (0 blue, pi red)
    pub operator_forward_direction: f64,
    /// s, for the heading PID
    pub timestamp: f64,
    /// s (odometry period; 1/250 on CAN FD)
    pub update_period: f64,
    /// robot-centric
    pub current_speeds: ChassisSpeeds,
}

impl Default for ControlParameters {
    fn default() -> Self {
        Self {
            pose_x: 0.0,
            pose_y: 0.0,
            heading: 0.0,
            operator_forward_direction: 0.0,
            timestamp: 0.0,
            update_period: 1.0 / 250.0,
            current_speeds: ChassisSpeeds::default(),
        }
    }
}

// Request structs: same fields and defaults as Phoenix 6 (26.x). Angles in rad, speeds m/s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Idle;
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SwerveDriveBrake {
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldCentric {
    pub velocity_x: f64,
    pub velocity_y: f64,
    pub rotational_rate: f64,
    pub deadband: f64,
    pub rotational_deadband: f64,
    pub center_of_rotation: Vec2,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
    pub desaturate_wheel_speeds: bool,
    pub forward_perspective: ForwardPerspective,
}
impl Default for FieldCentric {
    fn default() -> Self {
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            rotational_rate: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            center_of_rotation: [0.0, 0.0],
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspective::OperatorPerspective,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotCentric {
    pub velocity_x: f64,
    pub velocity_y: f64,
    pub rotational_rate: f64,
    pub deadband: f64,
    pub rotational_deadband: f64,
    pub center_of_rotation: Vec2,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
    pub desaturate_wheel_speeds: bool,
}
impl Default for RobotCentric {
    fn default() -> Self {
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            rotational_rate: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            center_of_rotation: [0.0, 0.0],
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PointWheelsAt {
    pub module_direction: f64,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
}
#[derive(Clone, Debug, PartialEq)]
pub struct ApplyRobotSpeeds {
    pub speeds: ChassisSpeeds,
    /// N, robot-centric
    pub wheel_force_feedforwards_x: Vec<f64>,
    pub wheel_force_feedforwards_y: Vec<f64>,
    pub center_of_rotation: Vec2,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
    pub desaturate_wheel_speeds: bool,
}
impl Default for ApplyRobotSpeeds {
    fn default() -> Self {
        Self {
            speeds: ChassisSpeeds::default(),
            wheel_force_feedforwards_x: Vec::new(),
            wheel_force_feedforwards_y: Vec::new(),
            center_of_rotation: [0.0, 0.0],
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
        }
    }
}
#[derive(Clone, Debug, PartialEq)]
pub struct ApplyFieldSpeeds {
    /// field-centric
    pub speeds: ChassisSpeeds,
    /// N, field-centric
    pub wheel_force_feedforwards_x: Vec<f64>,
    pub wheel_force_feedforwards_y: Vec<f64>,
    pub center_of_rotation: Vec2,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
    pub desaturate_wheel_speeds: bool,
    pub forward_perspective: ForwardPerspective,
}
impl Default for ApplyFieldSpeeds {
    fn default() -> Self {
        Self {
            speeds: ChassisSpeeds::default(),
            wheel_force_feedforwards_x: Vec::new(),
            wheel_force_feedforwards_y: Vec::new(),
            center_of_rotation: [0.0, 0.0],
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspective::BlueAlliance,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeadingGains {
    pub k_p: f64,
    pub k_i: f64,
    pub k_d: f64,
    pub i_zone: f64,
}
impl Default for HeadingGains {
    fn default() -> Self {
        Self {
            k_p: 0.0,
            k_i: 0.0,
            k_d: 0.0,
            i_zone: f64::INFINITY,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldCentricFacingAngle {
    pub velocity_x: f64,
    pub velocity_y: f64,
    pub target_direction: f64,
    pub target_rate_feedforward: f64,
    pub deadband: f64,
    pub rotational_deadband: f64,
    pub max_abs_rotational_rate: f64,
    pub center_of_rotation: Vec2,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
    pub desaturate_wheel_speeds: bool,
    pub forward_perspective: ForwardPerspective,
    pub target_direction_perspective: TargetDirectionPerspective,
    pub heading_controller: HeadingGains,
}
impl Default for FieldCentricFacingAngle {
    fn default() -> Self {
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            target_direction: 0.0,
            target_rate_feedforward: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            max_abs_rotational_rate: 0.0,
            center_of_rotation: [0.0, 0.0],
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspective::OperatorPerspective,
            target_direction_perspective: TargetDirectionPerspective::UseForwardPerspective,
            heading_controller: HeadingGains::default(),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotCentricFacingAngle {
    pub velocity_x: f64,
    pub velocity_y: f64,
    /// field-centric heading
    pub target_direction: f64,
    pub target_rate_feedforward: f64,
    pub deadband: f64,
    pub rotational_deadband: f64,
    pub max_abs_rotational_rate: f64,
    pub center_of_rotation: Vec2,
    pub drive_request_type: DriveRequestType,
    pub steer_request_type: SteerRequestType,
    pub desaturate_wheel_speeds: bool,
    pub forward_perspective: ForwardPerspective,
    pub heading_controller: HeadingGains,
}
impl Default for RobotCentricFacingAngle {
    fn default() -> Self {
        Self {
            velocity_x: 0.0,
            velocity_y: 0.0,
            target_direction: 0.0,
            target_rate_feedforward: 0.0,
            deadband: 0.0,
            rotational_deadband: 0.0,
            max_abs_rotational_rate: 0.0,
            center_of_rotation: [0.0, 0.0],
            drive_request_type: DriveRequestType::OpenLoopVoltage,
            steer_request_type: SteerRequestType::Position,
            desaturate_wheel_speeds: true,
            forward_perspective: ForwardPerspective::OperatorPerspective,
            heading_controller: HeadingGains::default(),
        }
    }
}

/// `std::variant` of the requests, in the C++ order.
#[derive(Clone, Debug, PartialEq)]
pub enum SwerveRequest {
    Idle(Idle),
    SwerveDriveBrake(SwerveDriveBrake),
    FieldCentric(FieldCentric),
    RobotCentric(RobotCentric),
    PointWheelsAt(PointWheelsAt),
    ApplyRobotSpeeds(ApplyRobotSpeeds),
    ApplyFieldSpeeds(ApplyFieldSpeeds),
    FieldCentricFacingAngle(FieldCentricFacingAngle),
    RobotCentricFacingAngle(RobotCentricFacingAngle),
}

impl Default for SwerveRequest {
    fn default() -> Self {
        SwerveRequest::Idle(Idle)
    }
}

impl SwerveRequest {
    /// `std::variant::index()`.
    pub fn index(&self) -> usize {
        match self {
            SwerveRequest::Idle(_) => 0,
            SwerveRequest::SwerveDriveBrake(_) => 1,
            SwerveRequest::FieldCentric(_) => 2,
            SwerveRequest::RobotCentric(_) => 3,
            SwerveRequest::PointWheelsAt(_) => 4,
            SwerveRequest::ApplyRobotSpeeds(_) => 5,
            SwerveRequest::ApplyFieldSpeeds(_) => 6,
            SwerveRequest::FieldCentricFacingAngle(_) => 7,
            SwerveRequest::RobotCentricFacingAngle(_) => 8,
        }
    }
}

macro_rules! swerve_request_from {
    ($($t:ident),*) => {
        $(impl From<$t> for SwerveRequest {
            fn from(r: $t) -> Self {
                SwerveRequest::$t(r)
            }
        })*
    };
}
swerve_request_from!(
    Idle,
    SwerveDriveBrake,
    FieldCentric,
    RobotCentric,
    PointWheelsAt,
    ApplyRobotSpeeds,
    ApplyFieldSpeeds,
    FieldCentricFacingAngle,
    RobotCentricFacingAngle
);

// ---------------------------------------------------------------------------------------
pub fn wrap_angle(a: f64) -> f64 {
    // std::fmod: Rust's % on f64 has the same semantics.
    let mut a = (a + PI) % (2.0 * PI);
    if a < 0.0 {
        a += 2.0 * PI;
    }
    a - PI
}

/// WPILib ChassisSpeeds::Discretize (Pose2d log of the constant-twist motion over dt).
pub fn discretize(s: ChassisSpeeds, dt: f64) -> ChassisSpeeds {
    if dt <= 0.0 {
        return s;
    }
    let dx = s.vx * dt;
    let dy = s.vy * dt;
    let dtheta = s.omega * dt;
    let half_dtheta = dtheta / 2.0;
    let cos_minus_one = dtheta.cos() - 1.0;
    let half_theta_by_tan = if cos_minus_one.abs() < 1e-9 {
        1.0 - dtheta * dtheta / 12.0
    } else {
        -(half_dtheta * dtheta.sin()) / cos_minus_one
    };
    // translation.RotateBy(Rotation2d(halfThetaByTan, -halfDtheta)) * hypot(halfThetaByTan, halfDtheta)
    let norm = half_theta_by_tan.hypot(half_dtheta);
    let c = half_theta_by_tan / norm;
    let sn = -half_dtheta / norm;
    let tx = (dx * c - dy * sn) * norm;
    let ty = (dx * sn + dy * c) * norm;
    ChassisSpeeds {
        vx: tx / dt,
        vy: ty / dt,
        omega: dtheta / dt,
    }
}

/// WPILib SwerveDriveKinematics::DesaturateWheelSpeeds.
pub fn desaturate(states: &mut [ModuleTarget], max_speed: f64) {
    let mut real = 0.0;
    for s in states.iter() {
        real = cpp::max(real, s.speed.abs());
    }
    if real > max_speed && real > 0.0 {
        for s in states.iter_mut() {
            s.speed = s.speed / real * max_speed;
        }
    }
}

/// WPILib SwerveModuleState::Optimize.
pub fn optimize(mut s: ModuleTarget, current_angle: f64) -> ModuleTarget {
    if wrap_angle(s.angle - current_angle).abs() > PI / 2.0 {
        s.speed = -s.speed;
        s.angle = wrap_angle(s.angle + PI);
    }
    s
}

/// PhoenixPIDController (frc::PIDController semantics with caller-supplied timestamps).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhoenixPid {
    g: HeadingGains,
    total: f64,
    prev_error: f64,
    last_time: f64,
    have_prev: bool,
}

impl PhoenixPid {
    pub fn set_gains(&mut self, g: &HeadingGains) {
        self.g = *g;
    }
    pub fn reset(&mut self) {
        self.total = 0.0;
        self.prev_error = 0.0;
        self.have_prev = false;
    }
    pub fn calculate(&mut self, measurement: f64, setpoint: f64, timestamp: f64) -> f64 {
        let dt = if self.have_prev {
            timestamp - self.last_time
        } else {
            0.0
        };
        self.last_time = timestamp;
        let error = wrap_angle(setpoint - measurement);
        if error.abs() > self.g.i_zone {
            self.total = 0.0;
        } else if self.g.k_i != 0.0 && dt > 0.0 {
            self.total = cpp::clamp(self.total + error * dt, -1.0 / self.g.k_i, 1.0 / self.g.k_i);
        }
        let derivative = if self.have_prev && dt > 0.0 {
            (error - self.prev_error) / dt
        } else {
            0.0
        };
        self.prev_error = error;
        self.have_prev = true;
        self.g.k_p * error + self.g.k_i * self.total + self.g.k_d * derivative
    }
}

/// One module's output: the requests to send plus the optimized target.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModuleCommand {
    pub drive: ControlRequest,
    pub steer: ControlRequest,
    /// after optimization (speed m/s, angle rad)
    pub target: ModuleTarget,
    /// false for Idle (leave the previous requests)
    pub apply: bool,
}

/// Apply Phoenix's SwerveModule motor-config defaults to a SwerveSim's TalonFx emulators.
/// (C++ defaults: slip_current 120, default base configs.)
pub fn configure_like_phoenix(
    sim: &mut SwerveSim,
    c: &DrivetrainConstants,
    steer_gains: &SlotGains,
    drive_gains: &SlotGains,
    slip_current: f64,
    drive_base: TalonFxConfig,
    steer_base: TalonFxConfig,
) {
    for i in 0..sim.module_count() {
        let mut d = drive_base;
        d.neutral = Neutral::Brake;
        d.slots[0] = *drive_gains;
        d.peak_forward_torque_current = slip_current;
        d.peak_reverse_torque_current = -slip_current;
        d.stator_limit = slip_current;
        d.stator_limit_enable = true;
        d.rotor_to_sensor_ratio = 1.0;
        d.sensor_to_mechanism_ratio = 1.0;
        sim.drive_motor_mut(i).configure(&d);
        let mut s = steer_base;
        s.slots[0] = *steer_gains;
        s.rotor_to_sensor_ratio = c.steer_gearing;
        s.sensor_to_mechanism_ratio = 1.0;
        s.mm_expo_kv = 0.12 * c.steer_gearing;
        s.mm_expo_ka = 1.2 / c.steer_gearing;
        s.continuous_wrap = true;
        sim.steer_motor_mut(i).configure(&s);
    }
}

#[derive(Clone, Debug)]
pub struct SwerveRequestEmulator {
    c: DrivetrainConstants,
    last_headings: Vec<f64>,
    last_targets: Vec<f64>,
    targets: Vec<ModuleTarget>,
    /// `std::variant_npos` until the first request.
    last_request_index: usize,
    pid: PhoenixPid,
}

fn rotate(x: &mut f64, y: &mut f64, angle: f64) {
    let c = angle.cos();
    let s = angle.sin();
    let nx = c * *x - s * *y;
    *y = s * *x + c * *y;
    *x = nx;
}

impl SwerveRequestEmulator {
    pub fn new(c: DrivetrainConstants) -> Self {
        let n = c.module_positions.len();
        Self {
            c,
            last_headings: vec![0.0; n],
            last_targets: vec![f64::NAN; n],
            targets: Vec::new(),
            last_request_index: usize::MAX,
            pid: PhoenixPid::default(),
        }
    }
    pub fn constants(&self) -> &DrivetrainConstants {
        &self.c
    }

    /// Compute every module's requests. current_angles (rad) and steer_velocities (rad/s) are the
    /// modules' azimuth angle and rate (the engine knows them exactly).
    pub fn compute(
        &mut self,
        request: &SwerveRequest,
        params: &ControlParameters,
        current_angles: &[f64],
        steer_velocities: &[f64],
    ) -> Vec<ModuleCommand> {
        let n = self.c.module_positions.len();
        let mut out = vec![ModuleCommand::default(); n];
        if request.index() != self.last_request_index {
            self.pid.reset();
        }
        self.last_request_index = request.index();
        match request {
            SwerveRequest::Idle(_) => {}
            SwerveRequest::SwerveDriveBrake(r) => {
                for i in 0..n {
                    let target = ModuleTarget {
                        speed: 0.0,
                        angle: self.c.module_positions[i][1].atan2(self.c.module_positions[i][0]),
                    };
                    out[i] = self.module(
                        i,
                        target,
                        0.0,
                        0.0,
                        r.drive_request_type,
                        r.steer_request_type,
                        params.update_period,
                        current_angles[i],
                        steer_velocities[i],
                    );
                }
            }
            SwerveRequest::PointWheelsAt(r) => {
                for i in 0..n {
                    out[i] = self.module(
                        i,
                        ModuleTarget {
                            speed: 0.0,
                            angle: r.module_direction,
                        },
                        0.0,
                        0.0,
                        r.drive_request_type,
                        r.steer_request_type,
                        params.update_period,
                        current_angles[i],
                        steer_velocities[i],
                    );
                }
            }
            SwerveRequest::FieldCentric(r) => {
                out = self.do_field_centric(r, params, current_angles, steer_velocities);
            }
            SwerveRequest::RobotCentric(r) => {
                let mut vx = r.velocity_x;
                let mut vy = r.velocity_y;
                let mut w = r.rotational_rate;
                if vx.hypot(vy) < r.deadband {
                    vx = 0.0;
                    vy = 0.0;
                }
                if w.abs() < r.rotational_deadband {
                    w = 0.0;
                }
                out = self.speeds(
                    discretize(ChassisSpeeds { vx, vy, omega: w }, params.update_period),
                    r.center_of_rotation,
                    r.desaturate_wheel_speeds,
                    &[],
                    &[],
                    r.drive_request_type,
                    r.steer_request_type,
                    params,
                    current_angles,
                    steer_velocities,
                );
            }
            SwerveRequest::ApplyRobotSpeeds(r) => {
                out = self.speeds(
                    discretize(r.speeds, params.update_period),
                    r.center_of_rotation,
                    r.desaturate_wheel_speeds,
                    &r.wheel_force_feedforwards_x,
                    &r.wheel_force_feedforwards_y,
                    r.drive_request_type,
                    r.steer_request_type,
                    params,
                    current_angles,
                    steer_velocities,
                );
            }
            SwerveRequest::ApplyFieldSpeeds(r) => {
                // Speeds and (field-centric) force feedforwards: perspective, then field -> robot.
                let op = r.forward_perspective == ForwardPerspective::OperatorPerspective;
                let mut vx = r.speeds.vx;
                let mut vy = r.speeds.vy;
                if op {
                    rotate(&mut vx, &mut vy, params.operator_forward_direction);
                }
                rotate(&mut vx, &mut vy, -params.heading);
                let mut fx = r.wheel_force_feedforwards_x.clone();
                let mut fy = r.wheel_force_feedforwards_y.clone();
                for i in 0..fx.len().min(fy.len()) {
                    if op {
                        rotate(&mut fx[i], &mut fy[i], params.operator_forward_direction);
                    }
                    rotate(&mut fx[i], &mut fy[i], -params.heading);
                }
                out = self.speeds(
                    discretize(
                        ChassisSpeeds {
                            vx,
                            vy,
                            omega: r.speeds.omega,
                        },
                        params.update_period,
                    ),
                    r.center_of_rotation,
                    r.desaturate_wheel_speeds,
                    &fx,
                    &fy,
                    r.drive_request_type,
                    r.steer_request_type,
                    params,
                    current_angles,
                    steer_velocities,
                );
            }
            SwerveRequest::FieldCentricFacingAngle(r) => {
                let mut face = r.target_direction;
                if r.target_direction_perspective
                    == TargetDirectionPerspective::UseForwardPerspective
                    && r.forward_perspective == ForwardPerspective::OperatorPerspective
                {
                    face += params.operator_forward_direction;
                }
                self.pid.set_gains(&r.heading_controller);
                let mut w = r.target_rate_feedforward
                    + self
                        .pid
                        .calculate(params.heading, wrap_angle(face), params.timestamp);
                if r.max_abs_rotational_rate > 0.0 {
                    w = cpp::clamp(w, -r.max_abs_rotational_rate, r.max_abs_rotational_rate);
                }
                let f = FieldCentric {
                    velocity_x: r.velocity_x,
                    velocity_y: r.velocity_y,
                    rotational_rate: w,
                    deadband: r.deadband,
                    rotational_deadband: r.rotational_deadband,
                    center_of_rotation: r.center_of_rotation,
                    drive_request_type: r.drive_request_type,
                    steer_request_type: r.steer_request_type,
                    desaturate_wheel_speeds: r.desaturate_wheel_speeds,
                    forward_perspective: r.forward_perspective,
                };
                out = self.do_field_centric(&f, params, current_angles, steer_velocities);
            }
            SwerveRequest::RobotCentricFacingAngle(r) => {
                let mut face = r.target_direction;
                if r.forward_perspective == ForwardPerspective::OperatorPerspective {
                    face += params.operator_forward_direction;
                }
                self.pid.set_gains(&r.heading_controller);
                let mut w = r.target_rate_feedforward
                    + self
                        .pid
                        .calculate(params.heading, wrap_angle(face), params.timestamp);
                if r.max_abs_rotational_rate > 0.0 {
                    w = cpp::clamp(w, -r.max_abs_rotational_rate, r.max_abs_rotational_rate);
                }
                let mut vx = r.velocity_x;
                let mut vy = r.velocity_y;
                if vx.hypot(vy) < r.deadband {
                    vx = 0.0;
                    vy = 0.0;
                }
                if w.abs() < r.rotational_deadband {
                    w = 0.0;
                }
                out = self.speeds(
                    discretize(ChassisSpeeds { vx, vy, omega: w }, params.update_period),
                    r.center_of_rotation,
                    r.desaturate_wheel_speeds,
                    &[],
                    &[],
                    r.drive_request_type,
                    r.steer_request_type,
                    params,
                    current_angles,
                    steer_velocities,
                );
            }
        }
        self.targets.resize(n, ModuleTarget::default());
        for i in 0..n {
            if out[i].apply {
                self.targets[i] = out[i].target;
            }
        }
        out
    }

    /// Compute from the sim's exact module angles and apply the requests to its TalonFxs.
    pub fn apply(
        &mut self,
        request: &SwerveRequest,
        sim: &mut SwerveSim,
        params: ControlParameters,
    ) -> Vec<ModuleCommand> {
        let mut angles = Vec::new();
        let mut rates = Vec::new();
        for i in 0..sim.module_count() {
            angles.push(sim.module_steer_angle(i));
            rates.push(sim.module_steer_rate(i));
        }
        let out = self.compute(request, &params, &angles, &rates);
        for i in 0..out.len().min(sim.module_count()) {
            if !out[i].apply {
                continue;
            }
            sim.drive_motor_mut(i).set_control(out[i].drive);
            sim.steer_motor_mut(i).set_control(out[i].steer);
        }
        out
    }
    /// Convenience: control parameters from the sim's true pose and speeds. (C++ defaults:
    /// operator_forward 0, update_period 1/250.)
    pub fn params_from(
        sim: &SwerveSim,
        timestamp: f64,
        operator_forward: f64,
        update_period: f64,
    ) -> ControlParameters {
        let pose = sim.pose();
        let v = sim.robot_velocity();
        ControlParameters {
            pose_x: pose.x,
            pose_y: pose.y,
            heading: pose.yaw,
            operator_forward_direction: operator_forward,
            timestamp,
            update_period,
            current_speeds: ChassisSpeeds {
                vx: v.vx,
                vy: v.vy,
                omega: v.omega,
            },
        }
    }
    pub fn target_states(&self) -> &[ModuleTarget] {
        &self.targets
    }

    fn do_field_centric(
        &mut self,
        r: &FieldCentric,
        params: &ControlParameters,
        angles: &[f64],
        rates: &[f64],
    ) -> Vec<ModuleCommand> {
        let mut vx = r.velocity_x;
        let mut vy = r.velocity_y;
        let mut w = r.rotational_rate;
        if r.forward_perspective == ForwardPerspective::OperatorPerspective {
            rotate(&mut vx, &mut vy, params.operator_forward_direction);
        }
        if vx.hypot(vy) < r.deadband {
            vx = 0.0;
            vy = 0.0;
        }
        if w.abs() < r.rotational_deadband {
            w = 0.0;
        }
        rotate(&mut vx, &mut vy, -params.heading); // ChassisSpeeds::FromFieldRelativeSpeeds
        self.speeds(
            discretize(ChassisSpeeds { vx, vy, omega: w }, params.update_period),
            r.center_of_rotation,
            r.desaturate_wheel_speeds,
            &[],
            &[],
            r.drive_request_type,
            r.steer_request_type,
            params,
            angles,
            rates,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn speeds(
        &mut self,
        s: ChassisSpeeds,
        center: Vec2,
        desaturate_speeds: bool,
        fx: &[f64],
        fy: &[f64],
        drive: DriveRequestType,
        steer: SteerRequestType,
        params: &ControlParameters,
        angles: &[f64],
        rates: &[f64],
    ) -> Vec<ModuleCommand> {
        let n = self.c.module_positions.len();
        let mut states = vec![ModuleTarget::default(); n];
        let still = s.vx == 0.0 && s.vy == 0.0 && s.omega == 0.0;
        for i in 0..n {
            if still {
                states[i] = ModuleTarget {
                    speed: 0.0,
                    angle: self.last_headings[i],
                };
                continue;
            }
            let x = self.c.module_positions[i][0] - center[0];
            let y = self.c.module_positions[i][1] - center[1];
            let mx = s.vx - s.omega * y;
            let my = s.vy + s.omega * x;
            states[i] = ModuleTarget {
                speed: mx.hypot(my),
                angle: my.atan2(mx),
            };
            self.last_headings[i] = states[i].angle;
        }
        if desaturate_speeds && self.c.speed_at_12_volts > 0.0 {
            desaturate(&mut states, self.c.speed_at_12_volts);
        }
        let mut out = vec![ModuleCommand::default(); n];
        for i in 0..n {
            out[i] = self.module(
                i,
                states[i],
                if i < fx.len() { fx[i] } else { 0.0 },
                if i < fy.len() { fy[i] } else { 0.0 },
                drive,
                steer,
                params.update_period,
                angles[i],
                rates[i],
            );
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn module(
        &mut self,
        i: usize,
        state: ModuleTarget,
        force_x: f64,
        force_y: f64,
        drive: DriveRequestType,
        steer: SteerRequestType,
        update_period: f64,
        current_angle: f64,
        steer_rate: f64,
    ) -> ModuleCommand {
        let c = &self.c;
        let mut cmd = ModuleCommand {
            apply: true,
            ..ModuleCommand::default()
        };
        let opt = optimize(state, current_angle);
        cmd.target = opt;
        let rotations_per_meter = c.drive_gearing / (2.0 * PI * c.wheel_radius);
        let mut velocity = opt.speed * rotations_per_meter;
        // ApplyVelocityCorrections: cosine compensation, then coupling.
        velocity *= cpp::max(0.0, (opt.angle - current_angle).cos());
        velocity += steer_rate / (2.0 * PI) * c.coupling_ratio;
        // Wheel force feedforward along the module direction.
        let force = force_x * opt.angle.cos() + force_y * opt.angle.sin();
        let motor_torque = force * c.wheel_radius / c.drive_gearing;
        let torque_current = motor_torque / c.drive_motor.kt();
        let ff_volts = torque_current / c.drive_motor.stall_current * 12.0;
        let torque_drive = c.drive_closed_loop_output == ClosedLoopOutputType::TorqueCurrentFOC;
        if drive == DriveRequestType::OpenLoopVoltage {
            let speed = velocity / rotations_per_meter;
            cmd.drive = VoltageOut {
                volts: speed / c.speed_at_12_volts * 12.0 + ff_volts,
                enable_foc: c.enable_foc,
                ..VoltageOut::default()
            }
            .into();
        } else if torque_drive {
            cmd.drive = VelocityTorqueCurrentFOC {
                velocity,
                acceleration: 0.0,
                feed_forward: torque_current,
                slot: 0,
                ..VelocityTorqueCurrentFOC::default()
            }
            .into();
        } else {
            cmd.drive = VelocityVoltage {
                velocity,
                acceleration: 0.0,
                feed_forward: ff_volts,
                slot: 0,
                enable_foc: c.enable_foc,
                ..VelocityVoltage::default()
            }
            .into();
        }
        let target_rot = opt.angle / (2.0 * PI);
        let mut steer_velocity = 0.0;
        if update_period > 0.0 && !self.last_targets[i].is_nan() {
            let mut delta = opt.angle - self.last_targets[i];
            delta -= PI * (delta / PI + 0.5).floor(); // ignore 180-degree flips
            steer_velocity = delta / update_period / (2.0 * PI);
        }
        self.last_targets[i] = opt.angle;
        let torque_steer = c.steer_closed_loop_output == ClosedLoopOutputType::TorqueCurrentFOC;
        cmd.steer = if steer == SteerRequestType::MotionMagicExpo {
            if torque_steer {
                MotionMagicExpoTorqueCurrentFOC {
                    position: target_rot,
                    ..Default::default()
                }
                .into()
            } else {
                MotionMagicExpoVoltage {
                    position: target_rot,
                    enable_foc: c.enable_foc,
                    ..Default::default()
                }
                .into()
            }
        } else if torque_steer {
            PositionTorqueCurrentFOC {
                position: target_rot,
                velocity: steer_velocity,
                ..Default::default()
            }
            .into()
        } else {
            PositionVoltage {
                position: target_rot,
                velocity: steer_velocity,
                enable_foc: c.enable_foc,
                ..Default::default()
            }
            .into()
        };
        cmd
    }
}

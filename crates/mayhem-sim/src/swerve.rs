//! mayhem::sim swerve drivetrain plant: a 6-DOF rigid chassis on per-wheel terrain contacts.
//! Port of `mayhem/sim/swerve.hpp`.
//!
//! Model (all world-frame SI; robot frame x forward, y left, z up):
//! - Chassis: rigid body with mass, a diagonal inertia (roll, pitch, yaw) about the centre of
//!   mass, gravity along -z. Semi-implicit Euler at an internal sub-step chosen from the
//!   stiffnesses (typically 2-4 per 1 ms step).
//! - Wheels: each module's wheel is a sphere of the wheel radius at the module location,
//!   cg_height - wheel_radius below the centre of mass. Terrain::sphere_contact gives depth and
//!   normal; the normal force is a stiff spring-damper (carpet/tread compliance), clamped >= 0,
//!   so a wheel can lift off and loads redistribute by themselves (load transfer under
//!   acceleration, a side climbing a bump, etc.).
//! - Tires: forces act in the local terrain plane. The drive direction (steer angle in the
//!   chassis) is projected onto that plane. Friction is elasto-plastic: a tangential "bristle"
//!   spring holds true static friction up to mu_s * N (a parked or X-locked robot does not
//!   creep), and above it the contact slides with a Stribeck curve
//!   mu(s) = mu_k + (mu_s - mu_k) exp(-|s| / slip_velocity) on the combined (longitudinal +
//!   lateral) slip velocity, i.e. a friction circle. The wheel's spin is integrated implicitly
//!   against the tire and motor damping, so it is stable at any sub-step.
//! - Drive: TalonFx torque * drive_gearing * drive_efficiency at the wheel; rolling resistance
//!   (rolling_resistance * N); the coupling ratio makes azimuth rotation turn the drive rotor
//!   (rotor turns = drive_gearing * wheel turns + coupling_ratio * azimuth turns) and feeds the
//!   drive torque back into the azimuth, as on a real coaxial module.
//! - Steer: azimuth inertia driven by steer TalonFx torque * steer_gearing, with tread scrub
//!   (Coulomb, mu_s * N * scrub_radius).
//! - Chassis contacts: the belly pan (a grid over the frame footprint at frame_clearance_m) and
//!   the bumpers (their bottom and top edges) are sampled against the Terrain with penalty
//!   springs and sliding friction, so a robot can scrape or high-centre ("beach") on a crest
//!   with its wheels unloaded, or catch its bumper on a ramp face. The bumper rectangle is also
//!   collided with Obstacles (walls and prisms whose height range overlaps the robot), with
//!   penalty spring-dampers and Coulomb friction; ContactEvents record each obstacle touched.
//! - Appendages: boxes fixed to the chassis outside the bumpers (a deployed intake, an arm over
//!   the side) collide with the same Obstacles in the same way while enabled, at their own height
//!   range; their ContactEvents carry the appendage's name in `part`. The robot code moves or
//!   disables them as the mechanism moves (set_appendage). They do not touch the terrain or other
//!   robots.
//!
//! Motors: drive_motor(i) / steer_motor(i) are TalonFx emulators that the plant steps once per
//! step() (the 1 kHz device rate) and samples between sub-steps with TalonFx::torque_at. Their
//! "device frame" is the plant frame: positive drive rolls the wheel forward along its steer
//! angle, positive steer turns the azimuth counter-clockwise (seen from above). Configure them
//! as on the robot; for Phoenix's FusedCANcoder steer set rotor_to_sensor_ratio = steer_gearing so
//! steer mechanism units are azimuth rotations (see swerve_requests).
//!
//! Pose conventions: pose()/pose3() report the robot origin (frame centre at floor level,
//! AdvantageScope's robot origin) rather than the centre of mass. Roll/pitch/yaw follow WPILib's
//! Rotation3d (right-handed about x, y, z; positive pitch = nose down).

use crate::cpp;
use crate::field::{
    geometry, ContactEvent, Obstacles, OrientedBox, Penetration, SurfaceContact, Terrain, Vec2,
    Vec3,
};
use crate::mechanisms::{detail, GRAVITY};
use crate::motor::{DcMotor, PI};
use crate::talonfx::TalonFx;

#[derive(Clone, Debug, PartialEq)]
pub struct SwerveParams {
    pub mass_kg: f64,
    /// yaw inertia about the centre of mass
    pub moi_kg_m2: f64,
    /// centre of mass above the floor
    pub cg_height_m: f64,
    /// robot frame, from the frame centre
    pub module_positions: Vec<[f64; 2]>,
    pub wheel_radius: f64,
    pub drive_gearing: f64,
    pub steer_gearing: f64,
    pub coupling_ratio: f64,
    pub drive_motor: DcMotor,
    pub steer_motor: DcMotor,
    /// kg*m^2 at the wheel: wheel + reflected drive rotor
    pub wheel_inertia: f64,
    /// kg*m^2 at the azimuth: module + reflected steer rotor
    pub steer_inertia: f64,
    pub mu_static: f64,
    pub mu_kinetic: f64,
    /// m/s, Stribeck decay
    pub slip_velocity: f64,
    pub rolling_resistance: f64,
    pub drive_efficiency: f64,
    pub bumper_length_x: f64,
    pub bumper_length_y: f64,
    // Beyond the required set (0 means "derive a default"):
    /// FOC curves; stall_current 0 = same as above
    pub drive_motor_foc: DcMotor,
    pub steer_motor_foc: DcMotor,
    /// centre of mass offset from the frame centre
    pub com_x: f64,
    pub com_y: f64,
    /// 0: solid box of the bumper footprint
    pub roll_moi_kg_m2: f64,
    pub pitch_moi_kg_m2: f64,
    /// belly-pan footprint; 0: bumpers - 0.15 m
    pub frame_length_x: f64,
    pub frame_length_y: f64,
    /// belly pan above the wheel contact plane
    pub frame_clearance_m: f64,
    pub bumper_bottom_m: f64,
    pub bumper_top_m: f64,
    pub robot_height_m: f64,
    /// N/m per wheel (carpet + tread)
    pub tire_normal_stiffness: f64,
    pub tire_normal_damping_ratio: f64,
    /// N/m per wheel, static-friction bristle
    pub tire_tangential_stiffness: f64,
    /// m, tread scrub torque arm when steering
    pub scrub_radius: f64,
    /// N/m per belly-pan / bumper sample
    pub frame_point_stiffness: f64,
    /// belly pan (aluminium/polycarbonate) on carpet/HDPE
    pub frame_friction: f64,
    /// vs obstacles
    pub bumper_stiffness: f64,
    pub bumper_damping_ratio: f64,
    pub bumper_friction: f64,
    pub frame_samples_x: i32,
    pub frame_samples_y: i32,
    /// belly pan carries > this share of the weight, or
    pub beached_frame_fraction: f64,
    /// wheels carry < this share while the frame touches,
    pub beached_wheel_fraction: f64,
    /// for longer than this: beached()
    pub beached_time_s: f64,
}

impl Default for SwerveParams {
    fn default() -> Self {
        Self {
            mass_kg: 60.0,
            moi_kg_m2: 6.0,
            cg_height_m: 0.2,
            module_positions: Vec::new(),
            wheel_radius: 0.0508,
            drive_gearing: 6.75,
            steer_gearing: 150.0 / 7.0,
            coupling_ratio: 0.0,
            drive_motor: DcMotor::kraken_x60(),
            steer_motor: DcMotor::kraken_x60(),
            wheel_inertia: 0.004,
            steer_inertia: 0.004,
            mu_static: 1.2,
            mu_kinetic: 1.0,
            slip_velocity: 0.05,
            rolling_resistance: 0.01,
            drive_efficiency: 0.97,
            bumper_length_x: 0.9,
            bumper_length_y: 0.9,
            drive_motor_foc: DcMotor::default(),
            steer_motor_foc: DcMotor::default(),
            com_x: 0.0,
            com_y: 0.0,
            roll_moi_kg_m2: 0.0,
            pitch_moi_kg_m2: 0.0,
            frame_length_x: 0.0,
            frame_length_y: 0.0,
            frame_clearance_m: 0.041,
            bumper_bottom_m: 0.04,
            bumper_top_m: 0.17,
            robot_height_m: 0.6,
            tire_normal_stiffness: 2e5,
            tire_normal_damping_ratio: 0.6,
            tire_tangential_stiffness: 1e5,
            scrub_radius: 0.01,
            frame_point_stiffness: 1e5,
            frame_friction: 0.3,
            bumper_stiffness: 1e6,
            bumper_damping_ratio: 0.4,
            bumper_friction: 0.4,
            frame_samples_x: 5,
            frame_samples_y: 5,
            beached_frame_fraction: 0.25,
            beached_wheel_fraction: 0.5,
            beached_time_s: 0.2,
        }
    }
}

/// A box fixed to the chassis outside the bumpers (a deployed intake, an arm over the side): robot
/// frame from the frame centre (x forward, y left), heights above the robot origin (the floor).
/// Collided with Obstacles like the bumpers while enabled.
#[derive(Clone, Debug, PartialEq)]
pub struct Appendage {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_min: f64,
    pub z_max: f64,
    pub enabled: bool,
}

impl Default for Appendage {
    fn default() -> Self {
        Self {
            name: String::new(),
            x_min: 0.0,
            x_max: 0.0,
            y_min: 0.0,
            y_max: 0.0,
            z_min: 0.0,
            z_max: 0.0,
            enabled: true,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose2 {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ChassisVelocity {
    pub vx: f64,
    pub vy: f64,
    pub omega: f64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

/// Small 3-vector, 3x3 matrix and quaternion helpers (C++ namespace `mayhem::sim::vec`).
pub mod vec {
    use crate::field::Vec3;

    #[inline]
    pub fn add(a: Vec3, b: Vec3) -> Vec3 {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
    }
    #[inline]
    pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
        [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
    }
    #[inline]
    pub fn scale(a: Vec3, s: f64) -> Vec3 {
        [a[0] * s, a[1] * s, a[2] * s]
    }
    #[inline]
    pub fn dot(a: Vec3, b: Vec3) -> f64 {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }
    #[inline]
    pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }
    #[inline]
    pub fn norm(a: Vec3) -> f64 {
        dot(a, a).sqrt()
    }
    /// Row-major 3x3.
    pub type Mat3 = [f64; 9];
    #[inline]
    pub fn mul(m: &Mat3, v: Vec3) -> Vec3 {
        [
            m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
            m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
            m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
        ]
    }
    #[inline]
    pub fn mul_t(m: &Mat3, v: Vec3) -> Vec3 {
        [
            m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
            m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
            m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
        ]
    }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Quat {
        pub w: f64,
        pub x: f64,
        pub y: f64,
        pub z: f64,
    }
    impl Default for Quat {
        fn default() -> Self {
            Self {
                w: 1.0,
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }
        }
    }
    pub fn to_matrix(q: &Quat) -> Mat3 {
        let (w, x, y, z) = (q.w, q.x, q.y, q.z);
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ]
    }
    /// q from WPILib-style roll, pitch, yaw (R = Rz(yaw) Ry(pitch) Rx(roll)).
    pub fn from_euler(roll: f64, pitch: f64, yaw: f64) -> Quat {
        let cr = (roll / 2.0).cos();
        let sr = (roll / 2.0).sin();
        let cp = (pitch / 2.0).cos();
        let sp = (pitch / 2.0).sin();
        let cy = (yaw / 2.0).cos();
        let sy = (yaw / 2.0).sin();
        Quat {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
    }
    /// Integrate a world-frame angular velocity over dt (exact rotation of |w| dt).
    pub fn integrate(q: &Quat, w: Vec3, dt: f64) -> Quat {
        let angle = norm(w) * dt;
        if angle < 1e-15 {
            return *q;
        }
        let s = (angle / 2.0).sin() / norm(w);
        let d = Quat {
            w: (angle / 2.0).cos(),
            x: w[0] * s,
            y: w[1] * s,
            z: w[2] * s,
        };
        let r = Quat {
            w: d.w * q.w - d.x * q.x - d.y * q.y - d.z * q.z,
            x: d.w * q.x + d.x * q.w + d.y * q.z - d.z * q.y,
            y: d.w * q.y - d.x * q.z + d.y * q.w + d.z * q.x,
            z: d.w * q.z + d.x * q.y - d.y * q.x + d.z * q.w,
        };
        let n = (r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z).sqrt();
        Quat {
            w: r.w / n,
            x: r.x / n,
            y: r.y / n,
            z: r.z / n,
        }
    }
}

use vec::{Mat3, Quat};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModuleState {
    /// rad (continuous, robot frame)
    pub steer_angle: f64,
    /// rad/s
    pub steer_rate: f64,
    /// rad
    pub wheel_angle: f64,
    /// rad/s
    pub wheel_speed: f64,
    /// N
    pub normal_force: f64,
    pub in_contact: bool,
    /// m/s, contact point vs tread
    pub slip_longitudinal: f64,
    pub slip_lateral: f64,
    pub sliding: bool,
    /// world
    pub contact_point: Vec3,
    pub force: Vec3,
}

#[derive(Clone, Debug)]
struct Mod {
    drive: TalonFx,
    steer: TalonFx,
    state: ModuleState,
    /// static-friction bristle displacement (world, in the contact plane)
    anchor: Vec3,
}

const MAX_WHEEL_LOAD: f64 = 8.0; // x weight, per wheel spring
const DEEP_OVERLAP: f64 = 0.03; // m: deeper than any real impact
const DEPENETRATION_SPEED: f64 = 0.5; // m/s: max push-out speed from a deep overlap

#[derive(Clone, Debug)]
pub struct SwerveSim {
    p: SwerveParams,
    modules: Vec<Mod>,
    /// body coordinates
    frame_samples: Vec<Vec3>,
    bumper_samples: Vec<Vec3>,
    substeps: i32,
    max_substep: f64,
    pos: Vec3,
    vel: Vec3,
    omega: Vec3,
    ext_force: Vec3,
    ext_torque: Vec3,
    prev_vel: Vec3,
    accel: Vec3,
    q: Quat,
    supply: f64,
    frame_normal: f64,
    unwrapped_yaw: f64,
    last_yaw: f64,
    time: f64,
    beached_timer: f64,
    beached: bool,
    events: Vec<ContactEvent>,
    event_keys: Vec<i32>,
    hints: Vec<Vec2>,
    appendages: Vec<Appendage>,
    appendage_hints: Vec<Vec<Vec2>>,
}

/// AddEvent: merge into the event with the same key, or add one.
fn add_event(
    events: &mut Vec<ContactEvent>,
    event_keys: &mut Vec<i32>,
    key: i32,
    name: &str,
    impulse: f64,
    at: Vec3,
    part: &str,
) {
    for i in 0..event_keys.len() {
        if event_keys[i] == key {
            events[i].impulse += impulse;
            events[i].x = at[0];
            events[i].y = at[1];
            events[i].z = at[2];
            return;
        }
    }
    event_keys.push(key);
    events.push(ContactEvent {
        name: name.to_string(),
        impulse,
        x: at[0],
        y: at[1],
        z: at[2],
        part: part.to_string(),
    });
}

impl SwerveSim {
    /// Panics if params.module_positions is empty (C++ throws std::invalid_argument).
    pub fn new(params: SwerveParams) -> Self {
        let mut p = params;
        if p.module_positions.is_empty() {
            panic!("SwerveParams.modulePositions is empty");
        }
        if p.drive_motor_foc.stall_current <= 0.0 {
            p.drive_motor_foc = p.drive_motor;
        }
        if p.steer_motor_foc.stall_current <= 0.0 {
            p.steer_motor_foc = p.steer_motor;
        }
        let lx = p.bumper_length_x;
        let ly = p.bumper_length_y;
        let h = cpp::max(p.robot_height_m, 2.0 * p.cg_height_m);
        if p.roll_moi_kg_m2 <= 0.0 {
            p.roll_moi_kg_m2 = p.mass_kg * (ly * ly + h * h) / 12.0;
        }
        if p.pitch_moi_kg_m2 <= 0.0 {
            p.pitch_moi_kg_m2 = p.mass_kg * (lx * lx + h * h) / 12.0;
        }
        if p.frame_length_x <= 0.0 {
            p.frame_length_x = cpp::max(0.1, lx - 0.15);
        }
        if p.frame_length_y <= 0.0 {
            p.frame_length_y = cpp::max(0.1, ly - 0.15);
        }
        let modules = (0..p.module_positions.len())
            .map(|_| Mod {
                drive: TalonFx::with_curves(p.drive_motor, p.drive_motor_foc, Default::default()),
                steer: TalonFx::with_curves(p.steer_motor, p.steer_motor_foc, Default::default()),
                state: ModuleState::default(),
                anchor: [0.0; 3],
            })
            .collect();
        let mut s = Self {
            p,
            modules,
            frame_samples: Vec::new(),
            bumper_samples: Vec::new(),
            substeps: 2,
            max_substep: 0.0005,
            pos: [0.0; 3],
            vel: [0.0; 3],
            omega: [0.0; 3],
            ext_force: [0.0; 3],
            ext_torque: [0.0; 3],
            prev_vel: [0.0; 3],
            accel: [0.0; 3],
            q: Quat::default(),
            supply: 0.0,
            frame_normal: 0.0,
            unwrapped_yaw: 0.0,
            last_yaw: 0.0,
            time: 0.0,
            beached_timer: 0.0,
            beached: false,
            events: Vec::new(),
            event_keys: Vec::new(),
            hints: Vec::new(),
            appendages: Vec::new(),
            appendage_hints: Vec::new(),
        };
        s.build_samples();
        s.choose_substeps();
        s.set_pose(0.0, 0.0, 0.0, None);
        s
    }

    pub fn params(&self) -> &SwerveParams {
        &self.p
    }
    pub fn module_count(&self) -> usize {
        self.modules.len()
    }
    pub fn drive_motor(&self, i: usize) -> &TalonFx {
        &self.modules[i].drive
    }
    pub fn steer_motor(&self, i: usize) -> &TalonFx {
        &self.modules[i].steer
    }
    pub fn drive_motor_mut(&mut self, i: usize) -> &mut TalonFx {
        &mut self.modules[i].drive
    }
    pub fn steer_motor_mut(&mut self, i: usize) -> &mut TalonFx {
        &mut self.modules[i].steer
    }
    /// Internal sub-steps per 1 ms (the sub-step length is fixed; longer steps use more).
    pub fn substeps(&self) -> i32 {
        self.substeps
    }

    /// Teleport to (x, y, yaw) at rest, seated on the terrain: roll and pitch come from a plane
    /// fitted through the terrain heights under the wheels.
    pub fn set_pose(&mut self, x: f64, y: f64, yaw: f64, terrain: Option<&Terrain>) {
        // plane z = ground + slope_x * u + slope_y * v (robot frame)
        let mut ground = 0.0;
        let mut slope_x = 0.0;
        let mut slope_y = 0.0;
        if let Some(terrain) = terrain {
            // Least squares over the module contact points (u, v robot frame).
            let c = yaw.cos();
            let s = yaw.sin();
            let mut a = [[0.0f64; 3]; 3];
            let mut b = [0.0f64; 3];
            for m in &self.p.module_positions {
                let u = m[0];
                let v = m[1];
                let h = terrain.height(x + c * u - s * v, y + s * u + c * v);
                let row = [1.0, u, v];
                for i in 0..3 {
                    b[i] += row[i] * h;
                    for j in 0..3 {
                        a[i][j] += row[i] * row[j];
                    }
                }
            }
            let mut sol = [0.0; 3];
            if solve3(&a, &b, &mut sol) {
                ground = sol[0];
                slope_x = sol[1];
                slope_y = sol[2];
            } else {
                ground = terrain.height(x, y);
            }
        }
        // Nose up (slope_x > 0) is negative pitch; left side up (slope_y > 0) is positive roll.
        let pitch = -slope_x.atan();
        let roll = (slope_y * slope_x.atan().cos()).atan();
        self.q = vec::from_euler(roll, pitch, yaw);
        let sag =
            self.p.mass_kg * GRAVITY / (self.p.tire_normal_stiffness * self.modules.len() as f64);
        let r = vec::to_matrix(&self.q);
        self.pos = vec::add(
            [x, y, ground - sag],
            vec::mul(&r, [self.p.com_x, self.p.com_y, self.p.cg_height_m]),
        );
        self.vel = [0.0; 3];
        self.omega = [0.0; 3];
        for m in &mut self.modules {
            m.state.wheel_speed = 0.0;
            m.state.steer_rate = 0.0;
            m.anchor = [0.0, 0.0, 0.0];
        }
        self.unwrapped_yaw = yaw;
        self.last_yaw = yaw;
        self.prev_vel = self.vel;
        self.accel = [0.0, 0.0, 0.0];
        self.beached_timer = 0.0;
        self.beached = false;
    }
    /// Set the chassis velocity (field vx, vy in m/s, yaw rate), e.g. to start a test moving.
    pub fn set_velocity(&mut self, vx: f64, vy: f64, omega: f64) {
        self.vel = [vx, vy, 0.0];
        self.omega = [0.0, 0.0, omega];
    }
    /// Height of the robot's top above its floor reference (for overhead obstacles).
    pub fn set_robot_height(&mut self, meters: f64) {
        self.p.robot_height_m = meters;
    }
    pub fn robot_height(&self) -> f64 {
        self.p.robot_height_m
    }

    /// Adds a box outside the bumpers that collides with Obstacles (see Appendage). Returns its index.
    pub fn add_appendage(&mut self, a: Appendage) -> i32 {
        self.appendages.push(a);
        self.appendage_hints.push(Vec::new());
        self.appendages.len() as i32 - 1
    }
    /// Moves, resizes, enables or disables appendage i (e.g. each loop from a pivot's angle). The name stays.
    #[allow(clippy::too_many_arguments)]
    pub fn set_appendage(
        &mut self,
        i: i32,
        x_min: f64,
        x_max: f64,
        y_min: f64,
        y_max: f64,
        z_min: f64,
        z_max: f64,
        enabled: bool,
    ) {
        let a = &mut self.appendages[i as usize];
        a.x_min = x_min;
        a.x_max = x_max;
        a.y_min = y_min;
        a.y_max = y_max;
        a.z_min = z_min;
        a.z_max = z_max;
        a.enabled = enabled;
    }
    pub fn get_appendage(&self, i: i32) -> &Appendage {
        &self.appendages[i as usize]
    }
    pub fn appendage_count(&self) -> usize {
        self.appendages.len()
    }

    /// Force (N) at a world point (z = centre-of-mass height), applied during the next step.
    pub fn apply_external_force(&mut self, fx: f64, fy: f64, px: f64, py: f64) {
        self.apply_external_force3(fx, fy, 0.0, px, py, self.pos[2]);
    }
    pub fn apply_external_force3(&mut self, fx: f64, fy: f64, fz: f64, px: f64, py: f64, pz: f64) {
        let f = [fx, fy, fz];
        self.ext_force = vec::add(self.ext_force, f);
        self.ext_torque = vec::add(
            self.ext_torque,
            vec::cross(vec::sub([px, py, pz], self.pos), f),
        );
    }

    /// Advance dt (typically 1 ms): steps every TalonFx once, then integrates the chassis over
    /// substeps() sub-steps. terrain/obstacles may be None (flat, open floor).
    pub fn step(
        &mut self,
        dt: f64,
        bus_voltage: f64,
        terrain: Option<&Terrain>,
        obstacles: Option<&Obstacles>,
    ) {
        self.supply = 0.0;
        let p = &self.p;
        for m in &mut self.modules {
            let s = &m.state;
            let d_rot =
                (p.drive_gearing * s.wheel_angle + p.coupling_ratio * s.steer_angle) / (2.0 * PI);
            let d_rps =
                (p.drive_gearing * s.wheel_speed + p.coupling_ratio * s.steer_rate) / (2.0 * PI);
            let s_rot = p.steer_gearing * s.steer_angle / (2.0 * PI);
            let s_rps = p.steer_gearing * s.steer_rate / (2.0 * PI);
            m.drive.step(dt, bus_voltage, d_rot, d_rps);
            m.steer.step(dt, bus_voltage, s_rot, s_rps);
            self.supply += m.drive.supply_current() + m.steer.supply_current();
        }
        self.events.clear();
        self.event_keys.clear();
        if let Some(o) = obstacles {
            if self.hints.len() != o.prisms().len() {
                self.hints = vec![[0.0, 0.0]; o.prisms().len()];
            }
        }
        // Sub-steps are at most max_substep long whatever dt is (the devices still update once per
        // call, so call at 1 ms for Phoenix-like closed loops).
        let n = 1.max((dt / self.max_substep - 1e-9).ceil() as i32);
        let h = dt / n as f64;
        for _ in 0..n {
            self.substep(h, terrain, obstacles);
        }
        self.ext_force = [0.0; 3];
        self.ext_torque = [0.0; 3];
        // Gyro yaw unwrapping, accelerometer, beaching.
        let yaw = self.pose3().yaw;
        let mut dy = yaw - self.last_yaw;
        dy -= 2.0 * PI * ((dy + PI) / (2.0 * PI)).floor();
        self.unwrapped_yaw += dy;
        self.last_yaw = yaw;
        self.accel = if dt > 0.0 {
            vec::scale(vec::sub(self.vel, self.prev_vel), 1.0 / dt)
        } else {
            [0.0, 0.0, 0.0]
        };
        self.prev_vel = self.vel;
        let weight = self.p.mass_kg * GRAVITY;
        let mut wheels = 0.0;
        for m in &self.modules {
            wheels += m.state.normal_force;
        }
        let condition = self.frame_normal > self.p.beached_frame_fraction * weight
            || (wheels < self.p.beached_wheel_fraction * weight
                && self.frame_normal > 0.05 * weight);
        self.beached_timer = if condition {
            self.beached_timer + dt
        } else {
            0.0
        };
        self.beached = self.beached_timer > self.p.beached_time_s;
        self.time += dt;
    }

    // --- Pose and motion -----------------------------------------------------------------
    /// Robot origin (frame centre at floor level) on the field, and heading.
    pub fn pose(&self) -> Pose2 {
        let p = self.pose3();
        Pose2 {
            x: p.x,
            y: p.y,
            yaw: p.yaw,
        }
    }
    pub fn pose3(&self) -> Pose3 {
        let r = vec::to_matrix(&self.q);
        let o = vec::add(
            self.pos,
            vec::mul(&r, [-self.p.com_x, -self.p.com_y, -self.p.cg_height_m]),
        );
        Pose3 {
            x: o[0],
            y: o[1],
            z: o[2],
            yaw: r[3].atan2(r[0]),
            pitch: cpp::clamp(-r[6], -1.0, 1.0).asin(),
            roll: r[7].atan2(r[8]),
        }
    }
    /// Field-relative velocity of the robot origin (vx, vy) and yaw rate.
    pub fn field_velocity(&self) -> ChassisVelocity {
        let r = vec::to_matrix(&self.q);
        let rel = vec::mul(&r, [-self.p.com_x, -self.p.com_y, -self.p.cg_height_m]);
        let v = vec::add(self.vel, vec::cross(self.omega, rel));
        ChassisVelocity {
            vx: v[0],
            vy: v[1],
            omega: self.omega[2],
        }
    }
    /// Robot-relative (vx forward, vy left, omega).
    pub fn robot_velocity(&self) -> ChassisVelocity {
        let f = self.field_velocity();
        let yaw = self.pose3().yaw;
        let c = yaw.cos();
        let s = yaw.sin();
        ChassisVelocity {
            vx: c * f.vx + s * f.vy,
            vy: -s * f.vx + c * f.vy,
            omega: f.omega,
        }
    }
    pub fn center_of_mass(&self) -> Vec3 {
        self.pos
    }
    pub fn linear_velocity(&self) -> Vec3 {
        self.vel
    }
    /// world frame
    pub fn angular_velocity(&self) -> Vec3 {
        self.omega
    }
    /// world frame, finite difference per step
    pub fn acceleration(&self) -> Vec3 {
        self.accel
    }
    pub fn time(&self) -> f64 {
        self.time
    }

    // --- Gyro (Pigeon2-like) -----------------------------------------------------------------
    /// Continuous (unwrapped) yaw, like Pigeon2 GetYaw (radians here).
    pub fn gyro_yaw(&self) -> f64 {
        self.unwrapped_yaw
    }
    pub fn gyro_pitch(&self) -> f64 {
        self.pose3().pitch
    }
    pub fn gyro_roll(&self) -> f64 {
        self.pose3().roll
    }
    /// Body-frame angular rates (roll rate about x, pitch rate about y, yaw rate about z), rad/s.
    pub fn gyro_rates(&self) -> Vec3 {
        vec::mul_t(&vec::to_matrix(&self.q), self.omega)
    }
    /// World-frame yaw rate (Pigeon2 AngularVelocityZWorld), rad/s.
    pub fn gyro_yaw_rate_world(&self) -> f64 {
        self.omega[2]
    }

    // --- Modules -----------------------------------------------------------------------------
    pub fn module(&self, i: usize) -> &ModuleState {
        &self.modules[i].state
    }
    pub fn module_drive_position(&self, i: usize) -> f64 {
        self.modules[i].state.wheel_angle * self.p.wheel_radius
    }
    pub fn module_drive_velocity(&self, i: usize) -> f64 {
        self.modules[i].state.wheel_speed * self.p.wheel_radius
    }
    pub fn module_steer_angle(&self, i: usize) -> f64 {
        self.modules[i].state.steer_angle
    }
    pub fn module_steer_rate(&self, i: usize) -> f64 {
        self.modules[i].state.steer_rate
    }
    pub fn module_normal_force(&self, i: usize) -> f64 {
        self.modules[i].state.normal_force
    }
    pub fn module_in_contact(&self, i: usize) -> bool {
        self.modules[i].state.in_contact
    }
    /// Magnitude of the tread slip velocity (m/s).
    pub fn module_slip(&self, i: usize) -> f64 {
        let s = &self.modules[i].state;
        s.slip_longitudinal.hypot(s.slip_lateral)
    }
    /// Set a module's azimuth (rad, robot frame), e.g. to match an absolute encoder offset.
    pub fn set_module_angle(&mut self, i: usize, radians: f64) {
        self.modules[i].state.steer_angle = radians;
        self.modules[i].state.steer_rate = 0.0;
    }

    // --- Contacts, electrical, state flags --------------------------------------------------
    pub fn total_supply_current(&self) -> f64 {
        self.supply
    }
    pub fn contacts(&self) -> &[ContactEvent] {
        &self.events
    }
    /// Total normal force on the belly pan and bumpers from the terrain (N), last sub-step.
    pub fn frame_contact_force(&self) -> f64 {
        self.frame_normal
    }
    pub fn frame_in_contact(&self) -> bool {
        self.frame_normal > 0.0
    }
    /// High-centred: the frame carries the robot instead of the wheels for > beached_time_s.
    pub fn beached(&self) -> bool {
        self.beached
    }
    pub fn high_centered(&self) -> bool {
        self.beached
    }
    /// Angle between the robot's up axis and world up (rad).
    pub fn tilt_angle(&self) -> f64 {
        cpp::clamp(vec::to_matrix(&self.q)[8], -1.0, 1.0).acos()
    }
    /// Signed distance (m) from the centre of mass, projected along gravity, to the edge of the
    /// support polygon of wheels in contact (negative: outside, the robot is tipping).
    pub fn support_margin(&self) -> f64 {
        let mut pts = Vec::new();
        for m in &self.modules {
            if m.state.in_contact {
                pts.push([m.state.contact_point[0], m.state.contact_point[1]]);
            }
        }
        if pts.len() < 3 {
            return -1.0;
        }
        let hull = hull(pts);
        if hull.len() < 3 {
            return -1.0;
        }
        let mut margin = 1e300;
        for i in 0..hull.len() {
            let a = hull[i];
            let b = hull[(i + 1) % hull.len()];
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if len < 1e-9 {
                continue;
            }
            margin = cpp::min(
                margin,
                geometry::cross(
                    [b[0] - a[0], b[1] - a[1]],
                    [self.pos[0] - a[0], self.pos[1] - a[1]],
                ) / len,
            );
        }
        margin
    }
    /// Tipped over: tilted more than 60 degrees.
    pub fn tipped_over(&self) -> bool {
        self.tilt_angle() > PI / 3.0
    }

    fn build_samples(&mut self) {
        let p = &self.p;
        let z_frame = -p.cg_height_m + p.frame_clearance_m;
        let nx = 2.max(p.frame_samples_x);
        let ny = 2.max(p.frame_samples_y);
        for i in 0..nx {
            for j in 0..ny {
                self.frame_samples.push([
                    -p.com_x + p.frame_length_x * (i as f64 / (nx - 1) as f64 - 0.5),
                    -p.com_y + p.frame_length_y * (j as f64 / (ny - 1) as f64 - 0.5),
                    z_frame,
                ]);
            }
        }
        // Bumper perimeter, bottom and top edges, about every 10 cm.
        let hx = p.bumper_length_x / 2.0;
        let hy = p.bumper_length_y / 2.0;
        for z in [p.bumper_bottom_m, p.bumper_top_m] {
            let bz = -p.cg_height_m + z;
            let sx = 2.max((p.bumper_length_x / 0.1).ceil() as i32);
            let sy = 2.max((p.bumper_length_y / 0.1).ceil() as i32);
            for i in 0..=sx {
                let x = -hx + p.bumper_length_x * i as f64 / sx as f64;
                self.bumper_samples.push([x - p.com_x, -hy - p.com_y, bz]);
                self.bumper_samples.push([x - p.com_x, hy - p.com_y, bz]);
            }
            for j in 1..sy {
                let y = -hy + p.bumper_length_y * j as f64 / sy as f64;
                self.bumper_samples.push([-hx - p.com_x, y - p.com_y, bz]);
                self.bumper_samples.push([hx - p.com_x, y - p.com_y, bz]);
            }
        }
    }

    fn choose_substeps(&mut self) {
        // Keep h * (fastest explicit rate) small for: tire bristles + damping on the chassis
        // (translation and yaw), wheel/frame/bumper springs.
        let p = &self.p;
        let n = self.modules.len() as f64;
        let mut r_max2 = 0.0;
        for m in &p.module_positions {
            r_max2 = cpp::max(r_max2, m[0] * m[0] + m[1] * m[1]);
        }
        let per_wheel_mass = p.mass_kg / n;
        let ct = 2.0 * 0.5 * (p.tire_tangential_stiffness * per_wheel_mass).sqrt();
        let rate = n * ct * cpp::max(1.0 / p.mass_kg, r_max2 / p.moi_kg_m2);
        let w_spring = (cpp::max_of(&[
            n * p.tire_normal_stiffness,
            n * p.tire_tangential_stiffness * cpp::max(1.0, r_max2 * p.mass_kg / p.moi_kg_m2),
            p.bumper_stiffness,
            9.0 * p.frame_point_stiffness,
        ]) / p.mass_kg)
            .sqrt();
        let dt = 0.001;
        let a = (dt * rate / 0.25).ceil() as i32;
        let b = (dt * w_spring / 0.15).ceil() as i32;
        self.substeps = cpp::clamp_i32(a.max(b).max(2), 2, 20);
        self.max_substep = dt / self.substeps as f64;
    }

    fn substep(&mut self, h: f64, terrain: Option<&Terrain>, obstacles: Option<&Obstacles>) {
        use vec::{add, cross, dot, mul, mul_t, norm, scale, sub};
        let r: Mat3 = vec::to_matrix(&self.q);
        let mut force = add([0.0, 0.0, -self.p.mass_kg * GRAVITY], self.ext_force);
        let mut torque = self.ext_torque;
        let n = self.modules.len() as f64;
        let per_wheel_mass = self.p.mass_kg / n;
        let weight = self.p.mass_kg * GRAVITY;
        let kn = self.p.tire_normal_stiffness;
        let cn = 2.0 * self.p.tire_normal_damping_ratio * (kn * per_wheel_mass).sqrt();
        let kt = self.p.tire_tangential_stiffness;
        let ct = 2.0 * 0.5 * (kt * per_wheel_mass).sqrt();
        let rr = self.p.wheel_radius;

        for i in 0..self.modules.len() {
            let p = &self.p;
            let mp = p.module_positions[i];
            let rb = [mp[0] - p.com_x, mp[1] - p.com_y, -p.cg_height_m + rr];
            let c = add(self.pos, mul(&r, rb));
            let sc = match terrain {
                Some(t) => t.sphere_contact(c[0], c[1], c[2], rr),
                None => SurfaceContact {
                    depth: rr - c[2],
                    normal: [0.0, 0.0, 1.0],
                    ..SurfaceContact::default()
                },
            };
            let nrm = sc.normal;
            let cp = sub(c, scale(nrm, rr));
            let rel = sub(cp, self.pos);
            let vcp = add(self.vel, cross(self.omega, rel));
            let mut normal = 0.0;
            // Spring capped at MAX_WHEEL_LOAD x weight so a teleport into the terrain cannot explode.
            if sc.depth > 0.0 {
                normal = cpp::clamp(
                    cpp::min(kn * sc.depth, MAX_WHEEL_LOAD * weight) - cn * dot(vcp, nrm),
                    0.0,
                    MAX_WHEEL_LOAD * weight,
                );
            }
            let m = &self.modules[i];
            let steer_angle = m.state.steer_angle;
            // Tread directions in the terrain plane.
            let heading = mul(&r, [steer_angle.cos(), steer_angle.sin(), 0.0]);
            let mut el = sub(heading, scale(nrm, dot(heading, nrm)));
            let el_len = norm(el);
            if el_len < 1e-6 {
                normal = 0.0;
            }
            el = if el_len > 1e-6 {
                scale(el, 1.0 / el_len)
            } else {
                [1.0, 0.0, 0.0]
            };
            let et = cross(nrm, el);
            let vl = dot(vcp, el);
            let vt = dot(vcp, et);
            // Drive torque at the wheel.
            let rotor_rps = (p.drive_gearing * m.state.wheel_speed
                + p.coupling_ratio * m.state.steer_rate)
                / (2.0 * PI);
            let motor_torque = m.drive.torque_at(rotor_rps);
            let eta = p.drive_efficiency;
            let g = p.drive_gearing;
            let wheel_torque = eta * g * motor_torque;
            let wheel_damping = eta * g * g * m.drive.rotor_damping();
            let rolling =
                -p.rolling_resistance * normal * rr * (m.state.wheel_speed * rr / 0.01).tanh();
            // Elasto-plastic tread contact.
            let mut zl = dot(m.anchor, el);
            let mut zt = dot(m.anchor, et);
            let mut fl = 0.0;
            let mut ft = 0.0;
            let jw = p.wheel_inertia;
            // Mu(): the Stribeck curve.
            let mu_of = |slip: f64| {
                p.mu_kinetic + (p.mu_static - p.mu_kinetic) * (-slip / p.slip_velocity).exp()
            };
            let steer_gearing = p.steer_gearing;
            let coupling = p.coupling_ratio;
            let steer_inertia = p.steer_inertia;
            let mu_static = p.mu_static;
            let scrub_radius = p.scrub_radius;
            let m = &mut self.modules[i];
            let s = &mut m.state;
            if normal <= 0.0 {
                zl = 0.0;
                zt = 0.0;
                s.wheel_speed += h * (wheel_torque + rolling) / (jw + h * wheel_damping);
                s.sliding = false;
                s.slip_longitudinal = vl - rr * s.wheel_speed;
                s.slip_lateral = vt;
            } else {
                let k = kt * h + ct;
                let sl0 = vl - rr * s.wheel_speed;
                let fl0 = -(kt * (zl + h * sl0) + ct * sl0);
                let w1 = s.wheel_speed
                    + h * (wheel_torque - rr * fl0 + rolling)
                        / (jw + h * wheel_damping + h * rr * rr * k);
                let sl = vl - rr * w1;
                fl = -(kt * (zl + h * sl) + ct * sl);
                ft = -(kt * (zt + h * vt) + ct * vt);
                let slip0 = sl0.hypot(vt);
                let fmax = mu_of(slip0) * normal;
                let fmag = fl.hypot(ft);
                if fmag <= fmax {
                    zl += h * sl;
                    zt += h * vt;
                    s.wheel_speed = w1;
                    s.sliding = false;
                    s.slip_longitudinal = sl;
                } else {
                    let (dl, dt2) = if slip0 > 1e-3 {
                        (-sl0 / slip0, -vt / slip0)
                    } else {
                        (fl / fmag, ft / fmag)
                    };
                    fl = fmax * dl;
                    ft = fmax * dt2;
                    s.wheel_speed +=
                        h * (wheel_torque - rr * fl + rolling) / (jw + h * wheel_damping);
                    zl = -fl / kt;
                    zt = -ft / kt;
                    s.sliding = true;
                    s.slip_longitudinal = vl - rr * s.wheel_speed;
                }
                s.slip_lateral = vt;
            }
            m.anchor = add(scale(el, zl), scale(et, zt));
            let fc = add(scale(nrm, normal), add(scale(el, fl), scale(et, ft)));
            force = add(force, fc);
            torque = add(torque, cross(rel, fc));
            let s = &mut m.state;
            s.wheel_angle += h * s.wheel_speed;
            s.normal_force = normal;
            s.in_contact = normal > 0.0;
            s.contact_point = cp;
            s.force = fc;
            // Azimuth.
            let steer_torque = steer_gearing
                * m.steer.torque_at(steer_gearing * s.steer_rate / (2.0 * PI))
                + coupling * motor_torque;
            let steer_damping = m.steer.rotor_damping() * steer_gearing * steer_gearing;
            detail::step_dof(
                h,
                steer_inertia,
                steer_torque,
                steer_damping,
                0.0,
                mu_static * normal * scrub_radius,
                -f64::INFINITY,
                f64::INFINITY,
                0.0,
                &mut s.steer_angle,
                &mut s.steer_rate,
            );
        }

        // Belly pan and bumper edges against the terrain.
        let kp = self.p.frame_point_stiffness;
        let cpd = 2.0 * 0.5 * (kp * self.p.mass_kg / 4.0).sqrt();
        let (pos, vel, omega) = (self.pos, self.vel, self.omega);
        let mut frame_normal = 0.0;
        let mut samples = |pts: &[Vec3], mu: f64, force: &mut Vec3, torque: &mut Vec3| {
            for b in pts {
                let w = add(pos, mul(&r, *b));
                let mut ground = 0.0;
                let mut nrm = [0.0, 0.0, 1.0];
                if let Some(t) = terrain {
                    ground = t.height(w[0], w[1]);
                    if ground > w[2] {
                        nrm = t.normal(w[0], w[1]);
                    }
                }
                let d = ground - w[2];
                if d <= 0.0 {
                    continue;
                }
                let rel = sub(w, pos);
                let vp = add(vel, cross(omega, rel));
                let vn = dot(vp, nrm);
                // Spring capped per sample; an overlap deeper than a real impact (a teleport into the
                // terrain) pushes out at no more than DEPENETRATION_SPEED.
                let mut spring = cpp::min(kp * d * nrm[2], weight);
                if d > DEEP_OVERLAP && vn > DEPENETRATION_SPEED {
                    spring = 0.0;
                }
                let fn_ = spring - cpd * vn;
                if fn_ <= 0.0 {
                    continue;
                }
                let vtan = sub(vp, scale(nrm, vn));
                let speed = norm(vtan);
                let fc = add(
                    scale(nrm, fn_),
                    scale(vtan, -mu * fn_ / (speed * speed + 1e-4).sqrt()),
                );
                *force = add(*force, fc);
                *torque = add(*torque, cross(rel, fc));
                frame_normal += fn_;
            }
        };
        samples(
            &self.frame_samples,
            self.p.frame_friction,
            &mut force,
            &mut torque,
        );
        samples(
            &self.bumper_samples,
            self.p.bumper_friction,
            &mut force,
            &mut torque,
        );
        // Roof (at the current robot height): an overturned robot rests on its top instead of sinking.
        {
            let hx = self.p.bumper_length_x / 2.0;
            let hy = self.p.bumper_length_y / 2.0;
            let z = -self.p.cg_height_m + self.p.robot_height_m;
            let mut roof = Vec::with_capacity(9);
            for sx in [-1.0, 0.0, 1.0] {
                for sy in [-1.0, 0.0, 1.0] {
                    roof.push([sx * hx - self.p.com_x, sy * hy - self.p.com_y, z]);
                }
            }
            samples(&roof, self.p.frame_friction, &mut force, &mut torque);
        }
        self.frame_normal = frame_normal;

        // Bumpers against obstacles.
        let mut depenetrate = [0.0, 0.0, 0.0];
        if let Some(obstacles) = obstacles {
            let p = &self.p;
            let origin = add(self.pos, mul(&r, [-p.com_x, -p.com_y, -p.cg_height_m]));
            let yaw = r[3].atan2(r[0]);
            let corners = OrientedBox {
                cx: origin[0],
                cy: origin[1],
                yaw,
                half_x: p.bumper_length_x / 2.0,
                half_y: p.bumper_length_y / 2.0,
            }
            .corners();
            let body: Vec<Vec2> = corners.to_vec();
            let z_lo = origin[2] + p.bumper_bottom_m;
            let z_hi = origin[2] + p.robot_height_m;
            let zc = origin[2] + 0.5 * (p.bumper_bottom_m + p.bumper_top_m);
            let kb = p.bumper_stiffness;
            let cb = 2.0 * p.bumper_damping_ratio * (kb * p.mass_kg).sqrt();
            let bumper_friction = p.bumper_friction;
            let top_of_bumper = origin[2] + p.bumper_top_m;
            let pos = self.pos;
            let omega = self.omega;
            let vel = &mut self.vel;
            let events = &mut self.events;
            let event_keys = &mut self.event_keys;
            // Obstacle forces are horizontal only (never up from an overhead structure's underside).
            // A contact acts at the middle of the height overlap (the bumpers for a wall, the robot's
            // top edge for an overhead arm) with the spring capped at 3x weight. An overlap deeper than
            // a real impact can produce (a teleport into the obstacle) is instead pushed out gently at
            // the robot out kinematically (no force, no torque) at DEPENETRATION_SPEED, and its
            // velocity into the obstacle is removed, so it always resolves without a launch.
            let mut respond = |pen: &Penetration,
                               key: i32,
                               name: &str,
                               overlap_lo: f64,
                               overlap_hi: f64,
                               part: &str,
                               force: &mut Vec3,
                               torque: &mut Vec3| {
                let at = [pen.point[0], pen.point[1], 0.5 * (overlap_lo + overlap_hi)];
                if pen.depth > DEEP_OVERLAP {
                    let push = cpp::min(pen.depth - 0.5 * DEEP_OVERLAP, DEPENETRATION_SPEED * h);
                    depenetrate[0] += push * pen.normal[0];
                    depenetrate[1] += push * pen.normal[1];
                    let v_in = vel[0] * pen.normal[0] + vel[1] * pen.normal[1];
                    if v_in < 0.0 {
                        vel[0] -= v_in * pen.normal[0];
                        vel[1] -= v_in * pen.normal[1];
                    }
                    add_event(events, event_keys, key, name, 0.0, at, part);
                    return;
                }
                let rel = sub(at, pos);
                let vp = add(*vel, cross(omega, rel));
                let vn = vp[0] * pen.normal[0] + vp[1] * pen.normal[1];
                let fn_ = cpp::min(
                    cpp::min(kb * pen.depth, 3.0 * weight) - cb * vn,
                    3.0 * weight,
                );
                if fn_ <= 0.0 {
                    return;
                }
                let t = [-pen.normal[1], pen.normal[0]];
                let vtan = vp[0] * t[0] + vp[1] * t[1];
                let ftan = -bumper_friction * fn_ * vtan / (vtan * vtan + 1e-4).sqrt();
                let fc = [
                    fn_ * pen.normal[0] + ftan * t[0],
                    fn_ * pen.normal[1] + ftan * t[1],
                    0.0,
                ];
                *force = add(*force, fc);
                *torque = add(*torque, cross(rel, fc));
                add_event(events, event_keys, key, name, fn_ * h, at, part);
            };
            for w in 0..obstacles.walls().len() {
                let pen = obstacles.body_vs_wall(&body, w);
                if pen.hit {
                    respond(
                        &pen,
                        -1 - w as i32,
                        &obstacles.walls()[w].name,
                        z_lo,
                        zc + (zc - z_lo),
                        "",
                        &mut force,
                        &mut torque,
                    );
                }
            }
            for i in 0..obstacles.prisms().len() {
                let pen = obstacles.body_vs_prism(&body, z_lo, z_hi, i, self.hints[i]);
                if pen.hit {
                    self.hints[i] = pen.normal;
                    let prism = &obstacles.prisms()[i];
                    // Reaching down to the bumpers: contact at bumper height; overhead: the overlap's middle.
                    if prism.z_min <= top_of_bumper {
                        respond(
                            &pen,
                            i as i32,
                            &prism.name,
                            z_lo,
                            zc + (zc - z_lo),
                            "",
                            &mut force,
                            &mut torque,
                        );
                    } else {
                        respond(
                            &pen,
                            i as i32,
                            &prism.name,
                            cpp::max(z_lo, prism.z_min),
                            cpp::min(z_hi, prism.z_max),
                            "",
                            &mut force,
                            &mut torque,
                        );
                    }
                } else {
                    self.hints[i] = [0.0, 0.0];
                }
            }
            // Appendages: the same contacts for each enabled box, at its own height range. Event keys
            // are offset per appendage so a bumper and an appendage on one obstacle are two events.
            let c = yaw.cos();
            let s = yaw.sin();
            for j in 0..self.appendages.len() {
                let a = &self.appendages[j];
                if !a.enabled || a.x_max <= a.x_min || a.y_max <= a.y_min || a.z_max <= a.z_min {
                    continue;
                }
                let hints = &mut self.appendage_hints[j];
                if hints.len() != obstacles.prisms().len() {
                    *hints = vec![[0.0, 0.0]; obstacles.prisms().len()];
                }
                let mut bx: Vec<Vec2> = Vec::with_capacity(4);
                for v in [
                    [a.x_max, a.y_max],
                    [a.x_min, a.y_max],
                    [a.x_min, a.y_min],
                    [a.x_max, a.y_min],
                ] {
                    // counter-clockwise
                    bx.push([
                        origin[0] + c * v[0] - s * v[1],
                        origin[1] + s * v[0] + c * v[1],
                    ]);
                }
                let lo = origin[2] + a.z_min;
                let hi = origin[2] + a.z_max;
                let base = ((j + 1) as i32) << 20;
                for w in 0..obstacles.walls().len() {
                    let pen = obstacles.body_vs_wall(&bx, w);
                    if pen.hit {
                        respond(
                            &pen,
                            base - 1 - w as i32,
                            &obstacles.walls()[w].name,
                            lo,
                            hi,
                            &a.name,
                            &mut force,
                            &mut torque,
                        );
                    }
                }
                for i in 0..obstacles.prisms().len() {
                    let pen = obstacles.body_vs_prism(&bx, lo, hi, i, hints[i]);
                    hints[i] = if pen.hit { pen.normal } else { [0.0, 0.0] };
                    if !pen.hit {
                        continue;
                    }
                    let prism = &obstacles.prisms()[i];
                    respond(
                        &pen,
                        base + i as i32,
                        &prism.name,
                        cpp::max(lo, prism.z_min),
                        cpp::min(hi, prism.z_max),
                        &a.name,
                        &mut force,
                        &mut torque,
                    );
                }
            }
        }

        // Integrate the chassis.
        {
            let len = depenetrate[0].hypot(depenetrate[1]);
            let cap = DEPENETRATION_SPEED * h;
            if len > cap {
                depenetrate = scale(depenetrate, cap / len);
            }
        }
        self.vel = add(self.vel, scale(force, h / self.p.mass_kg));
        let inv = [
            1.0 / self.p.roll_moi_kg_m2,
            1.0 / self.p.pitch_moi_kg_m2,
            1.0 / self.p.moi_kg_m2,
        ];
        let inertia = [
            self.p.roll_moi_kg_m2,
            self.p.pitch_moi_kg_m2,
            self.p.moi_kg_m2,
        ];
        let wb = mul_t(&r, self.omega);
        let lb = [inertia[0] * wb[0], inertia[1] * wb[1], inertia[2] * wb[2]];
        let tb = sub(mul_t(&r, torque), cross(wb, lb));
        let wb_new = [
            wb[0] + h * tb[0] * inv[0],
            wb[1] + h * tb[1] * inv[1],
            wb[2] + h * tb[2] * inv[2],
        ];
        self.omega = mul(&r, wb_new);
        self.pos = add(add(self.pos, scale(self.vel, h)), depenetrate);
        self.q = vec::integrate(&self.q, self.omega, h);
    }
}

fn solve3(a: &[[f64; 3]; 3], b: &[f64; 3], x: &mut [f64; 3]) -> bool {
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det.abs() < 1e-12 {
        return false;
    }
    for k in 0..3 {
        let mut m = [[0.0f64; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = if j == k { b[i] } else { a[i][j] };
            }
        }
        x[k] = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
            / det;
    }
    true
}

/// Monotone-chain convex hull (CCW). `std::sort` of `std::array<double, 2>` is lexicographic;
/// equal points are identical, so the sort's instability cannot change the result.
fn hull(mut pts: Vec<Vec2>) -> Vec<Vec2> {
    pts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut h: Vec<Vec2> = Vec::new();
    for _pass in 0..2 {
        let start = h.len();
        for p in &pts {
            while h.len() >= start + 2 && {
                let n = h.len();
                geometry::cross(
                    [h[n - 1][0] - h[n - 2][0], h[n - 1][1] - h[n - 2][1]],
                    [p[0] - h[n - 2][0], p[1] - h[n - 2][1]],
                ) <= 0.0
            } {
                h.pop();
            }
            h.push(*p);
        }
        h.pop();
        pts.reverse();
    }
    h
}

/// Bumper-to-bumper contact between two robots (penalty spring-damper with Coulomb friction, the
/// same model as obstacles). Call once per 1 ms before both robots' step; the forces are applied
/// through apply_external_force and both robots record a ContactEvent named `name_of_b` /
/// `name_of_a` only in this return value (true while touching). (C++ defaults: stiffness 1e6,
/// damping_ratio 0.4, friction 0.4.)
pub fn collide_robots(
    a: &mut SwerveSim,
    b: &mut SwerveSim,
    stiffness: f64,
    damping_ratio: f64,
    friction: f64,
) -> bool {
    let pa = a.pose3();
    let pb = b.pose3();
    let qa = a.params().clone();
    let qb = b.params().clone();
    // Height ranges must overlap (a robot on a platform can sit above another's bumpers).
    if pa.z + qa.bumper_bottom_m >= pb.z + b.robot_height()
        || pb.z + qb.bumper_bottom_m >= pa.z + a.robot_height()
    {
        return false;
    }
    let ca = OrientedBox {
        cx: pa.x,
        cy: pa.y,
        yaw: pa.yaw,
        half_x: qa.bumper_length_x / 2.0,
        half_y: qa.bumper_length_y / 2.0,
    }
    .corners();
    let cb = OrientedBox {
        cx: pb.x,
        cy: pb.y,
        yaw: pb.yaw,
        half_x: qb.bumper_length_x / 2.0,
        half_y: qb.bumper_length_y / 2.0,
    }
    .corners();
    let pen = geometry::polygons(&ca, &cb, [0.0, 0.0]);
    if !pen.hit {
        return false;
    }
    let point_velocity = |s: &SwerveSim, p: &Pose3, at: Vec2| -> Vec2 {
        let v = s.field_velocity();
        [
            v.vx - v.omega * (at[1] - p.y),
            v.vy + v.omega * (at[0] - p.x),
        ]
    };
    let va = point_velocity(a, &pa, pen.point);
    let vb = point_velocity(b, &pb, pen.point);
    let rel = [va[0] - vb[0], va[1] - vb[1]];
    let vn = rel[0] * pen.normal[0] + rel[1] * pen.normal[1];
    let reduced = qa.mass_kg * qb.mass_kg / (qa.mass_kg + qb.mass_kg);
    // Same robustness as obstacles: spring capped at 3x the lighter robot's weight; an overlap
    // deeper than a real impact (robots teleported into each other) separates at <= 0.5 m/s.
    let cap = 3.0 * cpp::min(qa.mass_kg, qb.mass_kg) * GRAVITY;
    let mut spring = cpp::min(stiffness * pen.depth, cap);
    if pen.depth > 0.03 {
        spring = if vn < 0.5 {
            cap * cpp::min(1.0, (0.5 - vn) / 0.5)
        } else {
            0.0
        };
    }
    let fn_ = cpp::min(
        spring - 2.0 * damping_ratio * (stiffness * reduced).sqrt() * vn,
        cap,
    );
    if fn_ <= 0.0 {
        return true;
    }
    let t = [-pen.normal[1], pen.normal[0]];
    let vt = rel[0] * t[0] + rel[1] * t[1];
    let ft = -friction * fn_ * vt / (vt * vt + 1e-4).sqrt();
    let fx = fn_ * pen.normal[0] + ft * t[0];
    let fy = fn_ * pen.normal[1] + ft * t[1];
    a.apply_external_force(fx, fy, pen.point[0], pen.point[1]);
    b.apply_external_force(-fx, -fy, pen.point[0], pen.point[1]);
    true
}

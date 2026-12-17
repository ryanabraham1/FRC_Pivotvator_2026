//! mayhem::sim generic 1-DOF plants: Flywheel, Arm, Elevator (and linear slides), Roller.
//! Port of `mayhem/sim/mechanisms.hpp`.
//!
//! Each plant is driven by rotor torque from one or more TalonFx and exposes the rotor position
//! (rot) and velocity (rot/s) to feed back into them:
//!
//! ```ignore
//! let tau = talon.step(dt, bus, arm.rotor_position(), arm.rotor_velocity());
//! arm.step(dt, tau, talon.rotor_damping());
//! ```
//!
//! `gearing` is rotor rotations per mechanism rotation (> 1 is a reduction). The optional third
//! argument, the motors' back-EMF damping at the rotor (N*m per rad/s, TalonFx::rotor_damping(),
//! summed over motors), is integrated implicitly so a stiff motor on a light mechanism stays
//! stable at 1 ms (pass 0 for the C++ default). Friction is implicit Coulomb (true sticking, no
//! creep) and hard stops are implicit spring-dampers (or rigid when stiffness <= 0), so nothing
//! explodes numerically. Inertias should include the motors' reflected rotor inertia
//! (J_rotor * gearing^2).
//!
//! The plants' internal state (`angle_`, `speed_`, ...) is public, as in the C++ (where it keeps
//! the structs aggregates), so they can be built with `Arm { inertia: .., ..Default::default() }`.

use crate::cpp;
use crate::motor::PI;

pub const GRAVITY: f64 = 9.80665;

pub mod detail {
    use crate::cpp;

    /// One implicit step of J dw/dt = tau + (motor damping about the current w) - viscous w -
    /// coulomb sign(w), with optional stops [lo, hi]. tau is the total torque evaluated at the
    /// current state (motor torque already contains -motor_damping * w).
    #[allow(clippy::too_many_arguments)]
    pub fn step_dof(
        dt: f64,
        inertia: f64,
        tau: f64,
        motor_damping: f64,
        viscous: f64,
        coulomb: f64,
        lo: f64,
        hi: f64,
        stiffness: f64,
        pos: &mut f64,
        vel: &mut f64,
    ) {
        let mut p = inertia * *vel + dt * (tau + motor_damping * *vel);
        let d = inertia + dt * (motor_damping + viscous);
        if coulomb > 0.0 {
            if p.abs() <= dt * coulomb {
                p = 0.0;
            } else {
                p -= (dt * coulomb).copysign(p);
            }
        }
        let mut w = p / d;
        let next = *pos + dt * w;
        if stiffness > 0.0 && (next > hi || next < lo) {
            let limit = if next > hi { hi } else { lo };
            let c = 2.0 * 0.7 * (stiffness * inertia).sqrt(); // damping ratio 0.7
            let w2 = (p - dt * stiffness * (*pos - limit)) / (d + dt * c + dt * dt * stiffness);
            let force = -stiffness * (*pos + dt * w2 - limit) - c * w2;
            // Only push away from the stop, never pull into it.
            if (limit == hi && force < 0.0) || (limit == lo && force > 0.0) {
                w = w2;
            }
        } else if stiffness <= 0.0 {
            if next > hi {
                *pos = hi;
                *vel = cpp::min(0.0, w);
                return;
            }
            if next < lo {
                *pos = lo;
                *vel = cpp::max(0.0, w);
                return;
            }
        }
        *vel = w;
        *pos += dt * w;
    }
}

/// Spinning mass, e.g. a shooter wheel. Position in rad, velocity in rad/s (mechanism).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flywheel {
    /// kg*m^2 at the flywheel
    pub inertia: f64,
    /// rotor rotations per flywheel rotation
    pub gearing: f64,
    /// N*m per rad/s at the flywheel
    pub viscous: f64,
    /// N*m at the flywheel
    pub coulomb_friction: f64,
    // Internal state.
    pub angle_: f64,
    pub speed_: f64,
}

impl Default for Flywheel {
    fn default() -> Self {
        Self {
            inertia: 0.002,
            gearing: 1.0,
            viscous: 0.0,
            coulomb_friction: 0.0,
            angle_: 0.0,
            speed_: 0.0,
        }
    }
}

impl Flywheel {
    pub fn step(&mut self, dt: f64, rotor_torque: f64, rotor_damping: f64) {
        detail::step_dof(
            dt,
            self.inertia,
            self.gearing * rotor_torque,
            rotor_damping * self.gearing * self.gearing,
            self.viscous,
            self.coulomb_friction,
            -f64::INFINITY,
            f64::INFINITY,
            0.0,
            &mut self.angle_,
            &mut self.speed_,
        );
    }
    /// Take energy out (J), e.g. a game piece leaving the wheel. Never reverses the wheel.
    pub fn remove_energy(&mut self, joules: f64) {
        let e = cpp::max(0.0, 0.5 * self.inertia * self.speed_ * self.speed_ - joules);
        self.speed_ = (2.0 * e / self.inertia).sqrt().copysign(self.speed_);
    }
    pub fn energy(&self) -> f64 {
        0.5 * self.inertia * self.speed_ * self.speed_
    }
    pub fn position(&self) -> f64 {
        self.angle_
    }
    pub fn velocity(&self) -> f64 {
        self.speed_
    }
    pub fn rotor_position(&self) -> f64 {
        self.angle_ * self.gearing / (2.0 * PI)
    }
    pub fn rotor_velocity(&self) -> f64 {
        self.speed_ * self.gearing / (2.0 * PI)
    }
    pub fn set_state(&mut self, angle_rad: f64, speed_rad_per_sec: f64) {
        self.angle_ = angle_rad;
        self.speed_ = speed_rad_per_sec;
    }
}

/// Pivoting arm. Angle in rad from horizontal, positive up, in the robot frame. Gravity acts on
/// angle + pitch_offset (set_pitch_offset: the robot's tilt in the arm's plane, positive raising
/// the arm's side), so a tilted robot changes the gravity torque.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arm {
    /// kg*m^2 about the pivot
    pub inertia: f64,
    pub gearing: f64,
    pub mass_kg: f64,
    /// pivot to centre of mass
    pub com_length_m: f64,
    pub min_angle: f64,
    pub max_angle: f64,
    /// N*m/rad; <= 0 is a rigid stop
    pub hard_stop_stiffness: f64,
    pub start_angle: f64,
    pub viscous: f64,
    pub coulomb_friction: f64,
    // Internal state.
    pub angle_: f64,
    pub speed_: f64,
    pub pitch_: f64,
    pub external_: f64,
    pub init_: bool,
}

impl Default for Arm {
    fn default() -> Self {
        Self {
            inertia: 0.1,
            gearing: 50.0,
            mass_kg: 2.0,
            com_length_m: 0.3,
            min_angle: -PI / 2.0,
            max_angle: PI / 2.0,
            hard_stop_stiffness: 0.0,
            start_angle: 0.0,
            viscous: 0.0,
            coulomb_friction: 0.0,
            angle_: 0.0,
            speed_: 0.0,
            pitch_: 0.0,
            external_: 0.0,
            init_: false,
        }
    }
}

impl Arm {
    pub fn step(&mut self, dt: f64, rotor_torque: f64, rotor_damping: f64) {
        self.init();
        let gravity =
            -self.mass_kg * GRAVITY * self.com_length_m * (self.angle_ + self.pitch_).cos();
        detail::step_dof(
            dt,
            self.inertia,
            self.gearing * rotor_torque + gravity + self.external_,
            rotor_damping * self.gearing * self.gearing,
            self.viscous,
            self.coulomb_friction,
            self.min_angle,
            self.max_angle,
            self.hard_stop_stiffness,
            &mut self.angle_,
            &mut self.speed_,
        );
    }
    pub fn set_pitch_offset(&mut self, radians: f64) {
        self.pitch_ = radians;
    }
    /// Extra torque at the pivot (N*m) applied every step until changed, e.g. a held piece.
    pub fn set_external_torque(&mut self, torque: f64) {
        self.external_ = torque;
    }
    pub fn angle(&mut self) -> f64 {
        self.init();
        self.angle_
    }
    pub fn position(&mut self) -> f64 {
        self.angle()
    }
    pub fn velocity(&self) -> f64 {
        self.speed_
    }
    pub fn rotor_position(&mut self) -> f64 {
        self.angle() * self.gearing / (2.0 * PI)
    }
    pub fn rotor_velocity(&self) -> f64 {
        self.speed_ * self.gearing / (2.0 * PI)
    }
    pub fn at_lower_stop(&mut self) -> bool {
        self.angle() <= self.min_angle + 1e-9
    }
    pub fn at_upper_stop(&mut self) -> bool {
        self.angle() >= self.max_angle - 1e-9
    }
    pub fn set_state(&mut self, angle_rad: f64, speed: f64) {
        self.angle_ = angle_rad;
        self.speed_ = speed;
        self.init_ = true;
    }
    /// Starts at start_angle (clamped to the stops) on first use.
    pub fn init(&mut self) {
        if !self.init_ {
            self.angle_ = cpp::clamp(self.start_angle, self.min_angle, self.max_angle);
            self.init_ = true;
        }
    }
}

/// Carriage on a drum or sprocket. Position in m along the travel. angle_from_horizontal (rad):
/// pi/2 is a vertical elevator, 0 a horizontal linear slide (no gravity). set_pitch_offset adds
/// the robot's tilt in the slide's plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Elevator {
    pub mass_kg: f64,
    /// m (pitch radius of the sprocket or pulley)
    pub drum_radius: f64,
    /// rotor rotations per drum rotation
    pub gearing: f64,
    /// m
    pub min: f64,
    /// m
    pub max: f64,
    pub angle_from_horizontal: f64,
    /// N/m; <= 0 is a rigid stop
    pub hard_stop_stiffness: f64,
    pub start: f64,
    /// N per m/s
    pub viscous: f64,
    /// N
    pub coulomb_friction: f64,
    // Internal state.
    pub x_: f64,
    pub v_: f64,
    pub pitch_: f64,
    pub external_: f64,
    pub init_: bool,
}

impl Default for Elevator {
    fn default() -> Self {
        Self {
            mass_kg: 5.0,
            drum_radius: 0.02,
            gearing: 10.0,
            min: 0.0,
            max: 1.0,
            angle_from_horizontal: PI / 2.0,
            hard_stop_stiffness: 0.0,
            start: 0.0,
            viscous: 0.0,
            coulomb_friction: 0.0,
            x_: 0.0,
            v_: 0.0,
            pitch_: 0.0,
            external_: 0.0,
            init_: false,
        }
    }
}

impl Elevator {
    pub fn step(&mut self, dt: f64, rotor_torque: f64, rotor_damping: f64) {
        self.init();
        let k = self.gearing / self.drum_radius; // N per rotor N*m
        let gravity = -self.mass_kg * GRAVITY * (self.angle_from_horizontal + self.pitch_).sin();
        detail::step_dof(
            dt,
            self.mass_kg,
            k * rotor_torque + gravity + self.external_,
            rotor_damping * k * k,
            self.viscous,
            self.coulomb_friction,
            self.min,
            self.max,
            self.hard_stop_stiffness,
            &mut self.x_,
            &mut self.v_,
        );
    }
    pub fn set_pitch_offset(&mut self, radians: f64) {
        self.pitch_ = radians;
    }
    pub fn set_external_force(&mut self, newtons: f64) {
        self.external_ = newtons;
    }
    pub fn position(&mut self) -> f64 {
        self.init();
        self.x_
    }
    pub fn velocity(&self) -> f64 {
        self.v_
    }
    pub fn rotor_position(&mut self) -> f64 {
        self.position() / (2.0 * PI * self.drum_radius) * self.gearing
    }
    pub fn rotor_velocity(&self) -> f64 {
        self.v_ / (2.0 * PI * self.drum_radius) * self.gearing
    }
    pub fn at_lower_stop(&mut self) -> bool {
        self.position() <= self.min + 1e-12
    }
    pub fn at_upper_stop(&mut self) -> bool {
        self.position() >= self.max - 1e-12
    }
    pub fn set_state(&mut self, position_m: f64, velocity: f64) {
        self.x_ = position_m;
        self.v_ = velocity;
        self.init_ = true;
    }
    /// Starts at `start` (clamped to the travel) on first use.
    pub fn init(&mut self) {
        if !self.init_ {
            self.x_ = cpp::clamp(self.start, self.min, self.max);
            self.init_ = true;
        }
    }
}

/// Intake/indexer roller. load_torque (N*m at the roller) resists motion like Coulomb friction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Roller {
    pub inertia: f64,
    pub gearing: f64,
    pub load_torque: f64,
    // Internal state.
    pub angle_: f64,
    pub speed_: f64,
}

impl Default for Roller {
    fn default() -> Self {
        Self {
            inertia: 0.0005,
            gearing: 3.0,
            load_torque: 0.0,
            angle_: 0.0,
            speed_: 0.0,
        }
    }
}

impl Roller {
    pub fn step(&mut self, dt: f64, rotor_torque: f64, rotor_damping: f64) {
        detail::step_dof(
            dt,
            self.inertia,
            self.gearing * rotor_torque,
            rotor_damping * self.gearing * self.gearing,
            0.0,
            self.load_torque,
            -f64::INFINITY,
            f64::INFINITY,
            0.0,
            &mut self.angle_,
            &mut self.speed_,
        );
    }
    pub fn set_load_torque(&mut self, torque: f64) {
        self.load_torque = torque;
    }
    pub fn position(&self) -> f64 {
        self.angle_
    }
    pub fn velocity(&self) -> f64 {
        self.speed_
    }
    pub fn rotor_position(&self) -> f64 {
        self.angle_ * self.gearing / (2.0 * PI)
    }
    pub fn rotor_velocity(&self) -> f64 {
        self.speed_ * self.gearing / (2.0 * PI)
    }
    /// Surface speed (m/s) of a roller of the given radius.
    pub fn surface_speed(&self, radius: f64) -> f64 {
        self.speed_ * radius
    }
    pub fn set_state(&mut self, angle_rad: f64, speed: f64) {
        self.angle_ = angle_rad;
        self.speed_ = speed;
    }
}

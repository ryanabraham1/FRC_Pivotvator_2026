//! mayhem::sim TalonFX firmware emulator. Port of `mayhem/sim/talonfx.hpp`.
//!
//! Emulates what a Phoenix 6 TalonFX does with a control request: unit conversion through
//! SensorToMechanismRatio * RotorToSensorRatio, slot gains (kP kI kD kS kV kA kG), Motion Magic
//! profiles (trapezoid, jerk-limited, Expo, velocity), peak-voltage clamps, the stator and supply
//! current limits (with SupplyCurrentLowerLimit / LowerTime), neutral brake/coast and FOC vs
//! trapezoidal motor curves, software limits and hardware limit switches (the device's own pin
//! or a remote sensor such as a CANrange). Call step() at 1 kHz (the device's closed-loop rate).
//!
//! Frames. step() takes the rotor position/velocity in the device's positive direction (what
//! Phoenix reports as RotorPosition, i.e. after Inverted) and returns the shaft torque in that
//! same direction. Wire your plant so that positive device output moves it positive: Phoenix
//! users already do this with SimState.Orientation. `inverted` therefore only matters for
//! followers, where it decides how the leader's output maps onto this motor (see Follower).
//!
//! Fidelity notes (Phoenix internals that are not documented and had to be chosen):
//! - kD acts on (reference velocity - measured velocity) in position modes and on
//!   (reference acceleration - measured acceleration) in velocity modes, so a step in the
//!   position target does not kick the output.
//! - The kI integrator resets when the request type or slot changes; the I term is clamped
//!   to the peak output so it cannot wind up without bound.
//! - Motion Magic re-plans from the current profile state every 1 ms (WPILib-equivalent
//!   trapezoid and exponential profiles); a profile starts from the measured position and
//!   velocity whenever a Motion Magic request is entered from another request type. A jerk
//!   limit uses an online jerk-limited approximation (the exact CTRE S-curve is not public).
//! - Motion Magic Expo assumes a 12 V maximum input: max velocity = 12 / kV, optionally
//!   capped by MotionMagicCruiseVelocity (implemented by scaling that maximum input).
//! - The supply limit lowers to SupplyCurrentLowerLimit after the demanded supply current
//!   has stayed at or above SupplyCurrentLimit for SupplyCurrentLowerTime, and returns to the
//!   regular limit once the demand drops below the lower limit. Regenerated current is not
//!   supply-limited.
//! - Velocity signals are noise- and latency-free (the device filters its velocity).
//! - Hardware limits: an asserted limit (or the request's LimitForward/ReverseMotion) puts the
//!   output in neutral (the configured brake/coast) whenever the demanded output (volts or amps,
//!   before the stator and supply limits) pushes in the blocked direction; output away from it
//!   is allowed. IgnoreHardwareLimits overrides both. The pin and remote states are read at each
//!   step (a remote CANrange at its own measurement rate). Autoset holds the position at the
//!   autoset value while the limit is asserted. Followers apply the leader's output and do not
//!   check their own limits.
//! - No voltage ramps or deadbands other than TorqueCurrentFOC's.
//!
//! Rust: the C++ keeps raw pointers to the leader TalonFx and to attached CanRanges; here they
//! are shared handles (`Rc<RefCell<..>>`), read (borrowed) during this device's step().

use std::cell::RefCell;
use std::rc::Rc;

use crate::canrange::CanRange;
use crate::cpp;
use crate::motor::{DcMotor, PI};

/// Gravity feedforward type (SlotGains::Gravity in C++).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Gravity {
    #[default]
    ElevatorStatic,
    ArmCosine,
}

/// kS sign source (SlotGains::StaticSign in C++).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StaticSign {
    #[default]
    VelocitySign,
    ClosedLoopSign,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SlotGains {
    pub k_p: f64,
    pub k_i: f64,
    pub k_d: f64,
    pub k_s: f64,
    pub k_v: f64,
    pub k_a: f64,
    pub k_g: f64,
    pub gravity: Gravity,
    pub static_sign: StaticSign,
    /// mechanism rotations
    pub gravity_arm_position_offset: f64,
}

/// Where a hardware limit reads its state (Phoenix ForwardLimitSourceValue / ReverseLimitSourceValue).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LimitSource {
    #[default]
    LimitSwitchPin,
    RemoteTalonFX,
    RemoteCANifier,
    RemoteCANcoder,
    RemoteCANrange,
    RemoteCANdiS1,
    RemoteCANdiS2,
    Disabled,
}

/// One direction of HardwareLimitSwitchConfigs. Phoenix 6 defaults: enabled, the device's own
/// pin, normally open (so an unwired pin never asserts; a normally-closed one always does).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HardwareLimitConfig {
    pub enable: bool,
    pub source: LimitSource,
    pub remote_sensor_id: i32,
    /// ForwardLimitTypeValue::NormallyClosed: asserted when the switch is open
    pub normally_closed: bool,
    pub autoset_position_enable: bool,
    /// mechanism rotations
    pub autoset_position_value: f64,
}

impl Default for HardwareLimitConfig {
    fn default() -> Self {
        Self {
            enable: true,
            source: LimitSource::LimitSwitchPin,
            remote_sensor_id: 0,
            normally_closed: false,
            autoset_position_enable: false,
            autoset_position_value: 0.0,
        }
    }
}

/// Neutral mode (TalonFxConfig::Neutral in C++).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Neutral {
    #[default]
    Coast,
    Brake,
}

/// Defaults are Phoenix 6 (2026) factory defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TalonFxConfig {
    pub slots: [SlotGains; 3],
    /// InvertedValue::Clockwise_Positive
    pub inverted: bool,
    pub neutral: Neutral,
    pub sensor_to_mechanism_ratio: f64,
    pub rotor_to_sensor_ratio: f64,
    pub continuous_wrap: bool,
    pub stator_limit_enable: bool,
    pub stator_limit: f64,
    pub supply_limit_enable: bool,
    pub supply_limit: f64,
    pub supply_lower_limit: f64,
    pub supply_lower_time: f64,
    pub peak_forward_voltage: f64,
    pub peak_reverse_voltage: f64,
    pub mm_cruise_velocity: f64,
    pub mm_acceleration: f64,
    pub mm_jerk: f64,
    pub mm_expo_kv: f64,
    pub mm_expo_ka: f64,
    // Beyond the required set:
    pub peak_forward_torque_current: f64,
    pub peak_reverse_torque_current: f64,
    pub peak_forward_duty_cycle: f64,
    pub peak_reverse_duty_cycle: f64,
    pub forward_soft_limit_enable: bool,
    pub reverse_soft_limit_enable: bool,
    /// mechanism rotations
    pub forward_soft_limit_threshold: f64,
    /// mechanism rotations
    pub reverse_soft_limit_threshold: f64,
    pub forward_hardware_limit: HardwareLimitConfig,
    pub reverse_hardware_limit: HardwareLimitConfig,
}

impl Default for TalonFxConfig {
    fn default() -> Self {
        Self {
            slots: [SlotGains::default(); 3],
            inverted: false,
            neutral: Neutral::Coast,
            sensor_to_mechanism_ratio: 1.0,
            rotor_to_sensor_ratio: 1.0,
            continuous_wrap: false,
            stator_limit_enable: true,
            stator_limit: 120.0,
            supply_limit_enable: true,
            supply_limit: 70.0,
            supply_lower_limit: 40.0,
            supply_lower_time: 1.0,
            peak_forward_voltage: 16.0,
            peak_reverse_voltage: -16.0,
            mm_cruise_velocity: 0.0,
            mm_acceleration: 0.0,
            mm_jerk: 0.0,
            mm_expo_kv: 0.12,
            mm_expo_ka: 0.1,
            peak_forward_torque_current: 800.0,
            peak_reverse_torque_current: -800.0,
            peak_forward_duty_cycle: 1.0,
            peak_reverse_duty_cycle: -1.0,
            forward_soft_limit_enable: false,
            reverse_soft_limit_enable: false,
            forward_soft_limit_threshold: 0.0,
            reverse_soft_limit_threshold: 0.0,
            forward_hardware_limit: HardwareLimitConfig::default(),
            reverse_hardware_limit: HardwareLimitConfig::default(),
        }
    }
}

// Control requests. Positions and velocities are mechanism units (rotations, rot/s).
// enable_foc picks the FOC motor curve (Phoenix's default is true). limit_forward_motion /
// limit_reverse_motion force that limit on; ignore_hardware_limits ignores the limit switches and
// both flags; ignore_software_limits ignores the soft limits (Phoenix's request parameters).

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NeutralOut;
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CoastOut;
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StaticBrake;

/// The limit flags every non-neutral, non-follower request carries.
macro_rules! limit_fields {
    ($(#[$m:meta])* pub struct $name:ident { $($(#[$fm:meta])* pub $f:ident : $t:ty = $d:expr),* $(,)? }) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct $name {
            $($(#[$fm])* pub $f: $t,)*
            pub limit_forward_motion: bool,
            pub limit_reverse_motion: bool,
            pub ignore_hardware_limits: bool,
            pub ignore_software_limits: bool,
        }
        impl Default for $name {
            fn default() -> Self {
                Self {
                    $($f: $d,)*
                    limit_forward_motion: false,
                    limit_reverse_motion: false,
                    ignore_hardware_limits: false,
                    ignore_software_limits: false,
                }
            }
        }
    };
}

limit_fields! { pub struct DutyCycleOut { pub output: f64 = 0.0, pub enable_foc: bool = true } }
limit_fields! { pub struct VoltageOut { pub volts: f64 = 0.0, pub enable_foc: bool = true } }
limit_fields! { pub struct TorqueCurrentFOC { pub amps: f64 = 0.0, pub max_abs_duty_cycle: f64 = 1.0, pub deadband: f64 = 0.0 } }
limit_fields! { pub struct VelocityVoltage { pub velocity: f64 = 0.0, pub acceleration: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0, pub enable_foc: bool = true } }
limit_fields! { pub struct PositionVoltage { pub position: f64 = 0.0, pub velocity: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0, pub enable_foc: bool = true } }
limit_fields! { pub struct MotionMagicVoltage { pub position: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0, pub enable_foc: bool = true } }
limit_fields! { pub struct MotionMagicExpoVoltage { pub position: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0, pub enable_foc: bool = true } }
limit_fields! { pub struct MotionMagicVelocityVoltage { pub velocity: f64 = 0.0, pub acceleration: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0, pub enable_foc: bool = true } }
// Torque-current (FOC) closed loops: gains and feed_forward are in amps.
limit_fields! { pub struct VelocityTorqueCurrentFOC { pub velocity: f64 = 0.0, pub acceleration: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0 } }
limit_fields! { pub struct PositionTorqueCurrentFOC { pub position: f64 = 0.0, pub velocity: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0 } }
limit_fields! { pub struct MotionMagicTorqueCurrentFOC { pub position: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0 } }
limit_fields! { pub struct MotionMagicExpoTorqueCurrentFOC { pub position: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0 } }
limit_fields! { pub struct MotionMagicVelocityTorqueCurrentFOC { pub velocity: f64 = 0.0, pub acceleration: f64 = 0.0, pub feed_forward: f64 = 0.0, pub slot: i32 = 0 } }

/// Followers: the caller resolves leader_id to a TalonFx and passes it to set_leader().
/// Follower: this motor's rotor turns the same raw direction as the leader's (opposed: the
/// opposite), ignoring this motor's Inverted, like Phoenix's MotorAlignmentValue.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Follower {
    pub leader_id: i32,
    pub opposed: bool,
}
/// StrictFollower: applies the leader's output in this motor's own Inverted frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StrictFollower {
    pub leader_id: i32,
}

/// `std::variant` of every request, in the C++ order (`index()` is the variant index).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlRequest {
    NeutralOut(NeutralOut),
    CoastOut(CoastOut),
    StaticBrake(StaticBrake),
    DutyCycleOut(DutyCycleOut),
    VoltageOut(VoltageOut),
    TorqueCurrentFOC(TorqueCurrentFOC),
    VelocityVoltage(VelocityVoltage),
    PositionVoltage(PositionVoltage),
    MotionMagicVoltage(MotionMagicVoltage),
    MotionMagicExpoVoltage(MotionMagicExpoVoltage),
    MotionMagicVelocityVoltage(MotionMagicVelocityVoltage),
    VelocityTorqueCurrentFOC(VelocityTorqueCurrentFOC),
    PositionTorqueCurrentFOC(PositionTorqueCurrentFOC),
    MotionMagicTorqueCurrentFOC(MotionMagicTorqueCurrentFOC),
    MotionMagicExpoTorqueCurrentFOC(MotionMagicExpoTorqueCurrentFOC),
    MotionMagicVelocityTorqueCurrentFOC(MotionMagicVelocityTorqueCurrentFOC),
    Follower(Follower),
    StrictFollower(StrictFollower),
}

impl Default for ControlRequest {
    fn default() -> Self {
        ControlRequest::NeutralOut(NeutralOut)
    }
}

macro_rules! request_from {
    ($($t:ident),*) => {
        $(impl From<$t> for ControlRequest {
            fn from(r: $t) -> Self {
                ControlRequest::$t(r)
            }
        })*
    };
}
request_from!(
    NeutralOut,
    CoastOut,
    StaticBrake,
    DutyCycleOut,
    VoltageOut,
    TorqueCurrentFOC,
    VelocityVoltage,
    PositionVoltage,
    MotionMagicVoltage,
    MotionMagicExpoVoltage,
    MotionMagicVelocityVoltage,
    VelocityTorqueCurrentFOC,
    PositionTorqueCurrentFOC,
    MotionMagicTorqueCurrentFOC,
    MotionMagicExpoTorqueCurrentFOC,
    MotionMagicVelocityTorqueCurrentFOC,
    Follower,
    StrictFollower
);

/// The (ignore_hardware_limits, limit_forward_motion, limit_reverse_motion, ignore_software_limits)
/// flags of a request that has them.
struct LimitFlags {
    ignore_hardware_limits: bool,
    limit_forward_motion: bool,
    limit_reverse_motion: bool,
    ignore_software_limits: bool,
}

impl ControlRequest {
    /// `std::variant::index()`.
    pub fn index(&self) -> usize {
        match self {
            ControlRequest::NeutralOut(_) => 0,
            ControlRequest::CoastOut(_) => 1,
            ControlRequest::StaticBrake(_) => 2,
            ControlRequest::DutyCycleOut(_) => 3,
            ControlRequest::VoltageOut(_) => 4,
            ControlRequest::TorqueCurrentFOC(_) => 5,
            ControlRequest::VelocityVoltage(_) => 6,
            ControlRequest::PositionVoltage(_) => 7,
            ControlRequest::MotionMagicVoltage(_) => 8,
            ControlRequest::MotionMagicExpoVoltage(_) => 9,
            ControlRequest::MotionMagicVelocityVoltage(_) => 10,
            ControlRequest::VelocityTorqueCurrentFOC(_) => 11,
            ControlRequest::PositionTorqueCurrentFOC(_) => 12,
            ControlRequest::MotionMagicTorqueCurrentFOC(_) => 13,
            ControlRequest::MotionMagicExpoTorqueCurrentFOC(_) => 14,
            ControlRequest::MotionMagicVelocityTorqueCurrentFOC(_) => 15,
            ControlRequest::Follower(_) => 16,
            ControlRequest::StrictFollower(_) => 17,
        }
    }

    /// The request's slot, or -1 for requests without one (C++ HasSlot).
    pub fn slot(&self) -> i32 {
        match self {
            ControlRequest::VelocityVoltage(r) => r.slot,
            ControlRequest::PositionVoltage(r) => r.slot,
            ControlRequest::MotionMagicVoltage(r) => r.slot,
            ControlRequest::MotionMagicExpoVoltage(r) => r.slot,
            ControlRequest::MotionMagicVelocityVoltage(r) => r.slot,
            ControlRequest::VelocityTorqueCurrentFOC(r) => r.slot,
            ControlRequest::PositionTorqueCurrentFOC(r) => r.slot,
            ControlRequest::MotionMagicTorqueCurrentFOC(r) => r.slot,
            ControlRequest::MotionMagicExpoTorqueCurrentFOC(r) => r.slot,
            ControlRequest::MotionMagicVelocityTorqueCurrentFOC(r) => r.slot,
            _ => -1,
        }
    }

    /// The limit flags (C++ HasLimits): None for neutral requests and followers.
    fn limit_flags(&self) -> Option<LimitFlags> {
        macro_rules! flags {
            ($r:expr) => {
                Some(LimitFlags {
                    ignore_hardware_limits: $r.ignore_hardware_limits,
                    limit_forward_motion: $r.limit_forward_motion,
                    limit_reverse_motion: $r.limit_reverse_motion,
                    ignore_software_limits: $r.ignore_software_limits,
                })
            };
        }
        match self {
            ControlRequest::DutyCycleOut(r) => flags!(r),
            ControlRequest::VoltageOut(r) => flags!(r),
            ControlRequest::TorqueCurrentFOC(r) => flags!(r),
            ControlRequest::VelocityVoltage(r) => flags!(r),
            ControlRequest::PositionVoltage(r) => flags!(r),
            ControlRequest::MotionMagicVoltage(r) => flags!(r),
            ControlRequest::MotionMagicExpoVoltage(r) => flags!(r),
            ControlRequest::MotionMagicVelocityVoltage(r) => flags!(r),
            ControlRequest::VelocityTorqueCurrentFOC(r) => flags!(r),
            ControlRequest::PositionTorqueCurrentFOC(r) => flags!(r),
            ControlRequest::MotionMagicTorqueCurrentFOC(r) => flags!(r),
            ControlRequest::MotionMagicExpoTorqueCurrentFOC(r) => flags!(r),
            ControlRequest::MotionMagicVelocityTorqueCurrentFOC(r) => flags!(r),
            _ => None,
        }
    }

    fn is_profiled(&self) -> bool {
        matches!(
            self,
            ControlRequest::MotionMagicVoltage(_)
                | ControlRequest::MotionMagicExpoVoltage(_)
                | ControlRequest::MotionMagicVelocityVoltage(_)
                | ControlRequest::MotionMagicTorqueCurrentFOC(_)
                | ControlRequest::MotionMagicExpoTorqueCurrentFOC(_)
                | ControlRequest::MotionMagicVelocityTorqueCurrentFOC(_)
        )
    }
}

// ---------------------------------------------------------------------------------------
/// Motion profiles (also usable on their own).
pub mod profile {
    use crate::cpp;

    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct State {
        pub position: f64,
        pub velocity: f64,
        pub acceleration: f64,
    }

    impl State {
        pub const fn new(position: f64, velocity: f64, acceleration: f64) -> Self {
            Self {
                position,
                velocity,
                acceleration,
            }
        }
    }

    /// WPILib TrapezoidProfile::Calculate(t, current, goal) (goal velocity may be nonzero).
    pub fn trapezoid(
        t: f64,
        mut current: State,
        mut goal: State,
        max_vel: f64,
        max_accel: f64,
    ) -> State {
        let direction = if current.position > goal.position {
            -1.0
        } else {
            1.0
        };
        let direct = |mut s: State| {
            s.position *= direction;
            s.velocity *= direction;
            s
        };
        current = direct(current);
        goal = direct(goal);
        if current.velocity > max_vel {
            current.velocity = max_vel;
        }
        let cutoff_begin = current.velocity / max_accel;
        let cutoff_dist_begin = cutoff_begin * cutoff_begin * max_accel / 2.0;
        let cutoff_end = goal.velocity / max_accel;
        let cutoff_dist_end = cutoff_end * cutoff_end * max_accel / 2.0;
        let full_trapezoid_dist =
            cutoff_dist_begin + (goal.position - current.position) + cutoff_dist_end;
        let mut acceleration_time = max_vel / max_accel;
        let mut full_speed_dist =
            full_trapezoid_dist - acceleration_time * acceleration_time * max_accel;
        if full_speed_dist < 0.0 {
            acceleration_time = (full_trapezoid_dist / max_accel).sqrt();
            full_speed_dist = 0.0;
        }
        let end_accel = acceleration_time - cutoff_begin;
        let end_full_speed = end_accel + full_speed_dist / max_vel;
        let end_decel = end_full_speed + acceleration_time - cutoff_end;
        let mut result = State::new(current.position, current.velocity, 0.0);
        if t < end_accel {
            result.velocity += t * max_accel;
            result.position += (current.velocity + t * max_accel / 2.0) * t;
            result.acceleration = max_accel;
        } else if t < end_full_speed {
            result.velocity = max_vel;
            result.position += (current.velocity + end_accel * max_accel / 2.0) * end_accel
                + max_vel * (t - end_accel);
        } else if t <= end_decel {
            result.velocity = goal.velocity + (end_decel - t) * max_accel;
            let time_left = end_decel - t;
            result.position =
                goal.position - (goal.velocity + time_left * max_accel / 2.0) * time_left;
            result.acceleration = -max_accel;
        } else {
            result = goal;
            result.acceleration = 0.0;
        }
        result = direct(result);
        result.acceleration *= direction;
        result
    }

    /// WPILib ExponentialProfile (dv/dt = A v + B u, |u| <= max_input); A = -kV/kA, B = 1/kA.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Exponential {
        u: f64,
        a: f64,
        b: f64,
    }

    const EPSILON: f64 = 1e-9;

    impl Exponential {
        pub fn new(max_input: f64, k_v: f64, k_a: f64) -> Self {
            Self {
                u: max_input,
                a: -k_v / k_a,
                b: 1.0 / k_a,
            }
        }
        pub fn max_velocity(&self) -> f64 {
            -self.u * self.b / self.a
        }
        pub fn calculate(&self, t: f64, current: State, goal: State) -> State {
            let direction = if self.should_flip_input(current, goal) {
                -1.0
            } else {
                1.0
            };
            let u = direction * self.u;
            let inflection = self.inflection_point(current, goal, u);
            let (inflection_time, total_time) = self.timing(current, inflection, goal, u);
            let mut r;
            if t < 0.0 {
                return current;
            }
            if t < inflection_time {
                r = State::new(
                    self.distance_from_time(t, u, current),
                    self.velocity_from_time(t, u, current),
                    0.0,
                );
                r.acceleration = self.a * r.velocity + self.b * u;
            } else if t < total_time {
                r = State::new(
                    self.distance_from_time(t - total_time, -u, goal),
                    self.velocity_from_time(t - total_time, -u, goal),
                    0.0,
                );
                r.acceleration = self.a * r.velocity - self.b * u;
            } else {
                r = goal;
                r.acceleration = 0.0;
            }
            r
        }

        fn distance_from_time(&self, t: f64, input: f64, initial: State) -> f64 {
            let (a, b) = (self.a, self.b);
            initial.position
                + (-b * input * t + (initial.velocity + b * input / a) * ((a * t).exp() - 1.0)) / a
        }
        fn velocity_from_time(&self, t: f64, input: f64, initial: State) -> f64 {
            let (a, b) = (self.a, self.b);
            (initial.velocity + b * input / a) * (a * t).exp() - b * input / a
        }
        fn time_from_velocity(&self, velocity: f64, input: f64, initial: f64) -> f64 {
            let (a, b) = (self.a, self.b);
            ((a * velocity + b * input) / (a * initial + b * input)).ln() / a
        }
        fn distance_from_velocity(&self, velocity: f64, input: f64, initial: State) -> f64 {
            let (a, b) = (self.a, self.b);
            initial.position + (velocity - initial.velocity) / a
                - b * input / (a * a)
                    * ((a * velocity + b * input) / (a * initial.velocity + b * input)).ln()
        }
        fn should_flip_input(&self, current: State, goal: State) -> bool {
            let u = self.u;
            let xf = goal.position;
            let v0 = current.velocity;
            let vf = goal.velocity;
            let x_forward = self.distance_from_velocity(vf, u, current);
            let x_reverse = self.distance_from_velocity(vf, -u, current);
            if v0 >= self.max_velocity() {
                return xf < x_reverse;
            }
            if v0 <= -self.max_velocity() {
                return xf < x_forward;
            }
            let a = v0 >= 0.0;
            let b = vf >= 0.0;
            let c = xf >= x_forward;
            let d = xf >= x_reverse;
            (a && !d) || (b && !c) || (!c && !d)
        }
        fn inflection_velocity(&self, input: f64, current: State, goal: State) -> f64 {
            let (a_, b_) = (self.a, self.b);
            let u_dir = if input > 0.0 {
                1.0
            } else if input < 0.0 {
                -1.0
            } else {
                0.0
            };
            let position_delta = goal.position - current.position;
            let velocity_delta = goal.velocity - current.velocity;
            let scalar = (a_ * current.velocity + b_ * input) * (a_ * goal.velocity - b_ * input);
            let power = -a_ / b_ / input * (a_ * position_delta - velocity_delta);
            let a = -a_ * a_;
            let c = b_ * b_ * input * input + scalar * power.exp();
            if -1e-9 < c && c < 0.0 {
                return 0.0;
            }
            u_dir * (-c / a).sqrt()
        }
        fn inflection_point(&self, current: State, goal: State, input: f64) -> State {
            if (current.position - goal.position).abs() < EPSILON
                && (current.velocity - goal.velocity).abs() < EPSILON
            {
                return current;
            }
            let v = self.inflection_velocity(input, current, goal);
            State::new(self.distance_from_velocity(v, -input, goal), v, 0.0)
        }
        /// Returns (inflection time, total time).
        fn timing(&self, current: State, inflection: State, goal: State, input: f64) -> (f64, f64) {
            let u_dir = if input > 0.0 { 1.0 } else { -1.0 };
            let forward;
            if (u_dir * self.max_velocity() - inflection.velocity).abs() < EPSILON {
                let mut solvable = inflection.velocity;
                let t_to_solvable;
                let x_at_solvable;
                if (current.velocity - inflection.velocity).abs() < EPSILON {
                    t_to_solvable = 0.0;
                    x_at_solvable = current.position;
                } else {
                    solvable += if current.velocity.abs() > self.max_velocity() {
                        u_dir * EPSILON
                    } else {
                        -u_dir * EPSILON
                    };
                    t_to_solvable = self.time_from_velocity(solvable, input, current.velocity);
                    x_at_solvable = self.distance_from_velocity(solvable, input, current);
                }
                forward = t_to_solvable
                    + u_dir * (inflection.position - x_at_solvable) / self.max_velocity();
            } else {
                forward = self.time_from_velocity(inflection.velocity, input, current.velocity);
            }
            let backward = self.time_from_velocity(inflection.velocity, -input, goal.velocity);
            (forward, forward - backward)
        }
    }

    /// Jerk-limited velocity tracking toward v_target (acceleration <= max_accel, |da/dt| <= jerk).
    pub fn jerk_velocity_step(
        dt: f64,
        mut s: State,
        v_target: f64,
        max_accel: f64,
        jerk: f64,
    ) -> State {
        let dv = v_target - s.velocity;
        let mut a_desired = cpp::min(max_accel, (2.0 * jerk * dv.abs()).sqrt());
        a_desired = if dv >= 0.0 { a_desired } else { -a_desired };
        // Do not overshoot the target velocity while ramping acceleration down.
        let da = cpp::clamp(a_desired - s.acceleration, -jerk * dt, jerk * dt);
        s.acceleration += da;
        let mut v_next = s.velocity + s.acceleration * dt;
        if (v_target - s.velocity) * (v_target - v_next) < 0.0 {
            v_next = v_target;
            s.acceleration = 0.0;
        }
        s.position += 0.5 * (s.velocity + v_next) * dt;
        s.velocity = v_next;
        s
    }

    /// Online jerk-limited (S-curve) position step toward goal (rest), approximating Motion Magic with jerk.
    pub fn s_curve_step(
        dt: f64,
        s: State,
        goal: f64,
        max_vel: f64,
        max_accel: f64,
        jerk: f64,
    ) -> State {
        let d = goal - s.position;
        let sign = if d >= 0.0 { 1.0 } else { -1.0 };
        let dist = d.abs();
        if dist < 1e-9 && s.velocity.abs() < 1e-6 {
            return State::new(goal, 0.0, 0.0);
        }
        // Highest speed that can still stop within dist (deceleration starts with a = 0).
        let d_knee = max_accel * max_accel * max_accel / (jerk * jerk);
        let v_stop = if dist >= d_knee {
            0.5 * (-max_accel * max_accel / jerk
                + (max_accel.powf(4.0) / (jerk * jerk) + 8.0 * max_accel * dist).sqrt())
        } else {
            (dist * dist * jerk).cbrt()
        };
        let next = jerk_velocity_step(dt, s, sign * cpp::min(max_vel, v_stop), max_accel, jerk);
        if (goal - next.position) * sign < 0.0 {
            return State::new(goal, 0.0, 0.0);
        }
        next
    }
}

// ---------------------------------------------------------------------------------------
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Mode {
    #[default]
    Coast,
    Brake,
    Voltage,
    Current,
}

#[derive(Clone, Copy, Debug)]
struct Demand {
    mode: Mode,
    value: f64,
    foc: bool,
}

#[derive(Clone, Debug)]
struct RemoteLimit {
    source: LimitSource,
    id: i32,
    closed: bool,
    range: Option<Rc<RefCell<CanRange>>>,
}

#[derive(Clone, Debug)]
pub struct TalonFx {
    trap: DcMotor,
    foc: DcMotor,
    cfg: TalonFxConfig,
    request: ControlRequest,
    leader: Option<Rc<RefCell<TalonFx>>>,
    sign: f64,
    rotor_pos: f64,
    rotor_vel: f64,
    offset: f64,
    rotor_offset: f64,
    bus: f64,
    pending_position: f64,
    have_pending: bool,
    last_velocity: f64,
    measured_accel: f64,
    have_last_velocity: bool,
    last_index: usize,
    last_slot: i32,
    integral: f64,
    profile_active: bool,
    profile: profile::State,
    mode: Mode,
    foc_active: bool,
    limited: bool,
    lowered: bool,
    volts: f64,
    current: f64,
    stator: f64,
    supply: f64,
    lower_timer: f64,
    reference: f64,
    reference_slope: f64,
    error: f64,
    closed_loop_output: f64,
    remotes: Vec<RemoteLimit>,
    forward_pin: bool,
    reverse_pin: bool,
    forward_asserted: bool,
    reverse_asserted: bool,
    forward_stopped: bool,
    reverse_stopped: bool,
    ignore_soft_limits: bool,
}

impl Default for TalonFx {
    fn default() -> Self {
        Self::new(DcMotor::kraken_x60(), TalonFxConfig::default())
    }
}

impl TalonFx {
    /// One curve used for both FOC and trapezoidal requests. (C++ defaults: Kraken X60, default
    /// config.)
    pub fn new(motor: DcMotor, config: TalonFxConfig) -> Self {
        Self::with_curves(motor, motor, config)
    }
    /// Separate trapezoidal and FOC curves, chosen per request by enable_foc.
    pub fn with_curves(trapezoidal: DcMotor, foc: DcMotor, config: TalonFxConfig) -> Self {
        Self {
            trap: trapezoidal,
            foc,
            cfg: config,
            request: ControlRequest::NeutralOut(NeutralOut),
            leader: None,
            sign: 1.0,
            rotor_pos: 0.0,
            rotor_vel: 0.0,
            offset: 0.0,
            rotor_offset: 0.0,
            bus: 12.0,
            pending_position: 0.0,
            have_pending: false,
            last_velocity: 0.0,
            measured_accel: 0.0,
            have_last_velocity: false,
            last_index: usize::MAX,
            last_slot: -2,
            integral: 0.0,
            profile_active: false,
            profile: profile::State::default(),
            mode: Mode::Coast,
            foc_active: true,
            limited: false,
            lowered: false,
            volts: 0.0,
            current: 0.0,
            stator: 0.0,
            supply: 0.0,
            lower_timer: 0.0,
            reference: 0.0,
            reference_slope: 0.0,
            error: 0.0,
            closed_loop_output: 0.0,
            remotes: Vec::new(),
            forward_pin: false,
            reverse_pin: false,
            forward_asserted: false,
            reverse_asserted: false,
            forward_stopped: false,
            reverse_stopped: false,
            ignore_soft_limits: false,
        }
    }
    /// Kraken X60 with both published curves.
    pub fn kraken_x60(config: TalonFxConfig) -> Self {
        Self::with_curves(DcMotor::kraken_x60(), DcMotor::kraken_x60_foc(), config)
    }
    pub fn kraken_x44(config: TalonFxConfig) -> Self {
        Self::with_curves(DcMotor::kraken_x44(), DcMotor::kraken_x44_foc(), config)
    }
    pub fn falcon500(config: TalonFxConfig) -> Self {
        Self::with_curves(DcMotor::falcon500(), DcMotor::falcon500_foc(), config)
    }

    pub fn configure(&mut self, config: &TalonFxConfig) {
        self.cfg = *config;
    }
    pub fn config(&self) -> &TalonFxConfig {
        &self.cfg
    }
    pub fn motor(&self, foc: bool) -> &DcMotor {
        if foc {
            &self.foc
        } else {
            &self.trap
        }
    }
    pub fn set_control(&mut self, request: impl Into<ControlRequest>) {
        self.request = request.into();
    }
    pub fn request(&self) -> &ControlRequest {
        &self.request
    }
    /// The leader for Follower / StrictFollower requests (step the leader first each tick).
    /// It is borrowed during this device's step().
    pub fn set_leader(&mut self, leader: Option<Rc<RefCell<TalonFx>>>) {
        self.leader = leader;
    }
    /// Like Phoenix SetPosition: the mechanism position (and rotor position) now read `rotations`.
    /// Takes effect at the rotor reading of the next step (the device latches its sensor then).
    pub fn set_mechanism_position(&mut self, rotations: f64) {
        self.pending_position = rotations;
        self.have_pending = true;
    }

    // Hardware limit inputs, read at each step by the limits whose source matches.
    /// The device's own limit pins: true when the switch is closed (pressed, for a normally-open switch).
    pub fn set_forward_limit_pin(&mut self, closed: bool) {
        self.forward_pin = closed;
    }
    pub fn set_reverse_limit_pin(&mut self, closed: bool) {
        self.reverse_pin = closed;
    }
    /// A remote sensor's limit state, by source and device ID (a remote CANrange: detected; a
    /// remote TalonFX: its limit pin; a CANdi: the input state). Holds until set again. Call it
    /// when that sensor's state changes, at the sensor's rate, or attach a CanRange instead.
    pub fn set_remote_limit(&mut self, source: LimitSource, id: i32, closed: bool) {
        self.remote(source, id).closed = closed;
    }
    /// Read a CANrange's is_detected() at each step for limits sourced from RemoteCANrange `id`
    /// (None detaches).
    pub fn attach_can_range(&mut self, id: i32, range: Option<Rc<RefCell<CanRange>>>) {
        self.remote(LimitSource::RemoteCANrange, id).range = range;
    }
    /// Whether each limit was asserted at the last step (Phoenix GetForward/ReverseLimit() == ClosedToGround).
    pub fn forward_limit(&self) -> bool {
        self.forward_asserted
    }
    pub fn reverse_limit(&self) -> bool {
        self.reverse_asserted
    }
    /// The last step's output was put in neutral by a hardware limit (Phoenix's hard limit faults).
    pub fn forward_hard_limit_stopped(&self) -> bool {
        self.forward_stopped
    }
    pub fn reverse_hard_limit_stopped(&self) -> bool {
        self.reverse_stopped
    }

    /// Run one device update: closed loop, profile, current limits. rotor_position_rot and
    /// rotor_velocity_rps are the rotor's position (rot) and velocity (rot/s) in this motor's
    /// positive direction (followers: the leader's mechanism direction, see header). Returns
    /// shaft torque (N*m) in the same direction, including back-EMF and internal friction;
    /// brake mode shorts the windings.
    pub fn step(
        &mut self,
        dt: f64,
        bus_voltage: f64,
        rotor_position_rot: f64,
        rotor_velocity_rps: f64,
    ) -> f64 {
        self.sign = self.follow_sign();
        self.rotor_pos = self.sign * rotor_position_rot;
        self.rotor_vel = self.sign * rotor_velocity_rps;
        if self.have_pending {
            self.offset = self.pending_position - self.rotor_pos / self.ratio();
            self.rotor_offset = self.pending_position * self.ratio() - self.rotor_pos;
            if self.profile_active {
                self.profile = profile::State::new(self.pending_position, self.velocity(), 0.0);
            }
            self.have_pending = false;
        }
        self.bus = cpp::max(0.0, bus_voltage);
        let velocity = self.velocity();
        self.measured_accel = if dt > 0.0 && self.have_last_velocity {
            (velocity - self.last_velocity) / dt
        } else {
            0.0
        };
        self.last_velocity = velocity;
        self.have_last_velocity = true;

        let index = self.request.index();
        let slot = self.request.slot();
        if index != self.last_index || slot != self.last_slot {
            self.integral = 0.0;
            if !self.request.is_profiled() || index != self.last_index {
                self.profile_active = false;
            }
        }
        self.last_index = index;
        self.last_slot = slot;

        self.read_limits();
        let mut demand = self.compute(dt);
        demand = self.hard_limited(demand);
        self.apply(demand, dt);
        self.sign * self.torque(self.rotor_vel)
    }

    /// Shaft torque at another rotor velocity with the voltage of the last step held (and the
    /// stator limit re-applied), for plants that sub-step between device updates.
    pub fn torque_at(&self, rotor_velocity_rps: f64) -> f64 {
        self.sign * self.torque(self.sign * rotor_velocity_rps)
    }
    /// dTorque/dRotorSpeed magnitude (N*m per rad/s) of the last step, for implicit plants.
    pub fn rotor_damping(&self) -> f64 {
        if self.mode == Mode::Coast || self.mode == Mode::Current || self.limited {
            return 0.0;
        }
        self.active_motor().damping()
    }

    pub fn position(&self) -> f64 {
        if self.have_pending {
            self.pending_position
        } else {
            self.rotor_pos / self.ratio() + self.offset
        }
    }
    pub fn velocity(&self) -> f64 {
        self.rotor_vel / self.ratio()
    }
    pub fn acceleration(&self) -> f64 {
        self.measured_accel
    }
    pub fn rotor_position(&self) -> f64 {
        if self.have_pending {
            self.pending_position * self.ratio()
        } else {
            self.rotor_pos + self.rotor_offset
        }
    }
    pub fn rotor_velocity(&self) -> f64 {
        self.rotor_vel
    }
    pub fn motor_voltage(&self) -> f64 {
        if self.mode == Mode::Coast {
            0.0
        } else {
            self.volts
        }
    }
    pub fn stator_current(&self) -> f64 {
        self.stator
    }
    pub fn supply_current(&self) -> f64 {
        self.supply
    }
    pub fn torque_current(&self) -> f64 {
        self.current
    }
    pub fn duty_cycle(&self) -> f64 {
        if self.bus > 0.0 {
            self.motor_voltage() / self.bus
        } else {
            0.0
        }
    }
    pub fn closed_loop_reference(&self) -> f64 {
        self.reference
    }
    pub fn closed_loop_reference_slope(&self) -> f64 {
        self.reference_slope
    }
    pub fn closed_loop_error(&self) -> f64 {
        self.error
    }
    pub fn closed_loop_output(&self) -> f64 {
        self.closed_loop_output
    }
    pub fn supply_limit_lowered(&self) -> bool {
        self.lowered
    }
    pub fn is_neutral(&self) -> bool {
        self.mode == Mode::Coast || self.mode == Mode::Brake
    }
    pub fn foc_active(&self) -> bool {
        self.foc_active
    }

    fn remote(&mut self, source: LimitSource, id: i32) -> &mut RemoteLimit {
        if let Some(i) = self
            .remotes
            .iter()
            .position(|r| r.source == source && r.id == id)
        {
            return &mut self.remotes[i];
        }
        self.remotes.push(RemoteLimit {
            source,
            id,
            closed: false,
            range: None,
        });
        self.remotes.last_mut().unwrap()
    }
    fn closed(&self, l: &HardwareLimitConfig, pin: bool) -> bool {
        match l.source {
            LimitSource::Disabled => false,
            LimitSource::LimitSwitchPin => pin,
            _ => {
                for r in &self.remotes {
                    if r.source == l.source && r.id == l.remote_sensor_id {
                        return match &r.range {
                            Some(range) => range.borrow().is_detected(),
                            None => r.closed,
                        };
                    }
                }
                false
            }
        }
    }
    fn asserted(&self, l: &HardwareLimitConfig, pin: bool) -> bool {
        if l.source == LimitSource::Disabled {
            return false;
        }
        self.closed(l, pin) != l.normally_closed
    }
    // Limit states and autoset, at the rotor reading of this step.
    fn read_limits(&mut self) {
        self.forward_asserted = self.asserted(&self.cfg.forward_hardware_limit, self.forward_pin);
        self.reverse_asserted = self.asserted(&self.cfg.reverse_hardware_limit, self.reverse_pin);
        for forward in [true, false] {
            let l = if forward {
                self.cfg.forward_hardware_limit
            } else {
                self.cfg.reverse_hardware_limit
            };
            let asserted = if forward {
                self.forward_asserted
            } else {
                self.reverse_asserted
            };
            if !asserted || !l.enable || !l.autoset_position_enable {
                continue;
            }
            self.offset = l.autoset_position_value - self.rotor_pos / self.ratio();
            self.rotor_offset = l.autoset_position_value * self.ratio() - self.rotor_pos;
            if self.profile_active {
                self.profile.position = l.autoset_position_value;
            }
        }
        self.ignore_soft_limits = self
            .request
            .limit_flags()
            .is_some_and(|f| f.ignore_software_limits);
    }
    // Neutral output when an active limit blocks the demanded direction.
    fn hard_limited(&mut self, d: Demand) -> Demand {
        self.forward_stopped = false;
        self.reverse_stopped = false;
        if d.mode != Mode::Voltage && d.mode != Mode::Current {
            return d;
        }
        // neutral requests and followers have no limit flags
        let Some(flags) = self.request.limit_flags() else {
            return d;
        };
        if flags.ignore_hardware_limits {
            return d;
        }
        let forward = flags.limit_forward_motion
            || (self.cfg.forward_hardware_limit.enable && self.forward_asserted);
        let reverse = flags.limit_reverse_motion
            || (self.cfg.reverse_hardware_limit.enable && self.reverse_asserted);
        self.forward_stopped = forward && d.value > 0.0;
        self.reverse_stopped = reverse && d.value < 0.0;
        if !self.forward_stopped && !self.reverse_stopped {
            return d;
        }
        Demand {
            mode: if self.cfg.neutral == Neutral::Brake {
                Mode::Brake
            } else {
                Mode::Coast
            },
            value: 0.0,
            foc: d.foc,
        }
    }

    fn ratio(&self) -> f64 {
        self.cfg.sensor_to_mechanism_ratio * self.cfg.rotor_to_sensor_ratio
    }
    fn active_motor(&self) -> &DcMotor {
        if self.foc_active {
            &self.foc
        } else {
            &self.trap
        }
    }
    fn follow_sign(&self) -> f64 {
        let Some(leader) = &self.leader else {
            return 1.0;
        };
        if let ControlRequest::Follower(f) = &self.request {
            let leader_sign = if leader.borrow().cfg.inverted {
                -1.0
            } else {
                1.0
            };
            let mine = if self.cfg.inverted { -1.0 } else { 1.0 };
            return leader_sign * (if f.opposed { -1.0 } else { 1.0 }) * mine;
        }
        1.0
    }

    // Closed loop: returns output (V or A) for a position or velocity target.
    #[allow(clippy::too_many_arguments)]
    fn closed_loop(
        &mut self,
        dt: f64,
        g: &SlotGains,
        position_mode: bool,
        target: f64,
        ref_vel: f64,
        ref_accel: f64,
        feed_forward: f64,
        peak: f64,
    ) -> f64 {
        let position = self.position();
        let velocity = self.velocity();
        let mut error = if position_mode {
            target - position
        } else {
            target - velocity
        };
        if position_mode && self.cfg.continuous_wrap {
            error -= (error + 0.5).floor();
        }
        self.integral += error * dt;
        let mut i_term = g.k_i * self.integral;
        if g.k_i != 0.0 && i_term.abs() > peak {
            i_term = peak.copysign(i_term);
            self.integral = i_term / g.k_i;
        }
        let d_term = if position_mode {
            g.k_d * (ref_vel - velocity)
        } else {
            g.k_d * (ref_accel - self.measured_accel)
        };
        let static_sign = if g.static_sign == StaticSign::VelocitySign {
            if ref_vel > 0.0 {
                1.0
            } else if ref_vel < 0.0 {
                -1.0
            } else {
                0.0
            }
        } else if error > 0.0 {
            1.0
        } else if error < 0.0 {
            -1.0
        } else {
            0.0
        };
        let gravity = if g.gravity == Gravity::ArmCosine {
            g.k_g * (2.0 * PI * (position + g.gravity_arm_position_offset)).cos()
        } else {
            g.k_g
        };
        self.reference = target;
        self.reference_slope = if position_mode { ref_vel } else { ref_accel };
        self.error = error;
        self.closed_loop_output = g.k_p * error
            + i_term
            + d_term
            + g.k_s * static_sign
            + g.k_v * ref_vel
            + g.k_a * ref_accel
            + gravity
            + feed_forward;
        self.closed_loop_output
    }

    fn slot_gains(&self, slot: i32) -> SlotGains {
        self.cfg.slots[cpp::clamp_i32(slot, 0, 2) as usize]
    }

    // Motion Magic position profile; returns the profile state after this tick.
    fn position_profile(&mut self, dt: f64, mut target: f64, expo: bool) -> profile::State {
        if !self.profile_active {
            self.profile = profile::State::new(self.position(), self.velocity(), 0.0);
            self.profile_active = true;
        }
        if self.cfg.continuous_wrap {
            // Plan the short way around.
            let mut delta = target - self.profile.position;
            delta -= (delta + 0.5).floor();
            target = self.profile.position + delta;
        }
        let cfg = &self.cfg;
        if expo {
            if cfg.mm_expo_kv <= 0.0 || cfg.mm_expo_ka <= 0.0 {
                return self.profile;
            }
            let mut max_input = 12.0;
            if cfg.mm_cruise_velocity > 0.0 {
                max_input = cpp::min(max_input, cfg.mm_cruise_velocity * cfg.mm_expo_kv);
            }
            self.profile = profile::Exponential::new(max_input, cfg.mm_expo_kv, cfg.mm_expo_ka)
                .calculate(dt, self.profile, profile::State::new(target, 0.0, 0.0));
        } else if cfg.mm_cruise_velocity > 0.0 && cfg.mm_acceleration > 0.0 {
            if cfg.mm_jerk > 0.0 {
                self.profile = profile::s_curve_step(
                    dt,
                    self.profile,
                    target,
                    cfg.mm_cruise_velocity,
                    cfg.mm_acceleration,
                    cfg.mm_jerk,
                );
            } else {
                self.profile = profile::trapezoid(
                    dt,
                    self.profile,
                    profile::State::new(target, 0.0, 0.0),
                    cfg.mm_cruise_velocity,
                    cfg.mm_acceleration,
                );
            }
        }
        self.profile
    }
    fn velocity_profile(&mut self, dt: f64, target: f64, request_accel: f64) -> profile::State {
        if !self.profile_active {
            self.profile = profile::State::new(self.position(), self.velocity(), 0.0);
            self.profile_active = true;
        }
        let accel = if request_accel > 0.0 {
            request_accel
        } else {
            self.cfg.mm_acceleration
        };
        if accel <= 0.0 {
            self.profile = profile::State::new(self.profile.position, target, 0.0);
        } else if self.cfg.mm_jerk > 0.0 {
            self.profile =
                profile::jerk_velocity_step(dt, self.profile, target, accel, self.cfg.mm_jerk);
        } else {
            let dv = cpp::clamp(target - self.profile.velocity, -accel * dt, accel * dt);
            self.profile.acceleration = if dt > 0.0 { dv / dt } else { 0.0 };
            self.profile.velocity += dv;
        }
        self.profile
    }

    fn compute(&mut self, dt: f64) -> Demand {
        let v_peak = cpp::max(
            self.cfg.peak_forward_voltage,
            -self.cfg.peak_reverse_voltage,
        );
        let a_peak = cpp::max(
            self.cfg.peak_forward_torque_current,
            -self.cfg.peak_reverse_torque_current,
        );
        let neutral = if self.cfg.neutral == Neutral::Brake {
            Mode::Brake
        } else {
            Mode::Coast
        };
        self.reference = 0.0;
        self.reference_slope = 0.0;
        self.error = 0.0;
        self.closed_loop_output = 0.0;
        let d = |mode: Mode, value: f64, foc: bool| Demand { mode, value, foc };
        match self.request {
            ControlRequest::NeutralOut(_) => d(neutral, 0.0, self.foc_active),
            ControlRequest::CoastOut(_) => d(Mode::Coast, 0.0, self.foc_active),
            ControlRequest::StaticBrake(_) => d(Mode::Brake, 0.0, self.foc_active),
            ControlRequest::DutyCycleOut(r) => {
                let duty = cpp::clamp(
                    r.output,
                    self.cfg.peak_reverse_duty_cycle,
                    self.cfg.peak_forward_duty_cycle,
                );
                d(Mode::Voltage, duty * self.bus, r.enable_foc)
            }
            ControlRequest::VoltageOut(r) => d(Mode::Voltage, r.volts, r.enable_foc),
            ControlRequest::TorqueCurrentFOC(r) => {
                if r.amps.abs() < r.deadband {
                    return d(neutral, 0.0, true);
                }
                d(Mode::Current, r.amps, true)
            }
            ControlRequest::VelocityVoltage(r) => {
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    false,
                    r.velocity,
                    r.velocity,
                    r.acceleration,
                    r.feed_forward,
                    v_peak,
                );
                d(Mode::Voltage, out, r.enable_foc)
            }
            ControlRequest::PositionVoltage(r) => {
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    true,
                    r.position,
                    r.velocity,
                    0.0,
                    r.feed_forward,
                    v_peak,
                );
                d(Mode::Voltage, out, r.enable_foc)
            }
            ControlRequest::MotionMagicVoltage(r) => {
                let s = self.position_profile(dt, r.position, false);
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    true,
                    s.position,
                    s.velocity,
                    s.acceleration,
                    r.feed_forward,
                    v_peak,
                );
                d(Mode::Voltage, out, r.enable_foc)
            }
            ControlRequest::MotionMagicExpoVoltage(r) => {
                let s = self.position_profile(dt, r.position, true);
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    true,
                    s.position,
                    s.velocity,
                    s.acceleration,
                    r.feed_forward,
                    v_peak,
                );
                d(Mode::Voltage, out, r.enable_foc)
            }
            ControlRequest::MotionMagicVelocityVoltage(r) => {
                let s = self.velocity_profile(dt, r.velocity, r.acceleration);
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    false,
                    s.velocity,
                    s.velocity,
                    s.acceleration,
                    r.feed_forward,
                    v_peak,
                );
                d(Mode::Voltage, out, r.enable_foc)
            }
            ControlRequest::VelocityTorqueCurrentFOC(r) => {
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    false,
                    r.velocity,
                    r.velocity,
                    r.acceleration,
                    r.feed_forward,
                    a_peak,
                );
                d(Mode::Current, out, true)
            }
            ControlRequest::PositionTorqueCurrentFOC(r) => {
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    true,
                    r.position,
                    r.velocity,
                    0.0,
                    r.feed_forward,
                    a_peak,
                );
                d(Mode::Current, out, true)
            }
            ControlRequest::MotionMagicTorqueCurrentFOC(r) => {
                let s = self.position_profile(dt, r.position, false);
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    true,
                    s.position,
                    s.velocity,
                    s.acceleration,
                    r.feed_forward,
                    a_peak,
                );
                d(Mode::Current, out, true)
            }
            ControlRequest::MotionMagicExpoTorqueCurrentFOC(r) => {
                let s = self.position_profile(dt, r.position, true);
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    true,
                    s.position,
                    s.velocity,
                    s.acceleration,
                    r.feed_forward,
                    a_peak,
                );
                d(Mode::Current, out, true)
            }
            ControlRequest::MotionMagicVelocityTorqueCurrentFOC(r) => {
                let s = self.velocity_profile(dt, r.velocity, r.acceleration);
                let g = self.slot_gains(r.slot);
                let out = self.closed_loop(
                    dt,
                    &g,
                    false,
                    s.velocity,
                    s.velocity,
                    s.acceleration,
                    r.feed_forward,
                    a_peak,
                );
                d(Mode::Current, out, true)
            }
            ControlRequest::Follower(_) | ControlRequest::StrictFollower(_) => {
                let Some(leader) = &self.leader else {
                    return d(neutral, 0.0, self.foc_active);
                };
                let leader = leader.borrow();
                if leader.is_neutral() {
                    return d(neutral, 0.0, self.foc_active);
                }
                // Follower: this device's voltage = leader's * (leader invert * alignment * own invert).
                // StrictFollower: the leader's output in this device's own frame.
                let v = leader.motor_voltage();
                if matches!(self.request, ControlRequest::Follower(_)) {
                    d(Mode::Voltage, v * self.sign, leader.foc_active())
                } else {
                    d(Mode::Voltage, v, leader.foc_active())
                }
            }
        }
    }

    // Shorted-winding (brake) current for a back-EMF current emf/R, within the stator limit.
    fn brake_current(&self, emf_current: f64) -> f64 {
        let i = -emf_current;
        if self.cfg.stator_limit_enable {
            cpp::clamp(i, -self.cfg.stator_limit, self.cfg.stator_limit)
        } else {
            i
        }
    }

    // Voltage after the stator limit at rotor speed w (rad/s), for a commanded voltage v.
    fn stator_limited(&self, v: f64, w: f64, limited: Option<&mut bool>) -> f64 {
        if !self.cfg.stator_limit_enable {
            return v;
        }
        let m = self.active_motor();
        let emf = w / m.kv();
        let band = self.cfg.stator_limit * m.r();
        let lo = emf - band;
        let hi = emf + band;
        if v > hi || v < lo {
            if let Some(l) = limited {
                *l = true;
            }
            return cpp::clamp(v, lo, hi);
        }
        v
    }

    fn apply(&mut self, d: Demand, dt: f64) {
        self.foc_active = d.foc;
        let m = *self.active_motor();
        let w = self.rotor_vel * 2.0 * PI;
        let emf = w / m.kv();
        self.limited = false;
        self.mode = d.mode;
        if d.mode == Mode::Coast || d.mode == Mode::Brake {
            self.current = if d.mode == Mode::Brake {
                self.brake_current(emf / m.r())
            } else {
                0.0
            };
            self.limited = d.mode == Mode::Brake && (self.current * m.r() + emf).abs() > 1e-12;
            // ~0 unless the limit acts
            self.volts = if d.mode == Mode::Brake {
                emf + self.current * m.r()
            } else {
                0.0
            };
            self.lower_timer = if self.lowered { self.lower_timer } else { 0.0 };
            self.report();
            return;
        }
        let mut v;
        if d.mode == Mode::Current {
            let mut amps = cpp::clamp(
                d.value,
                self.cfg.peak_reverse_torque_current,
                self.cfg.peak_forward_torque_current,
            );
            if self.cfg.stator_limit_enable {
                amps = cpp::clamp(amps, -self.cfg.stator_limit, self.cfg.stator_limit);
            }
            v = emf + amps * m.r();
        } else {
            v = cpp::clamp(
                d.value,
                self.cfg.peak_reverse_voltage,
                self.cfg.peak_forward_voltage,
            );
            let mut limited = self.limited;
            v = self.stator_limited(v, w, Some(&mut limited));
            self.limited = limited;
        }
        // Soft limits stop output that drives further past the threshold.
        let pos = self.position();
        if !self.ignore_soft_limits
            && self.cfg.forward_soft_limit_enable
            && pos >= self.cfg.forward_soft_limit_threshold
            && v > 0.0
        {
            v = 0.0;
        }
        if !self.ignore_soft_limits
            && self.cfg.reverse_soft_limit_enable
            && pos <= self.cfg.reverse_soft_limit_threshold
            && v < 0.0
        {
            v = 0.0;
        }
        v = cpp::clamp(v, -self.bus, self.bus);
        // Supply limit: I_supply = V (V - emf) / (R Vbus).
        if self.cfg.supply_limit_enable && self.bus > 0.0 {
            let demand = v * (v - emf) / (m.r() * self.bus);
            let lowerable = self.cfg.supply_lower_time > 0.0
                && self.cfg.supply_lower_limit < self.cfg.supply_limit;
            if lowerable {
                if self.lowered {
                    if demand < self.cfg.supply_lower_limit {
                        self.lowered = false;
                        self.lower_timer = 0.0;
                    }
                } else if demand >= self.cfg.supply_limit {
                    self.lower_timer += dt;
                    if self.lower_timer > self.cfg.supply_lower_time {
                        self.lowered = true;
                    }
                } else {
                    self.lower_timer = 0.0;
                }
            } else {
                self.lowered = false;
            }
            let limit = if self.lowered {
                self.cfg.supply_lower_limit
            } else {
                self.cfg.supply_limit
            };
            if demand > limit {
                let c = limit * m.r() * self.bus;
                let root = (emf * emf + 4.0 * c).sqrt();
                v = if v > 0.0 {
                    0.5 * (emf + root)
                } else {
                    0.5 * (emf - root)
                };
                self.limited = true;
            }
        }
        // The stator limit is enforced last and in both signs: |stator current| <= stator_limit even
        // when the request (or a sagging bus) sits far below the back-EMF (regenerative current).
        // This can need a terminal voltage above the bus when the back-EMF exceeds it; the emulator
        // applies it anyway (Phoenix limits |stator|), so treat bus-overspeed regen as approximate.
        let mut limited = self.limited;
        v = self.stator_limited(v, w, Some(&mut limited));
        self.limited = limited;
        if d.mode == Mode::Current {
            self.limited = true; // current loop: no back-EMF damping
        }
        self.volts = v;
        self.current = (v - emf) / m.r();
        self.report();
    }

    fn report(&mut self) {
        let i = self.current;
        self.stator = if i * self.volts > 0.0 || (self.volts == 0.0 && i == 0.0) {
            i.abs()
        } else {
            -i.abs()
        };
        self.supply = if self.bus > 0.0 {
            self.volts * i / self.bus
        } else {
            0.0
        };
    }

    fn torque(&self, rotor_vel_rps: f64) -> f64 {
        let m = self.active_motor();
        let w = rotor_vel_rps * 2.0 * PI;
        let i;
        if self.mode == Mode::Coast {
            i = 0.0;
        } else if self.mode == Mode::Brake {
            i = self.brake_current(w / m.kv() / m.r());
        } else if self.mode == Mode::Current {
            // Current loop holds current until the bus runs out.
            let v = cpp::clamp(
                self.volts + (w - self.rotor_vel * 2.0 * PI) / m.kv(),
                -self.bus,
                self.bus,
            );
            let mut ii = (v - w / m.kv()) / m.r();
            if self.cfg.stator_limit_enable {
                ii = cpp::clamp(ii, -self.cfg.stator_limit, self.cfg.stator_limit);
            }
            i = ii;
        } else {
            let v = self.stator_limited(self.volts, w, None);
            i = (v - w / m.kv()) / m.r();
        }
        // Internal friction (Kt * free current), smoothly signed over ~1% of free speed.
        let friction = m.friction_torque() * (w / (0.01 * m.free_speed)).tanh();
        m.kt() * i - friction
    }
}

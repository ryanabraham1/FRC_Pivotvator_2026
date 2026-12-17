//! `ctre::phoenix6::swerve::PhoenixPIDController`: the heading controller of the facing-angle
//! swerve requests (gains, i-zone, continuous input, tolerances).
//!
//! Only the configuration is carried here: the request math (Phoenix's `Apply`) runs in Phoenix
//! on the robot and in the simulator's swerve request emulator, which read these gains.

/// Phoenix-centric PID controller taken from WPI's frc#PIDController class (configuration).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhoenixPIDController {
    kp: f64,
    ki: f64,
    kd: f64,
    i_zone: f64,
    maximum_integral: f64,
    minimum_integral: f64,
    maximum_input: f64,
    minimum_input: f64,
    continuous: bool,
    position_tolerance: f64,
    velocity_tolerance: f64,
}

impl PhoenixPIDController {
    /// Allocates a PhoenixPIDController with the given constants for Kp, Ki, and Kd.
    pub const fn new(kp: f64, ki: f64, kd: f64) -> Self {
        Self {
            kp,
            ki,
            kd,
            i_zone: f64::INFINITY,
            maximum_integral: 1.0,
            minimum_integral: -1.0,
            maximum_input: 0.0,
            minimum_input: 0.0,
            continuous: false,
            position_tolerance: 0.05,
            velocity_tolerance: f64::INFINITY,
        }
    }

    /// Sets the PID Controller gain parameters.
    pub fn set_pid(&mut self, kp: f64, ki: f64, kd: f64) {
        self.kp = kp;
        self.ki = ki;
        self.kd = kd;
    }

    /// Sets the proportional coefficient of the PID controller gain.
    pub fn set_p(&mut self, kp: f64) {
        self.kp = kp;
    }

    /// Sets the integral coefficient of the PID controller gain.
    pub fn set_i(&mut self, ki: f64) {
        self.ki = ki;
    }

    /// Sets the differential coefficient of the PID controller gain.
    pub fn set_d(&mut self, kd: f64) {
        self.kd = kd;
    }

    /// Sets the IZone range. When the absolute value of the position error is greater than
    /// IZone, the total accumulated error will reset to zero, disabling integral gain until
    /// the absolute value of the position error is less than IZone. This is used to prevent
    /// integral windup. Must be non-negative. Passing a value of zero will effectively disable
    /// integral gain. Passing a value of infinity disables IZone functionality.
    pub fn set_i_zone(&mut self, i_zone: f64) {
        self.i_zone = i_zone;
    }

    /// The proportional coefficient.
    pub fn get_p(&self) -> f64 {
        self.kp
    }

    /// The integral coefficient.
    pub fn get_i(&self) -> f64 {
        self.ki
    }

    /// The differential coefficient.
    pub fn get_d(&self) -> f64 {
        self.kd
    }

    /// The IZone range.
    pub fn get_i_zone(&self) -> f64 {
        self.i_zone
    }

    /// The position tolerance of this controller.
    pub fn get_position_tolerance(&self) -> f64 {
        self.position_tolerance
    }

    /// The velocity tolerance of this controller.
    pub fn get_velocity_tolerance(&self) -> f64 {
        self.velocity_tolerance
    }

    /// Enables continuous input. Rather than using the max and min input range as constraints,
    /// it considers them to be the same point and automatically calculates the shortest route
    /// to the setpoint.
    pub fn enable_continuous_input(&mut self, minimum_input: f64, maximum_input: f64) {
        self.continuous = true;
        self.minimum_input = minimum_input;
        self.maximum_input = maximum_input;
    }

    /// Disables continuous input.
    pub fn disable_continuous_input(&mut self) {
        self.continuous = false;
    }

    /// Returns true if continuous input is enabled.
    pub fn is_continuous_input_enabled(&self) -> bool {
        self.continuous
    }

    /// The continuous input range (min, max).
    pub fn get_continuous_input_range(&self) -> (f64, f64) {
        (self.minimum_input, self.maximum_input)
    }

    /// Sets the minimum and maximum values for the integrator.
    pub fn set_integrator_range(&mut self, minimum_integral: f64, maximum_integral: f64) {
        self.minimum_integral = minimum_integral;
        self.maximum_integral = maximum_integral;
    }

    /// The integrator range (min, max).
    pub fn get_integrator_range(&self) -> (f64, f64) {
        (self.minimum_integral, self.maximum_integral)
    }

    /// Sets the error which is considered tolerable for use with AtSetpoint.
    pub fn set_tolerance(&mut self, position_tolerance: f64, velocity_tolerance: f64) {
        self.position_tolerance = position_tolerance;
        self.velocity_tolerance = velocity_tolerance;
    }
}

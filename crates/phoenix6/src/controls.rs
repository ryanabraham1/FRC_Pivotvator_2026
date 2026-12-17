// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (ctre/phoenix6/controls/*.hpp). Do not edit by hand.
//! Phoenix 6 control requests (`ctre::phoenix6::controls`) a TalonFX accepts, with the C++
//! defaults. Required fields (no C++ default) are the `new` arguments, in C++ order.

#![allow(
    clippy::doc_lazy_continuation,
    clippy::doc_overindented_list_items,
    clippy::too_many_arguments,
    clippy::new_without_default
)]

use crate::signals::*;

/// Request coast neutral output of actuator.  The bridge is disabled and the
/// rotor is allowed to coast.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoastOut {
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl CoastOut {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new() -> Self {
        Self {
            use_timesync: false,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "CoastOut"
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

impl Default for CoastOut {
    fn default() -> Self {
        Self::new()
    }
}

/// Request a specified motor duty cycle with a differential position
/// closed-loop.
///
/// This control mode will output a proportion of the supplied voltage which is supplied by the user. It will
/// also set the motor's differential position setpoint to the specified position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialDutyCycle {
    /// Proportion of supply voltage to apply on the Average axis in
    /// fractional units between -1 and +1.
    ///
    /// - Units: fractional
    pub average_output: f64,
    /// Differential position to drive towards in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_output: f64, differential_position: f64) -> Self {
        Self {
            average_output,
            differential_position,
            enable_foc: true,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialDutyCycle"
    }

    /// Modifies this Control Request's AverageOutput parameter and returns itself.
    pub const fn with_average_output(mut self, new_average_output: f64) -> Self {
        self.average_output = new_average_output;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Follow the differential motor output of another Talon.
///
/// If Talon is in torque control, the differential torque is copied - which will increase the total torque
/// applied. If Talon is in duty cycle output control, the differential duty cycle is matched. If Talon is in
/// voltage output control, the differential motor voltage is matched. Motor direction either matches leader's
/// configured direction or opposes it based on the MotorAlignment.
///
/// The leader must enable its DifferentialOutput status signal. The update rate of the status signal
/// determines the update rate of the follower's output and should be no slower than 20 Hz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialFollower {
    /// Device ID of the differential leader to follow.
    pub leader_id: i32,
    /// Set to Aligned for motor invert to match the leader's configured
    /// Invert - which is typical when leader and follower are mechanically linked
    /// and spin in the same direction.  Set to Opposed for motor invert to oppose
    /// the leader's configured Invert - this is typical where the leader and
    /// follower mechanically spin in opposite directions.
    pub motor_alignment: MotorAlignmentValue,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialFollower {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(leader_id: i32, motor_alignment: MotorAlignmentValue) -> Self {
        Self {
            leader_id,
            motor_alignment,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialFollower"
    }

    /// Modifies this Control Request's LeaderID parameter and returns itself.
    pub const fn with_leader_id(mut self, new_leader_id: i32) -> Self {
        self.leader_id = new_leader_id;
        self
    }

    /// Modifies this Control Request's MotorAlignment parameter and returns itself.
    pub const fn with_motor_alignment(mut self, new_motor_alignment: MotorAlignmentValue) -> Self {
        self.motor_alignment = new_motor_alignment;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using a motion profile, and
/// PID to a differential position setpoint.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the Cruise Velocity,
/// Acceleration, and (optional) Jerk specified via the Motion Magic® configuration values.  This control mode
/// does not use the Expo_kV or Expo_kA configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialMotionMagicDutyCycle {
    /// Average position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub average_position: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialMotionMagicDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_position: f64, differential_position: f64) -> Self {
        Self {
            average_position,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialMotionMagicDutyCycle"
    }

    /// Modifies this Control Request's AveragePosition parameter and returns itself.
    pub const fn with_average_position(mut self, new_average_position: f64) -> Self {
        self.average_position = new_average_position;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using an exponential motion
/// profile, and PID to a differential position setpoint.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the Cruise Velocity
/// (optional) and the mechanism kV and kA, specified via the Motion Magic® configuration values.  Note that
/// unlike the slot gains, the Expo_kV and Expo_kA configs are always in output units of Volts.
///
/// Setting Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on Expo_kV.
/// This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialMotionMagicExpoDutyCycle {
    /// Average position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub average_position: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialMotionMagicExpoDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_position: f64, differential_position: f64) -> Self {
        Self {
            average_position,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialMotionMagicExpoDutyCycle"
    }

    /// Modifies this Control Request's AveragePosition parameter and returns itself.
    pub const fn with_average_position(mut self, new_average_position: f64) -> Self {
        self.average_position = new_average_position;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using an exponential motion
/// profile, and PID to a differential position setpoint.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the Cruise Velocity
/// (optional) and the mechanism kV and kA, specified via the Motion Magic® configuration values.  Note that
/// unlike the slot gains, the Expo_kV and Expo_kA configs are always in output units of Volts.
///
/// Setting Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on Expo_kV.
/// This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialMotionMagicExpoVoltage {
    /// Average position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub average_position: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialMotionMagicExpoVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_position: f64, differential_position: f64) -> Self {
        Self {
            average_position,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialMotionMagicExpoVoltage"
    }

    /// Modifies this Control Request's AveragePosition parameter and returns itself.
    pub const fn with_average_position(mut self, new_average_position: f64) -> Self {
        self.average_position = new_average_position;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final velocity using a motion profile, and
/// PID to a differential position setpoint.  This allows smooth transitions
/// between velocity set points.
///
/// Motion Magic® Velocity produces a motion profile in real-time while attempting to honor the specified
/// Acceleration and (optional) Jerk.  This control mode does not use the CruiseVelocity, Expo_kV, or Expo_kA
/// configs.
///
/// Acceleration and jerk are specified in the Motion Magic® persistent configuration values.  If Jerk is set
/// to zero, Motion Magic® will produce a trapezoidal acceleration profile.
///
/// Target velocity can also be changed on-the-fly and Motion Magic® will do its best to adjust the profile.
/// This control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialMotionMagicVelocityDutyCycle {
    /// Average velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub average_velocity: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialMotionMagicVelocityDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_velocity: f64, differential_position: f64) -> Self {
        Self {
            average_velocity,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialMotionMagicVelocityDutyCycle"
    }

    /// Modifies this Control Request's AverageVelocity parameter and returns itself.
    pub const fn with_average_velocity(mut self, new_average_velocity: f64) -> Self {
        self.average_velocity = new_average_velocity;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final velocity using a motion profile, and
/// PID to a differential position setpoint.  This allows smooth transitions
/// between velocity set points.
///
/// Motion Magic® Velocity produces a motion profile in real-time while attempting to honor the specified
/// Acceleration and (optional) Jerk.  This control mode does not use the CruiseVelocity, Expo_kV, or Expo_kA
/// configs.
///
/// Acceleration and jerk are specified in the Motion Magic® persistent configuration values.  If Jerk is set
/// to zero, Motion Magic® will produce a trapezoidal acceleration profile.
///
/// Target velocity can also be changed on-the-fly and Motion Magic® will do its best to adjust the profile.
/// This control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialMotionMagicVelocityVoltage {
    /// Average velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub average_velocity: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialMotionMagicVelocityVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_velocity: f64, differential_position: f64) -> Self {
        Self {
            average_velocity,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialMotionMagicVelocityVoltage"
    }

    /// Modifies this Control Request's AverageVelocity parameter and returns itself.
    pub const fn with_average_velocity(mut self, new_average_velocity: f64) -> Self {
        self.average_velocity = new_average_velocity;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using a motion profile, and
/// PID to a differential position setpoint.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the Cruise Velocity,
/// Acceleration, and (optional) Jerk specified via the Motion Magic® configuration values.  This control mode
/// does not use the Expo_kV or Expo_kA configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialMotionMagicVoltage {
    /// Average position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub average_position: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialMotionMagicVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_position: f64, differential_position: f64) -> Self {
        Self {
            average_position,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialMotionMagicVoltage"
    }

    /// Modifies this Control Request's AveragePosition parameter and returns itself.
    pub const fn with_average_position(mut self, new_average_position: f64) -> Self {
        self.average_position = new_average_position;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target position with a differential position setpoint.
///
/// This control mode will set the motor's position setpoint to the position specified by the user. It will
/// also set the motor's differential position setpoint to the specified position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialPositionDutyCycle {
    /// Average position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub average_position: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialPositionDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_position: f64, differential_position: f64) -> Self {
        Self {
            average_position,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialPositionDutyCycle"
    }

    /// Modifies this Control Request's AveragePosition parameter and returns itself.
    pub const fn with_average_position(mut self, new_average_position: f64) -> Self {
        self.average_position = new_average_position;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target position with a differential position setpoint
///
/// This control mode will set the motor's position setpoint to the position specified by the user. It will
/// also set the motor's differential position setpoint to the specified position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialPositionVoltage {
    /// Average position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub average_position: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialPositionVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_position: f64, differential_position: f64) -> Self {
        Self {
            average_position,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialPositionVoltage"
    }

    /// Modifies this Control Request's AveragePosition parameter and returns itself.
    pub const fn with_average_position(mut self, new_average_position: f64) -> Self {
        self.average_position = new_average_position;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Follow the differential motor output of another Talon while ignoring the
/// leader's invert setting.
///
/// If Talon is in torque control, the differential torque is copied - which will increase the total torque
/// applied. If Talon is in duty cycle output control, the differential duty cycle is matched. If Talon is in
/// voltage output control, the differential motor voltage is matched. Motor direction is strictly determined
/// by the configured invert and not the leader. If you want motor direction to match or oppose the leader, use
/// DifferentialFollower instead.
///
/// The leader must enable its DifferentialOutput status signal. The update rate of the status signal
/// determines the update rate of the follower's output and should be no slower than 20 Hz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialStrictFollower {
    /// Device ID of the differential leader to follow.
    pub leader_id: i32,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialStrictFollower {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(leader_id: i32) -> Self {
        Self {
            leader_id,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialStrictFollower"
    }

    /// Modifies this Control Request's LeaderID parameter and returns itself.
    pub const fn with_leader_id(mut self, new_leader_id: i32) -> Self {
        self.leader_id = new_leader_id;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target velocity with a differential position setpoint.
///
/// This control mode will set the motor's velocity setpoint to the velocity specified by the user. It will
/// also set the motor's differential position setpoint to the specified position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialVelocityDutyCycle {
    /// Average velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub average_velocity: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialVelocityDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_velocity: f64, differential_position: f64) -> Self {
        Self {
            average_velocity,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialVelocityDutyCycle"
    }

    /// Modifies this Control Request's AverageVelocity parameter and returns itself.
    pub const fn with_average_velocity(mut self, new_average_velocity: f64) -> Self {
        self.average_velocity = new_average_velocity;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target velocity with a differential position setpoint.
///
/// This control mode will set the motor's velocity setpoint to the velocity specified by the user. It will
/// also set the motor's differential position setpoint to the specified position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialVelocityVoltage {
    /// Average velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub average_velocity: f64,
    /// Differential position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the average controller by selecting
    /// the slot.  Use the configuration api to set the gain values for the selected
    /// slot before enabling this feature. Slot must be within \[0,2\].
    pub average_slot: i32,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialVelocityVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_velocity: f64, differential_position: f64) -> Self {
        Self {
            average_velocity,
            differential_position,
            enable_foc: true,
            average_slot: 0,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialVelocityVoltage"
    }

    /// Modifies this Control Request's AverageVelocity parameter and returns itself.
    pub const fn with_average_velocity(mut self, new_average_velocity: f64) -> Self {
        self.average_velocity = new_average_velocity;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's AverageSlot parameter and returns itself.
    pub const fn with_average_slot(mut self, new_average_slot: i32) -> Self {
        self.average_slot = new_average_slot;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request a specified voltage with a differential position closed-loop.
///
/// This control mode will attempt to apply the specified voltage to the motor. If the supply voltage is below
/// the requested voltage, the motor controller will output the supply voltage. It will also set the motor's
/// differential position setpoint to the specified position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialVoltage {
    /// Voltage to attempt to drive at on the Average axis.
    ///
    /// - Units: Volts
    pub average_output: f64,
    /// Differential position to drive towards in rotations.
    ///
    /// - Units: rotations
    pub differential_position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Select which gains are applied to the differential controller by
    /// selecting the slot.  Use the configuration api to set the gain values for the
    /// selected slot before enabling this feature. Slot must be within \[0,2\].
    pub differential_slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DifferentialVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(average_output: f64, differential_position: f64) -> Self {
        Self {
            average_output,
            differential_position,
            enable_foc: true,
            differential_slot: 1,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DifferentialVoltage"
    }

    /// Modifies this Control Request's AverageOutput parameter and returns itself.
    pub const fn with_average_output(mut self, new_average_output: f64) -> Self {
        self.average_output = new_average_output;
        self
    }

    /// Modifies this Control Request's DifferentialPosition parameter and returns itself.
    pub const fn with_differential_position(mut self, new_differential_position: f64) -> Self {
        self.differential_position = new_differential_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's DifferentialSlot parameter and returns itself.
    pub const fn with_differential_slot(mut self, new_differential_slot: i32) -> Self {
        self.differential_slot = new_differential_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request a specified motor duty cycle.
///
/// This control mode will output a proportion of the supplied voltage which is supplied by the user.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DutyCycleOut {
    /// Proportion of supply voltage to apply in fractional units between -1
    /// and +1
    ///
    /// - Units: fractional
    pub output: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DutyCycleOut {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(output: f64) -> Self {
        Self {
            output,
            enable_foc: true,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DutyCycleOut"
    }

    /// Modifies this Control Request's Output parameter and returns itself.
    pub const fn with_output(mut self, new_output: f64) -> Self {
        self.output = new_output;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro and CANivore;
/// Requests Motion Magic® to target a final position using a motion profile.
/// This dynamic request allows runtime changes to Cruise Velocity, Acceleration,
/// and (optional) Jerk.  Users can optionally provide a duty cycle feedforward.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the specified Cruise
/// Velocity, Acceleration, and (optional) Jerk.  This control mode does not use the Expo_kV or Expo_kA
/// configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile. This
/// control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicMotionMagicDutyCycle {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Cruise velocity for profiling.  The signage does not matter as the
    /// device will use the absolute value for profile generation.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Acceleration for profiling.  The signage does not matter as the device
    /// will use the absolute value for profile generation
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Jerk for profiling.  The signage does not matter as the device will
    /// use the absolute value for profile generation.
    ///
    /// Jerk is optional; if this is set to zero, then Motion Magic® will not apply a
    /// Jerk limit.
    ///
    /// - Units: rotations per second³
    pub jerk: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DynamicMotionMagicDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64, velocity: f64, acceleration: f64) -> Self {
        Self {
            position,
            velocity,
            acceleration,
            jerk: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DynamicMotionMagicDutyCycle"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's Jerk parameter and returns itself.
    pub const fn with_jerk(mut self, new_jerk: f64) -> Self {
        self.jerk = new_jerk;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro and CANivore;
/// Requests Motion Magic® Expo to target a final position using an exponential
/// motion profile.  This dynamic request allows runtime changes to the profile
/// kV, kA, and (optional) Cruise Velocity.  Users can optionally provide a duty
/// cycle feedforward.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the specified Cruise
/// Velocity (optional) and the mechanism kV and kA.  Note that unlike the slot gains, the Expo_kV and Expo_kA
/// parameters are always in output units of Volts.
///
/// Setting the Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on
/// Expo_kV.  This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile. This
/// control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicMotionMagicExpoDutyCycle {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Mechanism kV for profiling.  Unlike the kV slot gain, this is always
    /// in units of V/rps.
    ///
    /// This represents the amount of voltage necessary to hold a velocity.  In terms
    /// of the Motion Magic® Expo profile, a higher kV results in a slower maximum
    /// velocity.
    ///
    /// - Units: V/rps
    pub k_v: f64,
    /// Mechanism kA for profiling.  Unlike the kA slot gain, this is always
    /// in units of V/rps².
    ///
    /// This represents the amount of voltage necessary to achieve an acceleration.
    /// In terms of the Motion Magic® Expo profile, a higher kA results in a slower
    /// acceleration.
    ///
    /// - Units: V/rps²
    pub k_a: f64,
    /// Cruise velocity for profiling.  The signage does not matter as the
    /// device will use the absolute value for profile generation.  Setting this to 0
    /// will allow the profile to run to the max possible velocity based on Expo_kV.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DynamicMotionMagicExpoDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64, k_v: f64, k_a: f64) -> Self {
        Self {
            position,
            k_v,
            k_a,
            velocity: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DynamicMotionMagicExpoDutyCycle"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's kV parameter and returns itself.
    pub const fn with_k_v(mut self, new_k_v: f64) -> Self {
        self.k_v = new_k_v;
        self
    }

    /// Modifies this Control Request's kA parameter and returns itself.
    pub const fn with_k_a(mut self, new_k_a: f64) -> Self {
        self.k_a = new_k_a;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro and CANivore;
/// Requests Motion Magic® Expo to target a final position using an exponential
/// motion profile.  This dynamic request allows runtime changes to the profile
/// kV, kA, and (optional) Cruise Velocity.  Users can optionally provide a
/// torque current feedforward.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the specified Cruise
/// Velocity (optional) and the mechanism kV and kA.  Note that unlike the slot gains, the Expo_kV and Expo_kA
/// parameters are always in output units of Volts.
///
/// Setting the Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on
/// Expo_kV.  This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile. This
/// control mode is based on torque current, so relevant closed-loop gains will use Amperes for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicMotionMagicExpoTorqueCurrentFOC {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Mechanism kV for profiling.  Unlike the kV slot gain, this is always
    /// in units of V/rps.
    ///
    /// This represents the amount of voltage necessary to hold a velocity.  In terms
    /// of the Motion Magic® Expo profile, a higher kV results in a slower maximum
    /// velocity.
    ///
    /// - Units: V/rps
    pub k_v: f64,
    /// Mechanism kA for profiling.  Unlike the kA slot gain, this is always
    /// in units of V/rps².
    ///
    /// This represents the amount of voltage necessary to achieve an acceleration.
    /// In terms of the Motion Magic® Expo profile, a higher kA results in a slower
    /// acceleration.
    ///
    /// - Units: V/rps²
    pub k_a: f64,
    /// Cruise velocity for profiling.  The signage does not matter as the
    /// device will use the absolute value for profile generation.  Setting this to 0
    /// will allow the profile to run to the max possible velocity based on Expo_kV.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DynamicMotionMagicExpoTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64, k_v: f64, k_a: f64) -> Self {
        Self {
            position,
            k_v,
            k_a,
            velocity: 0.0,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DynamicMotionMagicExpoTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's kV parameter and returns itself.
    pub const fn with_k_v(mut self, new_k_v: f64) -> Self {
        self.k_v = new_k_v;
        self
    }

    /// Modifies this Control Request's kA parameter and returns itself.
    pub const fn with_k_a(mut self, new_k_a: f64) -> Self {
        self.k_a = new_k_a;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro and CANivore;
/// Requests Motion Magic® Expo to target a final position using an exponential
/// motion profile.  This dynamic request allows runtime changes to the profile
/// kV, kA, and (optional) Cruise Velocity.  Users can optionally provide a
/// voltage feedforward.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the specified Cruise
/// Velocity (optional) and the mechanism kV and kA.  Note that unlike the slot gains, the Expo_kV and Expo_kA
/// parameters are always in output units of Volts.
///
/// Setting the Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on
/// Expo_kV.  This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicMotionMagicExpoVoltage {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Mechanism kV for profiling.  Unlike the kV slot gain, this is always
    /// in units of V/rps.
    ///
    /// This represents the amount of voltage necessary to hold a velocity.  In terms
    /// of the Motion Magic® Expo profile, a higher kV results in a slower maximum
    /// velocity.
    ///
    /// - Units: V/rps
    pub k_v: f64,
    /// Mechanism kA for profiling.  Unlike the kA slot gain, this is always
    /// in units of V/rps².
    ///
    /// This represents the amount of voltage necessary to achieve an acceleration.
    /// In terms of the Motion Magic® Expo profile, a higher kA results in a slower
    /// acceleration.
    ///
    /// - Units: V/rps²
    pub k_a: f64,
    /// Cruise velocity for profiling.  The signage does not matter as the
    /// device will use the absolute value for profile generation.  Setting this to 0
    /// will allow the profile to run to the max possible velocity based on Expo_kV.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts. This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DynamicMotionMagicExpoVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64, k_v: f64, k_a: f64) -> Self {
        Self {
            position,
            k_v,
            k_a,
            velocity: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DynamicMotionMagicExpoVoltage"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's kV parameter and returns itself.
    pub const fn with_k_v(mut self, new_k_v: f64) -> Self {
        self.k_v = new_k_v;
        self
    }

    /// Modifies this Control Request's kA parameter and returns itself.
    pub const fn with_k_a(mut self, new_k_a: f64) -> Self {
        self.k_a = new_k_a;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro and CANivore;
/// Requests Motion Magic® to target a final position using a motion profile.
/// This dynamic request allows runtime changes to Cruise Velocity, Acceleration,
/// and (optional) Jerk.  Users can optionally provide a torque current
/// feedforward.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the specified Cruise
/// Velocity, Acceleration, and (optional) Jerk.  This control mode does not use the Expo_kV or Expo_kA
/// configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile. This
/// control mode is based on torque current, so relevant closed-loop gains will use Amperes for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicMotionMagicTorqueCurrentFOC {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Cruise velocity for profiling.  The signage does not matter as the
    /// device will use the absolute value for profile generation.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Acceleration for profiling.  The signage does not matter as the device
    /// will use the absolute value for profile generation.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Jerk for profiling.  The signage does not matter as the device will
    /// use the absolute value for profile generation.
    ///
    /// Jerk is optional; if this is set to zero, then Motion Magic® will not apply a
    /// Jerk limit.
    ///
    /// - Units: rotations per second³
    pub jerk: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DynamicMotionMagicTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64, velocity: f64, acceleration: f64) -> Self {
        Self {
            position,
            velocity,
            acceleration,
            jerk: 0.0,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DynamicMotionMagicTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's Jerk parameter and returns itself.
    pub const fn with_jerk(mut self, new_jerk: f64) -> Self {
        self.jerk = new_jerk;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro and CANivore;
/// Requests Motion Magic® to target a final position using a motion profile.
/// This dynamic request allows runtime changes to Cruise Velocity, Acceleration,
/// and (optional) Jerk.  Users can optionally provide a voltage feedforward.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the specified Cruise
/// Velocity, Acceleration, and (optional) Jerk.  This control mode does not use the Expo_kV or Expo_kA
/// configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicMotionMagicVoltage {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Cruise velocity for profiling.  The signage does not matter as the
    /// device will use the absolute value for profile generation.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Acceleration for profiling.  The signage does not matter as the device
    /// will use the absolute value for profile generation.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Jerk for profiling.  The signage does not matter as the device will
    /// use the absolute value for profile generation.
    ///
    /// Jerk is optional; if this is set to zero, then Motion Magic® will not apply a
    /// Jerk limit.
    ///
    /// - Units: rotations per second³
    pub jerk: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts. This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl DynamicMotionMagicVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64, velocity: f64, acceleration: f64) -> Self {
        Self {
            position,
            velocity,
            acceleration,
            jerk: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "DynamicMotionMagicVoltage"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's Jerk parameter and returns itself.
    pub const fn with_jerk(mut self, new_jerk: f64) -> Self {
        self.jerk = new_jerk;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Follow the motor output of another Talon.
///
/// The follower will atomically change its output type when it receives the leader's latest output status
/// signal (DutyCycle, MotorVoltage, TorqueCurrent). If Talon is in torque control, the torque is copied -
/// which will increase the total torque applied. If Talon is in duty cycle output control, the duty cycle is
/// matched. If Talon is in voltage output control, the motor voltage is matched. Motor direction either
/// matches the leader's configured direction or opposes it based on the MotorAlignment.
///
/// The leader must ensure the status signal corresponding to its control output type (DutyCycle, MotorVoltage,
/// TorqueCurrent) is enabled. The update rate of the status signal determines the update rate of the
/// follower's output and should be no slower than 20 Hz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Follower {
    /// Device ID of the leader to follow.
    pub leader_id: i32,
    /// Set to Aligned for motor invert to match the leader's configured
    /// Invert - which is typical when leader and follower are mechanically linked
    /// and spin in the same direction.  Set to Opposed for motor invert to oppose
    /// the leader's configured Invert - this is typical where the leader and
    /// follower mechanically spin in opposite directions.
    pub motor_alignment: MotorAlignmentValue,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl Follower {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(leader_id: i32, motor_alignment: MotorAlignmentValue) -> Self {
        Self {
            leader_id,
            motor_alignment,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "Follower"
    }

    /// Modifies this Control Request's LeaderID parameter and returns itself.
    pub const fn with_leader_id(mut self, new_leader_id: i32) -> Self {
        self.leader_id = new_leader_id;
        self
    }

    /// Modifies this Control Request's MotorAlignment parameter and returns itself.
    pub const fn with_motor_alignment(mut self, new_motor_alignment: MotorAlignmentValue) -> Self {
        self.motor_alignment = new_motor_alignment;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using a motion profile.
/// Users can optionally provide a duty cycle feedforward.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the Cruise Velocity,
/// Acceleration, and (optional) Jerk specified via the Motion Magic® configuration values.  This control mode
/// does not use the Expo_kV or Expo_kA configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicDutyCycle {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicDutyCycle"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using an exponential motion
/// profile.  Users can optionally provide a duty cycle feedforward.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the Cruise Velocity
/// (optional) and the mechanism kV and kA, specified via the Motion Magic® configuration values.  Note that
/// unlike the slot gains, the Expo_kV and Expo_kA configs are always in output units of Volts.
///
/// Setting Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on Expo_kV.
/// This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicExpoDutyCycle {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicExpoDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicExpoDutyCycle"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro;
/// Requests Motion Magic® to target a final position using an exponential motion
/// profile.  Users can optionally provide a torque current feedforward.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the Cruise Velocity
/// (optional) and the mechanism kV and kA, specified via the Motion Magic® configuration values.  Note that
/// unlike the slot gains, the Expo_kV and Expo_kA configs are always in output units of Volts.
///
/// Setting Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on Expo_kV.
/// This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is based on torque current, so relevant closed-loop gains will use Amperes for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicExpoTorqueCurrentFOC {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicExpoTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicExpoTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using an exponential motion
/// profile.  Users can optionally provide a voltage feedforward.
///
/// Motion Magic® Expo produces a motion profile in real-time while attempting to honor the Cruise Velocity
/// (optional) and the mechanism kV and kA, specified via the Motion Magic® configuration values.  Note that
/// unlike the slot gains, the Expo_kV and Expo_kA configs are always in output units of Volts.
///
/// Setting Cruise Velocity to 0 will allow the profile to run to the max possible velocity based on Expo_kV.
/// This control mode does not use the Acceleration or Jerk configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicExpoVoltage {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts. This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicExpoVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicExpoVoltage"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro;
/// Requests Motion Magic® to target a final position using a motion profile.
/// Users can optionally provide a torque current feedforward.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the Cruise Velocity,
/// Acceleration, and (optional) Jerk specified via the Motion Magic® configuration values.  This control mode
/// does not use the Expo_kV or Expo_kA configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is based on torque current, so relevant closed-loop gains will use Amperes for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicTorqueCurrentFOC {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final velocity using a motion profile.
/// This allows smooth transitions between velocity set points.  Users can
/// optionally provide a duty cycle feedforward.
///
/// Motion Magic® Velocity produces a motion profile in real-time while attempting to honor the specified
/// Acceleration and (optional) Jerk.  This control mode does not use the CruiseVelocity, Expo_kV, or Expo_kA
/// configs.
///
/// If the specified acceleration is zero, the Acceleration under Motion Magic® configuration parameter is used
/// instead.  This allows for runtime adjustment of acceleration for advanced users.  Jerk is also specified in
/// the Motion Magic® persistent configuration values.  If Jerk is set to zero, Motion Magic® will produce a
/// trapezoidal acceleration profile.
///
/// Target velocity can also be changed on-the-fly and Motion Magic® will do its best to adjust the profile.
/// This control mode is duty cycle based, so relevant closed-loop gains will use fractional duty cycle for the
/// numerator:  +1.0 represents full forward output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicVelocityDutyCycle {
    /// Target velocity to drive toward in rotations per second.  This can be
    /// changed on-the fly.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// This is the absolute Acceleration to use generating the profile.  If
    /// this parameter is zero, the Acceleration persistent configuration parameter
    /// is used instead. Acceleration is in rotations per second squared.  If
    /// nonzero, the signage does not matter as the absolute value is used.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicVelocityDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(velocity: f64) -> Self {
        Self {
            velocity,
            acceleration: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicVelocityDutyCycle"
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final velocity using a motion profile.
/// This allows smooth transitions between velocity set points.  Users can
/// optionally provide a torque feedforward.
///
/// Motion Magic® Velocity produces a motion profile in real-time while attempting to honor the specified
/// Acceleration and (optional) Jerk.  This control mode does not use the CruiseVelocity, Expo_kV, or Expo_kA
/// configs.
///
/// If the specified acceleration is zero, the Acceleration under Motion Magic® configuration parameter is used
/// instead.  This allows for runtime adjustment of acceleration for advanced users.  Jerk is also specified in
/// the Motion Magic® persistent configuration values.  If Jerk is set to zero, Motion Magic® will produce a
/// trapezoidal acceleration profile.
///
/// Target velocity can also be changed on-the-fly and Motion Magic® will do its best to adjust the profile.
/// This control mode is based on torque current, so relevant closed-loop gains will use Amperes for the
/// numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicVelocityTorqueCurrentFOC {
    /// Target velocity to drive toward in rotations per second.  This can be
    /// changed on-the fly.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// This is the absolute Acceleration to use generating the profile.  If
    /// this parameter is zero, the Acceleration persistent configuration parameter
    /// is used instead. Acceleration is in rotations per second squared.  If
    /// nonzero, the signage does not matter as the absolute value is used.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicVelocityTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(velocity: f64) -> Self {
        Self {
            velocity,
            acceleration: 0.0,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicVelocityTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final velocity using a motion profile.
/// This allows smooth transitions between velocity set points.  Users can
/// optionally provide a voltage feedforward.
///
/// Motion Magic® Velocity produces a motion profile in real-time while attempting to honor the specified
/// Acceleration and (optional) Jerk.  This control mode does not use the CruiseVelocity, Expo_kV, or Expo_kA
/// configs.
///
/// If the specified acceleration is zero, the Acceleration under Motion Magic® configuration parameter is used
/// instead.  This allows for runtime adjustment of acceleration for advanced users.  Jerk is also specified in
/// the Motion Magic® persistent configuration values.  If Jerk is set to zero, Motion Magic® will produce a
/// trapezoidal acceleration profile.
///
/// Target velocity can also be changed on-the-fly and Motion Magic® will do its best to adjust the profile.
/// This control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicVelocityVoltage {
    /// Target velocity to drive toward in rotations per second.  This can be
    /// changed on-the fly.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// This is the absolute Acceleration to use generating the profile.  If
    /// this parameter is zero, the Acceleration persistent configuration parameter
    /// is used instead. Acceleration is in rotations per second squared.  If
    /// nonzero, the signage does not matter as the absolute value is used.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts. This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicVelocityVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(velocity: f64) -> Self {
        Self {
            velocity,
            acceleration: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicVelocityVoltage"
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requests Motion Magic® to target a final position using a motion profile.
/// Users can optionally provide a voltage feedforward.
///
/// Motion Magic® produces a motion profile in real-time while attempting to honor the Cruise Velocity,
/// Acceleration, and (optional) Jerk specified via the Motion Magic® configuration values.  This control mode
/// does not use the Expo_kV or Expo_kA configs.
///
/// Target position can be changed on-the-fly and Motion Magic® will do its best to adjust the profile.  This
/// control mode is voltage-based, so relevant closed-loop gains will use Volts for the numerator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicVoltage {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts. This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MotionMagicVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MotionMagicVoltage"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Plays a single tone at the user specified frequency.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MusicTone {
    /// Sound frequency to play.  A value of zero will silence the device. The
    /// effective frequency range is 10-20000 Hz.  Any nonzero frequency less than 10
    /// Hz will be capped to 10 Hz.  Any frequency above 20 kHz will be capped to 20
    /// kHz.
    ///
    /// - Units: Hz
    pub audio_frequency: f64,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl MusicTone {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(audio_frequency: f64) -> Self {
        Self {
            audio_frequency,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "MusicTone"
    }

    /// Modifies this Control Request's AudioFrequency parameter and returns itself.
    pub const fn with_audio_frequency(mut self, new_audio_frequency: f64) -> Self {
        self.audio_frequency = new_audio_frequency;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request neutral output of actuator. The applied brake type is determined by
/// the NeutralMode configuration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NeutralOut {
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl NeutralOut {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new() -> Self {
        Self {
            use_timesync: false,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "NeutralOut"
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

impl Default for NeutralOut {
    fn default() -> Self {
        Self::new()
    }
}

/// Request PID to target position with duty cycle feedforward.
///
/// This control mode will set the motor's position setpoint to the position specified by the user. In
/// addition, it will apply an additional duty cycle as an arbitrary feedforward value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionDutyCycle {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Velocity to drive toward in rotations per second. This is typically
    /// used for motion profiles generated by the robot program.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl PositionDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            velocity: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "PositionDutyCycle"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro;
/// Request PID to target position with torque current feedforward.
///
/// This control mode will set the motor's position setpoint to the position specified by the user. In
/// addition, it will apply an additional torque current as an arbitrary feedforward value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionTorqueCurrentFOC {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Velocity to drive toward in rotations per second. This is typically
    /// used for motion profiles generated by the robot program.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl PositionTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            velocity: 0.0,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "PositionTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target position with voltage feedforward
///
/// This control mode will set the motor's position setpoint to the position specified by the user. In
/// addition, it will apply an additional voltage as an arbitrary feedforward value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionVoltage {
    /// Position to drive toward in rotations.
    ///
    /// - Units: rotations
    pub position: f64,
    /// Velocity to drive toward in rotations per second. This is typically
    /// used for motion profiles generated by the robot program.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts. This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl PositionVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(position: f64) -> Self {
        Self {
            position,
            velocity: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "PositionVoltage"
    }

    /// Modifies this Control Request's Position parameter and returns itself.
    pub const fn with_position(mut self, new_position: f64) -> Self {
        self.position = new_position;
        self
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Applies full neutral-brake by shorting motor leads together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticBrake {
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl StaticBrake {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new() -> Self {
        Self {
            use_timesync: false,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "StaticBrake"
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

impl Default for StaticBrake {
    fn default() -> Self {
        Self::new()
    }
}

/// Follow the motor output of another Talon while ignoring the leader's invert
/// setting.
///
/// The follower will atomically change its output type when it receives the leader's latest output status
/// signal (DutyCycle, MotorVoltage, TorqueCurrent). If Talon is in torque control, the torque is copied -
/// which will increase the total torque applied. If Talon is in duty cycle output control, the duty cycle is
/// matched. If Talon is in voltage output control, the motor voltage is matched. Motor direction is strictly
/// determined by the configured invert and not the leader. If you want motor direction to match or oppose the
/// leader, use Follower instead.
///
/// The leader must ensure the status signal corresponding to its control output type (DutyCycle, MotorVoltage,
/// TorqueCurrent) is enabled. The update rate of the status signal determines the update rate of the
/// follower's output and should be no slower than 20 Hz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrictFollower {
    /// Device ID of the leader to follow.
    pub leader_id: i32,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl StrictFollower {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(leader_id: i32) -> Self {
        Self {
            leader_id,
            update_freq_hz: 20.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "StrictFollower"
    }

    /// Modifies this Control Request's LeaderID parameter and returns itself.
    pub const fn with_leader_id(mut self, new_leader_id: i32) -> Self {
        self.leader_id = new_leader_id;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro;
/// Request a specified motor current (field oriented control).
///
/// This control request will drive the motor to the requested motor (stator) current value.  This leverages
/// field oriented control (FOC), which means greater peak power than what is documented.  This scales to
/// torque based on Motor's kT constant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorqueCurrentFOC {
    /// Amount of motor current in Amperes
    ///
    /// - Units: A
    pub output: f64,
    /// The maximum absolute motor output that can be applied, which
    /// effectively limits the velocity. For example, 0.50 means no more than 50%
    /// output in either direction.  This is useful for preventing the motor from
    /// spinning to its terminal velocity when there is no external torque applied
    /// unto the rotor.  Note this is absolute maximum, so the value should be
    /// between zero and one.
    ///
    /// - Units: fractional
    pub max_abs_duty_cycle: f64,
    /// Deadband in Amperes.  If torque request is within deadband, the bridge
    /// output is neutral. If deadband is set to zero then there is effectively no
    /// deadband. Note if deadband is zero, a free spinning motor will spin for quite
    /// a while as the firmware attempts to hold the motor's bemf. If user expects
    /// motor to cease spinning quickly with a demand of zero, we recommend a
    /// deadband of one Ampere. This value will be converted to an integral value of
    /// amps.
    ///
    /// - Units: A
    pub deadband: f64,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl TorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(output: f64) -> Self {
        Self {
            output,
            max_abs_duty_cycle: 1.0,
            deadband: 0.0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "TorqueCurrentFOC"
    }

    /// Modifies this Control Request's Output parameter and returns itself.
    pub const fn with_output(mut self, new_output: f64) -> Self {
        self.output = new_output;
        self
    }

    /// Modifies this Control Request's MaxAbsDutyCycle parameter and returns itself.
    pub const fn with_max_abs_duty_cycle(mut self, new_max_abs_duty_cycle: f64) -> Self {
        self.max_abs_duty_cycle = new_max_abs_duty_cycle;
        self
    }

    /// Modifies this Control Request's Deadband parameter and returns itself.
    pub const fn with_deadband(mut self, new_deadband: f64) -> Self {
        self.deadband = new_deadband;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target velocity with duty cycle feedforward.
///
/// This control mode will set the motor's velocity setpoint to the velocity specified by the user. In
/// addition, it will apply an additional voltage as an arbitrary feedforward value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VelocityDutyCycle {
    /// Velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Acceleration to drive toward in rotations per second squared. This is
    /// typically used for motion profiles generated by the robot program.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in fractional units between -1 and +1. This is
    /// added to the output of the onboard feedforward terms.
    ///
    /// - Units: fractional
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl VelocityDutyCycle {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(velocity: f64) -> Self {
        Self {
            velocity,
            acceleration: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "VelocityDutyCycle"
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Requires Phoenix Pro;
/// Request PID to target velocity with torque current feedforward.
///
/// This control mode will set the motor's velocity setpoint to the velocity specified by the user. In
/// addition, it will apply an additional torque current as an arbitrary feedforward value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VelocityTorqueCurrentFOC {
    /// Velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Acceleration to drive toward in rotations per second squared. This is
    /// typically used for motion profiles generated by the robot program.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Feedforward to apply in torque current in Amperes. This is added to
    /// the output of the onboard feedforward terms.
    ///
    /// User can use motor's kT to scale Newton-meter to Amperes.
    ///
    /// - Units: A
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to coast the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0A (zero torque).
    pub override_coast_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl VelocityTorqueCurrentFOC {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(velocity: f64) -> Self {
        Self {
            velocity,
            acceleration: 0.0,
            feed_forward: 0.0,
            slot: 0,
            override_coast_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "VelocityTorqueCurrentFOC"
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideCoastDurNeutral parameter and returns itself.
    pub const fn with_override_coast_dur_neutral(
        mut self,
        new_override_coast_dur_neutral: bool,
    ) -> Self {
        self.override_coast_dur_neutral = new_override_coast_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request PID to target velocity with voltage feedforward.
///
/// This control mode will set the motor's velocity setpoint to the velocity specified by the user. In
/// addition, it will apply an additional voltage as an arbitrary feedforward value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VelocityVoltage {
    /// Velocity to drive toward in rotations per second.
    ///
    /// - Units: rotations per second
    pub velocity: f64,
    /// Acceleration to drive toward in rotations per second squared. This is
    /// typically used for motion profiles generated by the robot program.
    ///
    /// - Units: rotations per second²
    pub acceleration: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Feedforward to apply in volts This is added to the output of the
    /// onboard feedforward terms.
    ///
    /// - Units: Volts
    pub feed_forward: f64,
    /// Select which gains are applied by selecting the slot.  Use the
    /// configuration api to set the gain values for the selected slot before
    /// enabling this feature. Slot must be within \[0,2\].
    pub slot: i32,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl VelocityVoltage {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(velocity: f64) -> Self {
        Self {
            velocity,
            acceleration: 0.0,
            enable_foc: true,
            feed_forward: 0.0,
            slot: 0,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "VelocityVoltage"
    }

    /// Modifies this Control Request's Velocity parameter and returns itself.
    pub const fn with_velocity(mut self, new_velocity: f64) -> Self {
        self.velocity = new_velocity;
        self
    }

    /// Modifies this Control Request's Acceleration parameter and returns itself.
    pub const fn with_acceleration(mut self, new_acceleration: f64) -> Self {
        self.acceleration = new_acceleration;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's FeedForward parameter and returns itself.
    pub const fn with_feed_forward(mut self, new_feed_forward: f64) -> Self {
        self.feed_forward = new_feed_forward;
        self
    }

    /// Modifies this Control Request's Slot parameter and returns itself.
    pub const fn with_slot(mut self, new_slot: i32) -> Self {
        self.slot = new_slot;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Request a specified voltage.
///
/// This control mode will attempt to apply the specified voltage to the motor. If the supply voltage is below
/// the requested voltage, the motor controller will output the supply voltage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoltageOut {
    /// Voltage to attempt to drive at
    ///
    /// - Units: Volts
    pub output: f64,
    /// Set to true to use FOC commutation (requires Phoenix Pro), which
    /// increases peak power by ~15% on supported devices (see
    /// hardware#traits#SupportsFOC). Set to false to use trapezoidal commutation.
    ///
    /// FOC improves motor performance by leveraging torque (current) control.
    /// However, this may be inconvenient for applications that require specifying
    /// duty cycle or voltage.  CTR-Electronics has developed a hybrid method that
    /// combines the performances gains of FOC while still allowing applications to
    /// provide duty cycle or voltage demand.  This not to be confused with simple
    /// sinusoidal control or phase voltage control which lacks the performance
    /// gains.
    pub enable_foc: bool,
    /// Set to true to static-brake the rotor when output is zero (or within
    /// deadband).  Set to false to use the NeutralMode configuration setting
    /// (default). This flag exists to provide the fundamental behavior of this
    /// control when output is zero, which is to provide 0V to the motor.
    pub override_brake_dur_neutral: bool,
    /// Set to true to force forward limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_forward_motion: bool,
    /// Set to true to force reverse limiting.  This allows users to use other
    /// limit switch sensors connected to robot controller.  This also allows use of
    /// active sensors that require external power.
    pub limit_reverse_motion: bool,
    /// Set to true to ignore hardware limit switches and the
    /// LimitForwardMotion and LimitReverseMotion parameters, instead allowing
    /// motion.
    ///
    /// This can be useful on mechanisms such as an intake/feeder, where a limit
    /// switch stops motion while intaking but should be ignored when feeding to a
    /// shooter.
    ///
    /// The hardware limit faults and Forward/ReverseLimit signals will still report
    /// the values of the limit switches regardless of this parameter.
    pub ignore_hardware_limits: bool,
    /// Set to true to ignore software limits, instead allowing motion.
    ///
    /// This can be useful when calibrating the zero point of a mechanism such as an
    /// elevator.
    ///
    /// The software limit faults will still report the values of the software limits
    /// regardless of this parameter.
    pub ignore_software_limits: bool,
    /// Set to true to delay applying this control request until a timesync
    /// boundary (requires Phoenix Pro and CANivore). This eliminates the impact of
    /// nondeterministic network delays in exchange for a larger but deterministic
    /// control latency.
    ///
    /// This requires setting the ControlTimesyncFreqHz config in MotorOutputConfigs.
    /// Additionally, when this is enabled, the UpdateFreqHz of this request should
    /// be set to 0 Hz.
    pub use_timesync: bool,
    /// The frequency at which this control will update.
    /// This is designated in Hertz, with a minimum of 20 Hz
    /// (every 50 ms) and a maximum of 1000 Hz (every 1 ms).
    /// Some update frequencies are not supported and will be
    /// promoted up to the next highest supported frequency.
    ///
    /// If this field is set to 0 Hz, the control request will
    /// be sent immediately as a one-shot frame. This may be useful
    /// for advanced applications that require outputs to be
    /// synchronized with data acquisition. In this case, we
    /// recommend not exceeding 50 ms between control calls.
    pub update_freq_hz: f64,
}

impl VoltageOut {
    /// The request with the required fields given and the rest at their defaults.
    pub const fn new(output: f64) -> Self {
        Self {
            output,
            enable_foc: true,
            override_brake_dur_neutral: false,
            limit_forward_motion: false,
            limit_reverse_motion: false,
            ignore_hardware_limits: false,
            ignore_software_limits: false,
            use_timesync: false,
            update_freq_hz: 100.0,
        }
    }

    /// The C++ `GetName()`.
    pub const fn get_name(&self) -> &'static str {
        "VoltageOut"
    }

    /// Modifies this Control Request's Output parameter and returns itself.
    pub const fn with_output(mut self, new_output: f64) -> Self {
        self.output = new_output;
        self
    }

    /// Modifies this Control Request's EnableFOC parameter and returns itself.
    pub const fn with_enable_foc(mut self, new_enable_foc: bool) -> Self {
        self.enable_foc = new_enable_foc;
        self
    }

    /// Modifies this Control Request's OverrideBrakeDurNeutral parameter and returns itself.
    pub const fn with_override_brake_dur_neutral(
        mut self,
        new_override_brake_dur_neutral: bool,
    ) -> Self {
        self.override_brake_dur_neutral = new_override_brake_dur_neutral;
        self
    }

    /// Modifies this Control Request's LimitForwardMotion parameter and returns itself.
    pub const fn with_limit_forward_motion(mut self, new_limit_forward_motion: bool) -> Self {
        self.limit_forward_motion = new_limit_forward_motion;
        self
    }

    /// Modifies this Control Request's LimitReverseMotion parameter and returns itself.
    pub const fn with_limit_reverse_motion(mut self, new_limit_reverse_motion: bool) -> Self {
        self.limit_reverse_motion = new_limit_reverse_motion;
        self
    }

    /// Modifies this Control Request's IgnoreHardwareLimits parameter and returns itself.
    pub const fn with_ignore_hardware_limits(mut self, new_ignore_hardware_limits: bool) -> Self {
        self.ignore_hardware_limits = new_ignore_hardware_limits;
        self
    }

    /// Modifies this Control Request's IgnoreSoftwareLimits parameter and returns itself.
    pub const fn with_ignore_software_limits(mut self, new_ignore_software_limits: bool) -> Self {
        self.ignore_software_limits = new_ignore_software_limits;
        self
    }

    /// Modifies this Control Request's UseTimesync parameter and returns itself.
    pub const fn with_use_timesync(mut self, new_use_timesync: bool) -> Self {
        self.use_timesync = new_use_timesync;
        self
    }

    /// Modifies this Control Request's UpdateFreqHz parameter and returns itself.
    pub const fn with_update_freq_hz(mut self, new_update_freq_hz: f64) -> Self {
        self.update_freq_hz = new_update_freq_hz;
        self
    }
}

/// Any control request a TalonFX accepts (the C++ `ControlRequest` base class).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlRequest {
    /// Generic empty control (does nothing).
    EmptyControl,
    /// [`CoastOut`]
    CoastOut(CoastOut),
    /// [`DifferentialDutyCycle`]
    DifferentialDutyCycle(DifferentialDutyCycle),
    /// [`DifferentialFollower`]
    DifferentialFollower(DifferentialFollower),
    /// [`DifferentialMotionMagicDutyCycle`]
    DifferentialMotionMagicDutyCycle(DifferentialMotionMagicDutyCycle),
    /// [`DifferentialMotionMagicExpoDutyCycle`]
    DifferentialMotionMagicExpoDutyCycle(DifferentialMotionMagicExpoDutyCycle),
    /// [`DifferentialMotionMagicExpoVoltage`]
    DifferentialMotionMagicExpoVoltage(DifferentialMotionMagicExpoVoltage),
    /// [`DifferentialMotionMagicVelocityDutyCycle`]
    DifferentialMotionMagicVelocityDutyCycle(DifferentialMotionMagicVelocityDutyCycle),
    /// [`DifferentialMotionMagicVelocityVoltage`]
    DifferentialMotionMagicVelocityVoltage(DifferentialMotionMagicVelocityVoltage),
    /// [`DifferentialMotionMagicVoltage`]
    DifferentialMotionMagicVoltage(DifferentialMotionMagicVoltage),
    /// [`DifferentialPositionDutyCycle`]
    DifferentialPositionDutyCycle(DifferentialPositionDutyCycle),
    /// [`DifferentialPositionVoltage`]
    DifferentialPositionVoltage(DifferentialPositionVoltage),
    /// [`DifferentialStrictFollower`]
    DifferentialStrictFollower(DifferentialStrictFollower),
    /// [`DifferentialVelocityDutyCycle`]
    DifferentialVelocityDutyCycle(DifferentialVelocityDutyCycle),
    /// [`DifferentialVelocityVoltage`]
    DifferentialVelocityVoltage(DifferentialVelocityVoltage),
    /// [`DifferentialVoltage`]
    DifferentialVoltage(DifferentialVoltage),
    /// [`DutyCycleOut`]
    DutyCycleOut(DutyCycleOut),
    /// [`DynamicMotionMagicDutyCycle`]
    DynamicMotionMagicDutyCycle(DynamicMotionMagicDutyCycle),
    /// [`DynamicMotionMagicExpoDutyCycle`]
    DynamicMotionMagicExpoDutyCycle(DynamicMotionMagicExpoDutyCycle),
    /// [`DynamicMotionMagicExpoTorqueCurrentFOC`]
    DynamicMotionMagicExpoTorqueCurrentFOC(DynamicMotionMagicExpoTorqueCurrentFOC),
    /// [`DynamicMotionMagicExpoVoltage`]
    DynamicMotionMagicExpoVoltage(DynamicMotionMagicExpoVoltage),
    /// [`DynamicMotionMagicTorqueCurrentFOC`]
    DynamicMotionMagicTorqueCurrentFOC(DynamicMotionMagicTorqueCurrentFOC),
    /// [`DynamicMotionMagicVoltage`]
    DynamicMotionMagicVoltage(DynamicMotionMagicVoltage),
    /// [`Follower`]
    Follower(Follower),
    /// [`MotionMagicDutyCycle`]
    MotionMagicDutyCycle(MotionMagicDutyCycle),
    /// [`MotionMagicExpoDutyCycle`]
    MotionMagicExpoDutyCycle(MotionMagicExpoDutyCycle),
    /// [`MotionMagicExpoTorqueCurrentFOC`]
    MotionMagicExpoTorqueCurrentFOC(MotionMagicExpoTorqueCurrentFOC),
    /// [`MotionMagicExpoVoltage`]
    MotionMagicExpoVoltage(MotionMagicExpoVoltage),
    /// [`MotionMagicTorqueCurrentFOC`]
    MotionMagicTorqueCurrentFOC(MotionMagicTorqueCurrentFOC),
    /// [`MotionMagicVelocityDutyCycle`]
    MotionMagicVelocityDutyCycle(MotionMagicVelocityDutyCycle),
    /// [`MotionMagicVelocityTorqueCurrentFOC`]
    MotionMagicVelocityTorqueCurrentFOC(MotionMagicVelocityTorqueCurrentFOC),
    /// [`MotionMagicVelocityVoltage`]
    MotionMagicVelocityVoltage(MotionMagicVelocityVoltage),
    /// [`MotionMagicVoltage`]
    MotionMagicVoltage(MotionMagicVoltage),
    /// [`MusicTone`]
    MusicTone(MusicTone),
    /// [`NeutralOut`]
    NeutralOut(NeutralOut),
    /// [`PositionDutyCycle`]
    PositionDutyCycle(PositionDutyCycle),
    /// [`PositionTorqueCurrentFOC`]
    PositionTorqueCurrentFOC(PositionTorqueCurrentFOC),
    /// [`PositionVoltage`]
    PositionVoltage(PositionVoltage),
    /// [`StaticBrake`]
    StaticBrake(StaticBrake),
    /// [`StrictFollower`]
    StrictFollower(StrictFollower),
    /// [`TorqueCurrentFOC`]
    TorqueCurrentFOC(TorqueCurrentFOC),
    /// [`VelocityDutyCycle`]
    VelocityDutyCycle(VelocityDutyCycle),
    /// [`VelocityTorqueCurrentFOC`]
    VelocityTorqueCurrentFOC(VelocityTorqueCurrentFOC),
    /// [`VelocityVoltage`]
    VelocityVoltage(VelocityVoltage),
    /// [`VoltageOut`]
    VoltageOut(VoltageOut),
}

impl ControlRequest {
    /// The C++ `GetName()` of the request.
    pub const fn get_name(&self) -> &'static str {
        match self {
            Self::EmptyControl => "EmptyControl",
            Self::CoastOut(_) => "CoastOut",
            Self::DifferentialDutyCycle(_) => "DifferentialDutyCycle",
            Self::DifferentialFollower(_) => "DifferentialFollower",
            Self::DifferentialMotionMagicDutyCycle(_) => "DifferentialMotionMagicDutyCycle",
            Self::DifferentialMotionMagicExpoDutyCycle(_) => "DifferentialMotionMagicExpoDutyCycle",
            Self::DifferentialMotionMagicExpoVoltage(_) => "DifferentialMotionMagicExpoVoltage",
            Self::DifferentialMotionMagicVelocityDutyCycle(_) => {
                "DifferentialMotionMagicVelocityDutyCycle"
            }
            Self::DifferentialMotionMagicVelocityVoltage(_) => {
                "DifferentialMotionMagicVelocityVoltage"
            }
            Self::DifferentialMotionMagicVoltage(_) => "DifferentialMotionMagicVoltage",
            Self::DifferentialPositionDutyCycle(_) => "DifferentialPositionDutyCycle",
            Self::DifferentialPositionVoltage(_) => "DifferentialPositionVoltage",
            Self::DifferentialStrictFollower(_) => "DifferentialStrictFollower",
            Self::DifferentialVelocityDutyCycle(_) => "DifferentialVelocityDutyCycle",
            Self::DifferentialVelocityVoltage(_) => "DifferentialVelocityVoltage",
            Self::DifferentialVoltage(_) => "DifferentialVoltage",
            Self::DutyCycleOut(_) => "DutyCycleOut",
            Self::DynamicMotionMagicDutyCycle(_) => "DynamicMotionMagicDutyCycle",
            Self::DynamicMotionMagicExpoDutyCycle(_) => "DynamicMotionMagicExpoDutyCycle",
            Self::DynamicMotionMagicExpoTorqueCurrentFOC(_) => {
                "DynamicMotionMagicExpoTorqueCurrentFOC"
            }
            Self::DynamicMotionMagicExpoVoltage(_) => "DynamicMotionMagicExpoVoltage",
            Self::DynamicMotionMagicTorqueCurrentFOC(_) => "DynamicMotionMagicTorqueCurrentFOC",
            Self::DynamicMotionMagicVoltage(_) => "DynamicMotionMagicVoltage",
            Self::Follower(_) => "Follower",
            Self::MotionMagicDutyCycle(_) => "MotionMagicDutyCycle",
            Self::MotionMagicExpoDutyCycle(_) => "MotionMagicExpoDutyCycle",
            Self::MotionMagicExpoTorqueCurrentFOC(_) => "MotionMagicExpoTorqueCurrentFOC",
            Self::MotionMagicExpoVoltage(_) => "MotionMagicExpoVoltage",
            Self::MotionMagicTorqueCurrentFOC(_) => "MotionMagicTorqueCurrentFOC",
            Self::MotionMagicVelocityDutyCycle(_) => "MotionMagicVelocityDutyCycle",
            Self::MotionMagicVelocityTorqueCurrentFOC(_) => "MotionMagicVelocityTorqueCurrentFOC",
            Self::MotionMagicVelocityVoltage(_) => "MotionMagicVelocityVoltage",
            Self::MotionMagicVoltage(_) => "MotionMagicVoltage",
            Self::MusicTone(_) => "MusicTone",
            Self::NeutralOut(_) => "NeutralOut",
            Self::PositionDutyCycle(_) => "PositionDutyCycle",
            Self::PositionTorqueCurrentFOC(_) => "PositionTorqueCurrentFOC",
            Self::PositionVoltage(_) => "PositionVoltage",
            Self::StaticBrake(_) => "StaticBrake",
            Self::StrictFollower(_) => "StrictFollower",
            Self::TorqueCurrentFOC(_) => "TorqueCurrentFOC",
            Self::VelocityDutyCycle(_) => "VelocityDutyCycle",
            Self::VelocityTorqueCurrentFOC(_) => "VelocityTorqueCurrentFOC",
            Self::VelocityVoltage(_) => "VelocityVoltage",
            Self::VoltageOut(_) => "VoltageOut",
        }
    }

    /// The request's update frequency (Hz); 0 for EmptyControl.
    pub const fn update_freq_hz(&self) -> f64 {
        match self {
            Self::EmptyControl => 0.0,
            Self::CoastOut(r) => r.update_freq_hz,
            Self::DifferentialDutyCycle(r) => r.update_freq_hz,
            Self::DifferentialFollower(r) => r.update_freq_hz,
            Self::DifferentialMotionMagicDutyCycle(r) => r.update_freq_hz,
            Self::DifferentialMotionMagicExpoDutyCycle(r) => r.update_freq_hz,
            Self::DifferentialMotionMagicExpoVoltage(r) => r.update_freq_hz,
            Self::DifferentialMotionMagicVelocityDutyCycle(r) => r.update_freq_hz,
            Self::DifferentialMotionMagicVelocityVoltage(r) => r.update_freq_hz,
            Self::DifferentialMotionMagicVoltage(r) => r.update_freq_hz,
            Self::DifferentialPositionDutyCycle(r) => r.update_freq_hz,
            Self::DifferentialPositionVoltage(r) => r.update_freq_hz,
            Self::DifferentialStrictFollower(r) => r.update_freq_hz,
            Self::DifferentialVelocityDutyCycle(r) => r.update_freq_hz,
            Self::DifferentialVelocityVoltage(r) => r.update_freq_hz,
            Self::DifferentialVoltage(r) => r.update_freq_hz,
            Self::DutyCycleOut(r) => r.update_freq_hz,
            Self::DynamicMotionMagicDutyCycle(r) => r.update_freq_hz,
            Self::DynamicMotionMagicExpoDutyCycle(r) => r.update_freq_hz,
            Self::DynamicMotionMagicExpoTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::DynamicMotionMagicExpoVoltage(r) => r.update_freq_hz,
            Self::DynamicMotionMagicTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::DynamicMotionMagicVoltage(r) => r.update_freq_hz,
            Self::Follower(r) => r.update_freq_hz,
            Self::MotionMagicDutyCycle(r) => r.update_freq_hz,
            Self::MotionMagicExpoDutyCycle(r) => r.update_freq_hz,
            Self::MotionMagicExpoTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::MotionMagicExpoVoltage(r) => r.update_freq_hz,
            Self::MotionMagicTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::MotionMagicVelocityDutyCycle(r) => r.update_freq_hz,
            Self::MotionMagicVelocityTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::MotionMagicVelocityVoltage(r) => r.update_freq_hz,
            Self::MotionMagicVoltage(r) => r.update_freq_hz,
            Self::MusicTone(r) => r.update_freq_hz,
            Self::NeutralOut(r) => r.update_freq_hz,
            Self::PositionDutyCycle(r) => r.update_freq_hz,
            Self::PositionTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::PositionVoltage(r) => r.update_freq_hz,
            Self::StaticBrake(r) => r.update_freq_hz,
            Self::StrictFollower(r) => r.update_freq_hz,
            Self::TorqueCurrentFOC(r) => r.update_freq_hz,
            Self::VelocityDutyCycle(r) => r.update_freq_hz,
            Self::VelocityTorqueCurrentFOC(r) => r.update_freq_hz,
            Self::VelocityVoltage(r) => r.update_freq_hz,
            Self::VoltageOut(r) => r.update_freq_hz,
        }
    }
}

impl From<CoastOut> for ControlRequest {
    fn from(r: CoastOut) -> Self {
        Self::CoastOut(r)
    }
}

impl From<&CoastOut> for ControlRequest {
    fn from(r: &CoastOut) -> Self {
        Self::CoastOut(*r)
    }
}

impl From<DifferentialDutyCycle> for ControlRequest {
    fn from(r: DifferentialDutyCycle) -> Self {
        Self::DifferentialDutyCycle(r)
    }
}

impl From<&DifferentialDutyCycle> for ControlRequest {
    fn from(r: &DifferentialDutyCycle) -> Self {
        Self::DifferentialDutyCycle(*r)
    }
}

impl From<DifferentialFollower> for ControlRequest {
    fn from(r: DifferentialFollower) -> Self {
        Self::DifferentialFollower(r)
    }
}

impl From<&DifferentialFollower> for ControlRequest {
    fn from(r: &DifferentialFollower) -> Self {
        Self::DifferentialFollower(*r)
    }
}

impl From<DifferentialMotionMagicDutyCycle> for ControlRequest {
    fn from(r: DifferentialMotionMagicDutyCycle) -> Self {
        Self::DifferentialMotionMagicDutyCycle(r)
    }
}

impl From<&DifferentialMotionMagicDutyCycle> for ControlRequest {
    fn from(r: &DifferentialMotionMagicDutyCycle) -> Self {
        Self::DifferentialMotionMagicDutyCycle(*r)
    }
}

impl From<DifferentialMotionMagicExpoDutyCycle> for ControlRequest {
    fn from(r: DifferentialMotionMagicExpoDutyCycle) -> Self {
        Self::DifferentialMotionMagicExpoDutyCycle(r)
    }
}

impl From<&DifferentialMotionMagicExpoDutyCycle> for ControlRequest {
    fn from(r: &DifferentialMotionMagicExpoDutyCycle) -> Self {
        Self::DifferentialMotionMagicExpoDutyCycle(*r)
    }
}

impl From<DifferentialMotionMagicExpoVoltage> for ControlRequest {
    fn from(r: DifferentialMotionMagicExpoVoltage) -> Self {
        Self::DifferentialMotionMagicExpoVoltage(r)
    }
}

impl From<&DifferentialMotionMagicExpoVoltage> for ControlRequest {
    fn from(r: &DifferentialMotionMagicExpoVoltage) -> Self {
        Self::DifferentialMotionMagicExpoVoltage(*r)
    }
}

impl From<DifferentialMotionMagicVelocityDutyCycle> for ControlRequest {
    fn from(r: DifferentialMotionMagicVelocityDutyCycle) -> Self {
        Self::DifferentialMotionMagicVelocityDutyCycle(r)
    }
}

impl From<&DifferentialMotionMagicVelocityDutyCycle> for ControlRequest {
    fn from(r: &DifferentialMotionMagicVelocityDutyCycle) -> Self {
        Self::DifferentialMotionMagicVelocityDutyCycle(*r)
    }
}

impl From<DifferentialMotionMagicVelocityVoltage> for ControlRequest {
    fn from(r: DifferentialMotionMagicVelocityVoltage) -> Self {
        Self::DifferentialMotionMagicVelocityVoltage(r)
    }
}

impl From<&DifferentialMotionMagicVelocityVoltage> for ControlRequest {
    fn from(r: &DifferentialMotionMagicVelocityVoltage) -> Self {
        Self::DifferentialMotionMagicVelocityVoltage(*r)
    }
}

impl From<DifferentialMotionMagicVoltage> for ControlRequest {
    fn from(r: DifferentialMotionMagicVoltage) -> Self {
        Self::DifferentialMotionMagicVoltage(r)
    }
}

impl From<&DifferentialMotionMagicVoltage> for ControlRequest {
    fn from(r: &DifferentialMotionMagicVoltage) -> Self {
        Self::DifferentialMotionMagicVoltage(*r)
    }
}

impl From<DifferentialPositionDutyCycle> for ControlRequest {
    fn from(r: DifferentialPositionDutyCycle) -> Self {
        Self::DifferentialPositionDutyCycle(r)
    }
}

impl From<&DifferentialPositionDutyCycle> for ControlRequest {
    fn from(r: &DifferentialPositionDutyCycle) -> Self {
        Self::DifferentialPositionDutyCycle(*r)
    }
}

impl From<DifferentialPositionVoltage> for ControlRequest {
    fn from(r: DifferentialPositionVoltage) -> Self {
        Self::DifferentialPositionVoltage(r)
    }
}

impl From<&DifferentialPositionVoltage> for ControlRequest {
    fn from(r: &DifferentialPositionVoltage) -> Self {
        Self::DifferentialPositionVoltage(*r)
    }
}

impl From<DifferentialStrictFollower> for ControlRequest {
    fn from(r: DifferentialStrictFollower) -> Self {
        Self::DifferentialStrictFollower(r)
    }
}

impl From<&DifferentialStrictFollower> for ControlRequest {
    fn from(r: &DifferentialStrictFollower) -> Self {
        Self::DifferentialStrictFollower(*r)
    }
}

impl From<DifferentialVelocityDutyCycle> for ControlRequest {
    fn from(r: DifferentialVelocityDutyCycle) -> Self {
        Self::DifferentialVelocityDutyCycle(r)
    }
}

impl From<&DifferentialVelocityDutyCycle> for ControlRequest {
    fn from(r: &DifferentialVelocityDutyCycle) -> Self {
        Self::DifferentialVelocityDutyCycle(*r)
    }
}

impl From<DifferentialVelocityVoltage> for ControlRequest {
    fn from(r: DifferentialVelocityVoltage) -> Self {
        Self::DifferentialVelocityVoltage(r)
    }
}

impl From<&DifferentialVelocityVoltage> for ControlRequest {
    fn from(r: &DifferentialVelocityVoltage) -> Self {
        Self::DifferentialVelocityVoltage(*r)
    }
}

impl From<DifferentialVoltage> for ControlRequest {
    fn from(r: DifferentialVoltage) -> Self {
        Self::DifferentialVoltage(r)
    }
}

impl From<&DifferentialVoltage> for ControlRequest {
    fn from(r: &DifferentialVoltage) -> Self {
        Self::DifferentialVoltage(*r)
    }
}

impl From<DutyCycleOut> for ControlRequest {
    fn from(r: DutyCycleOut) -> Self {
        Self::DutyCycleOut(r)
    }
}

impl From<&DutyCycleOut> for ControlRequest {
    fn from(r: &DutyCycleOut) -> Self {
        Self::DutyCycleOut(*r)
    }
}

impl From<DynamicMotionMagicDutyCycle> for ControlRequest {
    fn from(r: DynamicMotionMagicDutyCycle) -> Self {
        Self::DynamicMotionMagicDutyCycle(r)
    }
}

impl From<&DynamicMotionMagicDutyCycle> for ControlRequest {
    fn from(r: &DynamicMotionMagicDutyCycle) -> Self {
        Self::DynamicMotionMagicDutyCycle(*r)
    }
}

impl From<DynamicMotionMagicExpoDutyCycle> for ControlRequest {
    fn from(r: DynamicMotionMagicExpoDutyCycle) -> Self {
        Self::DynamicMotionMagicExpoDutyCycle(r)
    }
}

impl From<&DynamicMotionMagicExpoDutyCycle> for ControlRequest {
    fn from(r: &DynamicMotionMagicExpoDutyCycle) -> Self {
        Self::DynamicMotionMagicExpoDutyCycle(*r)
    }
}

impl From<DynamicMotionMagicExpoTorqueCurrentFOC> for ControlRequest {
    fn from(r: DynamicMotionMagicExpoTorqueCurrentFOC) -> Self {
        Self::DynamicMotionMagicExpoTorqueCurrentFOC(r)
    }
}

impl From<&DynamicMotionMagicExpoTorqueCurrentFOC> for ControlRequest {
    fn from(r: &DynamicMotionMagicExpoTorqueCurrentFOC) -> Self {
        Self::DynamicMotionMagicExpoTorqueCurrentFOC(*r)
    }
}

impl From<DynamicMotionMagicExpoVoltage> for ControlRequest {
    fn from(r: DynamicMotionMagicExpoVoltage) -> Self {
        Self::DynamicMotionMagicExpoVoltage(r)
    }
}

impl From<&DynamicMotionMagicExpoVoltage> for ControlRequest {
    fn from(r: &DynamicMotionMagicExpoVoltage) -> Self {
        Self::DynamicMotionMagicExpoVoltage(*r)
    }
}

impl From<DynamicMotionMagicTorqueCurrentFOC> for ControlRequest {
    fn from(r: DynamicMotionMagicTorqueCurrentFOC) -> Self {
        Self::DynamicMotionMagicTorqueCurrentFOC(r)
    }
}

impl From<&DynamicMotionMagicTorqueCurrentFOC> for ControlRequest {
    fn from(r: &DynamicMotionMagicTorqueCurrentFOC) -> Self {
        Self::DynamicMotionMagicTorqueCurrentFOC(*r)
    }
}

impl From<DynamicMotionMagicVoltage> for ControlRequest {
    fn from(r: DynamicMotionMagicVoltage) -> Self {
        Self::DynamicMotionMagicVoltage(r)
    }
}

impl From<&DynamicMotionMagicVoltage> for ControlRequest {
    fn from(r: &DynamicMotionMagicVoltage) -> Self {
        Self::DynamicMotionMagicVoltage(*r)
    }
}

impl From<Follower> for ControlRequest {
    fn from(r: Follower) -> Self {
        Self::Follower(r)
    }
}

impl From<&Follower> for ControlRequest {
    fn from(r: &Follower) -> Self {
        Self::Follower(*r)
    }
}

impl From<MotionMagicDutyCycle> for ControlRequest {
    fn from(r: MotionMagicDutyCycle) -> Self {
        Self::MotionMagicDutyCycle(r)
    }
}

impl From<&MotionMagicDutyCycle> for ControlRequest {
    fn from(r: &MotionMagicDutyCycle) -> Self {
        Self::MotionMagicDutyCycle(*r)
    }
}

impl From<MotionMagicExpoDutyCycle> for ControlRequest {
    fn from(r: MotionMagicExpoDutyCycle) -> Self {
        Self::MotionMagicExpoDutyCycle(r)
    }
}

impl From<&MotionMagicExpoDutyCycle> for ControlRequest {
    fn from(r: &MotionMagicExpoDutyCycle) -> Self {
        Self::MotionMagicExpoDutyCycle(*r)
    }
}

impl From<MotionMagicExpoTorqueCurrentFOC> for ControlRequest {
    fn from(r: MotionMagicExpoTorqueCurrentFOC) -> Self {
        Self::MotionMagicExpoTorqueCurrentFOC(r)
    }
}

impl From<&MotionMagicExpoTorqueCurrentFOC> for ControlRequest {
    fn from(r: &MotionMagicExpoTorqueCurrentFOC) -> Self {
        Self::MotionMagicExpoTorqueCurrentFOC(*r)
    }
}

impl From<MotionMagicExpoVoltage> for ControlRequest {
    fn from(r: MotionMagicExpoVoltage) -> Self {
        Self::MotionMagicExpoVoltage(r)
    }
}

impl From<&MotionMagicExpoVoltage> for ControlRequest {
    fn from(r: &MotionMagicExpoVoltage) -> Self {
        Self::MotionMagicExpoVoltage(*r)
    }
}

impl From<MotionMagicTorqueCurrentFOC> for ControlRequest {
    fn from(r: MotionMagicTorqueCurrentFOC) -> Self {
        Self::MotionMagicTorqueCurrentFOC(r)
    }
}

impl From<&MotionMagicTorqueCurrentFOC> for ControlRequest {
    fn from(r: &MotionMagicTorqueCurrentFOC) -> Self {
        Self::MotionMagicTorqueCurrentFOC(*r)
    }
}

impl From<MotionMagicVelocityDutyCycle> for ControlRequest {
    fn from(r: MotionMagicVelocityDutyCycle) -> Self {
        Self::MotionMagicVelocityDutyCycle(r)
    }
}

impl From<&MotionMagicVelocityDutyCycle> for ControlRequest {
    fn from(r: &MotionMagicVelocityDutyCycle) -> Self {
        Self::MotionMagicVelocityDutyCycle(*r)
    }
}

impl From<MotionMagicVelocityTorqueCurrentFOC> for ControlRequest {
    fn from(r: MotionMagicVelocityTorqueCurrentFOC) -> Self {
        Self::MotionMagicVelocityTorqueCurrentFOC(r)
    }
}

impl From<&MotionMagicVelocityTorqueCurrentFOC> for ControlRequest {
    fn from(r: &MotionMagicVelocityTorqueCurrentFOC) -> Self {
        Self::MotionMagicVelocityTorqueCurrentFOC(*r)
    }
}

impl From<MotionMagicVelocityVoltage> for ControlRequest {
    fn from(r: MotionMagicVelocityVoltage) -> Self {
        Self::MotionMagicVelocityVoltage(r)
    }
}

impl From<&MotionMagicVelocityVoltage> for ControlRequest {
    fn from(r: &MotionMagicVelocityVoltage) -> Self {
        Self::MotionMagicVelocityVoltage(*r)
    }
}

impl From<MotionMagicVoltage> for ControlRequest {
    fn from(r: MotionMagicVoltage) -> Self {
        Self::MotionMagicVoltage(r)
    }
}

impl From<&MotionMagicVoltage> for ControlRequest {
    fn from(r: &MotionMagicVoltage) -> Self {
        Self::MotionMagicVoltage(*r)
    }
}

impl From<MusicTone> for ControlRequest {
    fn from(r: MusicTone) -> Self {
        Self::MusicTone(r)
    }
}

impl From<&MusicTone> for ControlRequest {
    fn from(r: &MusicTone) -> Self {
        Self::MusicTone(*r)
    }
}

impl From<NeutralOut> for ControlRequest {
    fn from(r: NeutralOut) -> Self {
        Self::NeutralOut(r)
    }
}

impl From<&NeutralOut> for ControlRequest {
    fn from(r: &NeutralOut) -> Self {
        Self::NeutralOut(*r)
    }
}

impl From<PositionDutyCycle> for ControlRequest {
    fn from(r: PositionDutyCycle) -> Self {
        Self::PositionDutyCycle(r)
    }
}

impl From<&PositionDutyCycle> for ControlRequest {
    fn from(r: &PositionDutyCycle) -> Self {
        Self::PositionDutyCycle(*r)
    }
}

impl From<PositionTorqueCurrentFOC> for ControlRequest {
    fn from(r: PositionTorqueCurrentFOC) -> Self {
        Self::PositionTorqueCurrentFOC(r)
    }
}

impl From<&PositionTorqueCurrentFOC> for ControlRequest {
    fn from(r: &PositionTorqueCurrentFOC) -> Self {
        Self::PositionTorqueCurrentFOC(*r)
    }
}

impl From<PositionVoltage> for ControlRequest {
    fn from(r: PositionVoltage) -> Self {
        Self::PositionVoltage(r)
    }
}

impl From<&PositionVoltage> for ControlRequest {
    fn from(r: &PositionVoltage) -> Self {
        Self::PositionVoltage(*r)
    }
}

impl From<StaticBrake> for ControlRequest {
    fn from(r: StaticBrake) -> Self {
        Self::StaticBrake(r)
    }
}

impl From<&StaticBrake> for ControlRequest {
    fn from(r: &StaticBrake) -> Self {
        Self::StaticBrake(*r)
    }
}

impl From<StrictFollower> for ControlRequest {
    fn from(r: StrictFollower) -> Self {
        Self::StrictFollower(r)
    }
}

impl From<&StrictFollower> for ControlRequest {
    fn from(r: &StrictFollower) -> Self {
        Self::StrictFollower(*r)
    }
}

impl From<TorqueCurrentFOC> for ControlRequest {
    fn from(r: TorqueCurrentFOC) -> Self {
        Self::TorqueCurrentFOC(r)
    }
}

impl From<&TorqueCurrentFOC> for ControlRequest {
    fn from(r: &TorqueCurrentFOC) -> Self {
        Self::TorqueCurrentFOC(*r)
    }
}

impl From<VelocityDutyCycle> for ControlRequest {
    fn from(r: VelocityDutyCycle) -> Self {
        Self::VelocityDutyCycle(r)
    }
}

impl From<&VelocityDutyCycle> for ControlRequest {
    fn from(r: &VelocityDutyCycle) -> Self {
        Self::VelocityDutyCycle(*r)
    }
}

impl From<VelocityTorqueCurrentFOC> for ControlRequest {
    fn from(r: VelocityTorqueCurrentFOC) -> Self {
        Self::VelocityTorqueCurrentFOC(r)
    }
}

impl From<&VelocityTorqueCurrentFOC> for ControlRequest {
    fn from(r: &VelocityTorqueCurrentFOC) -> Self {
        Self::VelocityTorqueCurrentFOC(*r)
    }
}

impl From<VelocityVoltage> for ControlRequest {
    fn from(r: VelocityVoltage) -> Self {
        Self::VelocityVoltage(r)
    }
}

impl From<&VelocityVoltage> for ControlRequest {
    fn from(r: &VelocityVoltage) -> Self {
        Self::VelocityVoltage(*r)
    }
}

impl From<VoltageOut> for ControlRequest {
    fn from(r: VoltageOut) -> Self {
        Self::VoltageOut(r)
    }
}

impl From<&VoltageOut> for ControlRequest {
    fn from(r: &VoltageOut) -> Self {
        Self::VoltageOut(*r)
    }
}

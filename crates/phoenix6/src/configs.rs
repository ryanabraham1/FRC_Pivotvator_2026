// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (ctre/phoenix6/configs/*.hpp, core/Core*.hpp). Do not edit by hand.
//! Phoenix 6 configs (`ctre::phoenix6::configs`) with the C++ defaults.
//!
//! Units are Phoenix's: rotations (`_tr`), rotations per second, amps, volts, seconds,
//! degrees where the C++ field is in degrees (each field's doc says which).
//! `with_*` builders take and return `self` (usable in `const` items).

#![allow(
    clippy::doc_lazy_continuation,
    clippy::doc_overindented_list_items,
    clippy::excessive_precision
)]

use crate::signals::*;

/// Configs that affect audible components of the device.
///
/// Includes configuration for the beep on boot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AudioConfigs {
    /// If true, the TalonFX will beep during boot-up.  This is
    /// useful for general debugging, and defaults to true.  If rotor is
    /// moving during boot-up, the beep will not occur regardless of this
    /// setting.
    ///
    /// - Default Value: True
    pub beep_on_boot: bool,
    /// If true, the TalonFX will beep during configuration API
    /// calls if device is disabled.  This is useful for general debugging,
    /// and defaults to true.  Note that if the rotor is moving, the beep
    /// will not occur regardless of this setting.
    ///
    /// - Default Value: True
    pub beep_on_config: bool,
    /// If true, the TalonFX will allow Orchestra and MusicTone
    /// requests during disabled state.  This can be used to address corner
    /// cases when music features are needed when disabled.  This setting
    /// defaults to false.  Note that if the rotor is moving, music
    /// features are always disabled regardless of this setting.
    ///
    /// - Default Value: False
    pub allow_music_dur_disable: bool,
}

impl AudioConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            beep_on_boot: true,
            beep_on_config: true,
            allow_music_dur_disable: false,
        }
    }

    /// Modifies this configuration's BeepOnBoot parameter and returns itself.
    pub const fn with_beep_on_boot(mut self, new_beep_on_boot: bool) -> Self {
        self.beep_on_boot = new_beep_on_boot;
        self
    }

    /// Modifies this configuration's BeepOnConfig parameter and returns itself.
    pub const fn with_beep_on_config(mut self, new_beep_on_config: bool) -> Self {
        self.beep_on_config = new_beep_on_config;
        self
    }

    /// Modifies this configuration's AllowMusicDurDisable parameter and returns itself.
    pub const fn with_allow_music_dur_disable(mut self, new_allow_music_dur_disable: bool) -> Self {
        self.allow_music_dur_disable = new_allow_music_dur_disable;
        self
    }
}

impl Default for AudioConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect general behavior during closed-looping.
///
/// Includes Continuous Wrap features.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosedLoopGeneralConfigs {
    /// Wrap position error within \[-0.5, +0.5) mechanism rotations.
    /// Typically used for continuous position closed-loops like swerve
    /// azimuth.
    ///
    /// This uses the mechanism rotation value. If there is a gear
    /// ratio between the sensor and the mechanism, make sure to apply a
    /// SensorToMechanismRatio so the closed loop operates on the full
    /// rotation.
    ///
    /// - Default Value: False
    pub continuous_wrap: bool,
    /// Wrap differential difference position error within \[-0.5,
    /// +0.5) mechanism rotations.  Typically used for continuous position
    /// closed-loops like a differential wrist.
    ///
    /// This uses the differential difference rotation value. If
    /// there is a gear ratio on the difference axis, make sure to apply a
    /// SensorToDifferentialRatio so the closed loop operates on the full
    /// rotation.
    ///
    /// - Default Value: False
    pub differential_continuous_wrap: bool,
    /// The position closed-loop error threshold for gain
    /// scheduling. When the absolute value of the closed-loop error is
    /// within the threshold (inclusive), the PID controller will
    /// automatically switch gains according to the configured
    /// GainSchedBehavior of the slot.
    ///
    /// When this is zero (default), no gain scheduling will occur.
    /// Additionally, this does not take effect for velocity closed-loop
    /// controls.
    ///
    /// This can be used to implement a closed-loop deadband or,
    /// less commonly, to switch to weaker gains when close to the target.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 1.0
    /// - Default Value: 0.0
    /// - Units: rotations
    pub gain_sched_error_threshold: f64,
    /// The behavior of kP output as the error crosses the
    /// GainSchedErrorThreshold during gain scheduling. The output of kP
    /// can be adjusted to maintain continuity in output, or it can be left
    /// discontinuous.
    pub gain_sched_kp_behavior: GainSchedKpBehaviorValue,
}

impl ClosedLoopGeneralConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            continuous_wrap: false,
            differential_continuous_wrap: false,
            gain_sched_error_threshold: 0.0,
            gain_sched_kp_behavior: GainSchedKpBehaviorValue::Continuous,
        }
    }

    /// Modifies this configuration's ContinuousWrap parameter and returns itself.
    pub const fn with_continuous_wrap(mut self, new_continuous_wrap: bool) -> Self {
        self.continuous_wrap = new_continuous_wrap;
        self
    }

    /// Modifies this configuration's DifferentialContinuousWrap parameter and returns itself.
    pub const fn with_differential_continuous_wrap(
        mut self,
        new_differential_continuous_wrap: bool,
    ) -> Self {
        self.differential_continuous_wrap = new_differential_continuous_wrap;
        self
    }

    /// Modifies this configuration's GainSchedErrorThreshold parameter and returns itself.
    pub const fn with_gain_sched_error_threshold(
        mut self,
        new_gain_sched_error_threshold: f64,
    ) -> Self {
        self.gain_sched_error_threshold = new_gain_sched_error_threshold;
        self
    }

    /// Modifies this configuration's GainSchedKpBehavior parameter and returns itself.
    pub const fn with_gain_sched_kp_behavior(
        mut self,
        new_gain_sched_kp_behavior: GainSchedKpBehaviorValue,
    ) -> Self {
        self.gain_sched_kp_behavior = new_gain_sched_kp_behavior;
        self
    }
}

impl Default for ClosedLoopGeneralConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the closed-loop control of this motor
/// controller.
///
/// Closed-loop ramp rates for the various control types.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosedLoopRampsConfigs {
    /// If non-zero, this determines how much time to ramp from 0%
    /// output to 100% during the closed-loop DutyCycle control modes.
    ///
    /// If the goal is to limit acceleration, it is more useful to ramp the
    /// closed-loop setpoint instead of the output. This can be achieved
    /// using Motion Magic® controls.
    ///
    /// The acceleration and current draw of the motor can also be better
    /// restricted using current limits instead of a ramp rate.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 1
    /// - Default Value: 0
    /// - Units: seconds
    pub duty_cycle_closed_loop_ramp_period: f64,
    /// If non-zero, this determines how much time to ramp from 0V
    /// output to 12V during the closed-loop Voltage control modes.
    ///
    /// If the goal is to limit acceleration, it is more useful to ramp the
    /// closed-loop setpoint instead of the output. This can be achieved
    /// using Motion Magic® controls.
    ///
    /// The acceleration and current draw of the motor can also be better
    /// restricted using current limits instead of a ramp rate.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 1
    /// - Default Value: 0
    /// - Units: seconds
    pub voltage_closed_loop_ramp_period: f64,
    /// If non-zero, this determines how much time to ramp from 0A
    /// output to 300A during the closed-loop TorqueCurrent control modes.
    ///
    /// Since TorqueCurrent is directly proportional to acceleration, this
    /// ramp limits jerk instead of acceleration.
    ///
    /// If the goal is to limit acceleration or jerk, it is more useful to
    /// ramp the closed-loop setpoint instead of the output. This can be
    /// achieved using Motion Magic® controls.
    ///
    /// The acceleration and current draw of the motor can also be better
    /// restricted using current limits instead of a ramp rate.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 10
    /// - Default Value: 0
    /// - Units: seconds
    pub torque_closed_loop_ramp_period: f64,
}

impl ClosedLoopRampsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            duty_cycle_closed_loop_ramp_period: 0.0,
            voltage_closed_loop_ramp_period: 0.0,
            torque_closed_loop_ramp_period: 0.0,
        }
    }

    /// Modifies this configuration's DutyCycleClosedLoopRampPeriod parameter and returns itself.
    pub const fn with_duty_cycle_closed_loop_ramp_period(
        mut self,
        new_duty_cycle_closed_loop_ramp_period: f64,
    ) -> Self {
        self.duty_cycle_closed_loop_ramp_period = new_duty_cycle_closed_loop_ramp_period;
        self
    }

    /// Modifies this configuration's VoltageClosedLoopRampPeriod parameter and returns itself.
    pub const fn with_voltage_closed_loop_ramp_period(
        mut self,
        new_voltage_closed_loop_ramp_period: f64,
    ) -> Self {
        self.voltage_closed_loop_ramp_period = new_voltage_closed_loop_ramp_period;
        self
    }

    /// Modifies this configuration's TorqueClosedLoopRampPeriod parameter and returns itself.
    pub const fn with_torque_closed_loop_ramp_period(
        mut self,
        new_torque_closed_loop_ramp_period: f64,
    ) -> Self {
        self.torque_closed_loop_ramp_period = new_torque_closed_loop_ramp_period;
        self
    }
}

impl Default for ClosedLoopRampsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that directly affect current limiting features.
///
/// Contains the supply/stator current limit thresholds and
/// whether to enable them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurrentLimitsConfigs {
    /// The amount of current allowed in the motor (motoring and
    /// regen current).  Note this requires StatorCurrentLimitEnable to be
    /// true.
    ///
    /// For torque current control, this is applied in addition to the
    /// PeakForwardTorqueCurrent and PeakReverseTorqueCurrent in
    /// TorqueCurrentConfigs.
    ///
    /// Stator current is directly proportional to torque, so this limit
    /// can be used to restrict the torque output of the motor, such as
    /// preventing wheel slip for a drivetrain.  Additionally, stator
    /// current limits can prevent brownouts during acceleration; supply
    /// current will never exceed the stator current limit and is often
    /// significantly lower than stator current.
    ///
    /// A reasonable starting point for a stator current limit is 120 A,
    /// with values commonly ranging from 80-160 A. Mechanisms with a hard
    /// stop may need a smaller limit to reduce the torque applied when
    /// running into the hard stop.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 800.0
    /// - Default Value: 120
    /// - Units: A
    pub stator_current_limit: f64,
    /// Enable motor stator current limiting.
    ///
    /// - Default Value: True
    pub stator_current_limit_enable: bool,
    /// The absolute maximum amount of supply current allowed.  Note
    /// this requires SupplyCurrentLimitEnable to be true.  Use
    /// SupplyCurrentLowerLimit and SupplyCurrentLowerTime to reduce the
    /// supply current limit after the time threshold is exceeded.
    ///
    /// Supply current is the current drawn from the battery, so this limit
    /// can be used to prevent breaker trips and improve battery longevity.
    /// Additionally, in scenarios where the robot experiences brownouts
    /// despite configuring stator current limits, a supply current limit
    /// can further help avoid brownouts. However, it is important to note
    /// that such brownouts may be caused by a bad battery or poor power
    /// wiring.
    ///
    /// A reasonable starting point for a supply current limit is 70 A with
    /// a lower limit of 40 A after 1.0 second. Supply current limits
    /// commonly range from 20-80 A depending on the breaker used.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 800.0
    /// - Default Value: 70
    /// - Units: A
    pub supply_current_limit: f64,
    /// Enable motor supply current limiting.
    ///
    /// - Default Value: True
    pub supply_current_limit_enable: bool,
    /// The amount of supply current allowed after the regular
    /// SupplyCurrentLimit is active for longer than
    /// SupplyCurrentLowerTime.  This allows higher current draws for a
    /// fixed period of time before reducing the current limit to protect
    /// breakers.  This has no effect if SupplyCurrentLimit is lower than
    /// this value or SupplyCurrentLowerTime is 0.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 500
    /// - Default Value: 40
    /// - Units: A
    pub supply_current_lower_limit: f64,
    /// Reduces supply current to the SupplyCurrentLowerLimit after
    /// limiting to SupplyCurrentLimit for this period of time.  If this is
    /// set to 0, SupplyCurrentLowerLimit will be ignored.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 5.0
    /// - Default Value: 1.0
    /// - Units: seconds
    pub supply_current_lower_time: f64,
}

impl CurrentLimitsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            stator_current_limit: 120.0,
            stator_current_limit_enable: true,
            supply_current_limit: 70.0,
            supply_current_limit_enable: true,
            supply_current_lower_limit: 40.0,
            supply_current_lower_time: 1.0,
        }
    }

    /// Modifies this configuration's StatorCurrentLimit parameter and returns itself.
    pub const fn with_stator_current_limit(mut self, new_stator_current_limit: f64) -> Self {
        self.stator_current_limit = new_stator_current_limit;
        self
    }

    /// Modifies this configuration's StatorCurrentLimitEnable parameter and returns itself.
    pub const fn with_stator_current_limit_enable(
        mut self,
        new_stator_current_limit_enable: bool,
    ) -> Self {
        self.stator_current_limit_enable = new_stator_current_limit_enable;
        self
    }

    /// Modifies this configuration's SupplyCurrentLimit parameter and returns itself.
    pub const fn with_supply_current_limit(mut self, new_supply_current_limit: f64) -> Self {
        self.supply_current_limit = new_supply_current_limit;
        self
    }

    /// Modifies this configuration's SupplyCurrentLimitEnable parameter and returns itself.
    pub const fn with_supply_current_limit_enable(
        mut self,
        new_supply_current_limit_enable: bool,
    ) -> Self {
        self.supply_current_limit_enable = new_supply_current_limit_enable;
        self
    }

    /// Modifies this configuration's SupplyCurrentLowerLimit parameter and returns itself.
    pub const fn with_supply_current_lower_limit(
        mut self,
        new_supply_current_lower_limit: f64,
    ) -> Self {
        self.supply_current_lower_limit = new_supply_current_lower_limit;
        self
    }

    /// Modifies this configuration's SupplyCurrentLowerTime parameter and returns itself.
    pub const fn with_supply_current_lower_time(
        mut self,
        new_supply_current_lower_time: f64,
    ) -> Self {
        self.supply_current_lower_time = new_supply_current_lower_time;
        self
    }
}

impl Default for CurrentLimitsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Custom Params.
///
/// Custom paramaters that have no real impact on controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CustomParamsConfigs {
    /// Custom parameter 0.  This is provided to allow
    /// end-applications to store persistent information in the device.
    ///
    /// - Minimum Value: -32768
    /// - Maximum Value: 32767
    /// - Default Value: 0
    /// - Units:
    pub custom_param0: i32,
    /// Custom parameter 1.  This is provided to allow
    /// end-applications to store persistent information in the device.
    ///
    /// - Minimum Value: -32768
    /// - Maximum Value: 32767
    /// - Default Value: 0
    /// - Units:
    pub custom_param1: i32,
}

impl CustomParamsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            custom_param0: 0,
            custom_param1: 0,
        }
    }

    /// Modifies this configuration's CustomParam0 parameter and returns itself.
    pub const fn with_custom_param0(mut self, new_custom_param0: i32) -> Self {
        self.custom_param0 = new_custom_param0;
        self
    }

    /// Modifies this configuration's CustomParam1 parameter and returns itself.
    pub const fn with_custom_param1(mut self, new_custom_param1: i32) -> Self {
        self.custom_param1 = new_custom_param1;
        self
    }
}

impl Default for CustomParamsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs related to constants used for differential control
/// of a mechanism.
///
/// Includes the differential peak outputs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialConstantsConfigs {
    /// Maximum differential output during duty cycle based
    /// differential control modes.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 1.0
    /// - Default Value: 1.0
    /// - Units: fractional
    pub peak_differential_duty_cycle: f64,
    /// Maximum differential output during voltage based
    /// differential control modes.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 32
    /// - Default Value: 16
    /// - Units: V
    pub peak_differential_voltage: f64,
    /// Maximum differential output during torque current based
    /// differential control modes.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 800
    /// - Default Value: 800
    /// - Units: A
    pub peak_differential_torque_current: f64,
}

impl DifferentialConstantsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            peak_differential_duty_cycle: 1.0,
            peak_differential_voltage: 16.0,
            peak_differential_torque_current: 800.0,
        }
    }

    /// Modifies this configuration's PeakDifferentialDutyCycle parameter and returns itself.
    pub const fn with_peak_differential_duty_cycle(
        mut self,
        new_peak_differential_duty_cycle: f64,
    ) -> Self {
        self.peak_differential_duty_cycle = new_peak_differential_duty_cycle;
        self
    }

    /// Modifies this configuration's PeakDifferentialVoltage parameter and returns itself.
    pub const fn with_peak_differential_voltage(
        mut self,
        new_peak_differential_voltage: f64,
    ) -> Self {
        self.peak_differential_voltage = new_peak_differential_voltage;
        self
    }

    /// Modifies this configuration's PeakDifferentialTorqueCurrent parameter and returns itself.
    pub const fn with_peak_differential_torque_current(
        mut self,
        new_peak_differential_torque_current: f64,
    ) -> Self {
        self.peak_differential_torque_current = new_peak_differential_torque_current;
        self
    }
}

impl Default for DifferentialConstantsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs related to sensors used for differential control of
/// a mechanism.
///
/// Includes the differential sensor sources and IDs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialSensorsConfigs {
    /// Choose what sensor source is used for differential control
    /// of a mechanism.  The default is Disabled.  All other options
    /// require setting the DifferentialTalonFXSensorID, as the average of
    /// this Talon FX's sensor and the remote TalonFX's sensor is used for
    /// the differential controller's primary targets.
    ///
    /// Choose RemoteTalonFX_HalfDiff to use another TalonFX on the same
    /// CAN bus.  Talon FX will update its differential position and
    /// velocity whenever the remote TalonFX publishes its information on
    /// CAN bus.  The differential controller will use half of the
    /// difference between this TalonFX's sensor and the remote Talon FX's
    /// sensor for the differential component of the output.
    ///
    /// Choose RemotePigeon2Yaw, RemotePigeon2Pitch, and RemotePigeon2Roll
    /// to use another Pigeon2 on the same CAN bus (this also requires
    /// setting DifferentialRemoteSensorID).  Talon FX will update its
    /// differential position to match the selected value whenever Pigeon2
    /// publishes its information on CAN bus. Note that the Talon FX
    /// differential position will be in rotations and not degrees.
    ///
    /// Choose RemoteCANcoder to use another CANcoder on the same CAN bus
    /// (this also requires setting DifferentialRemoteSensorID).  Talon FX
    /// will update its differential position and velocity to match the
    /// CANcoder whenever CANcoder publishes its information on CAN bus.
    pub differential_sensor_source: DifferentialSensorSourceValue,
    /// Device ID of which remote Talon FX to use.  This is used
    /// whenever the Differential Sensor Source is not disabled.
    ///
    /// The differential Talon FX must enable its Position and Velocity
    /// status signals. The update rate of the status signals determines
    /// the update rate of differential control.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 62
    /// - Default Value: 0
    /// - Units:
    pub differential_talonfx_sensor_id: i32,
    /// Device ID of which remote sensor to use on the differential
    /// axis.  This is used when the Differential Sensor Source is not
    /// Disabled or RemoteTalonFX_HalfDiff.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 62
    /// - Default Value: 0
    /// - Units:
    pub differential_remote_sensor_id: i32,
    /// The ratio of sensor rotations to the differential
    /// mechanism's difference output, where a ratio greater than 1 is a
    /// reduction.
    ///
    /// When using RemoteTalonFX_HalfDiff, the sensor is considered half of
    /// the difference between the two devices' mechanism
    /// positions/velocities. As a result, this should be set to the gear
    /// ratio on the difference axis when using RemoteTalonFX_HalfDiff, or
    /// any gear ratio between the sensor and the mechanism differential
    /// when using another sensor source.
    ///
    /// We recommend against using this config to perform onboard unit
    /// conversions.  Instead, unit conversions should be performed in
    /// robot code using the units library.
    ///
    /// If this is set to zero, the device will reset back to one.
    ///
    /// - Minimum Value: -1000
    /// - Maximum Value: 1000
    /// - Default Value: 1.0
    /// - Units: scalar
    pub sensor_to_differential_ratio: f64,
}

impl DifferentialSensorsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            differential_sensor_source: DifferentialSensorSourceValue::Disabled,
            differential_talonfx_sensor_id: 0,
            differential_remote_sensor_id: 0,
            sensor_to_differential_ratio: 1.0,
        }
    }

    /// Modifies this configuration's DifferentialSensorSource parameter and returns itself.
    pub const fn with_differential_sensor_source(
        mut self,
        new_differential_sensor_source: DifferentialSensorSourceValue,
    ) -> Self {
        self.differential_sensor_source = new_differential_sensor_source;
        self
    }

    /// Modifies this configuration's DifferentialTalonFXSensorID parameter and returns itself.
    pub const fn with_differential_talonfx_sensor_id(
        mut self,
        new_differential_talonfx_sensor_id: i32,
    ) -> Self {
        self.differential_talonfx_sensor_id = new_differential_talonfx_sensor_id;
        self
    }

    /// Modifies this configuration's DifferentialRemoteSensorID parameter and returns itself.
    pub const fn with_differential_remote_sensor_id(
        mut self,
        new_differential_remote_sensor_id: i32,
    ) -> Self {
        self.differential_remote_sensor_id = new_differential_remote_sensor_id;
        self
    }

    /// Modifies this configuration's SensorToDifferentialRatio parameter and returns itself.
    pub const fn with_sensor_to_differential_ratio(
        mut self,
        new_sensor_to_differential_ratio: f64,
    ) -> Self {
        self.sensor_to_differential_ratio = new_sensor_to_differential_ratio;
        self
    }
}

impl Default for DifferentialSensorsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the feedback of this motor controller.
///
/// Includes feedback sensor source, any offsets for the
/// feedback sensor, and various ratios to describe the
/// relationship between the sensor and the mechanism for
/// closed looping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeedbackConfigs {
    /// The offset added to the absolute integrated rotor sensor.
    /// This can be used to zero the rotor in applications that are within
    /// one rotor rotation.
    ///
    /// - Minimum Value: -1
    /// - Maximum Value: 1
    /// - Default Value: 0.0
    /// - Units: rotations
    pub feedback_rotor_offset: f64,
    /// The ratio of sensor rotations to the mechanism's output,
    /// where a ratio greater than 1 is a reduction.
    ///
    /// This is equivalent to the mechanism's gear ratio if the sensor is
    /// located on the input of a gearbox.  If sensor is on the output of a
    /// gearbox, then this is typically set to 1.
    ///
    /// We recommend against using this config to perform onboard unit
    /// conversions.  Instead, unit conversions should be performed in
    /// robot code using the units library.
    ///
    /// If this is set to zero, the device will reset back to one.
    ///
    /// - Minimum Value: -1000
    /// - Maximum Value: 1000
    /// - Default Value: 1.0
    /// - Units: scalar
    pub sensor_to_mechanism_ratio: f64,
    /// The ratio of motor rotor rotations to remote sensor
    /// rotations, where a ratio greater than 1 is a reduction.
    ///
    /// The Talon FX is capable of fusing a remote CANcoder with its rotor
    /// sensor to produce a high-bandwidth sensor source.  This feature
    /// requires specifying the ratio between the motor rotor and the
    /// remote sensor.
    ///
    /// If this is set to zero, the device will reset back to one.
    ///
    /// - Minimum Value: -1000
    /// - Maximum Value: 1000
    /// - Default Value: 1.0
    /// - Units: scalar
    pub rotor_to_sensor_ratio: f64,
    /// Choose what sensor source is reported via API and used by
    /// closed-loop and limit features.  The default is RotorSensor, which
    /// uses the internal rotor sensor in the Talon.
    ///
    /// Choose Remote* to use another sensor on the same CAN bus (this also
    /// requires setting FeedbackRemoteSensorID).  Talon will update its
    /// position and velocity whenever the remote sensor publishes its
    /// information on CAN bus, and the Talon internal rotor will not be
    /// used.
    ///
    /// Choose Fused* (requires Phoenix Pro) and Talon will fuse another
    /// sensor's information with the internal rotor, which provides the
    /// best possible position and velocity for accuracy and bandwidth
    /// (this also requires setting FeedbackRemoteSensorID).  This was
    /// developed for applications such as swerve-azimuth.
    ///
    /// Choose Sync* (requires Phoenix Pro) and Talon will synchronize its
    /// internal rotor position against another sensor, then continue to
    /// use the rotor sensor for closed loop control (this also requires
    /// setting FeedbackRemoteSensorID).  The Talon will report if its
    /// internal position differs significantly from the reported remote
    /// sensor position.  This was developed for mechanisms where there is
    /// a risk of the sensor failing in such a way that it reports a
    /// position that does not match the mechanism, such as the sensor
    /// mounting assembly breaking off.
    ///
    /// Choose RemotePigeon2Yaw, RemotePigeon2Pitch, and RemotePigeon2Roll
    /// to use another Pigeon2 on the same CAN bus (this also requires
    /// setting FeedbackRemoteSensorID).  Talon will update its position to
    /// match the selected value whenever Pigeon2 publishes its information
    /// on CAN bus. Note that the Talon position will be in rotations and
    /// not degrees.
    ///
    /// Note: When the feedback source is changed to Fused* or
    /// Sync*, the Talon needs a period of time to fuse before sensor-based
    /// (soft-limit, closed loop, etc.) features are used. This period of
    /// time is determined by the update frequency of the remote sensor's
    /// Position signal.
    pub feedback_sensor_source: FeedbackSensorSourceValue,
    /// Device ID of which remote device to use.  This is not used
    /// if the Sensor Source is the internal rotor sensor.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 62
    /// - Default Value: 0
    /// - Units:
    pub feedback_remote_sensor_id: i32,
    /// The configurable time constant of the Kalman velocity
    /// filter. The velocity Kalman filter will adjust to act as a low-pass
    /// with this value as its time constant.
    ///
    /// If the user is aiming for an expected cutoff frequency,
    /// the frequency is calculated as 1 / (2 * π * τ) with τ being the
    /// time constant.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 1
    /// - Default Value: 0
    /// - Units: seconds
    pub velocity_filter_time_constant: f64,
}

impl FeedbackConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            feedback_rotor_offset: 0.0,
            sensor_to_mechanism_ratio: 1.0,
            rotor_to_sensor_ratio: 1.0,
            feedback_sensor_source: FeedbackSensorSourceValue::RotorSensor,
            feedback_remote_sensor_id: 0,
            velocity_filter_time_constant: 0.0,
        }
    }

    /// Modifies this configuration's FeedbackRotorOffset parameter and returns itself.
    pub const fn with_feedback_rotor_offset(mut self, new_feedback_rotor_offset: f64) -> Self {
        self.feedback_rotor_offset = new_feedback_rotor_offset;
        self
    }

    /// Modifies this configuration's SensorToMechanismRatio parameter and returns itself.
    pub const fn with_sensor_to_mechanism_ratio(
        mut self,
        new_sensor_to_mechanism_ratio: f64,
    ) -> Self {
        self.sensor_to_mechanism_ratio = new_sensor_to_mechanism_ratio;
        self
    }

    /// Modifies this configuration's RotorToSensorRatio parameter and returns itself.
    pub const fn with_rotor_to_sensor_ratio(mut self, new_rotor_to_sensor_ratio: f64) -> Self {
        self.rotor_to_sensor_ratio = new_rotor_to_sensor_ratio;
        self
    }

    /// Modifies this configuration's FeedbackSensorSource parameter and returns itself.
    pub const fn with_feedback_sensor_source(
        mut self,
        new_feedback_sensor_source: FeedbackSensorSourceValue,
    ) -> Self {
        self.feedback_sensor_source = new_feedback_sensor_source;
        self
    }

    /// Modifies this configuration's FeedbackRemoteSensorID parameter and returns itself.
    pub const fn with_feedback_remote_sensor_id(
        mut self,
        new_feedback_remote_sensor_id: i32,
    ) -> Self {
        self.feedback_remote_sensor_id = new_feedback_remote_sensor_id;
        self
    }

    /// Modifies this configuration's VelocityFilterTimeConstant parameter and returns itself.
    pub const fn with_velocity_filter_time_constant(
        mut self,
        new_velocity_filter_time_constant: f64,
    ) -> Self {
        self.velocity_filter_time_constant = new_velocity_filter_time_constant;
        self
    }
}

impl Default for FeedbackConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the ToF Field of View
///
/// Includes range and center configs
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FovParamsConfigs {
    /// Specifies the target center of the Field of View in the X
    /// direction.
    ///
    /// The exact value may be different for different CANrange
    /// devices due to imperfections in the sensing silicon.
    ///
    /// - Minimum Value: -11.8
    /// - Maximum Value: 11.8
    /// - Default Value: 0
    /// - Units: deg
    pub fov_center_x: f64,
    /// Specifies the target center of the Field of View in the Y
    /// direction.
    ///
    /// The exact value may be different for different CANrange
    /// devices due to imperfections in the sensing silicon.
    ///
    /// - Minimum Value: -11.8
    /// - Maximum Value: 11.8
    /// - Default Value: 0
    /// - Units: deg
    pub fov_center_y: f64,
    /// Specifies the target range of the Field of View in the X
    /// direction. This is the full range of the FOV.
    ///
    /// The magnitude of this is capped to abs(27 - 2*FOVCenterX).
    ///
    /// The exact value may be different for different CANrange
    /// devices due to imperfections in the sensing silicon.
    ///
    /// - Minimum Value: 6.75
    /// - Maximum Value: 27
    /// - Default Value: 27
    /// - Units: deg
    pub fov_range_x: f64,
    /// Specifies the target range of the Field of View in the Y
    /// direction. This is the full range of the FOV.
    ///
    /// The magnitude of this is capped to abs(27 - 2*FOVCenterY).
    ///
    /// The exact value may be different for different CANrange
    /// devices due to imperfections in the sensing silicon.
    ///
    /// - Minimum Value: 6.75
    /// - Maximum Value: 27
    /// - Default Value: 27
    /// - Units: deg
    pub fov_range_y: f64,
}

impl FovParamsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            fov_center_x: 0.0,
            fov_center_y: 0.0,
            fov_range_x: 27.0,
            fov_range_y: 27.0,
        }
    }

    /// Modifies this configuration's FOVCenterX parameter and returns itself.
    pub const fn with_fov_center_x(mut self, new_fov_center_x: f64) -> Self {
        self.fov_center_x = new_fov_center_x;
        self
    }

    /// Modifies this configuration's FOVCenterY parameter and returns itself.
    pub const fn with_fov_center_y(mut self, new_fov_center_y: f64) -> Self {
        self.fov_center_y = new_fov_center_y;
        self
    }

    /// Modifies this configuration's FOVRangeX parameter and returns itself.
    pub const fn with_fov_range_x(mut self, new_fov_range_x: f64) -> Self {
        self.fov_range_x = new_fov_range_x;
        self
    }

    /// Modifies this configuration's FOVRangeY parameter and returns itself.
    pub const fn with_fov_range_y(mut self, new_fov_range_y: f64) -> Self {
        self.fov_range_y = new_fov_range_y;
        self
    }
}

impl Default for FovParamsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs to trim the Pigeon2's gyroscope.
///
/// Pigeon2 allows the user to trim the gyroscope's
/// sensitivity. While this isn't necessary for the Pigeon2,
/// as it comes calibrated out-of-the-box, users can make use
/// of this to make the Pigeon2 even more accurate for their
/// application.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroTrimConfigs {
    /// The gyro scalar component for the X axis.
    ///
    /// - Minimum Value: -180
    /// - Maximum Value: 180
    /// - Default Value: 0
    /// - Units: deg per rotation
    pub gyro_scalar_x: f64,
    /// The gyro scalar component for the Y axis.
    ///
    /// - Minimum Value: -180
    /// - Maximum Value: 180
    /// - Default Value: 0
    /// - Units: deg per rotation
    pub gyro_scalar_y: f64,
    /// The gyro scalar component for the Z axis.
    ///
    /// - Minimum Value: -180
    /// - Maximum Value: 180
    /// - Default Value: 0
    /// - Units: deg per rotation
    pub gyro_scalar_z: f64,
}

impl GyroTrimConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            gyro_scalar_x: 0.0,
            gyro_scalar_y: 0.0,
            gyro_scalar_z: 0.0,
        }
    }

    /// Modifies this configuration's GyroScalarX parameter and returns itself.
    pub const fn with_gyro_scalar_x(mut self, new_gyro_scalar_x: f64) -> Self {
        self.gyro_scalar_x = new_gyro_scalar_x;
        self
    }

    /// Modifies this configuration's GyroScalarY parameter and returns itself.
    pub const fn with_gyro_scalar_y(mut self, new_gyro_scalar_y: f64) -> Self {
        self.gyro_scalar_y = new_gyro_scalar_y;
        self
    }

    /// Modifies this configuration's GyroScalarZ parameter and returns itself.
    pub const fn with_gyro_scalar_z(mut self, new_gyro_scalar_z: f64) -> Self {
        self.gyro_scalar_z = new_gyro_scalar_z;
        self
    }
}

impl Default for GyroTrimConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that change how the motor controller behaves under
/// different limit switch states.
///
/// Includes configs such as enabling limit switches,
/// configuring the remote sensor ID, the source, and the
/// position to set on limit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HardwareLimitSwitchConfigs {
    /// Determines if the forward limit switch is normally-open
    /// (default) or normally-closed.
    pub forward_limit_type: ForwardLimitTypeValue,
    /// If enabled, the position is automatically set to a specific
    /// value, specified by ForwardLimitAutosetPositionValue, when the
    /// forward limit switch is asserted.
    ///
    /// - Default Value: False
    pub forward_limit_autoset_position_enable: bool,
    /// The value to automatically set the position to when the
    /// forward limit switch is asserted.  This has no effect if
    /// ForwardLimitAutosetPositionEnable is false.
    ///
    /// - Minimum Value: -3.4e+38
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units: rotations
    pub forward_limit_autoset_position_value: f64,
    /// If enabled, motor output is set to neutral when the forward
    /// limit switch is asserted and positive output is requested.
    ///
    /// - Default Value: True
    pub forward_limit_enable: bool,
    /// Determines where to poll the forward limit switch.  This
    /// defaults to the forward limit switch pin on the limit switch
    /// connector.
    ///
    /// Choose RemoteTalonFX to use the forward limit switch attached to
    /// another Talon FX on the same CAN bus (this also requires setting
    /// ForwardLimitRemoteSensorID).
    ///
    /// Choose RemoteCANifier to use the forward limit switch attached to
    /// another CANifier on the same CAN bus (this also requires setting
    /// ForwardLimitRemoteSensorID).
    ///
    /// Choose RemoteCANcoder to use another CANcoder on the same CAN bus
    /// (this also requires setting ForwardLimitRemoteSensorID).  The
    /// forward limit will assert when the CANcoder magnet strength changes
    /// from BAD (red) to ADEQUATE (orange) or GOOD (green).
    pub forward_limit_source: ForwardLimitSourceValue,
    /// Device ID of the remote device if using remote limit switch
    /// features for the forward limit switch.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 62
    /// - Default Value: 0
    /// - Units:
    pub forward_limit_remote_sensor_id: i32,
    /// Determines if the reverse limit switch is normally-open
    /// (default) or normally-closed.
    pub reverse_limit_type: ReverseLimitTypeValue,
    /// If enabled, the position is automatically set to a specific
    /// value, specified by ReverseLimitAutosetPositionValue, when the
    /// reverse limit switch is asserted.
    ///
    /// - Default Value: False
    pub reverse_limit_autoset_position_enable: bool,
    /// The value to automatically set the position to when the
    /// reverse limit switch is asserted.  This has no effect if
    /// ReverseLimitAutosetPositionEnable is false.
    ///
    /// - Minimum Value: -3.4e+38
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units: rotations
    pub reverse_limit_autoset_position_value: f64,
    /// If enabled, motor output is set to neutral when reverse
    /// limit switch is asseted and negative output is requested.
    ///
    /// - Default Value: True
    pub reverse_limit_enable: bool,
    /// Determines where to poll the reverse limit switch.  This
    /// defaults to the reverse limit switch pin on the limit switch
    /// connector.
    ///
    /// Choose RemoteTalonFX to use the reverse limit switch attached to
    /// another Talon FX on the same CAN bus (this also requires setting
    /// ReverseLimitRemoteSensorID).
    ///
    /// Choose RemoteCANifier to use the reverse limit switch attached to
    /// another CANifier on the same CAN bus (this also requires setting
    /// ReverseLimitRemoteSensorID).
    ///
    /// Choose RemoteCANcoder to use another CANcoder on the same CAN bus
    /// (this also requires setting ReverseLimitRemoteSensorID).  The
    /// reverse limit will assert when the CANcoder magnet strength changes
    /// from BAD (red) to ADEQUATE (orange) or GOOD (green).
    pub reverse_limit_source: ReverseLimitSourceValue,
    /// Device ID of the remote device if using remote limit switch
    /// features for the reverse limit switch.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 62
    /// - Default Value: 0
    /// - Units:
    pub reverse_limit_remote_sensor_id: i32,
}

impl HardwareLimitSwitchConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            forward_limit_type: ForwardLimitTypeValue::NormallyOpen,
            forward_limit_autoset_position_enable: false,
            forward_limit_autoset_position_value: 0.0,
            forward_limit_enable: true,
            forward_limit_source: ForwardLimitSourceValue::LimitSwitchPin,
            forward_limit_remote_sensor_id: 0,
            reverse_limit_type: ReverseLimitTypeValue::NormallyOpen,
            reverse_limit_autoset_position_enable: false,
            reverse_limit_autoset_position_value: 0.0,
            reverse_limit_enable: true,
            reverse_limit_source: ReverseLimitSourceValue::LimitSwitchPin,
            reverse_limit_remote_sensor_id: 0,
        }
    }

    /// Modifies this configuration's ForwardLimitType parameter and returns itself.
    pub const fn with_forward_limit_type(
        mut self,
        new_forward_limit_type: ForwardLimitTypeValue,
    ) -> Self {
        self.forward_limit_type = new_forward_limit_type;
        self
    }

    /// Modifies this configuration's ForwardLimitAutosetPositionEnable parameter and returns itself.
    pub const fn with_forward_limit_autoset_position_enable(
        mut self,
        new_forward_limit_autoset_position_enable: bool,
    ) -> Self {
        self.forward_limit_autoset_position_enable = new_forward_limit_autoset_position_enable;
        self
    }

    /// Modifies this configuration's ForwardLimitAutosetPositionValue parameter and returns itself.
    pub const fn with_forward_limit_autoset_position_value(
        mut self,
        new_forward_limit_autoset_position_value: f64,
    ) -> Self {
        self.forward_limit_autoset_position_value = new_forward_limit_autoset_position_value;
        self
    }

    /// Modifies this configuration's ForwardLimitEnable parameter and returns itself.
    pub const fn with_forward_limit_enable(mut self, new_forward_limit_enable: bool) -> Self {
        self.forward_limit_enable = new_forward_limit_enable;
        self
    }

    /// Modifies this configuration's ForwardLimitSource parameter and returns itself.
    pub const fn with_forward_limit_source(
        mut self,
        new_forward_limit_source: ForwardLimitSourceValue,
    ) -> Self {
        self.forward_limit_source = new_forward_limit_source;
        self
    }

    /// Modifies this configuration's ForwardLimitRemoteSensorID parameter and returns itself.
    pub const fn with_forward_limit_remote_sensor_id(
        mut self,
        new_forward_limit_remote_sensor_id: i32,
    ) -> Self {
        self.forward_limit_remote_sensor_id = new_forward_limit_remote_sensor_id;
        self
    }

    /// Modifies this configuration's ReverseLimitType parameter and returns itself.
    pub const fn with_reverse_limit_type(
        mut self,
        new_reverse_limit_type: ReverseLimitTypeValue,
    ) -> Self {
        self.reverse_limit_type = new_reverse_limit_type;
        self
    }

    /// Modifies this configuration's ReverseLimitAutosetPositionEnable parameter and returns itself.
    pub const fn with_reverse_limit_autoset_position_enable(
        mut self,
        new_reverse_limit_autoset_position_enable: bool,
    ) -> Self {
        self.reverse_limit_autoset_position_enable = new_reverse_limit_autoset_position_enable;
        self
    }

    /// Modifies this configuration's ReverseLimitAutosetPositionValue parameter and returns itself.
    pub const fn with_reverse_limit_autoset_position_value(
        mut self,
        new_reverse_limit_autoset_position_value: f64,
    ) -> Self {
        self.reverse_limit_autoset_position_value = new_reverse_limit_autoset_position_value;
        self
    }

    /// Modifies this configuration's ReverseLimitEnable parameter and returns itself.
    pub const fn with_reverse_limit_enable(mut self, new_reverse_limit_enable: bool) -> Self {
        self.reverse_limit_enable = new_reverse_limit_enable;
        self
    }

    /// Modifies this configuration's ReverseLimitSource parameter and returns itself.
    pub const fn with_reverse_limit_source(
        mut self,
        new_reverse_limit_source: ReverseLimitSourceValue,
    ) -> Self {
        self.reverse_limit_source = new_reverse_limit_source;
        self
    }

    /// Modifies this configuration's ReverseLimitRemoteSensorID parameter and returns itself.
    pub const fn with_reverse_limit_remote_sensor_id(
        mut self,
        new_reverse_limit_remote_sensor_id: i32,
    ) -> Self {
        self.reverse_limit_remote_sensor_id = new_reverse_limit_remote_sensor_id;
        self
    }
}

impl Default for HardwareLimitSwitchConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the magnet sensor and how to interpret
/// it.
///
/// Includes sensor direction, the sensor discontinuity point,
/// and the magnet offset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagnetSensorConfigs {
    /// Direction of the sensor to determine positive rotation, as
    /// seen facing the LED side of the CANcoder.
    pub sensor_direction: SensorDirectionValue,
    /// This offset is added to the reported position, allowing the
    /// application to trim the zero position.  When set to the default
    /// value of zero, position reports zero when magnet north pole aligns
    /// with the LED.
    ///
    /// - Minimum Value: -1
    /// - Maximum Value: 1
    /// - Default Value: 0
    /// - Units: rotations
    pub magnet_offset: f64,
    /// The positive discontinuity point of the absolute sensor in
    /// rotations. This determines the point at which the absolute sensor
    /// wraps around, keeping the absolute position (after offset) in the
    /// range \[x-1, x).
    ///
    /// - Setting this to 1 makes the absolute position unsigned \[0, 1)
    /// - Setting this to 0.5 makes the absolute position signed \[-0.5,
    /// 0.5)
    /// - Setting this to 0 makes the absolute position always negative
    /// \[-1, 0)
    ///
    /// Many rotational mechanisms such as arms have a region of motion
    /// that is unreachable. This should be set to the center of that
    /// region of motion, in non-negative rotations. This affects the
    /// position of the device at bootup.
    ///
    /// For example, consider an arm which can travel from -0.2 to
    /// 0.6 rotations with a little leeway, where 0 is horizontally
    /// forward. Since -0.2 rotations has the same absolute position as 0.8
    /// rotations, we can say that the arm typically does not travel in the
    /// range (0.6, 0.8) rotations. As a result, the discontinuity point
    /// would be the center of that range, which is 0.7 rotations. This
    /// results in an absolute sensor range of \[-0.3, 0.7) rotations.
    ///
    /// Given a total range of motion less than 1 rotation, users can
    /// calculate the discontinuity point using mean(lowerLimit,
    /// upperLimit) + 0.5. If that results in a value outside the range \[0,
    /// 1\], either cap the value to \[0, 1\], or add/subtract 1.0 rotation
    /// from your lower and upper limits of motion.
    ///
    /// On a Talon motor controller, this is only supported when using the
    /// PulseWidth sensor source.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 1.0
    /// - Default Value: 0.5
    /// - Units: rotations
    pub absolute_sensor_discontinuity_point: f64,
}

impl MagnetSensorConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            sensor_direction: SensorDirectionValue::CounterClockwisePositive,
            magnet_offset: 0.0,
            absolute_sensor_discontinuity_point: 0.5,
        }
    }

    /// Modifies this configuration's SensorDirection parameter and returns itself.
    pub const fn with_sensor_direction(
        mut self,
        new_sensor_direction: SensorDirectionValue,
    ) -> Self {
        self.sensor_direction = new_sensor_direction;
        self
    }

    /// Modifies this configuration's MagnetOffset parameter and returns itself.
    pub const fn with_magnet_offset(mut self, new_magnet_offset: f64) -> Self {
        self.magnet_offset = new_magnet_offset;
        self
    }

    /// Modifies this configuration's AbsoluteSensorDiscontinuityPoint parameter and returns itself.
    pub const fn with_absolute_sensor_discontinuity_point(
        mut self,
        new_absolute_sensor_discontinuity_point: f64,
    ) -> Self {
        self.absolute_sensor_discontinuity_point = new_absolute_sensor_discontinuity_point;
        self
    }
}

impl Default for MagnetSensorConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs for Motion Magic®.
///
/// Includes Velocity, Acceleration, Jerk, and Expo
/// parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMagicConfigs {
    /// This is the maximum velocity Motion Magic® based control
    /// modes are allowed to use.  Motion Magic® Velocity control modes do
    /// not use this config.
    ///
    /// When using Motion Magic® Expo control modes, setting this to 0 will
    /// allow the profile to run to the max possible velocity based on
    /// Expo_kV.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 9999
    /// - Default Value: 0
    /// - Units: rot per sec
    pub motion_magic_cruise_velocity: f64,
    /// This is the target acceleration Motion Magic® based control
    /// modes are allowed to use.  Motion Magic® Expo control modes do not
    /// use this config.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 9999
    /// - Default Value: 0
    /// - Units: rot per sec²
    pub motion_magic_acceleration: f64,
    /// This is the target jerk (acceleration derivative) Motion
    /// Magic® based control modes are allowed to use.  Motion Magic® Expo
    /// control modes do not use this config.  This allows Motion Magic® to
    /// generate S-Curve profiles.
    ///
    /// Jerk is optional; if this is set to zero, then Motion Magic® will
    /// not apply a Jerk limit.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 9999
    /// - Default Value: 0
    /// - Units: rot per sec³
    pub motion_magic_jerk: f64,
    /// This is the target kV used only by Motion Magic® Expo
    /// control modes. Unlike the kV slot gain, this is always in units of
    /// V/rps.
    ///
    /// This represents the amount of voltage necessary to hold a velocity.
    /// In terms of the Motion Magic® Expo profile, a higher kV results in
    /// a slower maximum velocity.
    ///
    /// - Minimum Value: 0.001
    /// - Maximum Value: 100
    /// - Default Value: 0.12
    /// - Units: V/rps
    pub motion_magic_expo_k_v: f64,
    /// This is the target kA used only by Motion Magic® Expo
    /// control modes. Unlike the kA slot gain, this is always in units of
    /// V/rps².
    ///
    /// This represents the amount of voltage necessary to achieve an
    /// acceleration. In terms of the Motion Magic® Expo profile, a higher
    /// kA results in a slower acceleration.
    ///
    /// - Minimum Value: 1e-05
    /// - Maximum Value: 100
    /// - Default Value: 0.1
    /// - Units: V/rps²
    pub motion_magic_expo_k_a: f64,
}

impl MotionMagicConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            motion_magic_cruise_velocity: 0.0,
            motion_magic_acceleration: 0.0,
            motion_magic_jerk: 0.0,
            motion_magic_expo_k_v: 0.12,
            motion_magic_expo_k_a: 0.1,
        }
    }

    /// Modifies this configuration's MotionMagicCruiseVelocity parameter and returns itself.
    pub const fn with_motion_magic_cruise_velocity(
        mut self,
        new_motion_magic_cruise_velocity: f64,
    ) -> Self {
        self.motion_magic_cruise_velocity = new_motion_magic_cruise_velocity;
        self
    }

    /// Modifies this configuration's MotionMagicAcceleration parameter and returns itself.
    pub const fn with_motion_magic_acceleration(
        mut self,
        new_motion_magic_acceleration: f64,
    ) -> Self {
        self.motion_magic_acceleration = new_motion_magic_acceleration;
        self
    }

    /// Modifies this configuration's MotionMagicJerk parameter and returns itself.
    pub const fn with_motion_magic_jerk(mut self, new_motion_magic_jerk: f64) -> Self {
        self.motion_magic_jerk = new_motion_magic_jerk;
        self
    }

    /// Modifies this configuration's MotionMagicExpo_kV parameter and returns itself.
    pub const fn with_motion_magic_expo_k_v(mut self, new_motion_magic_expo_k_v: f64) -> Self {
        self.motion_magic_expo_k_v = new_motion_magic_expo_k_v;
        self
    }

    /// Modifies this configuration's MotionMagicExpo_kA parameter and returns itself.
    pub const fn with_motion_magic_expo_k_a(mut self, new_motion_magic_expo_k_a: f64) -> Self {
        self.motion_magic_expo_k_a = new_motion_magic_expo_k_a;
        self
    }
}

impl Default for MotionMagicConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that directly affect motor output.
///
/// Includes motor invert, neutral mode, and other features
/// related to motor output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorOutputConfigs {
    /// Invert state of the device as seen from the front of the
    /// motor.
    pub inverted: InvertedValue,
    /// The state of the motor controller bridge when output is
    /// neutral or disabled.
    pub neutral_mode: NeutralModeValue,
    /// Configures the output deadband duty cycle during duty cycle
    /// and voltage based control modes.
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 0.25
    /// - Default Value: 0
    /// - Units: fractional
    pub duty_cycle_neutral_deadband: f64,
    /// Maximum (forward) output during duty cycle based control
    /// modes.
    ///
    /// - Minimum Value: -1.0
    /// - Maximum Value: 1.0
    /// - Default Value: 1
    /// - Units: fractional
    pub peak_forward_duty_cycle: f64,
    /// Minimum (reverse) output during duty cycle based control
    /// modes.
    ///
    /// - Minimum Value: -1.0
    /// - Maximum Value: 1.0
    /// - Default Value: -1
    /// - Units: fractional
    pub peak_reverse_duty_cycle: f64,
    /// When a control request UseTimesync is enabled, this
    /// determines the time-sychronized frequency at which control requests
    /// are applied.
    ///
    /// The application of the control request will be delayed
    /// until the next timesync boundary at the frequency defined by this
    /// config. When set to 0 Hz, timesync will never be used for control
    /// requests, regardless of the value of UseTimesync.
    ///
    /// - Minimum Value: 50
    /// - Maximum Value: 500
    /// - Default Value: 0
    /// - Units: Hz
    pub control_timesync_freq_hz: f64,
}

impl MotorOutputConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            inverted: InvertedValue::CounterClockwisePositive,
            neutral_mode: NeutralModeValue::Coast,
            duty_cycle_neutral_deadband: 0.0,
            peak_forward_duty_cycle: 1.0,
            peak_reverse_duty_cycle: -1.0,
            control_timesync_freq_hz: 0.0,
        }
    }

    /// Modifies this configuration's Inverted parameter and returns itself.
    pub const fn with_inverted(mut self, new_inverted: InvertedValue) -> Self {
        self.inverted = new_inverted;
        self
    }

    /// Modifies this configuration's NeutralMode parameter and returns itself.
    pub const fn with_neutral_mode(mut self, new_neutral_mode: NeutralModeValue) -> Self {
        self.neutral_mode = new_neutral_mode;
        self
    }

    /// Modifies this configuration's DutyCycleNeutralDeadband parameter and returns itself.
    pub const fn with_duty_cycle_neutral_deadband(
        mut self,
        new_duty_cycle_neutral_deadband: f64,
    ) -> Self {
        self.duty_cycle_neutral_deadband = new_duty_cycle_neutral_deadband;
        self
    }

    /// Modifies this configuration's PeakForwardDutyCycle parameter and returns itself.
    pub const fn with_peak_forward_duty_cycle(mut self, new_peak_forward_duty_cycle: f64) -> Self {
        self.peak_forward_duty_cycle = new_peak_forward_duty_cycle;
        self
    }

    /// Modifies this configuration's PeakReverseDutyCycle parameter and returns itself.
    pub const fn with_peak_reverse_duty_cycle(mut self, new_peak_reverse_duty_cycle: f64) -> Self {
        self.peak_reverse_duty_cycle = new_peak_reverse_duty_cycle;
        self
    }

    /// Modifies this configuration's ControlTimesyncFreqHz parameter and returns itself.
    pub const fn with_control_timesync_freq_hz(
        mut self,
        new_control_timesync_freq_hz: f64,
    ) -> Self {
        self.control_timesync_freq_hz = new_control_timesync_freq_hz;
        self
    }
}

impl Default for MotorOutputConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs for Pigeon 2's Mount Pose configuration.
///
/// These configs allow the Pigeon2 to be mounted in whatever
/// orientation that's desired and ensure the reported
/// Yaw/Pitch/Roll is from the robot's reference.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountPoseConfigs {
    /// The mounting calibration yaw-component.
    ///
    /// - Minimum Value: -360
    /// - Maximum Value: 360
    /// - Default Value: 0
    /// - Units: deg
    pub mount_pose_yaw: f64,
    /// The mounting calibration pitch-component.
    ///
    /// - Minimum Value: -360
    /// - Maximum Value: 360
    /// - Default Value: 0
    /// - Units: deg
    pub mount_pose_pitch: f64,
    /// The mounting calibration roll-component.
    ///
    /// - Minimum Value: -360
    /// - Maximum Value: 360
    /// - Default Value: 0
    /// - Units: deg
    pub mount_pose_roll: f64,
}

impl MountPoseConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            mount_pose_yaw: 0.0,
            mount_pose_pitch: 0.0,
            mount_pose_roll: 0.0,
        }
    }

    /// Modifies this configuration's MountPoseYaw parameter and returns itself.
    pub const fn with_mount_pose_yaw(mut self, new_mount_pose_yaw: f64) -> Self {
        self.mount_pose_yaw = new_mount_pose_yaw;
        self
    }

    /// Modifies this configuration's MountPosePitch parameter and returns itself.
    pub const fn with_mount_pose_pitch(mut self, new_mount_pose_pitch: f64) -> Self {
        self.mount_pose_pitch = new_mount_pose_pitch;
        self
    }

    /// Modifies this configuration's MountPoseRoll parameter and returns itself.
    pub const fn with_mount_pose_roll(mut self, new_mount_pose_roll: f64) -> Self {
        self.mount_pose_roll = new_mount_pose_roll;
        self
    }
}

impl Default for MountPoseConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the open-loop control of this motor
/// controller.
///
/// Open-loop ramp rates for the various control types.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OpenLoopRampsConfigs {
    /// If non-zero, this determines how much time to ramp from 0%
    /// output to 100% during the open-loop DutyCycleOut control mode.
    ///
    /// This provides an easy way to limit the acceleration of the motor.
    /// However, the acceleration and current draw of the motor can be
    /// better restricted using current limits instead of a ramp rate.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 1
    /// - Default Value: 0
    /// - Units: seconds
    pub duty_cycle_open_loop_ramp_period: f64,
    /// If non-zero, this determines how much time to ramp from 0V
    /// output to 12V during the open-loop VoltageOut control mode.
    ///
    /// This provides an easy way to limit the acceleration of the motor.
    /// However, the acceleration and current draw of the motor can be
    /// better restricted using current limits instead of a ramp rate.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 1
    /// - Default Value: 0
    /// - Units: seconds
    pub voltage_open_loop_ramp_period: f64,
    /// If non-zero, this determines how much time to ramp from 0A
    /// output to 300A during the open-loop TorqueCurrent control mode.
    ///
    /// Since TorqueCurrent is directly proportional to acceleration, this
    /// ramp limits jerk instead of acceleration.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 10
    /// - Default Value: 0
    /// - Units: seconds
    pub torque_open_loop_ramp_period: f64,
}

impl OpenLoopRampsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            duty_cycle_open_loop_ramp_period: 0.0,
            voltage_open_loop_ramp_period: 0.0,
            torque_open_loop_ramp_period: 0.0,
        }
    }

    /// Modifies this configuration's DutyCycleOpenLoopRampPeriod parameter and returns itself.
    pub const fn with_duty_cycle_open_loop_ramp_period(
        mut self,
        new_duty_cycle_open_loop_ramp_period: f64,
    ) -> Self {
        self.duty_cycle_open_loop_ramp_period = new_duty_cycle_open_loop_ramp_period;
        self
    }

    /// Modifies this configuration's VoltageOpenLoopRampPeriod parameter and returns itself.
    pub const fn with_voltage_open_loop_ramp_period(
        mut self,
        new_voltage_open_loop_ramp_period: f64,
    ) -> Self {
        self.voltage_open_loop_ramp_period = new_voltage_open_loop_ramp_period;
        self
    }

    /// Modifies this configuration's TorqueOpenLoopRampPeriod parameter and returns itself.
    pub const fn with_torque_open_loop_ramp_period(
        mut self,
        new_torque_open_loop_ramp_period: f64,
    ) -> Self {
        self.torque_open_loop_ramp_period = new_torque_open_loop_ramp_period;
        self
    }
}

impl Default for OpenLoopRampsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs to enable/disable various features of the Pigeon2.
///
/// These configs allow the user to enable or disable various
/// aspects of the Pigeon2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pigeon2FeaturesConfigs {
    /// Turns on or off the magnetometer fusing for 9-axis. FRC
    /// users are not recommended to turn this on, as the magnetic
    /// influence of the robot will likely negatively affect the
    /// performance of the Pigeon2.
    ///
    /// - Default Value: False
    pub enable_compass: bool,
    /// Disables using the temperature compensation feature.
    ///
    /// - Default Value: False
    pub disable_temperature_compensation: bool,
    /// Disables using the no-motion calibration feature.
    ///
    /// - Default Value: False
    pub disable_no_motion_calibration: bool,
}

impl Pigeon2FeaturesConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            enable_compass: false,
            disable_temperature_compensation: false,
            disable_no_motion_calibration: false,
        }
    }

    /// Modifies this configuration's EnableCompass parameter and returns itself.
    pub const fn with_enable_compass(mut self, new_enable_compass: bool) -> Self {
        self.enable_compass = new_enable_compass;
        self
    }

    /// Modifies this configuration's DisableTemperatureCompensation parameter and returns itself.
    pub const fn with_disable_temperature_compensation(
        mut self,
        new_disable_temperature_compensation: bool,
    ) -> Self {
        self.disable_temperature_compensation = new_disable_temperature_compensation;
        self
    }

    /// Modifies this configuration's DisableNoMotionCalibration parameter and returns itself.
    pub const fn with_disable_no_motion_calibration(
        mut self,
        new_disable_no_motion_calibration: bool,
    ) -> Self {
        self.disable_no_motion_calibration = new_disable_no_motion_calibration;
        self
    }
}

impl Default for Pigeon2FeaturesConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the ToF Proximity detection
///
/// Includes proximity mode and the threshold for simple
/// detection
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProximityParamsConfigs {
    /// Threshold for object detection.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 4
    /// - Default Value: 0.4
    /// - Units: m
    pub proximity_threshold: f64,
    /// How far above and below the threshold the distance needs to
    /// be to trigger undetected and detected, respectively. This is used
    /// to prevent bouncing between the detected and undetected states for
    /// objects on the threshold.
    ///
    /// If the threshold is set to 0.1 meters, and the hysteresis is 0.01
    /// meters, then an object needs to be within 0.09 meters to be
    /// detected. After the object is first detected, the distance then
    /// needs to exceed 0.11 meters to become undetected again.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 1
    /// - Default Value: 0.01
    /// - Units: m
    pub proximity_hysteresis: f64,
    /// The minimum allowable signal strength before determining the
    /// measurement is valid.
    ///
    /// If the signal strength is particularly low, this typically means
    /// the object is far away and there's fewer total samples to derive
    /// the distance from. Set this value to be below the lowest strength
    /// you see when you're detecting an object with the CANrange; the
    /// default of 2500 is typically acceptable in most cases.
    ///
    /// - Minimum Value: 1
    /// - Maximum Value: 15000
    /// - Default Value: 2500
    /// - Units:
    pub min_signal_strength_for_valid_measurement: f64,
}

impl ProximityParamsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            proximity_threshold: 0.4,
            proximity_hysteresis: 0.01,
            min_signal_strength_for_valid_measurement: 2500.0,
        }
    }

    /// Modifies this configuration's ProximityThreshold parameter and returns itself.
    pub const fn with_proximity_threshold(mut self, new_proximity_threshold: f64) -> Self {
        self.proximity_threshold = new_proximity_threshold;
        self
    }

    /// Modifies this configuration's ProximityHysteresis parameter and returns itself.
    pub const fn with_proximity_hysteresis(mut self, new_proximity_hysteresis: f64) -> Self {
        self.proximity_hysteresis = new_proximity_hysteresis;
        self
    }

    /// Modifies this configuration's MinSignalStrengthForValidMeasurement parameter and returns itself.
    pub const fn with_min_signal_strength_for_valid_measurement(
        mut self,
        new_min_signal_strength_for_valid_measurement: f64,
    ) -> Self {
        self.min_signal_strength_for_valid_measurement =
            new_min_signal_strength_for_valid_measurement;
        self
    }
}

impl Default for ProximityParamsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Gains for the specified slot.
///
/// If this slot is selected, these gains are used in closed
/// loop control requests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot0Configs {
    /// Proportional gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by error in the input, the units
    /// should be defined as units of output per unit of input error. For
    /// example, when controlling velocity using a duty cycle closed loop,
    /// the units for the proportional gain will be duty cycle per rps of
    /// error, or 1/rps.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_p: f64,
    /// Integral gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by error in the input integrated over
    /// time (in units of seconds), the units should be defined as units of
    /// output per unit of integrated input error. For example, when
    /// controlling velocity using a duty cycle closed loop, integrating
    /// velocity over time results in rps * s = rotations. Therefore, the
    /// units for the integral gain will be duty cycle per rotation of
    /// accumulated error, or 1/rot.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_i: f64,
    /// Derivative gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the derivative of error in the
    /// input with respect to time (in units of seconds), the units should
    /// be defined as units of output per unit of the differentiated input
    /// error. For example, when controlling velocity using a duty cycle
    /// closed loop, the derivative of velocity with respect to time is rot
    /// per sec², which is acceleration. Therefore, the units for the
    /// derivative gain will be duty cycle per unit of acceleration error,
    /// or 1/(rot per sec²).
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_d: f64,
    /// Static feedforward gain.
    ///
    /// This is added to the closed loop output. The unit for this
    /// constant is dependent on the control mode, typically fractional
    /// duty cycle, voltage, or torque current.
    ///
    /// The sign is typically determined by reference velocity when using
    /// position, velocity, and Motion Magic® closed loop modes. However,
    /// when using position closed loop with zero velocity reference (no
    /// motion profiling), the application can instead use the position
    /// closed loop error by setting the Static Feedforward Sign
    /// configuration parameter.  When doing so, we recommend the minimal
    /// amount of kS, otherwise the motor output may dither when closed
    /// loop error is near zero.
    ///
    /// - Minimum Value: -128
    /// - Maximum Value: 127
    /// - Default Value: 0
    /// - Units:
    pub k_s: f64,
    /// Velocity feedforward gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the requested velocity, the units
    /// should be defined as units of output per unit of requested input
    /// velocity. For example, when controlling velocity using a duty cycle
    /// closed loop, the units for the velocity feedfoward gain will be
    /// duty cycle per requested rps, or 1/rps.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_v: f64,
    /// Acceleration feedforward gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the requested acceleration, the
    /// units should be defined as units of output per unit of requested
    /// input acceleration. For example, when controlling velocity using a
    /// duty cycle closed loop, the units for the acceleration feedfoward
    /// gain will be duty cycle per requested rot per sec², or 1/(rot per
    /// sec²).
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_a: f64,
    /// Gravity feedforward/feedback gain. The type of gravity
    /// compensation is selected by #GravityType.
    ///
    /// This is added to the closed loop output. The sign is
    /// determined by the gravity type. The unit for this constant is
    /// dependent on the control mode, typically fractional duty cycle,
    /// voltage, or torque current.
    ///
    /// Note that kG may be negative for some counterbalanced mechanisms.
    ///
    /// - Minimum Value: -128
    /// - Maximum Value: 127
    /// - Default Value: 0
    /// - Units:
    pub k_g: f64,
    /// Gravity feedforward/feedback type.
    ///
    /// This determines the type of the gravity feedforward/feedback.
    ///
    /// Choose Elevator_Static for systems where the gravity feedforward is
    /// constant, such as an elevator. The gravity feedforward output will
    /// always have the same sign.
    ///
    /// Choose Arm_Cosine for systems where the gravity feedback is
    /// dependent on the angular position of the mechanism, such as an arm.
    /// The gravity feedback output will vary depending on the mechanism
    /// angular position. Note that the sensor offset and ratios must be
    /// configured so that the sensor reports a position of 0 when the
    /// mechanism is horizonal (parallel to the ground), and the reported
    /// sensor position is 1:1 with the mechanism.
    pub gravity_type: GravityTypeValue,
    /// Static feedforward sign during position closed loop.
    ///
    /// This determines the sign of the applied kS during position
    /// closed-loop modes. The default behavior uses the velocity reference
    /// sign. This works well with velocity closed loop, Motion Magic®
    /// controls, and position closed loop when velocity reference is
    /// specified (motion profiling).
    ///
    /// However, when using position closed loop with zero velocity
    /// reference (no motion profiling), the application may want to apply
    /// static feedforward based on the sign of closed loop error instead.
    /// When doing so, we recommend using the minimal amount of kS,
    /// otherwise the motor output may dither when closed loop error is
    /// near zero.
    pub static_feedforward_sign: StaticFeedforwardSignValue,
    /// Gravity feedback position offset when using the Arm/Cosine
    /// gravity type.
    ///
    /// This is an offset applied to the position of the arm, within
    /// (-0.25, 0.25) rot, before calculating the output of kG. This is
    /// useful when the center of gravity of the arm is offset from the
    /// actual zero point of the arm, such as when the arm and intake form
    /// an L shape.
    ///
    /// - Minimum Value: -0.25
    /// - Maximum Value: 0.25
    /// - Default Value: 0
    /// - Units: rotations
    pub gravity_arm_position_offset: f64,
    /// The behavior of the gain scheduler on this slot. This
    /// specifies which gains to use while within the configured
    /// GainSchedErrorThreshold. The default is to continue using the
    /// specified slot.
    ///
    /// Gain scheduling will not take effect when running velocity
    /// closed-loop controls.
    pub gain_sched_behavior: GainSchedBehaviorValue,
}

impl Slot0Configs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            k_p: 0.0,
            k_i: 0.0,
            k_d: 0.0,
            k_s: 0.0,
            k_v: 0.0,
            k_a: 0.0,
            k_g: 0.0,
            gravity_type: GravityTypeValue::ElevatorStatic,
            static_feedforward_sign: StaticFeedforwardSignValue::UseVelocitySign,
            gravity_arm_position_offset: 0.0,
            gain_sched_behavior: GainSchedBehaviorValue::Inactive,
        }
    }

    /// Modifies this configuration's kP parameter and returns itself.
    pub const fn with_k_p(mut self, new_k_p: f64) -> Self {
        self.k_p = new_k_p;
        self
    }

    /// Modifies this configuration's kI parameter and returns itself.
    pub const fn with_k_i(mut self, new_k_i: f64) -> Self {
        self.k_i = new_k_i;
        self
    }

    /// Modifies this configuration's kD parameter and returns itself.
    pub const fn with_k_d(mut self, new_k_d: f64) -> Self {
        self.k_d = new_k_d;
        self
    }

    /// Modifies this configuration's kS parameter and returns itself.
    pub const fn with_k_s(mut self, new_k_s: f64) -> Self {
        self.k_s = new_k_s;
        self
    }

    /// Modifies this configuration's kV parameter and returns itself.
    pub const fn with_k_v(mut self, new_k_v: f64) -> Self {
        self.k_v = new_k_v;
        self
    }

    /// Modifies this configuration's kA parameter and returns itself.
    pub const fn with_k_a(mut self, new_k_a: f64) -> Self {
        self.k_a = new_k_a;
        self
    }

    /// Modifies this configuration's kG parameter and returns itself.
    pub const fn with_k_g(mut self, new_k_g: f64) -> Self {
        self.k_g = new_k_g;
        self
    }

    /// Modifies this configuration's GravityType parameter and returns itself.
    pub const fn with_gravity_type(mut self, new_gravity_type: GravityTypeValue) -> Self {
        self.gravity_type = new_gravity_type;
        self
    }

    /// Modifies this configuration's StaticFeedforwardSign parameter and returns itself.
    pub const fn with_static_feedforward_sign(
        mut self,
        new_static_feedforward_sign: StaticFeedforwardSignValue,
    ) -> Self {
        self.static_feedforward_sign = new_static_feedforward_sign;
        self
    }

    /// Modifies this configuration's GravityArmPositionOffset parameter and returns itself.
    pub const fn with_gravity_arm_position_offset(
        mut self,
        new_gravity_arm_position_offset: f64,
    ) -> Self {
        self.gravity_arm_position_offset = new_gravity_arm_position_offset;
        self
    }

    /// Modifies this configuration's GainSchedBehavior parameter and returns itself.
    pub const fn with_gain_sched_behavior(
        mut self,
        new_gain_sched_behavior: GainSchedBehaviorValue,
    ) -> Self {
        self.gain_sched_behavior = new_gain_sched_behavior;
        self
    }
}

impl Default for Slot0Configs {
    fn default() -> Self {
        Self::new()
    }
}

/// Gains for the specified slot.
///
/// If this slot is selected, these gains are used in closed
/// loop control requests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot1Configs {
    /// Proportional gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by error in the input, the units
    /// should be defined as units of output per unit of input error. For
    /// example, when controlling velocity using a duty cycle closed loop,
    /// the units for the proportional gain will be duty cycle per rps, or
    /// 1/rps.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_p: f64,
    /// Integral gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by error in the input integrated over
    /// time (in units of seconds), the units should be defined as units of
    /// output per unit of integrated input error. For example, when
    /// controlling velocity using a duty cycle closed loop, integrating
    /// velocity over time results in rps * s = rotations. Therefore, the
    /// units for the integral gain will be duty cycle per rotation of
    /// accumulated error, or 1/rot.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_i: f64,
    /// Derivative gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the derivative of error in the
    /// input with respect to time (in units of seconds), the units should
    /// be defined as units of output per unit of the differentiated input
    /// error. For example, when controlling velocity using a duty cycle
    /// closed loop, the derivative of velocity with respect to time is rot
    /// per sec², which is acceleration. Therefore, the units for the
    /// derivative gain will be duty cycle per unit of acceleration error,
    /// or 1/(rot per sec²).
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_d: f64,
    /// Static feedforward gain.
    ///
    /// This is added to the closed loop output. The unit for this
    /// constant is dependent on the control mode, typically fractional
    /// duty cycle, voltage, or torque current.
    ///
    /// The sign is typically determined by reference velocity when using
    /// position, velocity, and Motion Magic® closed loop modes. However,
    /// when using position closed loop with zero velocity reference (no
    /// motion profiling), the application can instead use the position
    /// closed loop error by setting the Static Feedforward Sign
    /// configuration parameter.  When doing so, we recommend the minimal
    /// amount of kS, otherwise the motor output may dither when closed
    /// loop error is near zero.
    ///
    /// - Minimum Value: -128
    /// - Maximum Value: 127
    /// - Default Value: 0
    /// - Units:
    pub k_s: f64,
    /// Velocity feedforward gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the requested velocity, the units
    /// should be defined as units of output per unit of requested input
    /// velocity. For example, when controlling velocity using a duty cycle
    /// closed loop, the units for the velocity feedfoward gain will be
    /// duty cycle per requested rps, or 1/rps.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_v: f64,
    /// Acceleration feedforward gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the requested acceleration, the
    /// units should be defined as units of output per unit of requested
    /// input acceleration. For example, when controlling velocity using a
    /// duty cycle closed loop, the units for the acceleration feedfoward
    /// gain will be duty cycle per requested rot per sec², or 1/(rot per
    /// sec²).
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_a: f64,
    /// Gravity feedforward/feedback gain. The type of gravity
    /// compensation is selected by #GravityType.
    ///
    /// This is added to the closed loop output. The sign is
    /// determined by the gravity type. The unit for this constant is
    /// dependent on the control mode, typically fractional duty cycle,
    /// voltage, or torque current.
    ///
    /// Note that kG may be negative for some counterbalanced mechanisms.
    ///
    /// - Minimum Value: -128
    /// - Maximum Value: 127
    /// - Default Value: 0
    /// - Units:
    pub k_g: f64,
    /// Gravity feedforward/feedback type.
    ///
    /// This determines the type of the gravity feedforward/feedback.
    ///
    /// Choose Elevator_Static for systems where the gravity feedforward is
    /// constant, such as an elevator. The gravity feedforward output will
    /// always be positive.
    ///
    /// Choose Arm_Cosine for systems where the gravity feedback is
    /// dependent on the angular position of the mechanism, such as an arm.
    /// The gravity feedback output will vary depending on the mechanism
    /// angular position. Note that the sensor offset and ratios must be
    /// configured so that the sensor position is 0 when the mechanism is
    /// horizonal, and one rotation of the mechanism corresponds to one
    /// rotation of the sensor position.
    pub gravity_type: GravityTypeValue,
    /// Static feedforward sign during position closed loop.
    ///
    /// This determines the sign of the applied kS during position
    /// closed-loop modes. The default behavior uses the velocity reference
    /// sign. This works well with velocity closed loop, Motion Magic®
    /// controls, and position closed loop when velocity reference is
    /// specified (motion profiling).
    ///
    /// However, when using position closed loop with zero velocity
    /// reference (no motion profiling), the application may want to apply
    /// static feedforward based on the closed loop error sign instead.
    /// When doing so, we recommend using the minimal amount of kS,
    /// otherwise the motor output may dither when closed loop error is
    /// near zero.
    pub static_feedforward_sign: StaticFeedforwardSignValue,
    /// Gravity feedback position offset when using the Arm/Cosine
    /// gravity type.
    ///
    /// This is an offset applied to the position of the arm, within
    /// (-0.25, 0.25) rot, before calculating the output of kG. This is
    /// useful when the center of gravity of the arm is offset from the
    /// actual zero point of the arm, such as when the arm and intake form
    /// an L shape.
    ///
    /// - Minimum Value: -0.25
    /// - Maximum Value: 0.25
    /// - Default Value: 0
    /// - Units: rotations
    pub gravity_arm_position_offset: f64,
    /// The behavior of the gain scheduler on this slot. This
    /// specifies which gains to use while within the configured
    /// GainSchedErrorThreshold. The default is to continue using the
    /// specified slot.
    ///
    /// Gain scheduling will not take effect when running velocity
    /// closed-loop controls.
    pub gain_sched_behavior: GainSchedBehaviorValue,
}

impl Slot1Configs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            k_p: 0.0,
            k_i: 0.0,
            k_d: 0.0,
            k_s: 0.0,
            k_v: 0.0,
            k_a: 0.0,
            k_g: 0.0,
            gravity_type: GravityTypeValue::ElevatorStatic,
            static_feedforward_sign: StaticFeedforwardSignValue::UseVelocitySign,
            gravity_arm_position_offset: 0.0,
            gain_sched_behavior: GainSchedBehaviorValue::Inactive,
        }
    }

    /// Modifies this configuration's kP parameter and returns itself.
    pub const fn with_k_p(mut self, new_k_p: f64) -> Self {
        self.k_p = new_k_p;
        self
    }

    /// Modifies this configuration's kI parameter and returns itself.
    pub const fn with_k_i(mut self, new_k_i: f64) -> Self {
        self.k_i = new_k_i;
        self
    }

    /// Modifies this configuration's kD parameter and returns itself.
    pub const fn with_k_d(mut self, new_k_d: f64) -> Self {
        self.k_d = new_k_d;
        self
    }

    /// Modifies this configuration's kS parameter and returns itself.
    pub const fn with_k_s(mut self, new_k_s: f64) -> Self {
        self.k_s = new_k_s;
        self
    }

    /// Modifies this configuration's kV parameter and returns itself.
    pub const fn with_k_v(mut self, new_k_v: f64) -> Self {
        self.k_v = new_k_v;
        self
    }

    /// Modifies this configuration's kA parameter and returns itself.
    pub const fn with_k_a(mut self, new_k_a: f64) -> Self {
        self.k_a = new_k_a;
        self
    }

    /// Modifies this configuration's kG parameter and returns itself.
    pub const fn with_k_g(mut self, new_k_g: f64) -> Self {
        self.k_g = new_k_g;
        self
    }

    /// Modifies this configuration's GravityType parameter and returns itself.
    pub const fn with_gravity_type(mut self, new_gravity_type: GravityTypeValue) -> Self {
        self.gravity_type = new_gravity_type;
        self
    }

    /// Modifies this configuration's StaticFeedforwardSign parameter and returns itself.
    pub const fn with_static_feedforward_sign(
        mut self,
        new_static_feedforward_sign: StaticFeedforwardSignValue,
    ) -> Self {
        self.static_feedforward_sign = new_static_feedforward_sign;
        self
    }

    /// Modifies this configuration's GravityArmPositionOffset parameter and returns itself.
    pub const fn with_gravity_arm_position_offset(
        mut self,
        new_gravity_arm_position_offset: f64,
    ) -> Self {
        self.gravity_arm_position_offset = new_gravity_arm_position_offset;
        self
    }

    /// Modifies this configuration's GainSchedBehavior parameter and returns itself.
    pub const fn with_gain_sched_behavior(
        mut self,
        new_gain_sched_behavior: GainSchedBehaviorValue,
    ) -> Self {
        self.gain_sched_behavior = new_gain_sched_behavior;
        self
    }
}

impl Default for Slot1Configs {
    fn default() -> Self {
        Self::new()
    }
}

/// Gains for the specified slot.
///
/// If this slot is selected, these gains are used in closed
/// loop control requests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot2Configs {
    /// Proportional gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by error in the input, the units
    /// should be defined as units of output per unit of input error. For
    /// example, when controlling velocity using a duty cycle closed loop,
    /// the units for the proportional gain will be duty cycle per rps, or
    /// 1/rps.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_p: f64,
    /// Integral gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by error in the input integrated over
    /// time (in units of seconds), the units should be defined as units of
    /// output per unit of integrated input error. For example, when
    /// controlling velocity using a duty cycle closed loop, integrating
    /// velocity over time results in rps * s = rotations. Therefore, the
    /// units for the integral gain will be duty cycle per rotation of
    /// accumulated error, or 1/rot.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_i: f64,
    /// Derivative gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the derivative of error in the
    /// input with respect to time (in units of seconds), the units should
    /// be defined as units of output per unit of the differentiated input
    /// error. For example, when controlling velocity using a duty cycle
    /// closed loop, the derivative of velocity with respect to time is rot
    /// per sec², which is acceleration. Therefore, the units for the
    /// derivative gain will be duty cycle per unit of acceleration error,
    /// or 1/(rot per sec²).
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_d: f64,
    /// Static feedforward gain.
    ///
    /// This is added to the closed loop output. The unit for this
    /// constant is dependent on the control mode, typically fractional
    /// duty cycle, voltage, or torque current.
    ///
    /// The sign is typically determined by reference velocity when using
    /// position, velocity, and Motion Magic® closed loop modes. However,
    /// when using position closed loop with zero velocity reference (no
    /// motion profiling), the application can instead use the position
    /// closed loop error by setting the Static Feedforward Sign
    /// configuration parameter.  When doing so, we recommend the minimal
    /// amount of kS, otherwise the motor output may dither when closed
    /// loop error is near zero.
    ///
    /// - Minimum Value: -128
    /// - Maximum Value: 127
    /// - Default Value: 0
    /// - Units:
    pub k_s: f64,
    /// Velocity feedforward gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the requested velocity, the units
    /// should be defined as units of output per unit of requested input
    /// velocity. For example, when controlling velocity using a duty cycle
    /// closed loop, the units for the velocity feedfoward gain will be
    /// duty cycle per requested rps, or 1/rps.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_v: f64,
    /// Acceleration feedforward gain.
    ///
    /// The units for this gain is dependent on the control mode.
    /// Since this gain is multiplied by the requested acceleration, the
    /// units should be defined as units of output per unit of requested
    /// input acceleration. For example, when controlling velocity using a
    /// duty cycle closed loop, the units for the acceleration feedfoward
    /// gain will be duty cycle per requested rot per sec², or 1/(rot per
    /// sec²).
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units:
    pub k_a: f64,
    /// Gravity feedforward/feedback gain. The type of gravity
    /// compensation is selected by #GravityType.
    ///
    /// This is added to the closed loop output. The sign is
    /// determined by the gravity type. The unit for this constant is
    /// dependent on the control mode, typically fractional duty cycle,
    /// voltage, or torque current.
    ///
    /// Note that kG may be negative for some counterbalanced mechanisms.
    ///
    /// - Minimum Value: -128
    /// - Maximum Value: 127
    /// - Default Value: 0
    /// - Units:
    pub k_g: f64,
    /// Gravity feedforward/feedback type.
    ///
    /// This determines the type of the gravity feedforward/feedback.
    ///
    /// Choose Elevator_Static for systems where the gravity feedforward is
    /// constant, such as an elevator. The gravity feedforward output will
    /// always be positive.
    ///
    /// Choose Arm_Cosine for systems where the gravity feedback is
    /// dependent on the angular position of the mechanism, such as an arm.
    /// The gravity feedback output will vary depending on the mechanism
    /// angular position. Note that the sensor offset and ratios must be
    /// configured so that the sensor position is 0 when the mechanism is
    /// horizonal, and one rotation of the mechanism corresponds to one
    /// rotation of the sensor position.
    pub gravity_type: GravityTypeValue,
    /// Static feedforward sign during position closed loop.
    ///
    /// This determines the sign of the applied kS during position
    /// closed-loop modes. The default behavior uses the velocity reference
    /// sign. This works well with velocity closed loop, Motion Magic®
    /// controls, and position closed loop when velocity reference is
    /// specified (motion profiling).
    ///
    /// However, when using position closed loop with zero velocity
    /// reference (no motion profiling), the application may want to apply
    /// static feedforward based on the closed loop error sign instead.
    /// When doing so, we recommend using the minimal amount of kS,
    /// otherwise the motor output may dither when closed loop error is
    /// near zero.
    pub static_feedforward_sign: StaticFeedforwardSignValue,
    /// Gravity feedback position offset when using the Arm/Cosine
    /// gravity type.
    ///
    /// This is an offset applied to the position of the arm, within
    /// (-0.25, 0.25) rot, before calculating the output of kG. This is
    /// useful when the center of gravity of the arm is offset from the
    /// actual zero point of the arm, such as when the arm and intake form
    /// an L shape.
    ///
    /// - Minimum Value: -0.25
    /// - Maximum Value: 0.25
    /// - Default Value: 0
    /// - Units: rotations
    pub gravity_arm_position_offset: f64,
    /// The behavior of the gain scheduler on this slot. This
    /// specifies which gains to use while within the configured
    /// GainSchedErrorThreshold. The default is to continue using the
    /// specified slot.
    ///
    /// Gain scheduling will not take effect when running velocity
    /// closed-loop controls.
    pub gain_sched_behavior: GainSchedBehaviorValue,
}

impl Slot2Configs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            k_p: 0.0,
            k_i: 0.0,
            k_d: 0.0,
            k_s: 0.0,
            k_v: 0.0,
            k_a: 0.0,
            k_g: 0.0,
            gravity_type: GravityTypeValue::ElevatorStatic,
            static_feedforward_sign: StaticFeedforwardSignValue::UseVelocitySign,
            gravity_arm_position_offset: 0.0,
            gain_sched_behavior: GainSchedBehaviorValue::Inactive,
        }
    }

    /// Modifies this configuration's kP parameter and returns itself.
    pub const fn with_k_p(mut self, new_k_p: f64) -> Self {
        self.k_p = new_k_p;
        self
    }

    /// Modifies this configuration's kI parameter and returns itself.
    pub const fn with_k_i(mut self, new_k_i: f64) -> Self {
        self.k_i = new_k_i;
        self
    }

    /// Modifies this configuration's kD parameter and returns itself.
    pub const fn with_k_d(mut self, new_k_d: f64) -> Self {
        self.k_d = new_k_d;
        self
    }

    /// Modifies this configuration's kS parameter and returns itself.
    pub const fn with_k_s(mut self, new_k_s: f64) -> Self {
        self.k_s = new_k_s;
        self
    }

    /// Modifies this configuration's kV parameter and returns itself.
    pub const fn with_k_v(mut self, new_k_v: f64) -> Self {
        self.k_v = new_k_v;
        self
    }

    /// Modifies this configuration's kA parameter and returns itself.
    pub const fn with_k_a(mut self, new_k_a: f64) -> Self {
        self.k_a = new_k_a;
        self
    }

    /// Modifies this configuration's kG parameter and returns itself.
    pub const fn with_k_g(mut self, new_k_g: f64) -> Self {
        self.k_g = new_k_g;
        self
    }

    /// Modifies this configuration's GravityType parameter and returns itself.
    pub const fn with_gravity_type(mut self, new_gravity_type: GravityTypeValue) -> Self {
        self.gravity_type = new_gravity_type;
        self
    }

    /// Modifies this configuration's StaticFeedforwardSign parameter and returns itself.
    pub const fn with_static_feedforward_sign(
        mut self,
        new_static_feedforward_sign: StaticFeedforwardSignValue,
    ) -> Self {
        self.static_feedforward_sign = new_static_feedforward_sign;
        self
    }

    /// Modifies this configuration's GravityArmPositionOffset parameter and returns itself.
    pub const fn with_gravity_arm_position_offset(
        mut self,
        new_gravity_arm_position_offset: f64,
    ) -> Self {
        self.gravity_arm_position_offset = new_gravity_arm_position_offset;
        self
    }

    /// Modifies this configuration's GainSchedBehavior parameter and returns itself.
    pub const fn with_gain_sched_behavior(
        mut self,
        new_gain_sched_behavior: GainSchedBehaviorValue,
    ) -> Self {
        self.gain_sched_behavior = new_gain_sched_behavior;
        self
    }
}

impl Default for Slot2Configs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect how software-limit switches behave.
///
/// Includes enabling software-limit switches and the
/// threshold at which they are tripped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoftwareLimitSwitchConfigs {
    /// If enabled, the motor output is set to neutral if position
    /// exceeds ForwardSoftLimitThreshold and forward output is requested.
    ///
    /// - Default Value: False
    pub forward_soft_limit_enable: bool,
    /// If enabled, the motor output is set to neutral if position
    /// exceeds ReverseSoftLimitThreshold and reverse output is requested.
    ///
    /// - Default Value: False
    pub reverse_soft_limit_enable: bool,
    /// Position threshold for forward soft limit features.
    /// ForwardSoftLimitEnable must be enabled for this to take effect.
    ///
    /// - Minimum Value: -3.4e+38
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units: rotations
    pub forward_soft_limit_threshold: f64,
    /// Position threshold for reverse soft limit features.
    /// ReverseSoftLimitEnable must be enabled for this to take effect.
    ///
    /// - Minimum Value: -3.4e+38
    /// - Maximum Value: 3.4e+38
    /// - Default Value: 0
    /// - Units: rotations
    pub reverse_soft_limit_threshold: f64,
}

impl SoftwareLimitSwitchConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            forward_soft_limit_enable: false,
            reverse_soft_limit_enable: false,
            forward_soft_limit_threshold: 0.0,
            reverse_soft_limit_threshold: 0.0,
        }
    }

    /// Modifies this configuration's ForwardSoftLimitEnable parameter and returns itself.
    pub const fn with_forward_soft_limit_enable(
        mut self,
        new_forward_soft_limit_enable: bool,
    ) -> Self {
        self.forward_soft_limit_enable = new_forward_soft_limit_enable;
        self
    }

    /// Modifies this configuration's ReverseSoftLimitEnable parameter and returns itself.
    pub const fn with_reverse_soft_limit_enable(
        mut self,
        new_reverse_soft_limit_enable: bool,
    ) -> Self {
        self.reverse_soft_limit_enable = new_reverse_soft_limit_enable;
        self
    }

    /// Modifies this configuration's ForwardSoftLimitThreshold parameter and returns itself.
    pub const fn with_forward_soft_limit_threshold(
        mut self,
        new_forward_soft_limit_threshold: f64,
    ) -> Self {
        self.forward_soft_limit_threshold = new_forward_soft_limit_threshold;
        self
    }

    /// Modifies this configuration's ReverseSoftLimitThreshold parameter and returns itself.
    pub const fn with_reverse_soft_limit_threshold(
        mut self,
        new_reverse_soft_limit_threshold: f64,
    ) -> Self {
        self.reverse_soft_limit_threshold = new_reverse_soft_limit_threshold;
        self
    }
}

impl Default for SoftwareLimitSwitchConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect the ToF sensor
///
/// Includes Update mode and frequency
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToFParamsConfigs {
    /// Update mode of the CANrange. The CANrange supports
    /// short-range and long-range detection at various update frequencies.
    pub update_mode: UpdateModeValue,
    /// Rate at which the CANrange will take measurements. A lower
    /// frequency may provide more stable readings but will reduce the data
    /// rate of the sensor.
    ///
    /// - Minimum Value: 5
    /// - Maximum Value: 50
    /// - Default Value: 50
    /// - Units: Hz
    pub update_frequency: f64,
}

impl ToFParamsConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            update_mode: UpdateModeValue::ShortRange100Hz,
            update_frequency: 50.0,
        }
    }

    /// Modifies this configuration's UpdateMode parameter and returns itself.
    pub const fn with_update_mode(mut self, new_update_mode: UpdateModeValue) -> Self {
        self.update_mode = new_update_mode;
        self
    }

    /// Modifies this configuration's UpdateFrequency parameter and returns itself.
    pub const fn with_update_frequency(mut self, new_update_frequency: f64) -> Self {
        self.update_frequency = new_update_frequency;
        self
    }
}

impl Default for ToFParamsConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect Torque Current control types.
///
/// Includes the maximum and minimum applied torque output and
/// the neutral deadband used during TorqueCurrentFOC
/// requests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorqueCurrentConfigs {
    /// Maximum (forward) output during torque current based control
    /// modes.
    ///
    /// - Minimum Value: -800
    /// - Maximum Value: 800
    /// - Default Value: 800
    /// - Units: A
    pub peak_forward_torque_current: f64,
    /// Minimum (reverse) output during torque current based control
    /// modes.
    ///
    /// - Minimum Value: -800
    /// - Maximum Value: 800
    /// - Default Value: -800
    /// - Units: A
    pub peak_reverse_torque_current: f64,
    /// Configures the output deadband during torque current based
    /// control modes.
    ///
    /// - Minimum Value: 0
    /// - Maximum Value: 25
    /// - Default Value: 0.0
    /// - Units: A
    pub torque_neutral_deadband: f64,
}

impl TorqueCurrentConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            peak_forward_torque_current: 800.0,
            peak_reverse_torque_current: -800.0,
            torque_neutral_deadband: 0.0,
        }
    }

    /// Modifies this configuration's PeakForwardTorqueCurrent parameter and returns itself.
    pub const fn with_peak_forward_torque_current(
        mut self,
        new_peak_forward_torque_current: f64,
    ) -> Self {
        self.peak_forward_torque_current = new_peak_forward_torque_current;
        self
    }

    /// Modifies this configuration's PeakReverseTorqueCurrent parameter and returns itself.
    pub const fn with_peak_reverse_torque_current(
        mut self,
        new_peak_reverse_torque_current: f64,
    ) -> Self {
        self.peak_reverse_torque_current = new_peak_reverse_torque_current;
        self
    }

    /// Modifies this configuration's TorqueNeutralDeadband parameter and returns itself.
    pub const fn with_torque_neutral_deadband(mut self, new_torque_neutral_deadband: f64) -> Self {
        self.torque_neutral_deadband = new_torque_neutral_deadband;
        self
    }
}

impl Default for TorqueCurrentConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Configs that affect Voltage control types.
///
/// Includes peak output voltages and other configs affecting
/// voltage measurements.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoltageConfigs {
    /// The time constant (in seconds) of the low-pass filter for
    /// the supply voltage.
    ///
    /// This impacts the filtering for the reported supply
    /// voltage, and any control strategies that use the supply voltage
    /// (such as voltage control on a motor controller).
    ///
    /// - Minimum Value: 0.0
    /// - Maximum Value: 0.1
    /// - Default Value: 0
    /// - Units: seconds
    pub supply_voltage_time_constant: f64,
    /// Maximum (forward) output during voltage based control modes.
    ///
    /// - Minimum Value: -32
    /// - Maximum Value: 32
    /// - Default Value: 16
    /// - Units: V
    pub peak_forward_voltage: f64,
    /// Minimum (reverse) output during voltage based control modes.
    ///
    /// - Minimum Value: -32
    /// - Maximum Value: 32
    /// - Default Value: -16
    /// - Units: V
    pub peak_reverse_voltage: f64,
}

impl VoltageConfigs {
    /// The configs with every field at its default.
    pub const fn new() -> Self {
        Self {
            supply_voltage_time_constant: 0.0,
            peak_forward_voltage: 16.0,
            peak_reverse_voltage: -16.0,
        }
    }

    /// Modifies this configuration's SupplyVoltageTimeConstant parameter and returns itself.
    pub const fn with_supply_voltage_time_constant(
        mut self,
        new_supply_voltage_time_constant: f64,
    ) -> Self {
        self.supply_voltage_time_constant = new_supply_voltage_time_constant;
        self
    }

    /// Modifies this configuration's PeakForwardVoltage parameter and returns itself.
    pub const fn with_peak_forward_voltage(mut self, new_peak_forward_voltage: f64) -> Self {
        self.peak_forward_voltage = new_peak_forward_voltage;
        self
    }

    /// Modifies this configuration's PeakReverseVoltage parameter and returns itself.
    pub const fn with_peak_reverse_voltage(mut self, new_peak_reverse_voltage: f64) -> Self {
        self.peak_reverse_voltage = new_peak_reverse_voltage;
        self
    }
}

impl Default for VoltageConfigs {
    fn default() -> Self {
        Self::new()
    }
}

/// Class description for the Talon FX integrated motor controller.
///
/// This defines all configurations for the hardware#TalonFX.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TalonFXConfiguration {
    /// True if we should factory default newer unsupported configs,
    /// false to leave newer unsupported configs alone.
    ///
    /// This flag addresses a corner case where the device may have
    /// firmware with newer configs that didn't exist when this
    /// version of the API was built. If this occurs and this
    /// flag is true, unsupported new configs will be factory
    /// defaulted to avoid unexpected behavior.
    ///
    /// This is also the behavior in Phoenix 5, so this flag
    /// is defaulted to true to match.
    pub future_proof_configs: bool,
    /// Configs that directly affect motor output.
    ///
    /// Includes motor invert, neutral mode, and other features
    /// related to motor output.
    ///
    /// Parameter list:
    ///
    /// - MotorOutputConfigs#Inverted
    /// - MotorOutputConfigs#NeutralMode
    /// - MotorOutputConfigs#DutyCycleNeutralDeadband
    /// - MotorOutputConfigs#PeakForwardDutyCycle
    /// - MotorOutputConfigs#PeakReverseDutyCycle
    /// - MotorOutputConfigs#ControlTimesyncFreqHz
    pub motor_output: MotorOutputConfigs,
    /// Configs that directly affect current limiting features.
    ///
    /// Contains the supply/stator current limit thresholds and
    /// whether to enable them.
    ///
    /// Parameter list:
    ///
    /// - CurrentLimitsConfigs#StatorCurrentLimit
    /// - CurrentLimitsConfigs#StatorCurrentLimitEnable
    /// - CurrentLimitsConfigs#SupplyCurrentLimit
    /// - CurrentLimitsConfigs#SupplyCurrentLimitEnable
    /// - CurrentLimitsConfigs#SupplyCurrentLowerLimit
    /// - CurrentLimitsConfigs#SupplyCurrentLowerTime
    pub current_limits: CurrentLimitsConfigs,
    /// Configs that affect Voltage control types.
    ///
    /// Includes peak output voltages and other configs affecting
    /// voltage measurements.
    ///
    /// Parameter list:
    ///
    /// - VoltageConfigs#SupplyVoltageTimeConstant
    /// - VoltageConfigs#PeakForwardVoltage
    /// - VoltageConfigs#PeakReverseVoltage
    pub voltage: VoltageConfigs,
    /// Configs that affect Torque Current control types.
    ///
    /// Includes the maximum and minimum applied torque output and
    /// the neutral deadband used during TorqueCurrentFOC
    /// requests.
    ///
    /// Parameter list:
    ///
    /// - TorqueCurrentConfigs#PeakForwardTorqueCurrent
    /// - TorqueCurrentConfigs#PeakReverseTorqueCurrent
    /// - TorqueCurrentConfigs#TorqueNeutralDeadband
    pub torque_current: TorqueCurrentConfigs,
    /// Configs that affect the feedback of this motor controller.
    ///
    /// Includes feedback sensor source, any offsets for the
    /// feedback sensor, and various ratios to describe the
    /// relationship between the sensor and the mechanism for
    /// closed looping.
    ///
    /// Parameter list:
    ///
    /// - FeedbackConfigs#FeedbackRotorOffset
    /// - FeedbackConfigs#SensorToMechanismRatio
    /// - FeedbackConfigs#RotorToSensorRatio
    /// - FeedbackConfigs#FeedbackSensorSource
    /// - FeedbackConfigs#FeedbackRemoteSensorID
    /// - FeedbackConfigs#VelocityFilterTimeConstant
    pub feedback: FeedbackConfigs,
    /// Configs related to sensors used for differential control of
    /// a mechanism.
    ///
    /// Includes the differential sensor sources and IDs.
    ///
    /// Parameter list:
    ///
    /// - DifferentialSensorsConfigs#DifferentialSensorSource
    /// - DifferentialSensorsConfigs#DifferentialTalonFXSensorID
    /// - DifferentialSensorsConfigs#DifferentialRemoteSensorID
    /// - DifferentialSensorsConfigs#SensorToDifferentialRatio
    pub differential_sensors: DifferentialSensorsConfigs,
    /// Configs related to constants used for differential control
    /// of a mechanism.
    ///
    /// Includes the differential peak outputs.
    ///
    /// Parameter list:
    ///
    /// - DifferentialConstantsConfigs#PeakDifferentialDutyCycle
    /// - DifferentialConstantsConfigs#PeakDifferentialVoltage
    /// - DifferentialConstantsConfigs#PeakDifferentialTorqueCurrent
    pub differential_constants: DifferentialConstantsConfigs,
    /// Configs that affect the open-loop control of this motor
    /// controller.
    ///
    /// Open-loop ramp rates for the various control types.
    ///
    /// Parameter list:
    ///
    /// - OpenLoopRampsConfigs#DutyCycleOpenLoopRampPeriod
    /// - OpenLoopRampsConfigs#VoltageOpenLoopRampPeriod
    /// - OpenLoopRampsConfigs#TorqueOpenLoopRampPeriod
    pub open_loop_ramps: OpenLoopRampsConfigs,
    /// Configs that affect the closed-loop control of this motor
    /// controller.
    ///
    /// Closed-loop ramp rates for the various control types.
    ///
    /// Parameter list:
    ///
    /// - ClosedLoopRampsConfigs#DutyCycleClosedLoopRampPeriod
    /// - ClosedLoopRampsConfigs#VoltageClosedLoopRampPeriod
    /// - ClosedLoopRampsConfigs#TorqueClosedLoopRampPeriod
    pub closed_loop_ramps: ClosedLoopRampsConfigs,
    /// Configs that change how the motor controller behaves under
    /// different limit switch states.
    ///
    /// Includes configs such as enabling limit switches,
    /// configuring the remote sensor ID, the source, and the
    /// position to set on limit.
    ///
    /// Parameter list:
    ///
    /// - HardwareLimitSwitchConfigs#ForwardLimitType
    /// - HardwareLimitSwitchConfigs#ForwardLimitAutosetPositionEnable
    /// - HardwareLimitSwitchConfigs#ForwardLimitAutosetPositionValue
    /// - HardwareLimitSwitchConfigs#ForwardLimitEnable
    /// - HardwareLimitSwitchConfigs#ForwardLimitSource
    /// - HardwareLimitSwitchConfigs#ForwardLimitRemoteSensorID
    /// - HardwareLimitSwitchConfigs#ReverseLimitType
    /// - HardwareLimitSwitchConfigs#ReverseLimitAutosetPositionEnable
    /// - HardwareLimitSwitchConfigs#ReverseLimitAutosetPositionValue
    /// - HardwareLimitSwitchConfigs#ReverseLimitEnable
    /// - HardwareLimitSwitchConfigs#ReverseLimitSource
    /// - HardwareLimitSwitchConfigs#ReverseLimitRemoteSensorID
    pub hardware_limit_switch: HardwareLimitSwitchConfigs,
    /// Configs that affect audible components of the device.
    ///
    /// Includes configuration for the beep on boot.
    ///
    /// Parameter list:
    ///
    /// - AudioConfigs#BeepOnBoot
    /// - AudioConfigs#BeepOnConfig
    /// - AudioConfigs#AllowMusicDurDisable
    pub audio: AudioConfigs,
    /// Configs that affect how software-limit switches behave.
    ///
    /// Includes enabling software-limit switches and the
    /// threshold at which they are tripped.
    ///
    /// Parameter list:
    ///
    /// - SoftwareLimitSwitchConfigs#ForwardSoftLimitEnable
    /// - SoftwareLimitSwitchConfigs#ReverseSoftLimitEnable
    /// - SoftwareLimitSwitchConfigs#ForwardSoftLimitThreshold
    /// - SoftwareLimitSwitchConfigs#ReverseSoftLimitThreshold
    pub software_limit_switch: SoftwareLimitSwitchConfigs,
    /// Configs for Motion Magic®.
    ///
    /// Includes Velocity, Acceleration, Jerk, and Expo
    /// parameters.
    ///
    /// Parameter list:
    ///
    /// - MotionMagicConfigs#MotionMagicCruiseVelocity
    /// - MotionMagicConfigs#MotionMagicAcceleration
    /// - MotionMagicConfigs#MotionMagicJerk
    /// - MotionMagicConfigs#MotionMagicExpo_kV
    /// - MotionMagicConfigs#MotionMagicExpo_kA
    pub motion_magic: MotionMagicConfigs,
    /// Custom Params.
    ///
    /// Custom paramaters that have no real impact on controller.
    ///
    /// Parameter list:
    ///
    /// - CustomParamsConfigs#CustomParam0
    /// - CustomParamsConfigs#CustomParam1
    pub custom_params: CustomParamsConfigs,
    /// Configs that affect general behavior during closed-looping.
    ///
    /// Includes Continuous Wrap features.
    ///
    /// Parameter list:
    ///
    /// - ClosedLoopGeneralConfigs#ContinuousWrap
    /// - ClosedLoopGeneralConfigs#DifferentialContinuousWrap
    /// - ClosedLoopGeneralConfigs#GainSchedErrorThreshold
    /// - ClosedLoopGeneralConfigs#GainSchedKpBehavior
    pub closed_loop_general: ClosedLoopGeneralConfigs,
    /// Gains for the specified slot.
    ///
    /// If this slot is selected, these gains are used in closed
    /// loop control requests.
    ///
    /// Parameter list:
    ///
    /// - Slot0Configs#kP
    /// - Slot0Configs#kI
    /// - Slot0Configs#kD
    /// - Slot0Configs#kS
    /// - Slot0Configs#kV
    /// - Slot0Configs#kA
    /// - Slot0Configs#kG
    /// - Slot0Configs#GravityType
    /// - Slot0Configs#StaticFeedforwardSign
    /// - Slot0Configs#GravityArmPositionOffset
    /// - Slot0Configs#GainSchedBehavior
    pub slot0: Slot0Configs,
    /// Gains for the specified slot.
    ///
    /// If this slot is selected, these gains are used in closed
    /// loop control requests.
    ///
    /// Parameter list:
    ///
    /// - Slot1Configs#kP
    /// - Slot1Configs#kI
    /// - Slot1Configs#kD
    /// - Slot1Configs#kS
    /// - Slot1Configs#kV
    /// - Slot1Configs#kA
    /// - Slot1Configs#kG
    /// - Slot1Configs#GravityType
    /// - Slot1Configs#StaticFeedforwardSign
    /// - Slot1Configs#GravityArmPositionOffset
    /// - Slot1Configs#GainSchedBehavior
    pub slot1: Slot1Configs,
    /// Gains for the specified slot.
    ///
    /// If this slot is selected, these gains are used in closed
    /// loop control requests.
    ///
    /// Parameter list:
    ///
    /// - Slot2Configs#kP
    /// - Slot2Configs#kI
    /// - Slot2Configs#kD
    /// - Slot2Configs#kS
    /// - Slot2Configs#kV
    /// - Slot2Configs#kA
    /// - Slot2Configs#kG
    /// - Slot2Configs#GravityType
    /// - Slot2Configs#StaticFeedforwardSign
    /// - Slot2Configs#GravityArmPositionOffset
    /// - Slot2Configs#GainSchedBehavior
    pub slot2: Slot2Configs,
}

impl TalonFXConfiguration {
    /// Every group at its defaults.
    pub const fn new() -> Self {
        Self {
            future_proof_configs: true,
            motor_output: MotorOutputConfigs::new(),
            current_limits: CurrentLimitsConfigs::new(),
            voltage: VoltageConfigs::new(),
            torque_current: TorqueCurrentConfigs::new(),
            feedback: FeedbackConfigs::new(),
            differential_sensors: DifferentialSensorsConfigs::new(),
            differential_constants: DifferentialConstantsConfigs::new(),
            open_loop_ramps: OpenLoopRampsConfigs::new(),
            closed_loop_ramps: ClosedLoopRampsConfigs::new(),
            hardware_limit_switch: HardwareLimitSwitchConfigs::new(),
            audio: AudioConfigs::new(),
            software_limit_switch: SoftwareLimitSwitchConfigs::new(),
            motion_magic: MotionMagicConfigs::new(),
            custom_params: CustomParamsConfigs::new(),
            closed_loop_general: ClosedLoopGeneralConfigs::new(),
            slot0: Slot0Configs::new(),
            slot1: Slot1Configs::new(),
            slot2: Slot2Configs::new(),
        }
    }

    /// Modifies this configuration's MotorOutput parameter and returns itself.
    pub const fn with_motor_output(mut self, new_motor_output: MotorOutputConfigs) -> Self {
        self.motor_output = new_motor_output;
        self
    }

    /// Modifies this configuration's CurrentLimits parameter and returns itself.
    pub const fn with_current_limits(mut self, new_current_limits: CurrentLimitsConfigs) -> Self {
        self.current_limits = new_current_limits;
        self
    }

    /// Modifies this configuration's Voltage parameter and returns itself.
    pub const fn with_voltage(mut self, new_voltage: VoltageConfigs) -> Self {
        self.voltage = new_voltage;
        self
    }

    /// Modifies this configuration's TorqueCurrent parameter and returns itself.
    pub const fn with_torque_current(mut self, new_torque_current: TorqueCurrentConfigs) -> Self {
        self.torque_current = new_torque_current;
        self
    }

    /// Modifies this configuration's Feedback parameter and returns itself.
    pub const fn with_feedback(mut self, new_feedback: FeedbackConfigs) -> Self {
        self.feedback = new_feedback;
        self
    }

    /// Modifies this configuration's DifferentialSensors parameter and returns itself.
    pub const fn with_differential_sensors(
        mut self,
        new_differential_sensors: DifferentialSensorsConfigs,
    ) -> Self {
        self.differential_sensors = new_differential_sensors;
        self
    }

    /// Modifies this configuration's DifferentialConstants parameter and returns itself.
    pub const fn with_differential_constants(
        mut self,
        new_differential_constants: DifferentialConstantsConfigs,
    ) -> Self {
        self.differential_constants = new_differential_constants;
        self
    }

    /// Modifies this configuration's OpenLoopRamps parameter and returns itself.
    pub const fn with_open_loop_ramps(mut self, new_open_loop_ramps: OpenLoopRampsConfigs) -> Self {
        self.open_loop_ramps = new_open_loop_ramps;
        self
    }

    /// Modifies this configuration's ClosedLoopRamps parameter and returns itself.
    pub const fn with_closed_loop_ramps(
        mut self,
        new_closed_loop_ramps: ClosedLoopRampsConfigs,
    ) -> Self {
        self.closed_loop_ramps = new_closed_loop_ramps;
        self
    }

    /// Modifies this configuration's HardwareLimitSwitch parameter and returns itself.
    pub const fn with_hardware_limit_switch(
        mut self,
        new_hardware_limit_switch: HardwareLimitSwitchConfigs,
    ) -> Self {
        self.hardware_limit_switch = new_hardware_limit_switch;
        self
    }

    /// Modifies this configuration's Audio parameter and returns itself.
    pub const fn with_audio(mut self, new_audio: AudioConfigs) -> Self {
        self.audio = new_audio;
        self
    }

    /// Modifies this configuration's SoftwareLimitSwitch parameter and returns itself.
    pub const fn with_software_limit_switch(
        mut self,
        new_software_limit_switch: SoftwareLimitSwitchConfigs,
    ) -> Self {
        self.software_limit_switch = new_software_limit_switch;
        self
    }

    /// Modifies this configuration's MotionMagic parameter and returns itself.
    pub const fn with_motion_magic(mut self, new_motion_magic: MotionMagicConfigs) -> Self {
        self.motion_magic = new_motion_magic;
        self
    }

    /// Modifies this configuration's CustomParams parameter and returns itself.
    pub const fn with_custom_params(mut self, new_custom_params: CustomParamsConfigs) -> Self {
        self.custom_params = new_custom_params;
        self
    }

    /// Modifies this configuration's ClosedLoopGeneral parameter and returns itself.
    pub const fn with_closed_loop_general(
        mut self,
        new_closed_loop_general: ClosedLoopGeneralConfigs,
    ) -> Self {
        self.closed_loop_general = new_closed_loop_general;
        self
    }

    /// Modifies this configuration's Slot0 parameter and returns itself.
    pub const fn with_slot0(mut self, new_slot0: Slot0Configs) -> Self {
        self.slot0 = new_slot0;
        self
    }

    /// Modifies this configuration's Slot1 parameter and returns itself.
    pub const fn with_slot1(mut self, new_slot1: Slot1Configs) -> Self {
        self.slot1 = new_slot1;
        self
    }

    /// Modifies this configuration's Slot2 parameter and returns itself.
    pub const fn with_slot2(mut self, new_slot2: Slot2Configs) -> Self {
        self.slot2 = new_slot2;
        self
    }
}

impl Default for TalonFXConfiguration {
    fn default() -> Self {
        Self::new()
    }
}

/// Class for CANcoder, a CAN based magnetic encoder that provides absolute and
/// relative position along with filtered velocity.
///
/// This defines all configurations for the hardware#CANcoder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CANcoderConfiguration {
    /// True if we should factory default newer unsupported configs,
    /// false to leave newer unsupported configs alone.
    ///
    /// This flag addresses a corner case where the device may have
    /// firmware with newer configs that didn't exist when this
    /// version of the API was built. If this occurs and this
    /// flag is true, unsupported new configs will be factory
    /// defaulted to avoid unexpected behavior.
    ///
    /// This is also the behavior in Phoenix 5, so this flag
    /// is defaulted to true to match.
    pub future_proof_configs: bool,
    /// Configs that affect the magnet sensor and how to interpret
    /// it.
    ///
    /// Includes sensor direction, the sensor discontinuity point,
    /// and the magnet offset.
    ///
    /// Parameter list:
    ///
    /// - MagnetSensorConfigs#SensorDirection
    /// - MagnetSensorConfigs#MagnetOffset
    /// - MagnetSensorConfigs#AbsoluteSensorDiscontinuityPoint
    pub magnet_sensor: MagnetSensorConfigs,
    /// Custom Params.
    ///
    /// Custom paramaters that have no real impact on controller.
    ///
    /// Parameter list:
    ///
    /// - CustomParamsConfigs#CustomParam0
    /// - CustomParamsConfigs#CustomParam1
    pub custom_params: CustomParamsConfigs,
}

impl CANcoderConfiguration {
    /// Every group at its defaults.
    pub const fn new() -> Self {
        Self {
            future_proof_configs: true,
            magnet_sensor: MagnetSensorConfigs::new(),
            custom_params: CustomParamsConfigs::new(),
        }
    }

    /// Modifies this configuration's MagnetSensor parameter and returns itself.
    pub const fn with_magnet_sensor(mut self, new_magnet_sensor: MagnetSensorConfigs) -> Self {
        self.magnet_sensor = new_magnet_sensor;
        self
    }

    /// Modifies this configuration's CustomParams parameter and returns itself.
    pub const fn with_custom_params(mut self, new_custom_params: CustomParamsConfigs) -> Self {
        self.custom_params = new_custom_params;
        self
    }
}

impl Default for CANcoderConfiguration {
    fn default() -> Self {
        Self::new()
    }
}

/// Class for CANrange, a CAN based Time of Flight (ToF) sensor that measures the
/// distance to the front of the device.
///
/// This defines all configurations for the hardware#CANrange.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CANrangeConfiguration {
    /// True if we should factory default newer unsupported configs,
    /// false to leave newer unsupported configs alone.
    ///
    /// This flag addresses a corner case where the device may have
    /// firmware with newer configs that didn't exist when this
    /// version of the API was built. If this occurs and this
    /// flag is true, unsupported new configs will be factory
    /// defaulted to avoid unexpected behavior.
    ///
    /// This is also the behavior in Phoenix 5, so this flag
    /// is defaulted to true to match.
    pub future_proof_configs: bool,
    /// Custom Params.
    ///
    /// Custom paramaters that have no real impact on controller.
    ///
    /// Parameter list:
    ///
    /// - CustomParamsConfigs#CustomParam0
    /// - CustomParamsConfigs#CustomParam1
    pub custom_params: CustomParamsConfigs,
    /// Configs that affect the ToF sensor
    ///
    /// Includes Update mode and frequency
    ///
    /// Parameter list:
    ///
    /// - ToFParamsConfigs#UpdateMode
    /// - ToFParamsConfigs#UpdateFrequency
    pub tof_params: ToFParamsConfigs,
    /// Configs that affect the ToF Proximity detection
    ///
    /// Includes proximity mode and the threshold for simple
    /// detection
    ///
    /// Parameter list:
    ///
    /// - ProximityParamsConfigs#ProximityThreshold
    /// - ProximityParamsConfigs#ProximityHysteresis
    /// - ProximityParamsConfigs#MinSignalStrengthForValidMeasurement
    pub proximity_params: ProximityParamsConfigs,
    /// Configs that affect the ToF Field of View
    ///
    /// Includes range and center configs
    ///
    /// Parameter list:
    ///
    /// - FovParamsConfigs#FOVCenterX
    /// - FovParamsConfigs#FOVCenterY
    /// - FovParamsConfigs#FOVRangeX
    /// - FovParamsConfigs#FOVRangeY
    pub fov_params: FovParamsConfigs,
}

impl CANrangeConfiguration {
    /// Every group at its defaults.
    pub const fn new() -> Self {
        Self {
            future_proof_configs: true,
            custom_params: CustomParamsConfigs::new(),
            tof_params: ToFParamsConfigs::new(),
            proximity_params: ProximityParamsConfigs::new(),
            fov_params: FovParamsConfigs::new(),
        }
    }

    /// Modifies this configuration's CustomParams parameter and returns itself.
    pub const fn with_custom_params(mut self, new_custom_params: CustomParamsConfigs) -> Self {
        self.custom_params = new_custom_params;
        self
    }

    /// Modifies this configuration's ToFParams parameter and returns itself.
    pub const fn with_tof_params(mut self, new_tof_params: ToFParamsConfigs) -> Self {
        self.tof_params = new_tof_params;
        self
    }

    /// Modifies this configuration's ProximityParams parameter and returns itself.
    pub const fn with_proximity_params(
        mut self,
        new_proximity_params: ProximityParamsConfigs,
    ) -> Self {
        self.proximity_params = new_proximity_params;
        self
    }

    /// Modifies this configuration's FovParams parameter and returns itself.
    pub const fn with_fov_params(mut self, new_fov_params: FovParamsConfigs) -> Self {
        self.fov_params = new_fov_params;
        self
    }
}

impl Default for CANrangeConfiguration {
    fn default() -> Self {
        Self::new()
    }
}

/// Class description for the Pigeon 2 IMU sensor that measures orientation.
///
/// This defines all configurations for the hardware#Pigeon2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pigeon2Configuration {
    /// True if we should factory default newer unsupported configs,
    /// false to leave newer unsupported configs alone.
    ///
    /// This flag addresses a corner case where the device may have
    /// firmware with newer configs that didn't exist when this
    /// version of the API was built. If this occurs and this
    /// flag is true, unsupported new configs will be factory
    /// defaulted to avoid unexpected behavior.
    ///
    /// This is also the behavior in Phoenix 5, so this flag
    /// is defaulted to true to match.
    pub future_proof_configs: bool,
    /// Configs for Pigeon 2's Mount Pose configuration.
    ///
    /// These configs allow the Pigeon2 to be mounted in whatever
    /// orientation that's desired and ensure the reported
    /// Yaw/Pitch/Roll is from the robot's reference.
    ///
    /// Parameter list:
    ///
    /// - MountPoseConfigs#MountPoseYaw
    /// - MountPoseConfigs#MountPosePitch
    /// - MountPoseConfigs#MountPoseRoll
    pub mount_pose: MountPoseConfigs,
    /// Configs to trim the Pigeon2's gyroscope.
    ///
    /// Pigeon2 allows the user to trim the gyroscope's
    /// sensitivity. While this isn't necessary for the Pigeon2,
    /// as it comes calibrated out-of-the-box, users can make use
    /// of this to make the Pigeon2 even more accurate for their
    /// application.
    ///
    /// Parameter list:
    ///
    /// - GyroTrimConfigs#GyroScalarX
    /// - GyroTrimConfigs#GyroScalarY
    /// - GyroTrimConfigs#GyroScalarZ
    pub gyro_trim: GyroTrimConfigs,
    /// Configs to enable/disable various features of the Pigeon2.
    ///
    /// These configs allow the user to enable or disable various
    /// aspects of the Pigeon2.
    ///
    /// Parameter list:
    ///
    /// - Pigeon2FeaturesConfigs#EnableCompass
    /// - Pigeon2FeaturesConfigs#DisableTemperatureCompensation
    /// - Pigeon2FeaturesConfigs#DisableNoMotionCalibration
    pub pigeon2_features: Pigeon2FeaturesConfigs,
    /// Custom Params.
    ///
    /// Custom paramaters that have no real impact on controller.
    ///
    /// Parameter list:
    ///
    /// - CustomParamsConfigs#CustomParam0
    /// - CustomParamsConfigs#CustomParam1
    pub custom_params: CustomParamsConfigs,
}

impl Pigeon2Configuration {
    /// Every group at its defaults.
    pub const fn new() -> Self {
        Self {
            future_proof_configs: true,
            mount_pose: MountPoseConfigs::new(),
            gyro_trim: GyroTrimConfigs::new(),
            pigeon2_features: Pigeon2FeaturesConfigs::new(),
            custom_params: CustomParamsConfigs::new(),
        }
    }

    /// Modifies this configuration's MountPose parameter and returns itself.
    pub const fn with_mount_pose(mut self, new_mount_pose: MountPoseConfigs) -> Self {
        self.mount_pose = new_mount_pose;
        self
    }

    /// Modifies this configuration's GyroTrim parameter and returns itself.
    pub const fn with_gyro_trim(mut self, new_gyro_trim: GyroTrimConfigs) -> Self {
        self.gyro_trim = new_gyro_trim;
        self
    }

    /// Modifies this configuration's Pigeon2Features parameter and returns itself.
    pub const fn with_pigeon2_features(
        mut self,
        new_pigeon2_features: Pigeon2FeaturesConfigs,
    ) -> Self {
        self.pigeon2_features = new_pigeon2_features;
        self
    }

    /// Modifies this configuration's CustomParams parameter and returns itself.
    pub const fn with_custom_params(mut self, new_custom_params: CustomParamsConfigs) -> Self {
        self.custom_params = new_custom_params;
        self
    }
}

impl Default for Pigeon2Configuration {
    fn default() -> Self {
        Self::new()
    }
}

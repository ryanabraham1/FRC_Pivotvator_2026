//! `subsystems/endeffector/EndEffectorConstants.h` (namespace `end_effector`): the end effector on
//! the wrist (CAD "03. Wrist Assembly"):
//!  - coral rollers: two Kraken X44s (CAD x +/-0.128, mirrored) each through 12t:40t and 14t:40t
//!    spur stages to a 1/2 in ThunderHex with two 4 in compliant wheels; the coral rides between
//!    the left and right wheel stacks. 40/12 x 40/14 = 9.52 : 1.
//!  - algae roller: one Kraken X60 (CAD top centre) through 12t:52t spurs and a 14t:22t #25 chain
//!    to the 12.375 in shaft of nine 2 in flex wheels across the top. 52/12 x 22/14 = 6.81 : 1.
//!
//! Positive voltage pulls a piece in. Mechanism velocity is roller rotations per second.
//!
//! Coral: a coral runs straight through between the wheel stacks (in and out of the same open
//! end, but nothing stops it at the far end), so a CANrange watches the middle of the coral path.
//! Algae: the CAD has no sensor; possession is read from the roller stalling against the seated
//! ball under hold voltage.
//!
//! Units: the C++ `units::second_t` constants are plain `f64` seconds and `units::hertz_t` is
//! plain `f64` hertz (identity conversions: the values are as written).

use phoenix6::configs::{
    CANrangeConfiguration, CurrentLimitsConfigs, FeedbackConfigs, MotorOutputConfigs,
    ProximityParamsConfigs, TalonFXConfiguration, ToFParamsConfigs,
};
use phoenix6::signals::{
    ForwardLimitSourceValue, InvertedValue, NeutralModeValue, ReverseLimitSourceValue,
    UpdateModeValue,
};

pub const CORAL_LEADER_ID: i32 = 27;
pub const CORAL_FOLLOWER_ID: i32 = 28;
pub const CORAL_FOLLOWER_OPPOSED: bool = true;
pub const ALGAE_MOTOR_ID: i32 = 29;
/// Two CANranges on the end effector's side plate, looking across the coral path 12 mm inside
/// each end: one at the open end (scoring / station end), one at the far end. NOT IN THE CAD:
/// mount them there. Each is a remote hardware limit on the coral wheels' Talon: pulling in
/// through the open end (positive), the far one stops the wheels the moment the coral's leading
/// end reaches it; pulling in through the far end (negative, off the carpet), the open-end one
/// does. Either way the coral stops centred, and then both see it (HasCoral).
pub const CORAL_OPEN_RANGE_ID: i32 = 30;
pub const CORAL_FAR_RANGE_ID: i32 = 31;
/// How far inside each end of the coral path the CANranges look (m).
pub const CORAL_RANGE_INSET_M: f64 = 0.012;
/// A reading under this is a coral in front of a CANrange (m); also its proximity threshold.
pub const CORAL_DETECT_M: f64 = 0.10;
/// Both CANranges must have seen nothing this long before a coral counts as gone (s).
pub const CORAL_GONE_SECONDS: f64 = 0.12;
/// Wheel voltage once a CANrange sees the coral coming in: slow enough that the limit (the Talon
/// gets the CANrange at 100 Hz) stops it within a centimetre.
pub const CORAL_INDEX_VOLTS: f64 = 2.5;

pub const CORAL_GEAR_RATIO: f64 = (40.0 / 12.0) * (40.0 / 14.0);
pub const ALGAE_GEAR_RATIO: f64 = (52.0 / 12.0) * (22.0 / 14.0);
pub const CORAL_WHEEL_RADIUS_M: f64 = 2.0 * 0.0254;
pub const ALGAE_WHEEL_RADIUS_M: f64 = 1.0 * 0.0254;
/// Free speed of each roller at 12 V [roller rot/s]: Kraken X44 7758 rpm, X60 6000 rpm.
pub const CORAL_FREE_RPS: f64 = 7758.0 / 60.0 / CORAL_GEAR_RATIO;
pub const ALGAE_FREE_RPS: f64 = 6000.0 / 60.0 / ALGAE_GEAR_RATIO;

pub const USE_FOC: bool = false;
/// Signal update frequency (Hz).
pub const UPDATE_FREQUENCY: f64 = 100.0;

// Roller voltages [V].
pub const CORAL_STATION_INTAKE_VOLTS: f64 = 7.0;
/// Negative: off the carpet the coral comes in through the far end (the end effector hangs down
/// with its open end toward the robot).
pub const CORAL_GROUND_INTAKE_VOLTS: f64 = -9.0;
/// 0 V in brake mode: the wheels clamp the coral (any push would run it out the far end).
pub const CORAL_HOLD_VOLTS: f64 = 0.0;
pub const CORAL_SCORE_VOLTS: f64 = -6.0;
pub const CORAL_L1_SCORE_VOLTS: f64 = -3.0;
pub const ALGAE_INTAKE_VOLTS: f64 = 10.0;
pub const ALGAE_HOLD_VOLTS: f64 = 1.0;
pub const ALGAE_PROCESSOR_VOLTS: f64 = -6.0;
pub const ALGAE_BARGE_VOLTS: f64 = -12.0;
pub const EJECT_VOLTS: f64 = -8.0;

/// Possession: the rollers count as stalled on a piece below this fraction of their free speed at
/// the applied voltage, after [`DETECT_SECONDS`]; they count as free above
/// [`RELEASE_FRACTION`] after [`RELEASE_SECONDS`].
pub const STALL_FRACTION: f64 = 0.25;
pub const RELEASE_FRACTION: f64 = 0.55;
pub const MIN_DETECT_VOLTS: f64 = 0.6;
/// (s)
pub const DETECT_SECONDS: f64 = 0.08;
/// (s)
pub const RELEASE_SECONDS: f64 = 0.25;

/// Each coral CANrange: short range at 100 Hz, detecting a coral under [`CORAL_DETECT_M`].
pub fn coral_range_configs() -> CANrangeConfiguration {
    CANrangeConfiguration::new()
        .with_tof_params(ToFParamsConfigs::new().with_update_mode(UpdateModeValue::ShortRange100Hz))
        .with_proximity_params(
            ProximityParamsConfigs::new()
                .with_proximity_threshold(CORAL_DETECT_M)
                .with_proximity_hysteresis(0.01),
        )
}

/// The coral roller Talons.
pub fn coral_motor_configs() -> TalonFXConfiguration {
    TalonFXConfiguration::new()
        .with_motor_output(
            MotorOutputConfigs::new()
                .with_neutral_mode(NeutralModeValue::Brake)
                .with_inverted(InvertedValue::CounterClockwisePositive),
        )
        .with_current_limits(
            CurrentLimitsConfigs::new()
                .with_stator_current_limit_enable(true)
                .with_stator_current_limit(40.0)
                .with_supply_current_limit_enable(true)
                .with_supply_current_limit(30.0),
        )
        .with_feedback(FeedbackConfigs::new().with_sensor_to_mechanism_ratio(CORAL_GEAR_RATIO))
}

/// The coral leader: the CANranges stop the wheels (remote hardware limits) the moment a coral
/// reaches the middle from either end: forward (pulling in through the open end) on the far one,
/// reverse on the open one.
pub fn coral_leader_configs() -> TalonFXConfiguration {
    let mut c = coral_motor_configs();
    c.hardware_limit_switch = c
        .hardware_limit_switch
        .with_forward_limit_source(ForwardLimitSourceValue::RemoteCANrange)
        .with_forward_limit_remote_sensor_id(CORAL_FAR_RANGE_ID)
        .with_forward_limit_enable(true)
        .with_reverse_limit_source(ReverseLimitSourceValue::RemoteCANrange)
        .with_reverse_limit_remote_sensor_id(CORAL_OPEN_RANGE_ID)
        .with_reverse_limit_enable(true);
    c
}

/// The algae roller Talon.
pub fn algae_motor_configs() -> TalonFXConfiguration {
    TalonFXConfiguration::new()
        .with_motor_output(
            MotorOutputConfigs::new()
                .with_neutral_mode(NeutralModeValue::Brake)
                .with_inverted(InvertedValue::CounterClockwisePositive),
        )
        .with_current_limits(
            CurrentLimitsConfigs::new()
                .with_stator_current_limit_enable(true)
                .with_stator_current_limit(60.0)
                .with_supply_current_limit_enable(true)
                .with_supply_current_limit(40.0),
        )
        .with_feedback(FeedbackConfigs::new().with_sensor_to_mechanism_ratio(ALGAE_GEAR_RATIO))
}

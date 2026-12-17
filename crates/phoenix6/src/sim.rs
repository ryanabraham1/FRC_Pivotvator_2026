//! The simulator's side of the device registry (this thread's devices).
//!
//! The robot code talks to its devices exactly as on the robot. Each loop the simulator reads
//! what every device was told (applied control, applied configs) and writes back what the
//! device would measure (signal values), which the robot sees on its next refresh.
//!
//! Devices are identified by (CAN bus name, kind, CAN ID): `""` is the default bus (the bus a
//! `TalonFX::new_default_bus(id)` is on); TunerConstants' devices are on `"main"`.
//!
//! Signal values are in Phoenix's units (rotations, rotations per second, volts, amps, ℃,
//! metres for CANrange distance, degrees for Pigeon 2 angles).

use crate::configs::{
    CANcoderConfiguration, CANrangeConfiguration, Pigeon2Configuration, TalonFXConfiguration,
};
use crate::controls::ControlRequest;
use crate::hardware::{
    self, cancoder_signal, canrange_signal, pigeon2_signal, talonfx_signal, DeviceConfigs,
    DeviceKey, DeviceKind,
};
use crate::swerve::{SwerveDriveState, SwerveDrivetrain};

fn key(kind: DeviceKind, bus: &str, id: i32) -> DeviceKey {
    DeviceKey {
        bus: bus.to_string(),
        kind,
        id,
    }
}

/// Forgets every device on this thread (between test robots). Device objects created before
/// keep working but no longer share state with new ones.
pub fn reset() {
    hardware::clear_registry();
}

/// Every device created on this thread, in (bus, kind, id) order.
pub fn devices() -> Vec<DeviceKey> {
    hardware::all_devices()
}

/// Whether a device was created on this thread.
pub fn exists(kind: DeviceKind, bus: &str, id: i32) -> bool {
    hardware::lookup(&key(kind, bus, id)).is_some()
}

/// The last control request sent to a device (`None` if none was, or no such device).
pub fn applied_control(kind: DeviceKind, bus: &str, id: i32) -> Option<ControlRequest> {
    hardware::lookup(&key(kind, bus, id)).and_then(|d| d.borrow().applied_control)
}

/// The last control request sent to a TalonFX.
pub fn talonfx_applied_control(bus: &str, id: i32) -> Option<ControlRequest> {
    applied_control(DeviceKind::TalonFX, bus, id)
}

/// A device's stored configuration, `None` until a config has been applied to it.
pub fn configs(kind: DeviceKind, bus: &str, id: i32) -> Option<DeviceConfigs> {
    let dev = hardware::lookup(&key(kind, bus, id))?;
    let d = dev.borrow();
    (d.config_applies > 0).then_some(d.configs)
}

/// How many configurator applies a device has received.
pub fn config_apply_count(kind: DeviceKind, bus: &str, id: i32) -> usize {
    hardware::lookup(&key(kind, bus, id)).map_or(0, |d| d.borrow().config_applies)
}

/// A TalonFX's stored configuration (`None` until something was applied).
pub fn talonfx_config(bus: &str, id: i32) -> Option<TalonFXConfiguration> {
    match configs(DeviceKind::TalonFX, bus, id)? {
        DeviceConfigs::TalonFX(c) => Some(c),
        _ => None,
    }
}

/// A CANcoder's stored configuration (`None` until something was applied).
pub fn cancoder_config(bus: &str, id: i32) -> Option<CANcoderConfiguration> {
    match configs(DeviceKind::CANcoder, bus, id)? {
        DeviceConfigs::CANcoder(c) => Some(c),
        _ => None,
    }
}

/// A CANrange's stored configuration (`None` until something was applied).
pub fn canrange_config(bus: &str, id: i32) -> Option<CANrangeConfiguration> {
    match configs(DeviceKind::CANrange, bus, id)? {
        DeviceConfigs::CANrange(c) => Some(c),
        _ => None,
    }
}

/// A Pigeon 2's stored configuration (`None` until something was applied).
pub fn pigeon2_config(bus: &str, id: i32) -> Option<Pigeon2Configuration> {
    match configs(DeviceKind::Pigeon2, bus, id)? {
        DeviceConfigs::Pigeon2(c) => Some(c),
        _ => None,
    }
}

/// The last value given to `set_position` (TalonFX, CANcoder) or `set_yaw` (Pigeon 2), and
/// how many times it was called.
pub fn last_set_position(kind: DeviceKind, bus: &str, id: i32) -> Option<(f64, usize)> {
    let dev = hardware::lookup(&key(kind, bus, id))?;
    let d = dev.borrow();
    d.last_set_position.map(|p| (p, d.set_position_calls))
}

/// Whether `optimize_bus_utilization` was called on a device (and its frequency).
pub fn optimized_bus_utilization(kind: DeviceKind, bus: &str, id: i32) -> Option<f64> {
    hardware::lookup(&key(kind, bus, id)).and_then(|d| d.borrow().optimized_bus_hz)
}

/// Makes a device answer (true, the default) or drop off the bus (false: refreshes fail with
/// RxTimeout, `is_connected()` is false, applies fail).
pub fn set_connected(kind: DeviceKind, bus: &str, id: i32, connected: bool) {
    if let Some(d) = hardware::lookup(&key(kind, bus, id)) {
        d.borrow_mut().connected = connected;
    }
}

/// Writes the latest value of signal `signal` (a `<device>_signal::*` index) of a device,
/// timestamped now. The robot sees it on its next refresh. Does nothing for a device that was
/// never created.
pub fn set_signal(kind: DeviceKind, bus: &str, id: i32, signal: i32, value: f64) {
    set_signal_at(
        kind,
        bus,
        id,
        signal,
        value,
        crate::utils::get_current_time_seconds(),
    );
}

/// [`set_signal`] with an explicit timestamp (s, `utils::get_current_time` timebase).
pub fn set_signal_at(kind: DeviceKind, bus: &str, id: i32, signal: i32, value: f64, time: f64) {
    if let Some(d) = hardware::lookup(&key(kind, bus, id)) {
        let mut d = d.borrow_mut();
        d.latest.insert(signal, value);
        d.latest_time.insert(signal, time);
    }
}

/// The latest value written for a signal (what the next refresh will read).
pub fn get_signal(kind: DeviceKind, bus: &str, id: i32, signal: i32) -> Option<f64> {
    hardware::lookup(&key(kind, bus, id)).and_then(|d| d.borrow().latest.get(&signal).copied())
}

macro_rules! setter {
    ($(#[$doc:meta])* $name:ident, $kind:ident, $sig:path) => {
        $(#[$doc])*
        pub fn $name(bus: &str, id: i32, value: f64) {
            set_signal(DeviceKind::$kind, bus, id, $sig, value);
        }
    };
}

setter!(
    /// TalonFX mechanism position (rotations, after SensorToMechanismRatio).
    set_talonfx_position, TalonFX, talonfx_signal::POSITION);
setter!(
    /// TalonFX mechanism velocity (rotations per second).
    set_talonfx_velocity, TalonFX, talonfx_signal::VELOCITY);
setter!(
    /// TalonFX mechanism acceleration (rotations per second²).
    set_talonfx_acceleration, TalonFX, talonfx_signal::ACCELERATION);
setter!(
    /// TalonFX rotor position (rotations).
    set_talonfx_rotor_position, TalonFX, talonfx_signal::ROTOR_POSITION);
setter!(
    /// TalonFX rotor velocity (rotations per second).
    set_talonfx_rotor_velocity, TalonFX, talonfx_signal::ROTOR_VELOCITY);
setter!(
    /// TalonFX applied motor voltage (V).
    set_talonfx_motor_voltage, TalonFX, talonfx_signal::MOTOR_VOLTAGE);
setter!(
    /// TalonFX stator current (A).
    set_talonfx_stator_current, TalonFX, talonfx_signal::STATOR_CURRENT);
setter!(
    /// TalonFX supply current (A).
    set_talonfx_supply_current, TalonFX, talonfx_signal::SUPPLY_CURRENT);
setter!(
    /// TalonFX torque current (A).
    set_talonfx_torque_current, TalonFX, talonfx_signal::TORQUE_CURRENT);
setter!(
    /// TalonFX supply voltage (V).
    set_talonfx_supply_voltage, TalonFX, talonfx_signal::SUPPLY_VOLTAGE);
setter!(
    /// TalonFX device temperature (℃).
    set_talonfx_device_temp, TalonFX, talonfx_signal::DEVICE_TEMP);
setter!(
    /// TalonFX duty cycle (fractional).
    set_talonfx_duty_cycle, TalonFX, talonfx_signal::DUTY_CYCLE);
setter!(
    /// TalonFX closed loop reference (rotations or rotations per second).
    set_talonfx_closed_loop_reference, TalonFX, talonfx_signal::CLOSED_LOOP_REFERENCE);
setter!(
    /// TalonFX closed loop error.
    set_talonfx_closed_loop_error, TalonFX, talonfx_signal::CLOSED_LOOP_ERROR);
setter!(
    /// CANcoder position (rotations).
    set_cancoder_position, CANcoder, cancoder_signal::POSITION);
setter!(
    /// CANcoder absolute position (rotations).
    set_cancoder_absolute_position, CANcoder, cancoder_signal::ABSOLUTE_POSITION);
setter!(
    /// CANcoder velocity (rotations per second).
    set_cancoder_velocity, CANcoder, cancoder_signal::VELOCITY);
setter!(
    /// CANrange distance (m).
    set_canrange_distance, CANrange, canrange_signal::DISTANCE);
setter!(
    /// CANrange signal strength.
    set_canrange_signal_strength, CANrange, canrange_signal::SIGNAL_STRENGTH);
setter!(
    /// Pigeon 2 yaw (degrees).
    set_pigeon2_yaw, Pigeon2, pigeon2_signal::YAW);
setter!(
    /// Pigeon 2 pitch (degrees).
    set_pigeon2_pitch, Pigeon2, pigeon2_signal::PITCH);
setter!(
    /// Pigeon 2 roll (degrees).
    set_pigeon2_roll, Pigeon2, pigeon2_signal::ROLL);
setter!(
    /// Pigeon 2 world-frame yaw rate (degrees per second).
    set_pigeon2_angular_velocity_z_world, Pigeon2, pigeon2_signal::ANGULAR_VELOCITY_Z_WORLD);

/// CANrange "is detected" (proximity) flag.
pub fn set_canrange_is_detected(bus: &str, id: i32, detected: bool) {
    set_signal(
        DeviceKind::CANrange,
        bus,
        id,
        canrange_signal::IS_DETECTED,
        if detected { 1.0 } else { 0.0 },
    );
}

/// Sets the state a simulated swerve drivetrain reports (`get_state`).
pub fn set_swerve_drive_state(drivetrain: &SwerveDrivetrain, state: SwerveDriveState) {
    drivetrain.sim_set_state(state);
}

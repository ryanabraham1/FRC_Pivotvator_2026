//! `ctre::phoenix6::hardware`: the devices (TalonFX, CANcoder, CANrange, Pigeon2) and what they
//! share (`ParentDevice`, the configurator).
//!
//! Every device object is a handle onto a per-thread device record keyed by (CAN bus, device
//! kind, CAN ID): two `TalonFX::new(5, &bus)` objects talk to the same motor, as two C++ objects
//! with the same ID talk to the same hardware. The record keeps the configs applied, the last
//! control request, and each status signal's state; the simulator reads and writes it through
//! [`crate::sim`].

mod signals_generated;

pub use signals_generated::{cancoder_signal, canrange_signal, pigeon2_signal, talonfx_signal};

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use crate::can_bus::CANBus;
use crate::configs::{
    CANcoderConfiguration, CANrangeConfiguration, Pigeon2Configuration, TalonFXConfiguration,
};
use crate::configs_apply::Configuration;
use crate::controls::ControlRequest;
use crate::status_code::StatusCode;
use crate::status_signal::{BaseStatusSignal, SignalState, SignalValue, StatusSignal};

/// The Phoenix 6 device types this crate supports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum DeviceKind {
    TalonFX = 0,
    CANcoder = 1,
    CANrange = 2,
    Pigeon2 = 3,
}

/// Identifies one device: CAN bus name, device kind, CAN ID.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DeviceKey {
    pub bus: String,
    pub kind: DeviceKind,
    pub id: i32,
}

/// A device's full stored configuration (one per device, so the TalonFX variant's size is fine).
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DeviceConfigs {
    TalonFX(TalonFXConfiguration),
    CANcoder(CANcoderConfiguration),
    CANrange(CANrangeConfiguration),
    Pigeon2(Pigeon2Configuration),
}

impl DeviceConfigs {
    fn defaults(kind: DeviceKind) -> Self {
        match kind {
            DeviceKind::TalonFX => Self::TalonFX(TalonFXConfiguration::new()),
            DeviceKind::CANcoder => Self::CANcoder(CANcoderConfiguration::new()),
            DeviceKind::CANrange => Self::CANrange(CANrangeConfiguration::new()),
            DeviceKind::Pigeon2 => Self::Pigeon2(Pigeon2Configuration::new()),
        }
    }
}

/// The per-thread record of one device.
pub(crate) struct DeviceState {
    pub(crate) key: DeviceKey,
    /// The device's stored configuration (factory defaults until something is applied).
    pub(crate) configs: DeviceConfigs,
    /// How many configurator applies have succeeded.
    pub(crate) config_applies: usize,
    /// The last control request sent (`GetAppliedControl`).
    pub(crate) applied_control: Option<ControlRequest>,
    /// Whether the device answers on the bus (sim: settable; always true by default).
    pub(crate) connected: bool,
    /// Latest values the device sent, by signal index (sim: written by the simulator).
    pub(crate) latest: BTreeMap<i32, f64>,
    /// When each latest value was sent (s, `utils::get_current_time_seconds` timebase).
    pub(crate) latest_time: BTreeMap<i32, f64>,
    /// Each signal's shared state, by signal index.
    pub(crate) signals: BTreeMap<i32, Rc<RefCell<SignalState>>>,
    /// The last value given to SetPosition / SetYaw, and how many times it was called.
    pub(crate) last_set_position: Option<f64>,
    pub(crate) set_position_calls: usize,
    /// OptimizeBusUtilization was called (the frequency it was given).
    pub(crate) optimized_bus_hz: Option<f64>,
    #[cfg(feature = "roborio")]
    pub(crate) ffi: *mut std::ffi::c_void,
}

impl Drop for DeviceState {
    fn drop(&mut self) {
        crate::backend::device_dropped(self);
    }
}

thread_local! {
    static REGISTRY: RefCell<BTreeMap<DeviceKey, Rc<RefCell<DeviceState>>>> =
        const { RefCell::new(BTreeMap::new()) };
}

pub(crate) fn lookup(key: &DeviceKey) -> Option<Rc<RefCell<DeviceState>>> {
    REGISTRY.with(|r| r.borrow().get(key).cloned())
}

pub(crate) fn all_devices() -> Vec<DeviceKey> {
    REGISTRY.with(|r| r.borrow().keys().cloned().collect())
}

pub(crate) fn clear_registry() {
    let old = REGISTRY.with(|r| std::mem::take(&mut *r.borrow_mut()));
    drop(old);
}

fn get_or_create(key: DeviceKey) -> Rc<RefCell<DeviceState>> {
    if let Some(existing) = lookup(&key) {
        return existing;
    }
    let mut state = DeviceState {
        configs: DeviceConfigs::defaults(key.kind),
        key: key.clone(),
        config_applies: 0,
        applied_control: None,
        connected: true,
        latest: BTreeMap::new(),
        latest_time: BTreeMap::new(),
        signals: BTreeMap::new(),
        last_set_position: None,
        set_position_calls: 0,
        optimized_bus_hz: None,
        #[cfg(feature = "roborio")]
        ffi: std::ptr::null_mut(),
    };
    crate::backend::device_created(&mut state);
    let rc = Rc::new(RefCell::new(state));
    REGISTRY.with(|r| r.borrow_mut().insert(key, rc.clone()));
    rc
}

/// Parent class for all devices (`ctre::phoenix6::hardware::ParentDevice`): a cheap shared
/// handle to the device record.
#[derive(Clone)]
pub struct ParentDevice {
    pub(crate) state: Rc<RefCell<DeviceState>>,
    network: CANBus,
}

impl std::fmt::Debug for ParentDevice {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ParentDevice")
            .field("key", &self.state.borrow().key)
            .finish()
    }
}

/// Default config/control timeout (s): `Configurator::DefaultTimeoutSeconds`.
pub const DEFAULT_TIMEOUT_SECONDS: f64 = 0.100;

impl ParentDevice {
    pub(crate) fn new(kind: DeviceKind, device_id: i32, canbus: &CANBus) -> Self {
        let key = DeviceKey {
            bus: canbus.get_name().to_string(),
            kind,
            id: device_id,
        };
        Self {
            state: get_or_create(key),
            network: canbus.clone(),
        }
    }

    /// The ID of this device.
    pub fn get_device_id(&self) -> i32 {
        self.state.borrow().key.id
    }

    /// The network (CAN bus) this device is on.
    pub fn get_network(&self) -> CANBus {
        self.network.clone()
    }

    /// The kind of device this is.
    pub fn get_device_kind(&self) -> DeviceKind {
        self.state.borrow().key.kind
    }

    /// The (bus, kind, id) key of this device.
    pub fn get_device_key(&self) -> DeviceKey {
        self.state.borrow().key.clone()
    }

    /// The latest applied control (`None` before the first `set_control`).
    pub fn get_applied_control(&self) -> Option<ControlRequest> {
        self.state.borrow().applied_control
    }

    /// Whether the device is connected: a status signal was received within the last 500 ms.
    pub fn is_connected(&self) -> bool {
        self.is_connected_with_latency(0.5)
    }

    /// Whether a status signal was received within `max_latency_seconds`.
    pub fn is_connected_with_latency(&self, max_latency_seconds: f64) -> bool {
        crate::backend::is_connected(&self.state.borrow(), max_latency_seconds)
    }

    /// Optimizes the device's bus utilization by reducing the update frequencies of its status
    /// signals: every signal that was not given an update frequency is disabled (4 Hz default
    /// for those that cannot be disabled).
    pub fn optimize_bus_utilization(&self) -> StatusCode {
        self.optimize_bus_utilization_with(4.0, 0.1)
    }

    /// [`Self::optimize_bus_utilization`] with the frequency for the signals that cannot be
    /// disabled and a timeout (s).
    pub fn optimize_bus_utilization_with(
        &self,
        optimized_freq_hz: f64,
        timeout_seconds: f64,
    ) -> StatusCode {
        let status = crate::backend::optimize_bus_utilization(
            &self.state.borrow(),
            optimized_freq_hz,
            timeout_seconds,
        );
        self.state.borrow_mut().optimized_bus_hz = Some(optimized_freq_hz);
        status
    }

    /// Optimizes the bus utilization of every device given (`OptimizeBusUtilizationForAll`).
    pub fn optimize_bus_utilization_for_all(devices: &[&ParentDevice]) -> StatusCode {
        let mut out = StatusCode::OK;
        for d in devices {
            let s = d.optimize_bus_utilization();
            if out.is_ok() {
                out = s;
            }
        }
        out
    }

    /// Resets the update frequencies of all the device's status signals to the defaults.
    pub fn reset_signal_frequencies(&self) -> StatusCode {
        let status = crate::backend::reset_signal_frequencies(&self.state.borrow());
        self.state.borrow_mut().optimized_bus_hz = None;
        status
    }

    /// Sends a control request (records it as the applied control).
    pub(crate) fn set_control_private(&self, request: ControlRequest) -> StatusCode {
        let status = crate::backend::set_control(&self.state.borrow(), &request);
        self.state.borrow_mut().applied_control = Some(request);
        status
    }

    /// The handle of signal `index` (created on first use) and an optional refresh.
    pub(crate) fn signal<T: SignalValue>(
        &self,
        index: i32,
        name: &'static str,
        units: &'static str,
        default_frequency_hz: f64,
        refresh: bool,
    ) -> StatusSignal<T> {
        let existing = self.state.borrow().signals.get(&index).cloned();
        let state = match existing {
            Some(s) => s,
            None => {
                let s = Rc::new(RefCell::new(SignalState {
                    index,
                    name,
                    units,
                    device: Rc::downgrade(&self.state),
                    value: 0.0,
                    timestamp: 0.0,
                    status: StatusCode::OK,
                    has_updated: false,
                    received: false,
                    update_frequency: default_frequency_hz,
                    #[cfg(feature = "roborio")]
                    ffi: crate::backend::signal_handle(&self.state.borrow(), index),
                }));
                self.state.borrow_mut().signals.insert(index, s.clone());
                s
            }
        };
        let signal = StatusSignal::from_base(BaseStatusSignal::from_state(state));
        if refresh {
            signal.refresh();
        }
        signal
    }

    fn apply<C: Configuration>(&self, configs: &C, timeout_seconds: f64) -> StatusCode {
        let status = crate::backend::apply_config(&self.state.borrow(), configs, timeout_seconds);
        if status.is_ok() {
            let mut st = self.state.borrow_mut();
            if !configs.apply_to(&mut st.configs) {
                return StatusCode::INVALID_PARAM_VALUE;
            }
            st.config_applies += 1;
        }
        status
    }

    fn refresh_configs<C: Configuration>(&self, configs: &mut C) -> StatusCode {
        if configs.refresh_from(&self.state.borrow().configs) {
            StatusCode::OK
        } else {
            StatusCode::INVALID_PARAM_VALUE
        }
    }

    fn set_position_impl(&self, value: f64, timeout_seconds: f64, signal: i32) -> StatusCode {
        let status = crate::backend::set_position(&self.state.borrow(), value, timeout_seconds);
        let mut st = self.state.borrow_mut();
        st.last_set_position = Some(value);
        st.set_position_calls += 1;
        // In simulation the device reports the new position right away.
        #[cfg(not(feature = "roborio"))]
        {
            st.latest.insert(signal, value);
        }
        #[cfg(feature = "roborio")]
        let _ = signal;
        status
    }
}

/// Applies configs to a device (`<Device>Configurator`): `apply` writes a whole configuration or
/// one config group; `refresh` reads the stored configs back.
#[derive(Clone, Debug)]
pub struct Configurator {
    device: ParentDevice,
    /// The timeout used by `apply`/`refresh` without an explicit one (s).
    pub default_timeout_seconds: f64,
}

/// `TalonFXConfigurator`.
pub type TalonFXConfigurator = Configurator;
/// `CANcoderConfigurator`.
pub type CANcoderConfigurator = Configurator;
/// `CANrangeConfigurator`.
pub type CANrangeConfigurator = Configurator;
/// `Pigeon2Configurator`.
pub type Pigeon2Configurator = Configurator;

impl Configurator {
    /// Applies the contents of the specified config to the device, waiting up to the default
    /// timeout (0.1 s) for the device to acknowledge. A config group (e.g.
    /// `CurrentLimitsConfigs`) changes only that group; a whole `<Device>Configuration` changes
    /// everything.
    pub fn apply<C: Configuration>(&self, configs: &C) -> StatusCode {
        self.device.apply(configs, self.default_timeout_seconds)
    }

    /// [`Self::apply`] with an explicit timeout (s).
    pub fn apply_with_timeout<C: Configuration>(
        &self,
        configs: &C,
        timeout_seconds: f64,
    ) -> StatusCode {
        self.device.apply(configs, timeout_seconds)
    }

    /// Refreshes the values of the specified config group from the device.
    pub fn refresh<C: Configuration>(&self, configs: &mut C) -> StatusCode {
        self.device.refresh_configs(configs)
    }

    /// Sets the mechanism position of the device in rotations (TalonFX, CANcoder).
    pub fn set_position(&self, new_value: f64) -> StatusCode {
        self.set_position_with_timeout(new_value, self.default_timeout_seconds)
    }

    /// [`Self::set_position`] with an explicit timeout (s).
    pub fn set_position_with_timeout(&self, new_value: f64, timeout_seconds: f64) -> StatusCode {
        let signal = match self.device.get_device_kind() {
            DeviceKind::TalonFX => talonfx_signal::POSITION,
            DeviceKind::CANcoder => cancoder_signal::POSITION,
            DeviceKind::Pigeon2 => pigeon2_signal::YAW,
            DeviceKind::CANrange => return StatusCode::INVALID_PARAM_VALUE,
        };
        self.device
            .set_position_impl(new_value, timeout_seconds, signal)
    }
}

macro_rules! device {
    ($(#[$doc:meta])* $name:ident, $kind:ident, $config:ty) => {
        $(#[$doc])*
        #[derive(Clone, Debug)]
        pub struct $name {
            device: ParentDevice,
        }

        impl $name {
            /// Constructs a new device object on `canbus` (`CANBus::default()` is the default
            /// bus: "rio" on the roboRIO).
            pub fn new(device_id: i32, canbus: &CANBus) -> Self {
                Self {
                    device: ParentDevice::new(DeviceKind::$kind, device_id, canbus),
                }
            }

            /// Constructs a new device object on the default CAN bus.
            pub fn new_default_bus(device_id: i32) -> Self {
                Self::new(device_id, &CANBus::default())
            }

            /// The configurator for this device.
            pub fn get_configurator(&self) -> Configurator {
                Configurator {
                    device: self.device.clone(),
                    default_timeout_seconds: DEFAULT_TIMEOUT_SECONDS,
                }
            }

            /// Same as [`Self::get_configurator`].
            pub fn configurator(&self) -> Configurator {
                self.get_configurator()
            }

            /// The device as a [`ParentDevice`] handle (for lists of devices).
            pub fn as_parent(&self) -> &ParentDevice {
                &self.device
            }

            /// The device's stored configuration (what the configurator has applied on top of
            /// the factory defaults).
            pub fn get_stored_configs(&self) -> $config {
                match self.device.state.borrow().configs {
                    DeviceConfigs::$kind(c) => c,
                    _ => unreachable!(),
                }
            }
        }

        impl std::ops::Deref for $name {
            type Target = ParentDevice;
            fn deref(&self) -> &ParentDevice {
                &self.device
            }
        }

        impl From<&$name> for ParentDevice {
            fn from(d: &$name) -> ParentDevice {
                d.device.clone()
            }
        }
    };
}

device!(
    /// Class description for the Talon FX integrated motor controller.
    TalonFX,
    TalonFX,
    TalonFXConfiguration
);
device!(
    /// Class for CANcoder, a CAN based magnetic encoder that provides absolute and relative
    /// position along with filtered velocity.
    CANcoder,
    CANcoder,
    CANcoderConfiguration
);
device!(
    /// Class for CANrange, a CAN based Time of Flight (ToF) sensor that measures the distance
    /// to the front of the device.
    CANrange,
    CANrange,
    CANrangeConfiguration
);
device!(
    /// Class description for the Pigeon 2 IMU sensor that measures orientation.
    Pigeon2,
    Pigeon2,
    Pigeon2Configuration
);

impl TalonFX {
    /// Request a specified motor control output (any [`ControlRequest`] or a concrete request
    /// such as `VoltageOut`). The request is recorded as the applied control.
    pub fn set_control(&self, request: impl Into<ControlRequest>) -> StatusCode {
        self.device.set_control_private(request.into())
    }

    /// Sets the mechanism position of the device in mechanism rotations.
    pub fn set_position(&self, new_value: f64) -> StatusCode {
        self.get_configurator().set_position(new_value)
    }

    /// [`Self::set_position`] with a timeout (s).
    pub fn set_position_with_timeout(&self, new_value: f64, timeout_seconds: f64) -> StatusCode {
        self.get_configurator()
            .set_position_with_timeout(new_value, timeout_seconds)
    }

    /// Sets the motor output to neutral (`NeutralOut`).
    pub fn set_neutral(&self) -> StatusCode {
        self.set_control(crate::controls::NeutralOut::new())
    }

    /// Common interface for stopping a motor: neutral output.
    pub fn stop_motor(&self) -> StatusCode {
        self.set_neutral()
    }

    /// Common interface for setting the speed of a motor controller: a `DutyCycleOut` of `speed`
    /// in [-1, 1].
    pub fn set(&self, speed: f64) -> StatusCode {
        self.set_control(crate::controls::DutyCycleOut::new(speed))
    }
}

impl CANcoder {
    /// Sets the current position of the device (rotations).
    pub fn set_position(&self, new_value: f64) -> StatusCode {
        self.get_configurator().set_position(new_value)
    }
}

impl Pigeon2 {
    /// The yaw of the Pigeon2 is set to the specified value (degrees).
    pub fn set_yaw(&self, new_value: f64) -> StatusCode {
        self.get_configurator().set_position(new_value)
    }

    /// The heading as a [`wpimath::Rotation2d`] from the yaw signal (refreshed).
    pub fn get_rotation2d(&self) -> wpimath::Rotation2d {
        wpimath::Rotation2d::from_degrees(self.get_yaw(true).get_value())
    }
}

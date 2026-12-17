//! `ctre::phoenix6::StatusSignal` / `BaseStatusSignal`: a device signal (position, velocity,
//! current, ...) with the value of its last refresh, its status code and timestamp.
//!
//! A signal is a cheap shared handle (`Clone`): the device keeps one state per signal and every
//! handle to it sees the same cached value, as every C++ reference to `talon.GetPosition()` does.
//! `get_value()` returns the value as of the last `refresh` (or `refresh_all`), never a newer one.

use std::cell::RefCell;
use std::marker::PhantomData;
use std::ops::Deref;
use std::rc::{Rc, Weak};

use crate::hardware::DeviceState;
use crate::status_code::StatusCode;

/// The value types a [`StatusSignal`] can hold: `f64` (unit-valued signals), `bool`, `i32` and the
/// [`signals`](crate::signals) enums. Phoenix carries every signal as a double.
pub trait SignalValue: Copy + std::fmt::Debug + 'static {
    /// The value from Phoenix's double representation.
    fn from_f64(value: f64) -> Self;
    /// The value as Phoenix's double representation.
    fn to_f64(self) -> f64;
}

impl SignalValue for f64 {
    fn from_f64(value: f64) -> Self {
        value
    }
    fn to_f64(self) -> f64 {
        self
    }
}

impl SignalValue for bool {
    fn from_f64(value: f64) -> Self {
        value != 0.0
    }
    fn to_f64(self) -> f64 {
        if self {
            1.0
        } else {
            0.0
        }
    }
}

impl SignalValue for i32 {
    fn from_f64(value: f64) -> Self {
        value as i32
    }
    fn to_f64(self) -> f64 {
        self as f64
    }
}

/// Information about the timestamp of a signal (`ctre::phoenix6::Timestamp`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Timestamp {
    time: f64,
    valid: bool,
}

impl Timestamp {
    pub(crate) fn new(time: f64, valid: bool) -> Self {
        Self { time, valid }
    }

    /// The time in seconds, in the timebase of [`utils::get_current_time_seconds`](crate::utils::get_current_time_seconds).
    pub fn get_time(&self) -> f64 {
        self.time
    }

    /// Whether this timestamp is valid (the signal has been received at least once).
    pub fn is_valid(&self) -> bool {
        self.valid
    }

    /// The latency of this timestamp: current time minus this timestamp (s).
    pub fn get_latency(&self) -> f64 {
        crate::utils::get_current_time_seconds() - self.time
    }
}

/// The shared state behind every handle to one device signal.
pub(crate) struct SignalState {
    /// The signal's index among its device's getters (the generated `<device>_signal` constants).
    #[cfg_attr(feature = "roborio", allow(dead_code))]
    pub(crate) index: i32,
    pub(crate) name: &'static str,
    pub(crate) units: &'static str,
    #[cfg_attr(feature = "roborio", allow(dead_code))]
    pub(crate) device: Weak<RefCell<DeviceState>>,
    pub(crate) value: f64,
    pub(crate) timestamp: f64,
    pub(crate) status: StatusCode,
    /// A refresh has seen a new value since the last `has_updated()`.
    pub(crate) has_updated: bool,
    pub(crate) received: bool,
    pub(crate) update_frequency: f64,
    /// The C++ `BaseStatusSignal*` in the shim (owned by the shim's device object).
    #[cfg(feature = "roborio")]
    pub(crate) ffi: *mut std::ffi::c_void,
}

/// The type-erased part of a status signal (`ctre::phoenix6::BaseStatusSignal`).
#[derive(Clone)]
pub struct BaseStatusSignal {
    pub(crate) state: Rc<RefCell<SignalState>>,
}

impl std::fmt::Debug for BaseStatusSignal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.state.borrow();
        f.debug_struct("BaseStatusSignal")
            .field("name", &s.name)
            .field("value", &s.value)
            .field("units", &s.units)
            .field("status", &s.status)
            .finish()
    }
}

impl BaseStatusSignal {
    pub(crate) fn from_state(state: Rc<RefCell<SignalState>>) -> Self {
        Self { state }
    }

    /// The name of this signal (the C++ getter's name without `Get`, e.g. "Position").
    pub fn get_name(&self) -> String {
        self.state.borrow().name.to_string()
    }

    /// The units of this signal ("rotations", "V", "A", ...; empty for unitless signals).
    pub fn get_units(&self) -> String {
        self.state.borrow().units.to_string()
    }

    /// The value of this signal as a double, as of the last refresh.
    pub fn get_value_as_double(&self) -> f64 {
        self.state.borrow().value
    }

    /// The error code from when this signal was last refreshed.
    pub fn get_status(&self) -> StatusCode {
        self.state.borrow().status
    }

    /// The most accurate timestamp available for this signal, as of the last refresh.
    pub fn get_timestamp(&self) -> Timestamp {
        let s = self.state.borrow();
        Timestamp::new(s.timestamp, s.received)
    }

    /// Whether the signal has been updated since the last check (clears the flag).
    pub fn has_updated(&self) -> bool {
        let mut s = self.state.borrow_mut();
        let updated = s.has_updated;
        s.has_updated = false;
        updated
    }

    /// Refreshes the value of this status signal: the latest value the device sent.
    /// Returns the status of the refresh.
    pub fn refresh_base(&self) -> StatusCode {
        crate::backend::refresh_signals(std::slice::from_ref(self), 0.0)
    }

    /// Waits up to `timeout_seconds` for new data, then refreshes (the C++ `WaitForUpdate`).
    /// In simulation the latest value is always available, so this does not wait.
    pub fn wait_for_update_base(&self, timeout_seconds: f64) -> StatusCode {
        crate::backend::refresh_signals(std::slice::from_ref(self), timeout_seconds)
    }

    /// Sets the rate at which the device will publish this signal (Hz; 0 disables it, otherwise
    /// at least 4 Hz and at most 1000 Hz).
    pub fn set_update_frequency(&self, frequency_hz: f64) -> StatusCode {
        Self::set_update_frequency_for_all(frequency_hz, std::slice::from_ref(self))
    }

    /// [`Self::set_update_frequency`] with a config timeout (s).
    pub fn set_update_frequency_with_timeout(
        &self,
        frequency_hz: f64,
        timeout_seconds: f64,
    ) -> StatusCode {
        crate::backend::set_update_frequency(
            std::slice::from_ref(self),
            frequency_hz,
            timeout_seconds,
        )
    }

    /// The update frequency applied to this signal (Hz).
    pub fn get_applied_update_frequency(&self) -> f64 {
        self.state.borrow().update_frequency
    }

    /// Performs a non-blocking refresh on all provided signals. This provides a performance
    /// improvement over separately calling Refresh() on each signal.
    ///
    /// Returns an aggregate status: an error if any signal failed (call `get_status()` on each
    /// to find which).
    pub fn refresh_all(signals: &[BaseStatusSignal]) -> StatusCode {
        crate::backend::refresh_signals(signals, 0.0)
    }

    /// Waits for new data on all provided signals up to `timeout_seconds`, then refreshes them.
    pub fn wait_for_all(timeout_seconds: f64, signals: &[BaseStatusSignal]) -> StatusCode {
        crate::backend::refresh_signals(signals, timeout_seconds)
    }

    /// Sets the update frequency of all specified status signals to the provided common
    /// frequency (Hz).
    pub fn set_update_frequency_for_all(
        frequency_hz: f64,
        signals: &[BaseStatusSignal],
    ) -> StatusCode {
        crate::backend::set_update_frequency(signals, frequency_hz, 0.1)
    }

    /// True if every signal's status is OK.
    pub fn is_all_good(signals: &[BaseStatusSignal]) -> bool {
        signals.iter().all(|s| s.get_status().is_ok())
    }
}

/// A device signal with a value of type `T` (`ctre::phoenix6::StatusSignal<T>`). Unit-valued
/// signals are `StatusSignal<f64>` in the units [`BaseStatusSignal::get_units`] gives.
pub struct StatusSignal<T: SignalValue> {
    base: BaseStatusSignal,
    _t: PhantomData<T>,
}

impl<T: SignalValue> Clone for StatusSignal<T> {
    fn clone(&self) -> Self {
        Self {
            base: self.base.clone(),
            _t: PhantomData,
        }
    }
}

impl<T: SignalValue> std::fmt::Debug for StatusSignal<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.base.fmt(f)
    }
}

impl<T: SignalValue> Deref for StatusSignal<T> {
    type Target = BaseStatusSignal;
    fn deref(&self) -> &BaseStatusSignal {
        &self.base
    }
}

impl<T: SignalValue> From<StatusSignal<T>> for BaseStatusSignal {
    fn from(s: StatusSignal<T>) -> Self {
        s.base
    }
}

impl<T: SignalValue> From<&StatusSignal<T>> for BaseStatusSignal {
    fn from(s: &StatusSignal<T>) -> Self {
        s.base.clone()
    }
}

impl<T: SignalValue> StatusSignal<T> {
    pub(crate) fn from_base(base: BaseStatusSignal) -> Self {
        Self {
            base,
            _t: PhantomData,
        }
    }

    /// The type-erased handle (for `refresh_all` / `set_update_frequency_for_all` lists).
    pub fn base(&self) -> BaseStatusSignal {
        self.base.clone()
    }

    /// The cached value from the last refresh.
    pub fn get_value(&self) -> T {
        T::from_f64(self.base.get_value_as_double())
    }

    /// Refreshes the value of this status signal and returns it (for chaining).
    pub fn refresh(&self) -> &Self {
        self.base.refresh_base();
        self
    }

    /// Waits up to `timeout_seconds` for new data, refreshes, and returns this signal.
    pub fn wait_for_update(&self, timeout_seconds: f64) -> &Self {
        self.base.wait_for_update_base(timeout_seconds);
        self
    }
}

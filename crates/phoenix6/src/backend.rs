//! What talks to the devices. In simulation (default) every call is answered from the device
//! record (the simulator writes sensor values with [`crate::sim`]); with the `roborio` feature
//! the calls also go to CTRE's Phoenix 6 through the shim (`crate::ffi`).

#[cfg(not(feature = "roborio"))]
use crate::{
    configs_apply::Configuration, controls::ControlRequest, hardware::DeviceState,
    status_code::StatusCode, status_signal::BaseStatusSignal,
};

/// Refreshes each signal from its device's latest data. Returns the first error (or OK).
#[cfg(not(feature = "roborio"))]
pub(crate) fn refresh_signals(signals: &[BaseStatusSignal], _timeout_seconds: f64) -> StatusCode {
    let mut out = StatusCode::OK;
    for s in signals {
        let mut st = s.state.borrow_mut();
        let status = match st.device.upgrade() {
            None => StatusCode::RX_TIMEOUT,
            Some(dev) => {
                let dev = dev.borrow();
                if !dev.connected {
                    StatusCode::RX_TIMEOUT
                } else {
                    let value = dev.latest.get(&st.index).copied().unwrap_or(0.0);
                    let time = dev
                        .latest_time
                        .get(&st.index)
                        .copied()
                        .unwrap_or_else(crate::utils::get_current_time_seconds);
                    if !st.received || value != st.value || time != st.timestamp {
                        st.has_updated = true;
                    }
                    st.value = value;
                    st.timestamp = time;
                    st.received = true;
                    StatusCode::OK
                }
            }
        };
        st.status = status;
        if out.is_ok() && !status.is_ok() {
            out = status;
        }
    }
    out
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn set_update_frequency(
    signals: &[BaseStatusSignal],
    frequency_hz: f64,
    _timeout_seconds: f64,
) -> StatusCode {
    for s in signals {
        s.state.borrow_mut().update_frequency = frequency_hz;
    }
    StatusCode::OK
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn device_created(_state: &mut DeviceState) {}

#[cfg(not(feature = "roborio"))]
pub(crate) fn device_dropped(_state: &mut DeviceState) {}

#[cfg(not(feature = "roborio"))]
pub(crate) fn is_connected(state: &DeviceState, _max_latency_seconds: f64) -> bool {
    state.connected
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn optimize_bus_utilization(
    _state: &DeviceState,
    _freq_hz: f64,
    _timeout_seconds: f64,
) -> StatusCode {
    StatusCode::OK
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn reset_signal_frequencies(_state: &DeviceState) -> StatusCode {
    StatusCode::OK
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn set_control(state: &DeviceState, _request: &ControlRequest) -> StatusCode {
    if state.connected {
        StatusCode::OK
    } else {
        StatusCode::ECU_IS_NOT_PRESENT
    }
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn apply_config<C: Configuration>(
    state: &DeviceState,
    _configs: &C,
    _timeout_seconds: f64,
) -> StatusCode {
    if state.connected {
        StatusCode::OK
    } else {
        StatusCode::CONFIG_FAILED
    }
}

#[cfg(not(feature = "roborio"))]
pub(crate) fn set_position(state: &DeviceState, _value: f64, _timeout_seconds: f64) -> StatusCode {
    if state.connected {
        StatusCode::OK
    } else {
        StatusCode::CONFIG_FAILED
    }
}

// --- roboRIO: through the shim ------------------------------------------------------------

#[cfg(feature = "roborio")]
pub(crate) use crate::ffi::backend::*;

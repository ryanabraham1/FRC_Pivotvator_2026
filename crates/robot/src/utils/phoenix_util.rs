//! `utils/PhoenixUtil.h` + `PhoenixUtil.cpp` (namespace `phoenix_util`): the robot's Phoenix 6
//! devices: configuring them, refreshing their signals once per loop, and dashboard alerts for
//! devices that drop off the bus or run hot. Alerts are information only: nothing about the
//! robot's behaviour depends on them.
//!
//! The C++ file-scope globals (the registered signals, watched devices, config alerts) are
//! thread-local here (crates/PORTING.md "Global state"): each test thread has its own robot. The
//! C++ keeps raw pointers to the devices and signals; Phoenix's Rust handles are cheap shared
//! handles onto the same device record, so this keeps clones of them.

use std::cell::RefCell;

use frc::errors::err;
use frc::{Alert, AlertType};
use phoenix6::hardware::Configurator;
use phoenix6::{
    BaseStatusSignal, CANcoder, CANrange, Configuration, ParentDevice, Pigeon2, StatusCode,
    StatusSignal, TalonFX,
};

/// Attempts at applying a configuration before it counts as failed.
pub const CONFIG_ATTEMPTS: i32 = 5;

/// A device a configuration can be applied to (the C++ template's `Device`: anything with
/// `GetConfigurator()` that is a `ParentDevice`).
pub trait ConfigurableDevice {
    fn get_configurator(&self) -> Configurator;
    fn as_parent(&self) -> &ParentDevice;
}

macro_rules! configurable {
    ($($t:ty),*) => {
        $(
            impl ConfigurableDevice for $t {
                fn get_configurator(&self) -> Configurator {
                    <$t>::get_configurator(self)
                }
                fn as_parent(&self) -> &ParentDevice {
                    <$t>::as_parent(self)
                }
            }
        )*
    };
}
configurable!(TalonFX, CANcoder, CANrange, Pigeon2);

struct WatchedDevice {
    device: ParentDevice,
    alert: Alert,
    disconnected: bool,
}

struct WatchedTemperature {
    signal: StatusSignal<f64>,
    alert: Alert,
    hot: bool,
}

#[derive(Default)]
struct State {
    signals: Vec<BaseStatusSignal>,
    devices: Vec<WatchedDevice>,
    temperatures: Vec<WatchedTemperature>,
    config_alerts: Vec<Alert>,
    alert_loop: i32,
}

thread_local! {
    static STATE: RefCell<State> = RefCell::new(State::default());
}

fn with_state<R>(f: impl FnOnce(&mut State) -> R) -> R {
    STATE.with(|s| f(&mut s.borrow_mut()))
}

/// 5 Hz.
const ALERT_PERIOD_LOOPS: i32 = 10;

/// Reports a configuration that could not be applied (alert + Driver Station error).
pub fn report_config_failure(device: &ParentDevice, name: &str, code: StatusCode) {
    let text = format!(
        "{} [{}] config failed ({}); check it in Tuner X.",
        name,
        device.get_device_id(),
        code.get_name()
    );
    frc::report_error(err::ERROR, "", &text);
    let mut alert = Alert::new(&text, AlertType::Error);
    alert.set(true);
    with_state(|s| s.config_alerts.push(alert));
}

/// Applies `config` to `device`, retrying until the device acknowledges it (Apply() waits for
/// the device's response, so OK means it took). A failure raises a dashboard alert.
pub fn apply<D: ConfigurableDevice + ?Sized, C: Configuration>(
    device: &D,
    config: &C,
    name: &str,
) -> bool {
    let mut code = StatusCode::OK;
    for _ in 0..CONFIG_ATTEMPTS {
        code = device.get_configurator().apply(config);
        if code.is_ok() {
            return true;
        }
    }
    report_config_failure(device.as_parent(), name, code);
    false
}

/// Signals the robot code reads: each is set to update at `rate` (Hz) and refreshed together
/// once per loop by [`refresh_all`] (one synchronized CAN read for all of them). The rate is part
/// of the call because a signal without one is switched off by OptimizeBusUtilization() and then
/// reads a frozen value on the robot, which the simulator does not show. (The swerve devices are
/// refreshed by Phoenix's odometry thread.)
pub fn register_signals(rate: f64, signals: &[&BaseStatusSignal]) {
    let list: Vec<BaseStatusSignal> = signals.iter().map(|s| (*s).clone()).collect();
    BaseStatusSignal::set_update_frequency_for_all(rate, &list);
    with_state(|s| s.signals.extend(list));
}

/// Refreshes every registered signal. Call once at the start of each robot loop.
pub fn refresh_all() {
    // (Cloned out of the state so a refresh never runs while it is borrowed.)
    let signals = with_state(|s| s.signals.clone());
    if !signals.is_empty() {
        BaseStatusSignal::refresh_all(&signals);
    }
}

pub fn registered_signal_count() -> usize {
    with_state(|s| s.signals.len())
}

/// Forgets every registered signal, watched device and alert (between test robots).
pub fn clear_registered_signals() {
    // Dropped outside the borrow (an Alert's drop updates its dashboard group).
    let old = with_state(std::mem::take);
    drop(old);
}

/// A watched device counts as hot above this temperature (C), and cool again below
/// [`COOL_C`].
pub const HOT_C: f64 = 70.0;
pub const COOL_C: f64 = 65.0;

/// Alerts while `device` has not been heard from on its CAN bus (Phoenix's IsConnected).
pub fn watch_device(device: &ParentDevice, name: &str) {
    let alert = Alert::new(
        &format!("{} [{}] is disconnected.", name, device.get_device_id()),
        AlertType::Error,
    );
    with_state(|s| {
        s.devices.push(WatchedDevice {
            device: device.clone(),
            alert,
            disconnected: false,
        })
    });
}

/// Alerts while `temperature` reads above [`HOT_C`] (registered here at 4 Hz).
pub fn watch_temperature(temperature: &StatusSignal<f64>, name: &str) {
    register_signals(4.0, &[temperature]);
    let alert = Alert::new(
        &format!("{} is over {} C.", name, HOT_C as i32),
        AlertType::Warning,
    );
    with_state(|s| {
        s.temperatures.push(WatchedTemperature {
            signal: temperature.clone(),
            alert,
            hot: false,
        })
    });
}

/// Checks the watched devices. Call once per loop; the checks run at 5 Hz.
pub fn update_device_alerts() {
    with_state(|s| {
        s.alert_loop += 1;
        if s.alert_loop < ALERT_PERIOD_LOOPS {
            return;
        }
        s.alert_loop = 0;
        for d in &mut s.devices {
            d.disconnected = !d.device.is_connected();
            d.alert.set(d.disconnected);
        }
        for t in &mut s.temperatures {
            if !t.signal.get_status().is_ok() {
                continue; // a device that is not talking has no reading (its disconnect alert is up)
            }
            let c = t.signal.get_value_as_double();
            t.hot = if t.hot { c > COOL_C } else { c > HOT_C };
            t.alert.set(t.hot);
        }
    });
}

pub fn disconnected_device_count() -> i32 {
    with_state(|s| s.devices.iter().map(|d| i32::from(d.disconnected)).sum())
}

pub fn hot_device_count() -> i32 {
    with_state(|s| s.temperatures.iter().map(|t| i32::from(t.hot)).sum())
}

/// Devices whose configuration could not be applied since boot.
pub fn config_failure_count() -> usize {
    with_state(|s| s.config_alerts.len())
}

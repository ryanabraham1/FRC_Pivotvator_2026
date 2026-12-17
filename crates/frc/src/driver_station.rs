//! `frc::DriverStation`: the robot's mode, alliance, match and joysticks as the Driver Station
//! sent them, read from the data the last [`refresh_data`] made current (TimedRobot refreshes at
//! the start of every loop).
//!
//! Ported from WPILib 2026's `DriverStation.cpp`, including the button edge latches, the
//! "FMSInfo" NetworkTables table it publishes on every refresh and the data log of the DS state
//! and joysticks ([`start_data_log`]).

use std::cell::RefCell;

use wpilog::{
    BooleanArrayLogEntry, BooleanLogEntry, DataLog, FloatArrayLogEntry, IntegerArrayLogEntry,
};

use crate::errors::{report_error, warn};
use crate::hal::{
    self, AllianceStationId, ControlWord, JoystickAxes, JoystickButtons, JoystickPovs,
};
use crate::nt::{self, NetworkTableInstance};

/// Number of joystick ports (`DriverStation::kJoystickPorts`).
pub const JOYSTICK_PORTS: i32 = 6;

/// `DriverStation::Alliance`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Alliance {
    Red,
    Blue,
}

/// `DriverStation::MatchType`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum MatchType {
    #[default]
    None,
    Practice,
    Qualification,
    Elimination,
}

/// `DriverStation::POVDirection` angles a POV reads (-1 when centered).
pub mod pov {
    pub const CENTER: i32 = -1;
    pub const UP: i32 = 0;
    pub const UP_RIGHT: i32 = 45;
    pub const RIGHT: i32 = 90;
    pub const DOWN_RIGHT: i32 = 135;
    pub const DOWN: i32 = 180;
    pub const DOWN_LEFT: i32 = 225;
    pub const LEFT: i32 = 270;
    pub const UP_LEFT: i32 = 315;
}

/// `MatchDataSenderEntry`: a publisher that only sets a value that changed.
struct MatchDataSenderEntry<T: nt::NtValue + PartialEq> {
    publisher: nt::Publisher<T>,
    prev: T,
}

impl<T: nt::NtValue + PartialEq> MatchDataSenderEntry<T> {
    fn new(table: &nt::NetworkTable, key: &str, initial: T, properties: &str) -> Self {
        let topic: nt::TypedTopic<T> = typed_topic(table, key);
        let publisher = topic.publish_ex(T::KIND.type_string(), properties, Default::default());
        publisher.set(initial.clone());
        MatchDataSenderEntry {
            publisher,
            prev: initial,
        }
    }
    fn set(&mut self, v: T) {
        if v != self.prev {
            self.publisher.set(v.clone());
            self.prev = v;
        }
    }
}

fn typed_topic<T: nt::NtValue>(table: &nt::NetworkTable, key: &str) -> nt::TypedTopic<T> {
    nt::TypedTopic::new(&format!("{}/{}", table.get_path(), key))
}

/// `MatchDataSender`: the "FMSInfo" table (what dashboards show as the match).
struct MatchDataSender {
    _type_meta_data: MatchDataSenderEntry<String>,
    game_specific_message: MatchDataSenderEntry<String>,
    event_name: MatchDataSenderEntry<String>,
    match_number: MatchDataSenderEntry<i64>,
    replay_number: MatchDataSenderEntry<i64>,
    match_type: MatchDataSenderEntry<i64>,
    alliance: MatchDataSenderEntry<bool>,
    station: MatchDataSenderEntry<i64>,
    control_word: MatchDataSenderEntry<i64>,
}

impl MatchDataSender {
    fn new() -> Self {
        let table = NetworkTableInstance::get_default().get_table("FMSInfo");
        MatchDataSender {
            _type_meta_data: MatchDataSenderEntry::new(
                &table,
                ".type",
                "FMSInfo".to_string(),
                "{\"SmartDashboard\":\"FMSInfo\"}",
            ),
            game_specific_message: MatchDataSenderEntry::new(
                &table,
                "GameSpecificMessage",
                String::new(),
                "{}",
            ),
            event_name: MatchDataSenderEntry::new(&table, "EventName", String::new(), "{}"),
            match_number: MatchDataSenderEntry::new(&table, "MatchNumber", 0, "{}"),
            replay_number: MatchDataSenderEntry::new(&table, "ReplayNumber", 0, "{}"),
            match_type: MatchDataSenderEntry::new(&table, "MatchType", 0, "{}"),
            alliance: MatchDataSenderEntry::new(&table, "IsRedAlliance", true, "{}"),
            station: MatchDataSenderEntry::new(&table, "StationNumber", 1, "{}"),
            control_word: MatchDataSenderEntry::new(&table, "FMSControlData", 0, "{}"),
        }
    }
}

/// `JoystickLogSender`: one joystick's buttons, axes and POVs in the data log.
struct JoystickLogSender {
    stick: i32,
    prev_buttons: JoystickButtons,
    prev_axes: JoystickAxes,
    prev_povs: JoystickPovs,
    log_buttons: BooleanArrayLogEntry,
    log_axes: FloatArrayLogEntry,
    log_povs: IntegerArrayLogEntry,
}

impl JoystickLogSender {
    fn new(log: &DataLog, stick: i32, timestamp: i64) -> Self {
        let mut s = JoystickLogSender {
            stick,
            prev_buttons: hal::get_joystick_buttons(stick),
            prev_axes: hal::get_joystick_axes(stick),
            prev_povs: hal::get_joystick_povs(stick),
            log_buttons: BooleanArrayLogEntry::with_metadata(
                log,
                &format!("DS:joystick{stick}/buttons"),
                "",
                timestamp,
            ),
            log_axes: FloatArrayLogEntry::with_metadata(
                log,
                &format!("DS:joystick{stick}/axes"),
                "",
                timestamp,
            ),
            log_povs: IntegerArrayLogEntry::with_metadata(
                log,
                &format!("DS:joystick{stick}/povs"),
                "",
                timestamp,
            ),
        };
        s.append_buttons(s.prev_buttons, timestamp);
        let axes = s.prev_axes;
        s.log_axes
            .append(&axes.axes[..axes.count.max(0) as usize], timestamp);
        s.append_povs(s.prev_povs, timestamp);
        s
    }

    fn send(&mut self, timestamp: i64) {
        let buttons = hal::get_joystick_buttons(self.stick);
        if buttons.count != self.prev_buttons.count || buttons.buttons != self.prev_buttons.buttons
        {
            self.append_buttons(buttons, timestamp);
        }
        self.prev_buttons = buttons;

        let axes = hal::get_joystick_axes(self.stick);
        let n = axes.count.max(0) as usize;
        if axes.count != self.prev_axes.count
            || axes.axes[..n]
                .iter()
                .zip(&self.prev_axes.axes[..n])
                .any(|(a, b)| a.to_bits() != b.to_bits())
        {
            self.log_axes.append(&axes.axes[..n], timestamp);
        }
        self.prev_axes = axes;

        let povs = hal::get_joystick_povs(self.stick);
        let n = povs.count.max(0) as usize;
        if povs.count != self.prev_povs.count || povs.povs[..n] != self.prev_povs.povs[..n] {
            self.append_povs(povs, timestamp);
        }
        self.prev_povs = povs;
    }

    fn append_buttons(&mut self, buttons: JoystickButtons, timestamp: i64) {
        let arr: Vec<bool> = (0..buttons.count as u32)
            .map(|i| buttons.buttons & (1u32 << i) != 0)
            .collect();
        self.log_buttons.append(&arr, timestamp);
    }

    fn append_povs(&mut self, povs: JoystickPovs, timestamp: i64) {
        let arr: Vec<i64> = povs.povs[..povs.count.max(0) as usize]
            .iter()
            .map(|&p| p as i64)
            .collect();
        self.log_povs.append(&arr, timestamp);
    }
}

/// `DataLogSender`: the DS mode bits (and joysticks) in the data log, appended when they change.
struct DataLogSender {
    prev_control_word: ControlWord,
    log_enabled: BooleanLogEntry,
    log_autonomous: BooleanLogEntry,
    log_test: BooleanLogEntry,
    log_estop: BooleanLogEntry,
    joysticks: Vec<JoystickLogSender>,
}

impl DataLogSender {
    fn new(log: &DataLog, log_joysticks: bool, timestamp: i64) -> Self {
        let s = DataLogSender {
            prev_control_word: hal::get_control_word(),
            log_enabled: BooleanLogEntry::with_metadata(log, "DS:enabled", "", timestamp),
            log_autonomous: BooleanLogEntry::with_metadata(log, "DS:autonomous", "", timestamp),
            log_test: BooleanLogEntry::with_metadata(log, "DS:test", "", timestamp),
            log_estop: BooleanLogEntry::with_metadata(log, "DS:estop", "", timestamp),
            joysticks: Vec::new(),
        };
        // append initial control word values
        let w = s.prev_control_word;
        s.log_enabled.append(w.enabled, timestamp);
        s.log_autonomous.append(w.autonomous, timestamp);
        s.log_test.append(w.test, timestamp);
        s.log_estop.append(w.e_stop, timestamp);
        let mut s = s;
        if log_joysticks {
            for i in 0..JOYSTICK_PORTS {
                s.joysticks.push(JoystickLogSender::new(log, i, timestamp));
            }
        }
        s
    }

    fn send(&mut self, timestamp: i64) {
        let w = hal::get_control_word();
        if w.enabled != self.prev_control_word.enabled {
            self.log_enabled.append(w.enabled, timestamp);
        }
        if w.autonomous != self.prev_control_word.autonomous {
            self.log_autonomous.append(w.autonomous, timestamp);
        }
        if w.test != self.prev_control_word.test {
            self.log_test.append(w.test, timestamp);
        }
        if w.e_stop != self.prev_control_word.e_stop {
            self.log_estop.append(w.e_stop, timestamp);
        }
        self.prev_control_word = w;
        for j in &mut self.joysticks {
            j.send(timestamp);
        }
    }
}

#[derive(Default)]
struct Instance {
    previous_button_states: [JoystickButtons; JOYSTICK_PORTS as usize],
    joystick_buttons_pressed: [u32; JOYSTICK_PORTS as usize],
    joystick_buttons_released: [u32; JOYSTICK_PORTS as usize],
    match_data_sender: Option<MatchDataSender>,
    data_log_sender: Option<DataLogSender>,
    silence_joystick_warning: bool,
    next_message_time: f64,
    refreshed_listeners: Vec<(u32, Box<dyn FnMut()>)>,
    next_listener: u32,
}

thread_local! {
    static INSTANCE: RefCell<Instance> = RefCell::new(Instance::default());
}

fn with<R>(f: impl FnOnce(&mut Instance) -> R) -> R {
    INSTANCE.with(|i| f(&mut i.borrow_mut()))
}

fn report_joystick_unplugged_warning(message: String) {
    let print = with(|inst| {
        if is_fms_attached() || !inst.silence_joystick_warning {
            let current_time = crate::timer::get_fpga_timestamp();
            if current_time > inst.next_message_time {
                inst.next_message_time = current_time + 1.0;
                return true;
            }
        }
        false
    });
    if print {
        report_error(warn::WARNING, "", &message);
    }
}

fn stick_in_range(stick: i32) -> bool {
    if !(0..JOYSTICK_PORTS).contains(&stick) {
        report_error(warn::WARNING, "", &format!("stick {stick} out of range"));
        return false;
    }
    true
}

/// `GetStickButton(stick, button)`: buttons are numbered from 1.
pub fn get_stick_button(stick: i32, button: i32) -> bool {
    if !stick_in_range(stick) {
        return false;
    }
    if button <= 0 {
        report_joystick_unplugged_warning(format!(
            "Joystick Button {button} index out of range; indexes begin at 1"
        ));
        return false;
    }
    let buttons = hal::get_joystick_buttons(stick);
    if button > buttons.count as i32 {
        report_joystick_unplugged_warning(format!(
            "Joystick Button {button} missing (max {}), check if all controllers are plugged in",
            buttons.count
        ));
        return false;
    }
    buttons.buttons & (1 << (button - 1)) != 0
}

fn stick_button_edge(stick: i32, button: i32, pressed: bool) -> bool {
    if !stick_in_range(stick) {
        return false;
    }
    if button <= 0 {
        report_joystick_unplugged_warning(format!(
            "Joystick Button {button} index out of range; indexes begin at 1"
        ));
        return false;
    }
    let buttons = hal::get_joystick_buttons(stick);
    if button > buttons.count as i32 {
        report_joystick_unplugged_warning(format!(
            "Joystick Button {button} missing (max {}), check if all controllers are plugged in",
            buttons.count
        ));
        return false;
    }
    with(|inst| {
        let flags = if pressed {
            &mut inst.joystick_buttons_pressed[stick as usize]
        } else {
            &mut inst.joystick_buttons_released[stick as usize]
        };
        let bit = 1u32 << (button - 1);
        if *flags & bit != 0 {
            *flags &= !bit;
            true
        } else {
            false
        }
    })
}

/// `GetStickButtonPressed`: whether the button was pressed since the last check (clears it).
pub fn get_stick_button_pressed(stick: i32, button: i32) -> bool {
    stick_button_edge(stick, button, true)
}

/// `GetStickButtonReleased`: whether the button was released since the last check (clears it).
pub fn get_stick_button_released(stick: i32, button: i32) -> bool {
    stick_button_edge(stick, button, false)
}

/// `GetStickAxis(stick, axis)`: -1..1 (0 when missing).
pub fn get_stick_axis(stick: i32, axis: i32) -> f64 {
    if !stick_in_range(stick) {
        return 0.0;
    }
    if !(0..hal::MAX_JOYSTICK_AXES as i32).contains(&axis) {
        report_error(warn::WARNING, "", &format!("axis {axis} out of range"));
        return 0.0;
    }
    let axes = hal::get_joystick_axes(stick);
    if axis >= axes.count as i32 {
        report_joystick_unplugged_warning(format!(
            "Joystick Axis {axis} missing (max {}), check if all controllers are plugged in",
            axes.count
        ));
        return 0.0;
    }
    axes.axes[axis as usize] as f64
}

/// `GetStickPOV(stick, pov)`: the angle in degrees, -1 when centered or missing.
pub fn get_stick_pov(stick: i32, pov: i32) -> i32 {
    if !stick_in_range(stick) {
        return -1;
    }
    if !(0..hal::MAX_JOYSTICK_POVS as i32).contains(&pov) {
        report_error(warn::WARNING, "", &format!("POV {pov} out of range"));
        return -1;
    }
    let povs = hal::get_joystick_povs(stick);
    if pov >= povs.count as i32 {
        report_joystick_unplugged_warning(format!(
            "Joystick POV {pov} missing (max {}), check if all controllers are plugged in",
            povs.count
        ));
        return -1;
    }
    povs.povs[pov as usize] as i32
}

/// `GetStickButtons(stick)`: the button bits.
pub fn get_stick_buttons(stick: i32) -> i32 {
    if !stick_in_range(stick) {
        return 0;
    }
    hal::get_joystick_buttons(stick).buttons as i32
}

/// `GetStickAxisCount`.
pub fn get_stick_axis_count(stick: i32) -> i32 {
    if !stick_in_range(stick) {
        return 0;
    }
    hal::get_joystick_axes(stick).count as i32
}

/// `GetStickPOVCount`.
pub fn get_stick_pov_count(stick: i32) -> i32 {
    if !stick_in_range(stick) {
        return 0;
    }
    hal::get_joystick_povs(stick).count as i32
}

/// `GetStickButtonCount`.
pub fn get_stick_button_count(stick: i32) -> i32 {
    if !stick_in_range(stick) {
        return 0;
    }
    hal::get_joystick_buttons(stick).count as i32
}

/// `GetJoystickIsXbox`.
pub fn get_joystick_is_xbox(stick: i32) -> bool {
    if !stick_in_range(stick) {
        return false;
    }
    hal::get_joystick_descriptor(stick).is_xbox
}

/// `GetJoystickType`.
pub fn get_joystick_type(stick: i32) -> i32 {
    if !stick_in_range(stick) {
        return -1;
    }
    hal::get_joystick_descriptor(stick).type_
}

/// `GetJoystickName`.
pub fn get_joystick_name(stick: i32) -> String {
    if !stick_in_range(stick) {
        return String::new();
    }
    hal::get_joystick_descriptor(stick).name
}

/// `IsJoystickConnected`: it has axes, buttons or POVs.
pub fn is_joystick_connected(stick: i32) -> bool {
    get_stick_axis_count(stick) > 0
        || get_stick_button_count(stick) > 0
        || get_stick_pov_count(stick) > 0
}

/// `IsEnabled`: enabled and the DS attached.
pub fn is_enabled() -> bool {
    let w = hal::get_control_word();
    w.enabled && w.ds_attached
}
/// `IsDisabled`.
pub fn is_disabled() -> bool {
    let w = hal::get_control_word();
    !(w.enabled && w.ds_attached)
}
/// `IsEStopped`.
pub fn is_e_stopped() -> bool {
    hal::get_control_word().e_stop
}
/// `IsAutonomous`.
pub fn is_autonomous() -> bool {
    hal::get_control_word().autonomous
}
/// `IsAutonomousEnabled`.
pub fn is_autonomous_enabled() -> bool {
    let w = hal::get_control_word();
    w.autonomous && w.enabled
}
/// `IsTeleop`: neither autonomous nor test.
pub fn is_teleop() -> bool {
    let w = hal::get_control_word();
    !(w.autonomous || w.test)
}
/// `IsTeleopEnabled`.
pub fn is_teleop_enabled() -> bool {
    let w = hal::get_control_word();
    !w.autonomous && !w.test && w.enabled
}
/// `IsTest`.
pub fn is_test() -> bool {
    hal::get_control_word().test
}
/// `IsTestEnabled`.
pub fn is_test_enabled() -> bool {
    let w = hal::get_control_word();
    w.test && w.enabled
}
/// `IsDSAttached`.
pub fn is_ds_attached() -> bool {
    hal::get_control_word().ds_attached
}
/// `IsFMSAttached`.
pub fn is_fms_attached() -> bool {
    hal::get_control_word().fms_attached
}

/// `GetGameSpecificMessage`.
pub fn get_game_specific_message() -> String {
    String::from_utf8_lossy(&hal::get_match_info().game_specific_message).into_owned()
}
/// `GetEventName`.
pub fn get_event_name() -> String {
    hal::get_match_info().event_name
}
/// `GetMatchType`.
pub fn get_match_type() -> MatchType {
    match hal::get_match_info().match_type {
        hal::MatchTypeHal::None => MatchType::None,
        hal::MatchTypeHal::Practice => MatchType::Practice,
        hal::MatchTypeHal::Qualification => MatchType::Qualification,
        hal::MatchTypeHal::Elimination => MatchType::Elimination,
    }
}
/// `GetMatchNumber`.
pub fn get_match_number() -> i32 {
    hal::get_match_info().match_number as i32
}
/// `GetReplayNumber`.
pub fn get_replay_number() -> i32 {
    hal::get_match_info().replay_number as i32
}

/// `GetAlliance`: empty until the Driver Station says.
pub fn get_alliance() -> Option<Alliance> {
    match hal::get_alliance_station() {
        AllianceStationId::Red1 | AllianceStationId::Red2 | AllianceStationId::Red3 => {
            Some(Alliance::Red)
        }
        AllianceStationId::Blue1 | AllianceStationId::Blue2 | AllianceStationId::Blue3 => {
            Some(Alliance::Blue)
        }
        AllianceStationId::Unknown => None,
    }
}

/// `GetLocation`: the driver station number (1-3).
pub fn get_location() -> Option<i32> {
    match hal::get_alliance_station() {
        AllianceStationId::Red1 | AllianceStationId::Blue1 => Some(1),
        AllianceStationId::Red2 | AllianceStationId::Blue2 => Some(2),
        AllianceStationId::Red3 | AllianceStationId::Blue3 => Some(3),
        AllianceStationId::Unknown => None,
    }
}

/// `GetMatchTime` (s): the time left in the current period, -1 when unknown.
pub fn get_match_time() -> f64 {
    hal::get_match_time()
}

/// `GetBatteryVoltage` (V).
pub fn get_battery_voltage() -> f64 {
    hal::get_vin_voltage()
}

/// `SilenceJoystickConnectionWarning`.
pub fn silence_joystick_connection_warning(silence: bool) {
    with(|i| i.silence_joystick_warning = silence);
}

/// `IsJoystickConnectionWarningSilenced`.
pub fn is_joystick_connection_warning_silenced() -> bool {
    !is_fms_attached() && with(|i| i.silence_joystick_warning)
}

/// `RefreshData`: makes the latest Driver Station data current, latches button edges, publishes
/// "FMSInfo" and appends the DS data log. TimedRobot calls this at the start of every loop.
pub fn refresh_data() {
    hal::refresh_ds_data();
    with(|inst| {
        // Compute the pressed and released buttons
        for i in 0..JOYSTICK_PORTS as usize {
            let current = hal::get_joystick_buttons(i as i32);
            // If buttons weren't pressed and are now, set flags in pressed
            inst.joystick_buttons_pressed[i] |=
                !inst.previous_button_states[i].buttons & current.buttons;
            // If buttons were pressed and aren't now, set flags in released
            inst.joystick_buttons_released[i] |=
                inst.previous_button_states[i].buttons & !current.buttons;
            inst.previous_button_states[i] = current;
        }
    });

    // refreshEvents.Wakeup(): the listeners (DataLogManager) run here, in order.
    let mut listeners = with(|i| std::mem::take(&mut i.refreshed_listeners));
    for (_, l) in listeners.iter_mut() {
        l();
    }
    with(|i| {
        listeners.append(&mut i.refreshed_listeners);
        i.refreshed_listeners = listeners;
    });

    send_match_data();
    let sender = with(|i| i.data_log_sender.take());
    if let Some(mut s) = sender {
        s.send(nt::now());
        with(|i| i.data_log_sender = Some(s));
    }
}

/// Calls `f` on every [`refresh_data`] (`ProvideRefreshedDataEventHandle`). Returns an id for
/// [`remove_refreshed_data_listener`].
pub fn add_refreshed_data_listener(f: Box<dyn FnMut()>) -> u32 {
    with(|i| {
        i.next_listener += 1;
        let id = i.next_listener;
        i.refreshed_listeners.push((id, f));
        id
    })
}

/// `RemoveRefreshedDataEventHandle`.
pub fn remove_refreshed_data_listener(id: u32) {
    with(|i| i.refreshed_listeners.retain(|(x, _)| *x != id));
}

/// `SendMatchData`: the "FMSInfo" table, set when a value changes.
fn send_match_data() {
    let (is_red_alliance, station_number) = match hal::get_alliance_station() {
        AllianceStationId::Blue1 => (false, 1),
        AllianceStationId::Blue2 => (false, 2),
        AllianceStationId::Blue3 => (false, 3),
        AllianceStationId::Red1 => (true, 1),
        AllianceStationId::Red2 => (true, 2),
        _ => (true, 3),
    };
    let info = hal::get_match_info();
    let word = hal::get_control_word();
    let sender = with(|i| i.match_data_sender.take());
    let mut sender = sender.unwrap_or_else(MatchDataSender::new);
    sender.alliance.set(is_red_alliance);
    sender.station.set(station_number);
    sender.event_name.set(info.event_name.clone());
    sender
        .game_specific_message
        .set(String::from_utf8_lossy(&info.game_specific_message).into_owned());
    sender.match_number.set(info.match_number as i64);
    sender.replay_number.set(info.replay_number as i64);
    sender.match_type.set(info.match_type as i32 as i64);
    sender.control_word.set(word.to_bits() as i64);
    with(|i| i.match_data_sender = Some(sender));
}

/// `StartDataLog`: logs the DS mode bits ("DS:enabled", "DS:autonomous", "DS:test", "DS:estop")
/// and, with `log_joysticks`, each joystick ("DS:joystick<n>/buttons|axes|povs") to `log`,
/// appending on change at every refresh. Only the first call does anything.
pub fn start_data_log(log: &DataLog, log_joysticks: bool) {
    if with(|i| i.data_log_sender.is_some()) {
        return;
    }
    let s = DataLogSender::new(log, log_joysticks, nt::now());
    with(|i| i.data_log_sender = Some(s));
}

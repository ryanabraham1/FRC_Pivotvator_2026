//! WPILib's simulation HAL (`hal/src/main/native/sim`): the Driver Station data and its caches
//! (`DriverStation.cpp`, `mockdata/DriverStationData.cpp`), the roboRIO's power data
//! (`mockdata/RoboRioData.cpp`) and the simulated FPGA clock (`MockHooks.cpp`).
//!
//! In C++ these are process-wide statics; here they are thread-local, so every test thread has its
//! own robot, Driver Station and clock (crates/PORTING.md "Global state").

use std::cell::RefCell;
use std::time::Instant;

use super::*;

/// One joystick's simulated data (`DriverStationData::JoystickData`).
#[derive(Clone, Debug, Default)]
pub(crate) struct SimJoystick {
    pub axes: JoystickAxes,
    pub povs: JoystickPovs,
    pub buttons: JoystickButtons,
    pub descriptor: JoystickDescriptor,
    pub outputs: i64,
    pub left_rumble: i32,
    pub right_rumble: i32,
}

/// The values the simulated Driver Station sets (`DriverStationData`).
#[derive(Clone, Debug)]
pub(crate) struct SimDsData {
    pub enabled: bool,
    pub autonomous: bool,
    pub test: bool,
    pub e_stop: bool,
    pub fms_attached: bool,
    pub ds_attached: bool,
    pub alliance_station_id: AllianceStationId,
    pub match_time: f64,
    pub joysticks: [SimJoystick; MAX_JOYSTICKS],
    pub match_info: MatchInfo,
}

impl Default for SimDsData {
    /// `DriverStationData::ResetData`.
    fn default() -> Self {
        SimDsData {
            enabled: false,
            autonomous: false,
            test: false,
            e_stop: false,
            fms_attached: false,
            ds_attached: false,
            alliance_station_id: AllianceStationId::Unknown,
            match_time: -1.0,
            joysticks: Default::default(),
            match_info: MatchInfo::default(),
        }
    }
}

/// `JoystickDataCache`: a snapshot of the data the robot reads until the next refresh.
#[derive(Clone, Copy, Debug, Default)]
struct DsCache {
    axes: [JoystickAxes; MAX_JOYSTICKS],
    povs: [JoystickPovs; MAX_JOYSTICKS],
    buttons: [JoystickButtons; MAX_JOYSTICKS],
    alliance_station: AllianceStationId,
    match_time: f64,
    control_word: ControlWord,
}

impl DsCache {
    /// `JoystickDataCache::Update`: snapshot the simulated data.
    fn update(&mut self, d: &SimDsData) {
        for i in 0..MAX_JOYSTICKS {
            self.axes[i] = d.joysticks[i].axes;
            self.povs[i] = d.joysticks[i].povs;
            self.buttons[i] = d.joysticks[i].buttons;
        }
        self.alliance_station = d.alliance_station_id;
        self.match_time = d.match_time;
        self.control_word = ControlWord {
            enabled: d.enabled,
            autonomous: d.autonomous,
            test: d.test,
            e_stop: d.e_stop,
            fms_attached: d.fms_attached,
            ds_attached: d.ds_attached,
        };
    }
}

/// The simulated roboRIO (`RoboRioData`), the parts the framework reads.
#[derive(Clone, Debug)]
pub(crate) struct SimRoboRio {
    pub vin_voltage: f64,
    pub vin_current: f64,
    pub brownout_voltage: f64,
    pub can_status: CanStatusHal,
}

impl Default for SimRoboRio {
    /// `RoboRioData::ResetData`.
    fn default() -> Self {
        SimRoboRio {
            vin_voltage: 12.0,
            vin_current: 0.0,
            brownout_voltage: 6.75,
            can_status: CanStatusHal::default(),
        }
    }
}

/// `MockHooks.cpp`'s clock: FPGA time = (pause time, or now) + step time - start time (µs).
#[derive(Clone, Copy, Debug)]
struct Timing {
    epoch: Instant,
    start: u64,
    pause: u64,
    step: u64,
}

impl Timing {
    /// `wpi::NowDefault()`: a monotonic µs clock. Starts at 1 so that 0 can mean "not paused".
    fn now_default(&self) -> u64 {
        self.epoch.elapsed().as_micros() as u64 + 1
    }
}

struct SimHal {
    ds: SimDsData,
    /// `currentCache`: the snapshot the last NotifyNewData made, not read yet.
    pending: Option<DsCache>,
    /// `currentRead`: what the robot reads.
    current: DsCache,
    newest_control_word: ControlWord,
    /// `tcpCurrent`: match info and descriptors as of the last refresh.
    tcp_match_info: MatchInfo,
    tcp_descriptors: [JoystickDescriptor; MAX_JOYSTICKS],
    rio: SimRoboRio,
    timing: Timing,
    program_started: bool,
    new_data_callbacks: Vec<Box<dyn FnMut()>>,
}

impl SimHal {
    fn new() -> Self {
        let epoch = Instant::now();
        let mut timing = Timing {
            epoch,
            start: 0,
            pause: 0,
            step: 0,
        };
        // HAL_Initialize restarts the clock: the program starts at FPGA time 0.
        timing.start = timing.now_default();
        SimHal {
            ds: SimDsData::default(),
            pending: None,
            current: DsCache::default(),
            newest_control_word: ControlWord::default(),
            tcp_match_info: MatchInfo::default(),
            tcp_descriptors: Default::default(),
            rio: SimRoboRio::default(),
            timing,
            program_started: false,
            new_data_callbacks: Vec::new(),
        }
    }
}

thread_local! {
    static HAL: RefCell<SimHal> = RefCell::new(SimHal::new());
}

fn with<R>(f: impl FnOnce(&mut SimHal) -> R) -> R {
    HAL.with(|h| f(&mut h.borrow_mut()))
}

// ---- HAL C API equivalents -----------------------------------------------------------------

/// `HAL_Initialize`. Nothing to set up in the simulation.
pub(crate) fn initialize(_timeout: i32, _mode: i32) -> bool {
    true
}

/// The runtime this backend is (`HAL_GetRuntimeType`).
pub(crate) fn get_runtime_type() -> RuntimeType {
    RuntimeType::Simulation
}

/// `HAL_ObserveUserProgramStarting`: the sim marks the program started.
pub(crate) fn observe_user_program_starting() {
    with(|h| h.program_started = true);
}
/// `HAL_ObserveUserProgramDisabled` (a no-op in the sim).
pub(crate) fn observe_user_program_disabled() {}
/// `HAL_ObserveUserProgramAutonomous` (a no-op in the sim).
pub(crate) fn observe_user_program_autonomous() {}
/// `HAL_ObserveUserProgramTeleop` (a no-op in the sim).
pub(crate) fn observe_user_program_teleop() {}
/// `HAL_ObserveUserProgramTest` (a no-op in the sim).
pub(crate) fn observe_user_program_test() {}

/// `HAL_RefreshDSData`: makes the data the last `NotifyNewData` captured current. Returns
/// whether there was new data.
pub(crate) fn refresh_ds_data() -> bool {
    with(|h| {
        let ds_attached = h.ds.ds_attached;
        let prev = h.pending.take();
        let had_new = prev.is_some();
        if let Some(p) = prev {
            h.current = p;
        }
        // If the DS is not attached the control word is zeroed: the rest of its fields are
        // garbage then, and the attach flag can change before the caches do.
        if !ds_attached {
            h.current.control_word = ControlWord::default();
        }
        h.newest_control_word = h.current.control_word;
        h.tcp_match_info = h.ds.match_info.clone();
        for i in 0..MAX_JOYSTICKS {
            h.tcp_descriptors[i] = h.ds.joysticks[i].descriptor.clone();
        }
        had_new
    })
}

/// `HAL_GetControlWord`.
pub(crate) fn get_control_word() -> ControlWord {
    with(|h| h.newest_control_word)
}
/// `HAL_GetAllianceStation`.
pub(crate) fn get_alliance_station() -> AllianceStationId {
    with(|h| h.current.alliance_station)
}
/// `HAL_GetMatchTime`.
pub(crate) fn get_match_time() -> f64 {
    with(|h| h.current.match_time)
}
/// `HAL_GetJoystickAxes` (an out-of-range stick reads empty).
pub(crate) fn get_joystick_axes(stick: i32) -> JoystickAxes {
    with(|h| {
        usize::try_from(stick)
            .ok()
            .and_then(|s| h.current.axes.get(s).copied())
            .unwrap_or_default()
    })
}
/// `HAL_GetJoystickPOVs`.
pub(crate) fn get_joystick_povs(stick: i32) -> JoystickPovs {
    with(|h| {
        usize::try_from(stick)
            .ok()
            .and_then(|s| h.current.povs.get(s).copied())
            .unwrap_or_default()
    })
}
/// `HAL_GetJoystickButtons`.
pub(crate) fn get_joystick_buttons(stick: i32) -> JoystickButtons {
    with(|h| {
        usize::try_from(stick)
            .ok()
            .and_then(|s| h.current.buttons.get(s).copied())
            .unwrap_or_default()
    })
}
/// `HAL_GetJoystickDescriptor`.
pub(crate) fn get_joystick_descriptor(stick: i32) -> JoystickDescriptor {
    with(|h| {
        usize::try_from(stick)
            .ok()
            .and_then(|s| h.tcp_descriptors.get(s).cloned())
            .unwrap_or_default()
    })
}
/// `HAL_SetJoystickOutputs`.
pub(crate) fn set_joystick_outputs(stick: i32, outputs: i64, left: i32, right: i32) {
    with(|h| {
        if let Some(j) = usize::try_from(stick)
            .ok()
            .and_then(|s| h.ds.joysticks.get_mut(s))
        {
            j.outputs = outputs;
            j.left_rumble = left;
            j.right_rumble = right;
        }
    })
}
/// `HAL_GetMatchInfo`.
pub(crate) fn get_match_info() -> MatchInfo {
    with(|h| h.tcp_match_info.clone())
}

/// `HAL_GetFPGATime` (µs): the simulated clock (`MockHooks.cpp` `GetFPGATime`).
///
/// 0 once the thread's HAL is destroyed: at thread exit, NetworkTables publishers held by other
/// thread-locals (SmartDashboard, the robot's own) stamp their unpublish with the time.
pub(crate) fn get_fpga_time() -> u64 {
    HAL.try_with(|h| {
        let t = h.borrow().timing;
        let cur = if t.pause == 0 {
            t.now_default()
        } else {
            t.pause
        };
        (cur + t.step).wrapping_sub(t.start)
    })
    .unwrap_or(0)
}

/// `HAL_GetVinVoltage` (V).
pub(crate) fn get_vin_voltage() -> f64 {
    with(|h| h.rio.vin_voltage)
}
/// `HAL_GetVinCurrent` (A).
pub(crate) fn get_vin_current() -> f64 {
    with(|h| h.rio.vin_current)
}
/// `HAL_GetBrownoutVoltage` (V).
pub(crate) fn get_brownout_voltage() -> f64 {
    with(|h| h.rio.brownout_voltage)
}
/// `HAL_SetBrownoutVoltage` (V).
pub(crate) fn set_brownout_voltage(volts: f64) {
    with(|h| h.rio.brownout_voltage = volts);
}
/// `HAL_GetBrownedOut`: the simulation never browns out.
pub(crate) fn get_browned_out() -> bool {
    false
}
/// `HAL_GetSystemTimeValid`: always true in the simulation.
pub(crate) fn get_system_time_valid() -> bool {
    true
}
/// `HAL_CAN_GetCANStatus`.
pub(crate) fn get_can_status() -> CanStatusHal {
    with(|h| h.rio.can_status)
}

/// `HAL_SendError`: prints `Error at <location>: <details>` (or Warning) to stderr. (The C++ sim
/// also suppresses a message repeated within a second; this prints every one.)
pub(crate) fn send_error(
    is_error: bool,
    _error_code: i32,
    details: &str,
    location: &str,
    call_stack: &str,
    _print_msg: bool,
) {
    let mut buf = String::new();
    if !location.is_empty() {
        buf.push_str(&format!(
            "{} at {}: ",
            if is_error { "Error" } else { "Warning" },
            location
        ));
    }
    buf.push_str(details);
    buf.push('\n');
    if !call_stack.is_empty() {
        buf.push_str(call_stack);
        buf.push('\n');
    }
    eprint!("{buf}");
}

/// `HAL_SendConsoleLine`.
#[allow(dead_code)]
pub(crate) fn send_console_line(line: &str) {
    println!("{line}");
}

/// `HAL_Report` (usage reporting): nothing to report to in the simulation.
pub(crate) fn report(_resource: i32, _instance: i32, _context: i32, _feature: &str) {}

// ---- Notifier (TimedRobot's loop timer) ----------------------------------------------------

/// A simulated `HAL_Notifier`: waits until the simulated FPGA clock reaches the alarm.
#[derive(Debug, Default)]
pub(crate) struct Notifier {
    alarm: Option<u64>,
    stopped: bool,
}

impl Notifier {
    /// `HAL_InitializeNotifier`.
    pub(crate) fn new(_name: &str) -> Self {
        Notifier::default()
    }
    /// `HAL_UpdateNotifierAlarm`.
    pub(crate) fn update_alarm(&mut self, trigger_time: u64) {
        self.alarm = Some(trigger_time);
    }
    /// `HAL_CancelNotifierAlarm`.
    #[allow(dead_code)]
    pub(crate) fn cancel_alarm(&mut self) {
        self.alarm = None;
    }
    /// `HAL_StopNotifier`: the next wait returns 0.
    pub(crate) fn stop(&mut self) {
        self.stopped = true;
    }
    /// `HAL_WaitForNotifierAlarm`: the FPGA time when the alarm fired, 0 when stopped. While the
    /// clock is paused nothing else moves it, so a paused wait steps it to the alarm (what
    /// `StepTiming` does for the C++ notifiers).
    pub(crate) fn wait_for_alarm(&mut self) -> u64 {
        if self.stopped {
            return 0;
        }
        let Some(alarm) = self.alarm else {
            return 0;
        };
        loop {
            let now = get_fpga_time();
            if now >= alarm {
                self.alarm = None;
                return now;
            }
            if is_timing_paused() {
                step_timing(alarm - now);
            } else {
                std::thread::sleep(std::time::Duration::from_micros((alarm - now).min(1000)));
            }
        }
    }
}

// ---- Simulation hooks (used by crate::sim) -------------------------------------------------

/// Changes the simulated Driver Station data (`HALSIM_SetDriverStation*`).
pub(crate) fn with_ds<R>(f: impl FnOnce(&mut SimDsData) -> R) -> R {
    with(|h| f(&mut h.ds))
}

/// Changes the simulated roboRIO data (`HALSIM_SetRoboRio*`).
pub(crate) fn with_rio<R>(f: impl FnOnce(&mut SimRoboRio) -> R) -> R {
    with(|h| f(&mut h.rio))
}

/// `HALSIM_NotifyDriverStationNewData` (`hal::NewDriverStationData`): marks the DS attached and
/// snapshots its data for the next `HAL_RefreshDSData`.
pub(crate) fn notify_new_data() {
    let callbacks = with(|h| {
        h.ds.ds_attached = true;
        let mut cache = DsCache::default();
        cache.update(&h.ds);
        h.pending = Some(cache);
        std::mem::take(&mut h.new_data_callbacks)
    });
    let mut callbacks = callbacks;
    for cb in callbacks.iter_mut() {
        cb();
    }
    with(|h| {
        callbacks.append(&mut h.new_data_callbacks);
        h.new_data_callbacks = callbacks;
    });
}

/// Calls `f` after each `notify_new_data` (`HALSIM_RegisterDriverStationNewDataCallback`).
#[allow(dead_code)]
pub(crate) fn register_new_data_callback(f: Box<dyn FnMut()>) {
    with(|h| h.new_data_callbacks.push(f));
}

/// `HALSIM_ResetDriverStationData`.
pub(crate) fn reset_ds_data() {
    with(|h| h.ds = SimDsData::default());
}

/// `HALSIM_ResetRoboRioData`.
pub(crate) fn reset_rio_data() {
    with(|h| h.rio = SimRoboRio::default());
}

/// `HALSIM_GetProgramStarted`.
pub(crate) fn get_program_started() -> bool {
    with(|h| h.program_started)
}
/// `HALSIM_SetProgramStarted`.
pub(crate) fn set_program_started() {
    with(|h| h.program_started = true);
}

/// `hal::RestartTiming`: the clock restarts at 0 (and stays paused if it was).
pub(crate) fn restart_timing() {
    with(|h| {
        let now = h.timing.now_default();
        h.timing.start = now;
        h.timing.step = 0;
        if h.timing.pause != 0 {
            h.timing.pause = h.timing.start;
        }
    })
}
/// `hal::PauseTiming`.
pub(crate) fn pause_timing() {
    with(|h| {
        if h.timing.pause == 0 {
            h.timing.pause = h.timing.now_default();
        }
    })
}
/// `hal::ResumeTiming`.
pub(crate) fn resume_timing() {
    with(|h| {
        if h.timing.pause != 0 {
            let now = h.timing.now_default();
            h.timing.start += now - h.timing.pause;
            h.timing.pause = 0;
        }
    })
}
/// `hal::IsTimingPaused`.
pub(crate) fn is_timing_paused() -> bool {
    with(|h| h.timing.pause != 0)
}
/// `hal::StepTiming` (µs).
pub(crate) fn step_timing(delta: u64) {
    with(|h| h.timing.step += delta);
}

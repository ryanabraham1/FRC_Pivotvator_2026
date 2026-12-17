//! The roboRIO backend: `extern "C"` calls into WPILib's HAL (`libwpiHal.so`, 2026.2.1), declared
//! by hand from `hal/*.h`. The only `unsafe` in this crate's HAL is here.

#![allow(non_snake_case)]

use std::ffi::{c_char, CString};

use super::*;

#[repr(C)]
#[derive(Clone, Copy)]
struct HAL_JoystickAxes {
    count: i16,
    axes: [f32; MAX_JOYSTICK_AXES],
    raw: [u8; MAX_JOYSTICK_AXES],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct HAL_JoystickPOVs {
    count: i16,
    povs: [i16; MAX_JOYSTICK_POVS],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct HAL_JoystickButtons {
    buttons: u32,
    count: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct HAL_JoystickDescriptor {
    is_xbox: u8,
    type_: u8,
    name: [c_char; 256],
    axis_count: u8,
    axis_types: [u8; MAX_JOYSTICK_AXES],
    button_count: u8,
    pov_count: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct HAL_MatchInfo {
    event_name: [c_char; 64],
    match_type: i32,
    match_number: u16,
    replay_number: u8,
    game_specific_message: [u8; 64],
    game_specific_message_size: u16,
}

type HalNotifierHandle = i32;

#[link(name = "wpiHal")]
extern "C" {
    fn HAL_Initialize(timeout: i32, mode: i32) -> i32;
    fn HAL_GetRuntimeType() -> i32;
    fn HAL_ObserveUserProgramStarting();
    fn HAL_ObserveUserProgramDisabled();
    fn HAL_ObserveUserProgramAutonomous();
    fn HAL_ObserveUserProgramTeleop();
    fn HAL_ObserveUserProgramTest();
    fn HAL_RefreshDSData() -> i32;
    fn HAL_GetControlWord(word: *mut u32) -> i32;
    fn HAL_GetAllianceStation(status: *mut i32) -> i32;
    fn HAL_GetMatchTime(status: *mut i32) -> f64;
    fn HAL_GetJoystickAxes(stick: i32, axes: *mut HAL_JoystickAxes) -> i32;
    fn HAL_GetJoystickPOVs(stick: i32, povs: *mut HAL_JoystickPOVs) -> i32;
    fn HAL_GetJoystickButtons(stick: i32, buttons: *mut HAL_JoystickButtons) -> i32;
    fn HAL_GetJoystickDescriptor(stick: i32, desc: *mut HAL_JoystickDescriptor) -> i32;
    fn HAL_SetJoystickOutputs(stick: i32, outputs: i64, left: i32, right: i32) -> i32;
    fn HAL_GetMatchInfo(info: *mut HAL_MatchInfo) -> i32;
    fn HAL_GetFPGATime(status: *mut i32) -> u64;
    fn HAL_GetVinVoltage(status: *mut i32) -> f64;
    fn HAL_GetVinCurrent(status: *mut i32) -> f64;
    fn HAL_GetBrownoutVoltage(status: *mut i32) -> f64;
    fn HAL_SetBrownoutVoltage(voltage: f64, status: *mut i32);
    fn HAL_GetBrownedOut(status: *mut i32) -> i32;
    fn HAL_GetSystemTimeValid(status: *mut i32) -> i32;
    fn HAL_CAN_GetCANStatus(
        percent_bus_utilization: *mut f32,
        bus_off_count: *mut u32,
        tx_full_count: *mut u32,
        receive_error_count: *mut u32,
        transmit_error_count: *mut u32,
        status: *mut i32,
    );
    fn HAL_SendError(
        is_error: i32,
        error_code: i32,
        is_lv_code: i32,
        details: *const c_char,
        location: *const c_char,
        call_stack: *const c_char,
        print_msg: i32,
    ) -> i32;
    fn HAL_SendConsoleLine(line: *const c_char) -> i32;
    fn HAL_Report(resource: i32, instance: i32, context: i32, feature: *const c_char) -> i64;
    fn HAL_InitializeNotifier(status: *mut i32) -> HalNotifierHandle;
    fn HAL_SetNotifierName(handle: HalNotifierHandle, name: *const c_char, status: *mut i32);
    fn HAL_StopNotifier(handle: HalNotifierHandle, status: *mut i32);
    fn HAL_CleanNotifier(handle: HalNotifierHandle);
    fn HAL_UpdateNotifierAlarm(handle: HalNotifierHandle, trigger_time: u64, status: *mut i32);
    fn HAL_CancelNotifierAlarm(handle: HalNotifierHandle, status: *mut i32);
    fn HAL_WaitForNotifierAlarm(handle: HalNotifierHandle, status: *mut i32) -> u64;
}

fn cstring(s: &str) -> CString {
    CString::new(s.replace('\0', " ")).unwrap_or_default()
}

fn c_chars_to_string(chars: &[c_char]) -> String {
    let bytes: Vec<u8> = chars
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

/// `HAL_Initialize`.
pub(crate) fn initialize(timeout: i32, mode: i32) -> bool {
    unsafe { HAL_Initialize(timeout, mode) != 0 }
}
/// `HAL_GetRuntimeType`.
pub(crate) fn get_runtime_type() -> RuntimeType {
    match unsafe { HAL_GetRuntimeType() } {
        0 => RuntimeType::RoboRio,
        1 => RuntimeType::RoboRio2,
        3 => RuntimeType::SystemCore,
        _ => RuntimeType::Simulation,
    }
}
/// `HAL_ObserveUserProgramStarting`.
pub(crate) fn observe_user_program_starting() {
    unsafe { HAL_ObserveUserProgramStarting() }
}
/// `HAL_ObserveUserProgramDisabled`.
pub(crate) fn observe_user_program_disabled() {
    unsafe { HAL_ObserveUserProgramDisabled() }
}
/// `HAL_ObserveUserProgramAutonomous`.
pub(crate) fn observe_user_program_autonomous() {
    unsafe { HAL_ObserveUserProgramAutonomous() }
}
/// `HAL_ObserveUserProgramTeleop`.
pub(crate) fn observe_user_program_teleop() {
    unsafe { HAL_ObserveUserProgramTeleop() }
}
/// `HAL_ObserveUserProgramTest`.
pub(crate) fn observe_user_program_test() {
    unsafe { HAL_ObserveUserProgramTest() }
}
/// `HAL_RefreshDSData`.
pub(crate) fn refresh_ds_data() -> bool {
    unsafe { HAL_RefreshDSData() != 0 }
}
/// `HAL_GetControlWord`.
pub(crate) fn get_control_word() -> ControlWord {
    let mut word = 0u32;
    unsafe { HAL_GetControlWord(&mut word) };
    ControlWord::from_bits(word)
}
/// `HAL_GetAllianceStation`.
pub(crate) fn get_alliance_station() -> AllianceStationId {
    let mut status = 0;
    AllianceStationId::from_i32(unsafe { HAL_GetAllianceStation(&mut status) })
}
/// `HAL_GetMatchTime`.
pub(crate) fn get_match_time() -> f64 {
    let mut status = 0;
    unsafe { HAL_GetMatchTime(&mut status) }
}
/// `HAL_GetJoystickAxes`.
pub(crate) fn get_joystick_axes(stick: i32) -> JoystickAxes {
    let mut a = HAL_JoystickAxes {
        count: 0,
        axes: [0.0; MAX_JOYSTICK_AXES],
        raw: [0; MAX_JOYSTICK_AXES],
    };
    unsafe { HAL_GetJoystickAxes(stick, &mut a) };
    JoystickAxes {
        count: a.count,
        axes: a.axes,
        raw: a.raw,
    }
}
/// `HAL_GetJoystickPOVs`.
pub(crate) fn get_joystick_povs(stick: i32) -> JoystickPovs {
    let mut p = HAL_JoystickPOVs {
        count: 0,
        povs: [0; MAX_JOYSTICK_POVS],
    };
    unsafe { HAL_GetJoystickPOVs(stick, &mut p) };
    JoystickPovs {
        count: p.count,
        povs: p.povs,
    }
}
/// `HAL_GetJoystickButtons`.
pub(crate) fn get_joystick_buttons(stick: i32) -> JoystickButtons {
    let mut b = HAL_JoystickButtons {
        buttons: 0,
        count: 0,
    };
    unsafe { HAL_GetJoystickButtons(stick, &mut b) };
    JoystickButtons {
        buttons: b.buttons,
        count: b.count,
    }
}
/// `HAL_GetJoystickDescriptor`.
pub(crate) fn get_joystick_descriptor(stick: i32) -> JoystickDescriptor {
    let mut d = HAL_JoystickDescriptor {
        is_xbox: 0,
        type_: 0,
        name: [0; 256],
        axis_count: 0,
        axis_types: [0; MAX_JOYSTICK_AXES],
        button_count: 0,
        pov_count: 0,
    };
    if unsafe { HAL_GetJoystickDescriptor(stick, &mut d) } < 0 {
        return JoystickDescriptor::default();
    }
    JoystickDescriptor {
        is_xbox: d.is_xbox != 0,
        type_: d.type_ as i32,
        name: c_chars_to_string(&d.name),
        axis_count: d.axis_count,
        axis_types: d.axis_types,
        button_count: d.button_count,
        pov_count: d.pov_count,
    }
}
/// `HAL_SetJoystickOutputs`.
pub(crate) fn set_joystick_outputs(stick: i32, outputs: i64, left: i32, right: i32) {
    unsafe { HAL_SetJoystickOutputs(stick, outputs, left, right) };
}
/// `HAL_GetMatchInfo`.
pub(crate) fn get_match_info() -> MatchInfo {
    let mut m = HAL_MatchInfo {
        event_name: [0; 64],
        match_type: 0,
        match_number: 0,
        replay_number: 0,
        game_specific_message: [0; 64],
        game_specific_message_size: 0,
    };
    unsafe { HAL_GetMatchInfo(&mut m) };
    let n = (m.game_specific_message_size as usize).min(64);
    MatchInfo {
        event_name: c_chars_to_string(&m.event_name),
        match_type: match m.match_type {
            1 => MatchTypeHal::Practice,
            2 => MatchTypeHal::Qualification,
            3 => MatchTypeHal::Elimination,
            _ => MatchTypeHal::None,
        },
        match_number: m.match_number,
        replay_number: m.replay_number,
        game_specific_message: m.game_specific_message[..n].to_vec(),
    }
}
/// `HAL_GetFPGATime` (µs).
pub(crate) fn get_fpga_time() -> u64 {
    let mut status = 0;
    unsafe { HAL_GetFPGATime(&mut status) }
}
/// `HAL_GetVinVoltage` (V).
pub(crate) fn get_vin_voltage() -> f64 {
    let mut status = 0;
    unsafe { HAL_GetVinVoltage(&mut status) }
}
/// `HAL_GetVinCurrent` (A).
pub(crate) fn get_vin_current() -> f64 {
    let mut status = 0;
    unsafe { HAL_GetVinCurrent(&mut status) }
}
/// `HAL_GetBrownoutVoltage` (V).
pub(crate) fn get_brownout_voltage() -> f64 {
    let mut status = 0;
    unsafe { HAL_GetBrownoutVoltage(&mut status) }
}
/// `HAL_SetBrownoutVoltage` (V).
pub(crate) fn set_brownout_voltage(volts: f64) {
    let mut status = 0;
    unsafe { HAL_SetBrownoutVoltage(volts, &mut status) };
}
/// `HAL_GetBrownedOut`.
pub(crate) fn get_browned_out() -> bool {
    let mut status = 0;
    unsafe { HAL_GetBrownedOut(&mut status) != 0 }
}
/// `HAL_GetSystemTimeValid`.
pub(crate) fn get_system_time_valid() -> bool {
    let mut status = 0;
    unsafe { HAL_GetSystemTimeValid(&mut status) != 0 }
}
/// `HAL_CAN_GetCANStatus`.
pub(crate) fn get_can_status() -> CanStatusHal {
    let mut s = CanStatusHal::default();
    let mut status = 0;
    unsafe {
        HAL_CAN_GetCANStatus(
            &mut s.percent_bus_utilization,
            &mut s.bus_off_count,
            &mut s.tx_full_count,
            &mut s.receive_error_count,
            &mut s.transmit_error_count,
            &mut status,
        )
    };
    s
}
/// `HAL_SendError`.
pub(crate) fn send_error(
    is_error: bool,
    error_code: i32,
    details: &str,
    location: &str,
    call_stack: &str,
    print_msg: bool,
) {
    let (d, l, c) = (cstring(details), cstring(location), cstring(call_stack));
    unsafe {
        HAL_SendError(
            is_error as i32,
            error_code,
            0,
            d.as_ptr(),
            l.as_ptr(),
            c.as_ptr(),
            print_msg as i32,
        )
    };
}
/// `HAL_SendConsoleLine`.
#[allow(dead_code)]
pub(crate) fn send_console_line(line: &str) {
    let l = cstring(line);
    unsafe { HAL_SendConsoleLine(l.as_ptr()) };
}
/// `HAL_Report` (usage reporting).
pub(crate) fn report(resource: i32, instance: i32, context: i32, feature: &str) {
    let f = cstring(feature);
    unsafe { HAL_Report(resource, instance, context, f.as_ptr()) };
}

/// A `HAL_Notifier` (TimedRobot's loop timer).
#[derive(Debug)]
pub(crate) struct Notifier {
    handle: HalNotifierHandle,
}

impl Notifier {
    /// `HAL_InitializeNotifier` + `HAL_SetNotifierName`.
    pub(crate) fn new(name: &str) -> Self {
        let mut status = 0;
        let handle = unsafe { HAL_InitializeNotifier(&mut status) };
        let n = cstring(name);
        unsafe { HAL_SetNotifierName(handle, n.as_ptr(), &mut status) };
        Notifier { handle }
    }
    /// `HAL_UpdateNotifierAlarm`.
    pub(crate) fn update_alarm(&mut self, trigger_time: u64) {
        let mut status = 0;
        unsafe { HAL_UpdateNotifierAlarm(self.handle, trigger_time, &mut status) };
    }
    /// `HAL_CancelNotifierAlarm`.
    #[allow(dead_code)]
    pub(crate) fn cancel_alarm(&mut self) {
        let mut status = 0;
        unsafe { HAL_CancelNotifierAlarm(self.handle, &mut status) };
    }
    /// `HAL_StopNotifier`.
    pub(crate) fn stop(&mut self) {
        let mut status = 0;
        unsafe { HAL_StopNotifier(self.handle, &mut status) };
    }
    /// `HAL_WaitForNotifierAlarm`: the FPGA time it fired, 0 when stopped.
    pub(crate) fn wait_for_alarm(&mut self) -> u64 {
        let mut status = 0;
        let t = unsafe { HAL_WaitForNotifierAlarm(self.handle, &mut status) };
        if status != 0 {
            0
        } else {
            t
        }
    }
}

impl Drop for Notifier {
    fn drop(&mut self) {
        let mut status = 0;
        unsafe {
            HAL_StopNotifier(self.handle, &mut status);
            HAL_CleanNotifier(self.handle);
        }
    }
}

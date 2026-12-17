//! `frc::sim`: the simulation hooks tests use to drive the robot program (WPILib's
//! `frc/simulation/*`): the stepped FPGA clock (`SimHooks.h`), the Driver Station
//! (`DriverStationSim`), controllers (`XboxControllerSim`, `GenericHIDSim`) and the roboRIO
//! (`RoboRioSim`).
//!
//! All of it is thread-local: each test thread simulates its own robot.

use crate::hal::{
    self, AllianceStationId, CanStatusHal, MatchTypeHal, MAX_JOYSTICK_AXES, MAX_JOYSTICK_POVS,
};
use crate::xbox_controller::{axis, button};

// ---- SimHooks -------------------------------------------------------------------------------

/// `frc::sim::RestartTiming()`: the FPGA clock restarts at 0 (staying paused if it was).
pub fn restart_timing() {
    hal::restart_timing();
}

/// `frc::sim::PauseTiming()`: the FPGA clock stops; only `step_timing` moves it.
pub fn pause_timing() {
    hal::pause_timing();
}

/// `frc::sim::ResumeTiming()`: the FPGA clock runs with the wall clock again.
pub fn resume_timing() {
    hal::resume_timing();
}

/// `frc::sim::IsTimingPaused()`.
pub fn is_timing_paused() -> bool {
    hal::is_timing_paused()
}

/// `frc::sim::StepTiming(delta)` (s): advances the clock. (In C++ this also waits for every
/// notifier to run; the simulated notifiers here run on the thread that waits on them.)
pub fn step_timing(delta: f64) {
    hal::step_timing((delta * 1e6) as u64);
}

/// `frc::sim::StepTimingAsync(delta)` (s): advances the clock without waiting for notifiers.
pub fn step_timing_async(delta: f64) {
    hal::step_timing((delta * 1e6) as u64);
}

/// `frc::sim::SetProgramStarted()`.
pub fn set_program_started() {
    hal::set_program_started();
}

/// `frc::sim::GetProgramStarted()`: the robot called `HAL_ObserveUserProgramStarting`.
pub fn get_program_started() -> bool {
    hal::get_program_started()
}

// ---- DriverStationSim -----------------------------------------------------------------------

/// `frc::sim::DriverStationSim`: sets what the simulated Driver Station sends. Changes reach the
/// robot at the next [`DriverStationSim::notify_new_data`] + `DriverStation::RefreshData`.
pub struct DriverStationSim;

impl DriverStationSim {
    /// `GetEnabled`.
    pub fn get_enabled() -> bool {
        hal::with_ds(|d| d.enabled)
    }
    /// `SetEnabled`.
    pub fn set_enabled(enabled: bool) {
        hal::with_ds(|d| d.enabled = enabled);
    }
    /// `GetAutonomous`.
    pub fn get_autonomous() -> bool {
        hal::with_ds(|d| d.autonomous)
    }
    /// `SetAutonomous`.
    pub fn set_autonomous(autonomous: bool) {
        hal::with_ds(|d| d.autonomous = autonomous);
    }
    /// `GetTest`.
    pub fn get_test() -> bool {
        hal::with_ds(|d| d.test)
    }
    /// `SetTest`.
    pub fn set_test(test: bool) {
        hal::with_ds(|d| d.test = test);
    }
    /// `GetEStop`.
    pub fn get_e_stop() -> bool {
        hal::with_ds(|d| d.e_stop)
    }
    /// `SetEStop`.
    pub fn set_e_stop(e_stop: bool) {
        hal::with_ds(|d| d.e_stop = e_stop);
    }
    /// `GetFmsAttached`.
    pub fn get_fms_attached() -> bool {
        hal::with_ds(|d| d.fms_attached)
    }
    /// `SetFmsAttached`.
    pub fn set_fms_attached(fms_attached: bool) {
        hal::with_ds(|d| d.fms_attached = fms_attached);
    }
    /// `GetDsAttached`.
    pub fn get_ds_attached() -> bool {
        hal::with_ds(|d| d.ds_attached)
    }
    /// `SetDsAttached`.
    pub fn set_ds_attached(ds_attached: bool) {
        hal::with_ds(|d| d.ds_attached = ds_attached);
    }
    /// `GetAllianceStationId`.
    pub fn get_alliance_station_id() -> AllianceStationId {
        hal::with_ds(|d| d.alliance_station_id)
    }
    /// `SetAllianceStationId` (`HAL_AllianceStationID_kRed1` = `AllianceStationId::Red1`...).
    pub fn set_alliance_station_id(id: AllianceStationId) {
        hal::with_ds(|d| d.alliance_station_id = id);
    }
    /// `GetMatchTime` (s).
    pub fn get_match_time() -> f64 {
        hal::with_ds(|d| d.match_time)
    }
    /// `SetMatchTime` (s).
    pub fn set_match_time(match_time: f64) {
        hal::with_ds(|d| d.match_time = match_time);
    }
    /// `NotifyNewData`: sends everything set so far (the DS attaches), then
    /// `DriverStation::RefreshData()`, so the robot sees it at once.
    pub fn notify_new_data() {
        hal::notify_new_data();
        crate::driver_station::refresh_data();
    }
    /// `SetJoystickButtons(stick, buttons)`: all button bits.
    pub fn set_joystick_buttons(stick: i32, buttons: u32) {
        with_joystick(stick, |j| j.buttons.buttons = buttons);
    }
    /// `SetJoystickAxisCount`.
    pub fn set_joystick_axis_count(stick: i32, count: i32) {
        with_joystick(stick, |j| {
            j.axes.count = count.clamp(0, MAX_JOYSTICK_AXES as i32) as i16
        });
    }
    /// `SetJoystickPOVCount`.
    pub fn set_joystick_pov_count(stick: i32, count: i32) {
        with_joystick(stick, |j| {
            j.povs.count = count.clamp(0, MAX_JOYSTICK_POVS as i32) as i16
        });
    }
    /// `SetJoystickButtonCount`.
    pub fn set_joystick_button_count(stick: i32, count: i32) {
        with_joystick(stick, |j| j.buttons.count = count.clamp(0, 32) as u8);
    }
    /// `SetJoystickButton(stick, button, state)` (buttons from 1).
    pub fn set_joystick_button(stick: i32, button: i32, state: bool) {
        if !(1..=32).contains(&button) {
            return;
        }
        with_joystick(stick, |j| {
            if state {
                j.buttons.buttons |= 1 << (button - 1);
            } else {
                j.buttons.buttons &= !(1 << (button - 1));
            }
        });
    }
    /// `SetJoystickAxis(stick, axis, value)`.
    pub fn set_joystick_axis(stick: i32, axis: i32, value: f64) {
        if !(0..MAX_JOYSTICK_AXES as i32).contains(&axis) {
            return;
        }
        with_joystick(stick, |j| j.axes.axes[axis as usize] = value as f32);
    }
    /// `SetJoystickPOV(stick, pov, value)` (degrees, -1 centered).
    pub fn set_joystick_pov(stick: i32, pov: i32, value: i32) {
        if !(0..MAX_JOYSTICK_POVS as i32).contains(&pov) {
            return;
        }
        with_joystick(stick, |j| j.povs.povs[pov as usize] = value as i16);
    }
    /// `SetJoystickIsXbox`.
    pub fn set_joystick_is_xbox(stick: i32, is_xbox: bool) {
        with_joystick(stick, |j| j.descriptor.is_xbox = is_xbox);
    }
    /// `SetJoystickType`.
    pub fn set_joystick_type(stick: i32, type_: i32) {
        with_joystick(stick, |j| j.descriptor.type_ = type_);
    }
    /// `SetJoystickName`.
    pub fn set_joystick_name(stick: i32, name: &str) {
        with_joystick(stick, |j| j.descriptor.name = name.to_string());
    }
    /// `GetJoystickOutputs`.
    pub fn get_joystick_outputs(stick: i32) -> i64 {
        with_joystick(stick, |j| j.outputs).unwrap_or(0)
    }
    /// `GetJoystickRumble(stick, rumbleNum)` (0 left, 1 right).
    pub fn get_joystick_rumble(stick: i32, rumble_num: i32) -> i32 {
        with_joystick(stick, |j| {
            if rumble_num == 0 {
                j.left_rumble
            } else {
                j.right_rumble
            }
        })
        .unwrap_or(0)
    }
    /// `SetGameSpecificMessage`.
    pub fn set_game_specific_message(message: &str) {
        hal::with_ds(|d| d.match_info.game_specific_message = message.as_bytes().to_vec());
    }
    /// `SetEventName`.
    pub fn set_event_name(name: &str) {
        hal::with_ds(|d| d.match_info.event_name = name.to_string());
    }
    /// `SetMatchType`.
    pub fn set_match_type(match_type: crate::driver_station::MatchType) {
        use crate::driver_station::MatchType;
        let t = match match_type {
            MatchType::None => MatchTypeHal::None,
            MatchType::Practice => MatchTypeHal::Practice,
            MatchType::Qualification => MatchTypeHal::Qualification,
            MatchType::Elimination => MatchTypeHal::Elimination,
        };
        hal::with_ds(|d| d.match_info.match_type = t);
    }
    /// `SetMatchNumber`.
    pub fn set_match_number(number: i32) {
        hal::with_ds(|d| d.match_info.match_number = number as u16);
    }
    /// `SetReplayNumber`.
    pub fn set_replay_number(number: i32) {
        hal::with_ds(|d| d.match_info.replay_number = number as u8);
    }
    /// `ResetData`: everything off, no alliance, match time -1, no joysticks.
    pub fn reset_data() {
        hal::reset_ds_data();
    }
}

fn with_joystick<R>(stick: i32, f: impl FnOnce(&mut hal::SimJoystick) -> R) -> Option<R> {
    hal::with_ds(|d| {
        usize::try_from(stick)
            .ok()
            .and_then(|s| d.joysticks.get_mut(s))
            .map(f)
    })
}

// ---- GenericHIDSim / XboxControllerSim -------------------------------------------------------

/// `frc::sim::GenericHIDSim`: a simulated joystick on a port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GenericHIDSim {
    port: i32,
}

impl GenericHIDSim {
    /// The joystick on `port`.
    pub fn new(port: i32) -> Self {
        GenericHIDSim { port }
    }
    /// `NotifyNewData`.
    pub fn notify_new_data(&self) {
        DriverStationSim::notify_new_data();
    }
    /// `SetRawButton(button, value)`.
    pub fn set_raw_button(&self, button: i32, value: bool) {
        DriverStationSim::set_joystick_button(self.port, button, value);
    }
    /// `SetRawAxis(axis, value)`.
    pub fn set_raw_axis(&self, axis: i32, value: f64) {
        DriverStationSim::set_joystick_axis(self.port, axis, value);
    }
    /// `SetPOV(pov, value)`.
    pub fn set_pov_index(&self, pov: i32, value: i32) {
        DriverStationSim::set_joystick_pov(self.port, pov, value);
    }
    /// `SetPOV(value)`: the first POV.
    pub fn set_pov(&self, value: i32) {
        self.set_pov_index(0, value);
    }
    /// `SetAxisCount`.
    pub fn set_axis_count(&self, count: i32) {
        DriverStationSim::set_joystick_axis_count(self.port, count);
    }
    /// `SetPOVCount`.
    pub fn set_pov_count(&self, count: i32) {
        DriverStationSim::set_joystick_pov_count(self.port, count);
    }
    /// `SetButtonCount`.
    pub fn set_button_count(&self, count: i32) {
        DriverStationSim::set_joystick_button_count(self.port, count);
    }
    /// `SetType`.
    pub fn set_type(&self, type_: i32) {
        DriverStationSim::set_joystick_type(self.port, type_);
    }
    /// `SetName`.
    pub fn set_name(&self, name: &str) {
        DriverStationSim::set_joystick_name(self.port, name);
    }
    /// `GetRumble(type)` (0..1 for each side; `left` picks the side).
    pub fn get_rumble(&self, left: bool) -> f64 {
        let v = DriverStationSim::get_joystick_rumble(self.port, if left { 0 } else { 1 });
        v as f64 / 65535.0
    }
}

/// `frc::sim::XboxControllerSim`: a simulated Xbox controller (6 axes, 10 buttons, 1 POV).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct XboxControllerSim {
    hid: GenericHIDSim,
}

macro_rules! xbox_buttons {
    ($($set:ident, $c:ident);* $(;)?) => {
        $(
            #[doc = concat!("`Set", stringify!($c), "`.")]
            pub fn $set(&self, value: bool) {
                self.hid.set_raw_button(button::$c, value);
            }
        )*
    };
}

macro_rules! xbox_axes {
    ($($set:ident, $c:ident);* $(;)?) => {
        $(
            #[doc = concat!("`Set", stringify!($c), "`.")]
            pub fn $set(&self, value: f64) {
                self.hid.set_raw_axis(axis::$c, value);
            }
        )*
    };
}

impl XboxControllerSim {
    /// The controller on `port`: 6 axes, 10 buttons and 1 POV, as an Xbox controller reports.
    pub fn new(port: i32) -> Self {
        let hid = GenericHIDSim::new(port);
        hid.set_axis_count(6);
        hid.set_button_count(10);
        hid.set_pov_count(1);
        XboxControllerSim { hid }
    }
    /// The underlying [`GenericHIDSim`].
    pub fn hid(&self) -> &GenericHIDSim {
        &self.hid
    }
    /// `NotifyNewData`.
    pub fn notify_new_data(&self) {
        self.hid.notify_new_data();
    }
    /// `SetPOV(value)`: degrees, -1 centered.
    pub fn set_pov(&self, value: i32) {
        self.hid.set_pov(value);
    }
    /// `SetRawButton`.
    pub fn set_raw_button(&self, button: i32, value: bool) {
        self.hid.set_raw_button(button, value);
    }
    /// `SetRawAxis`.
    pub fn set_raw_axis(&self, axis: i32, value: f64) {
        self.hid.set_raw_axis(axis, value);
    }
    xbox_axes! {
        set_left_x, LEFT_X;
        set_right_x, RIGHT_X;
        set_left_y, LEFT_Y;
        set_right_y, RIGHT_Y;
        set_left_trigger_axis, LEFT_TRIGGER;
        set_right_trigger_axis, RIGHT_TRIGGER;
    }
    xbox_buttons! {
        set_a_button, A;
        set_b_button, B;
        set_x_button, X;
        set_y_button, Y;
        set_left_bumper_button, LEFT_BUMPER;
        set_right_bumper_button, RIGHT_BUMPER;
        set_back_button, BACK;
        set_start_button, START;
        set_left_stick_button, LEFT_STICK;
        set_right_stick_button, RIGHT_STICK;
    }
}

// ---- RoboRioSim -----------------------------------------------------------------------------

/// `frc::sim::RoboRioSim`: the simulated roboRIO's power and CAN bus.
pub struct RoboRioSim;

impl RoboRioSim {
    /// `GetVInVoltage` (V).
    pub fn get_vin_voltage() -> f64 {
        hal::with_rio(|r| r.vin_voltage)
    }
    /// `SetVInVoltage` (V): what `RobotController::GetBatteryVoltage` reads (12 V by default).
    pub fn set_vin_voltage(volts: f64) {
        hal::with_rio(|r| r.vin_voltage = volts);
    }
    /// `GetVInCurrent` (A).
    pub fn get_vin_current() -> f64 {
        hal::with_rio(|r| r.vin_current)
    }
    /// `SetVInCurrent` (A).
    pub fn set_vin_current(amps: f64) {
        hal::with_rio(|r| r.vin_current = amps);
    }
    /// `GetBrownoutVoltage` (V).
    pub fn get_brownout_voltage() -> f64 {
        hal::with_rio(|r| r.brownout_voltage)
    }
    /// `SetBrownoutVoltage` (V).
    pub fn set_brownout_voltage(volts: f64) {
        hal::with_rio(|r| r.brownout_voltage = volts);
    }
    /// What `RobotController::GetCANStatus` reads (`HALSIM_RegisterCanGetCANStatusCallback`;
    /// zeros by default).
    pub fn set_can_status(status: crate::robot_controller::CANStatus) {
        hal::with_rio(|r| {
            r.can_status = CanStatusHal {
                percent_bus_utilization: status.percent_bus_utilization,
                bus_off_count: status.bus_off_count as u32,
                tx_full_count: status.tx_full_count as u32,
                receive_error_count: status.receive_error_count as u32,
                transmit_error_count: status.transmit_error_count as u32,
            }
        });
    }
    /// `ResetData`.
    pub fn reset_data() {
        hal::reset_rio_data();
    }
}

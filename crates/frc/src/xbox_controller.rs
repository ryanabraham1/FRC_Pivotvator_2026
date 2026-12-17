//! `frc::XboxController` (and the `frc::GenericHID` it is built on): an Xbox controller on a
//! Driver Station port, with WPILib's button and axis numbering.

use crate::driver_station;

/// `frc::GenericHID`: any joystick on a Driver Station port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GenericHID {
    port: i32,
}

/// `GenericHID::RumbleType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RumbleType {
    LeftRumble,
    RightRumble,
    BothRumble,
}

impl GenericHID {
    /// The joystick on `port` (0-5).
    pub fn new(port: i32) -> Self {
        GenericHID { port }
    }
    /// `GetPort`.
    pub fn get_port(&self) -> i32 {
        self.port
    }
    /// `GetRawButton(button)` (from 1).
    pub fn get_raw_button(&self, button: i32) -> bool {
        driver_station::get_stick_button(self.port, button)
    }
    /// `GetRawButtonPressed(button)`: pressed since the last check.
    pub fn get_raw_button_pressed(&self, button: i32) -> bool {
        driver_station::get_stick_button_pressed(self.port, button)
    }
    /// `GetRawButtonReleased(button)`: released since the last check.
    pub fn get_raw_button_released(&self, button: i32) -> bool {
        driver_station::get_stick_button_released(self.port, button)
    }
    /// `GetRawAxis(axis)`.
    pub fn get_raw_axis(&self, axis: i32) -> f64 {
        driver_station::get_stick_axis(self.port, axis)
    }
    /// `GetPOV(pov)`: degrees, -1 when centered.
    pub fn get_pov_index(&self, pov: i32) -> i32 {
        driver_station::get_stick_pov(self.port, pov)
    }
    /// `GetPOV()`: the first POV, degrees, -1 when centered.
    pub fn get_pov(&self) -> i32 {
        self.get_pov_index(0)
    }
    /// `GetAxisCount`.
    pub fn get_axis_count(&self) -> i32 {
        driver_station::get_stick_axis_count(self.port)
    }
    /// `GetPOVCount`.
    pub fn get_pov_count(&self) -> i32 {
        driver_station::get_stick_pov_count(self.port)
    }
    /// `GetButtonCount`.
    pub fn get_button_count(&self) -> i32 {
        driver_station::get_stick_button_count(self.port)
    }
    /// `IsConnected`.
    pub fn is_connected(&self) -> bool {
        driver_station::is_joystick_connected(self.port)
    }
    /// `GetName`.
    pub fn get_name(&self) -> String {
        driver_station::get_joystick_name(self.port)
    }
    /// `SetRumble(type, value)` (0..1).
    pub fn set_rumble(&mut self, kind: RumbleType, value: f64) {
        let value = value.clamp(0.0, 1.0);
        let rumble_value = (value * 65535.0) as u16;
        let (l, r) = crate::xbox_controller::rumble_state(self.port);
        let (l, r) = match kind {
            RumbleType::LeftRumble => (rumble_value, r),
            RumbleType::RightRumble => (l, rumble_value),
            RumbleType::BothRumble => (rumble_value, rumble_value),
        };
        crate::xbox_controller::set_rumble_state(self.port, l, r);
        crate::hal::set_joystick_outputs(self.port, 0, l as i32, r as i32);
    }
}

thread_local! {
    static RUMBLE: std::cell::RefCell<[(u16, u16); 6]> = const { std::cell::RefCell::new([(0, 0); 6]) };
}

pub(crate) fn rumble_state(port: i32) -> (u16, u16) {
    RUMBLE.with(|r| r.borrow().get(port as usize).copied().unwrap_or((0, 0)))
}

pub(crate) fn set_rumble_state(port: i32, l: u16, r: u16) {
    RUMBLE.with(|x| {
        if let Some(s) = x.borrow_mut().get_mut(port as usize) {
            *s = (l, r);
        }
    });
}

/// `XboxController::Button`: button numbers.
pub mod button {
    pub const A: i32 = 1;
    pub const B: i32 = 2;
    pub const X: i32 = 3;
    pub const Y: i32 = 4;
    pub const LEFT_BUMPER: i32 = 5;
    pub const RIGHT_BUMPER: i32 = 6;
    pub const BACK: i32 = 7;
    pub const START: i32 = 8;
    pub const LEFT_STICK: i32 = 9;
    pub const RIGHT_STICK: i32 = 10;
}

/// `XboxController::Axis`: axis numbers.
pub mod axis {
    pub const LEFT_X: i32 = 0;
    pub const RIGHT_X: i32 = 4;
    pub const LEFT_Y: i32 = 1;
    pub const RIGHT_Y: i32 = 5;
    pub const LEFT_TRIGGER: i32 = 2;
    pub const RIGHT_TRIGGER: i32 = 3;
}

/// `frc::XboxController`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct XboxController {
    hid: GenericHID,
}

impl XboxController {
    /// The controller on `port` (0-5).
    pub fn new(port: i32) -> Self {
        XboxController {
            hid: GenericHID::new(port),
        }
    }
    /// The underlying [`GenericHID`].
    pub fn hid(&self) -> &GenericHID {
        &self.hid
    }
    /// `GetPort`.
    pub fn get_port(&self) -> i32 {
        self.hid.get_port()
    }
    /// `IsConnected`.
    pub fn is_connected(&self) -> bool {
        self.hid.is_connected()
    }
    /// `GetPOV()`: the D-pad in degrees, -1 untouched.
    pub fn get_pov(&self) -> i32 {
        self.hid.get_pov()
    }
    /// `GetRawButton`.
    pub fn get_raw_button(&self, button: i32) -> bool {
        self.hid.get_raw_button(button)
    }
    /// `GetRawAxis`.
    pub fn get_raw_axis(&self, axis: i32) -> f64 {
        self.hid.get_raw_axis(axis)
    }
    /// `SetRumble`.
    pub fn set_rumble(&mut self, kind: RumbleType, value: f64) {
        self.hid.set_rumble(kind, value);
    }
    /// `GetLeftX`.
    pub fn get_left_x(&self) -> f64 {
        self.hid.get_raw_axis(axis::LEFT_X)
    }
    /// `GetRightX`.
    pub fn get_right_x(&self) -> f64 {
        self.hid.get_raw_axis(axis::RIGHT_X)
    }
    /// `GetLeftY`.
    pub fn get_left_y(&self) -> f64 {
        self.hid.get_raw_axis(axis::LEFT_Y)
    }
    /// `GetRightY`.
    pub fn get_right_y(&self) -> f64 {
        self.hid.get_raw_axis(axis::RIGHT_Y)
    }
    /// `GetLeftTriggerAxis` (0..1).
    pub fn get_left_trigger_axis(&self) -> f64 {
        self.hid.get_raw_axis(axis::LEFT_TRIGGER)
    }
    /// `GetRightTriggerAxis` (0..1).
    pub fn get_right_trigger_axis(&self) -> f64 {
        self.hid.get_raw_axis(axis::RIGHT_TRIGGER)
    }
    /// `GetAButton`.
    pub fn get_a_button(&self) -> bool {
        self.hid.get_raw_button(button::A)
    }
    /// `GetAButtonPressed`: pressed since the last check.
    pub fn get_a_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::A)
    }
    /// `GetAButtonReleased`: released since the last check.
    pub fn get_a_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::A)
    }
    /// `GetBButton`.
    pub fn get_b_button(&self) -> bool {
        self.hid.get_raw_button(button::B)
    }
    /// `GetBButtonPressed`: pressed since the last check.
    pub fn get_b_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::B)
    }
    /// `GetBButtonReleased`: released since the last check.
    pub fn get_b_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::B)
    }
    /// `GetXButton`.
    pub fn get_x_button(&self) -> bool {
        self.hid.get_raw_button(button::X)
    }
    /// `GetXButtonPressed`: pressed since the last check.
    pub fn get_x_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::X)
    }
    /// `GetXButtonReleased`: released since the last check.
    pub fn get_x_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::X)
    }
    /// `GetYButton`.
    pub fn get_y_button(&self) -> bool {
        self.hid.get_raw_button(button::Y)
    }
    /// `GetYButtonPressed`: pressed since the last check.
    pub fn get_y_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::Y)
    }
    /// `GetYButtonReleased`: released since the last check.
    pub fn get_y_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::Y)
    }
    /// `GetLeftBumperButton`.
    pub fn get_left_bumper_button(&self) -> bool {
        self.hid.get_raw_button(button::LEFT_BUMPER)
    }
    /// `GetLeftBumperButtonPressed`: pressed since the last check.
    pub fn get_left_bumper_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::LEFT_BUMPER)
    }
    /// `GetLeftBumperButtonReleased`: released since the last check.
    pub fn get_left_bumper_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::LEFT_BUMPER)
    }
    /// `GetRightBumperButton`.
    pub fn get_right_bumper_button(&self) -> bool {
        self.hid.get_raw_button(button::RIGHT_BUMPER)
    }
    /// `GetRightBumperButtonPressed`: pressed since the last check.
    pub fn get_right_bumper_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::RIGHT_BUMPER)
    }
    /// `GetRightBumperButtonReleased`: released since the last check.
    pub fn get_right_bumper_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::RIGHT_BUMPER)
    }
    /// `GetBackButton`.
    pub fn get_back_button(&self) -> bool {
        self.hid.get_raw_button(button::BACK)
    }
    /// `GetBackButtonPressed`: pressed since the last check.
    pub fn get_back_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::BACK)
    }
    /// `GetBackButtonReleased`: released since the last check.
    pub fn get_back_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::BACK)
    }
    /// `GetStartButton`.
    pub fn get_start_button(&self) -> bool {
        self.hid.get_raw_button(button::START)
    }
    /// `GetStartButtonPressed`: pressed since the last check.
    pub fn get_start_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::START)
    }
    /// `GetStartButtonReleased`: released since the last check.
    pub fn get_start_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::START)
    }
    /// `GetLeftStickButton`.
    pub fn get_left_stick_button(&self) -> bool {
        self.hid.get_raw_button(button::LEFT_STICK)
    }
    /// `GetLeftStickButtonPressed`: pressed since the last check.
    pub fn get_left_stick_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::LEFT_STICK)
    }
    /// `GetLeftStickButtonReleased`: released since the last check.
    pub fn get_left_stick_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::LEFT_STICK)
    }
    /// `GetRightStickButton`.
    pub fn get_right_stick_button(&self) -> bool {
        self.hid.get_raw_button(button::RIGHT_STICK)
    }
    /// `GetRightStickButtonPressed`: pressed since the last check.
    pub fn get_right_stick_button_pressed(&mut self) -> bool {
        self.hid.get_raw_button_pressed(button::RIGHT_STICK)
    }
    /// `GetRightStickButtonReleased`: released since the last check.
    pub fn get_right_stick_button_released(&mut self) -> bool {
        self.hid.get_raw_button_released(button::RIGHT_STICK)
    }
    /// `GetLeftBumper` (deprecated alias of `GetLeftBumperButton`).
    pub fn get_left_bumper(&self) -> bool {
        self.get_left_bumper_button()
    }
    /// `GetRightBumper` (deprecated alias of `GetRightBumperButton`).
    pub fn get_right_bumper(&self) -> bool {
        self.get_right_bumper_button()
    }
}

//! `frc::RobotController`: the roboRIO's clock, power and CAN bus.

use crate::hal;

/// `frc::CANStatus`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CANStatus {
    pub percent_bus_utilization: f32,
    pub bus_off_count: i32,
    pub tx_full_count: i32,
    pub receive_error_count: i32,
    pub transmit_error_count: i32,
}

/// `RobotController::GetFPGATime()` (µs).
pub fn get_fpga_time() -> u64 {
    hal::get_fpga_time()
}

/// `RobotController::GetTime()` (µs): the FPGA time (WPILib's default time source).
pub fn get_time() -> u64 {
    get_fpga_time()
}

/// `RobotController::GetBatteryVoltage()` (V).
pub fn get_battery_voltage() -> f64 {
    hal::get_vin_voltage()
}

/// `RobotController::GetInputVoltage()` (V).
pub fn get_input_voltage() -> f64 {
    hal::get_vin_voltage()
}

/// `RobotController::GetInputCurrent()` (A).
pub fn get_input_current() -> f64 {
    hal::get_vin_current()
}

/// `RobotController::IsBrownedOut()`.
pub fn is_browned_out() -> bool {
    hal::get_browned_out()
}

/// `RobotController::GetBrownoutVoltage()` (V).
pub fn get_brownout_voltage() -> f64 {
    hal::get_brownout_voltage()
}

/// `RobotController::SetBrownoutVoltage(volts)`: the voltage below which the roboRIO disables
/// outputs (6.75 V by default).
pub fn set_brownout_voltage(volts: f64) {
    hal::set_brownout_voltage(volts);
}

/// `RobotController::IsSystemTimeValid()`: the clock has been set (by the Driver Station).
pub fn is_system_time_valid() -> bool {
    hal::get_system_time_valid()
}

/// `RobotController::GetCANStatus()`.
pub fn get_can_status() -> CANStatus {
    let s = hal::get_can_status();
    CANStatus {
        percent_bus_utilization: s.percent_bus_utilization,
        bus_off_count: s.bus_off_count as i32,
        tx_full_count: s.tx_full_count as i32,
        receive_error_count: s.receive_error_count as i32,
        transmit_error_count: s.transmit_error_count as i32,
    }
}

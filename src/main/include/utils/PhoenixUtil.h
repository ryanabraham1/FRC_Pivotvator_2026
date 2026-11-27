// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <cstddef>
#include <initializer_list>
#include <string>
#include <string_view>

#include <ctre/phoenix/StatusCodes.h>
#include <units/frequency.h>
#include <units/temperature.h>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/hardware/ParentDevice.hpp>

/**
 * The robot's Phoenix 6 devices: configuring them, refreshing their signals once per loop, and
 * dashboard alerts for devices that drop off the bus or run hot. Alerts are information only:
 * nothing about the robot's behaviour depends on them.
 */
namespace phoenix_util {

/** Attempts at applying a configuration before it counts as failed. */
inline constexpr int kConfigAttempts = 5;

/** Reports a configuration that could not be applied (alert + Driver Station error). */
void ReportConfigFailure(ctre::phoenix6::hardware::ParentDevice& device, std::string_view name,
                         ctre::phoenix::StatusCode code);

/**
 * Applies {@code config} to {@code device}, retrying until the device acknowledges it (Apply()
 * waits for the device's response, so OK means it took). A failure raises a dashboard alert.
 */
template <typename Device, typename Config>
bool Apply(Device& device, const Config& config, std::string_view name) {
  ctre::phoenix::StatusCode code = ctre::phoenix::StatusCode::OK;
  for (int i = 0; i < kConfigAttempts; i++) {
    code = device.GetConfigurator().Apply(config);
    if (code.IsOK()) {
      return true;
    }
  }
  ReportConfigFailure(device, name, code);
  return false;
}

/**
 * Signals the robot code reads: each is set to update at {@code rate} and refreshed together once
 * per loop by RefreshAll() (one synchronized CAN read for all of them). The rate is part of the
 * call because a signal without one is switched off by OptimizeBusUtilization() and then reads a
 * frozen value on the robot, which the simulator does not show. (The swerve devices are refreshed
 * by Phoenix's odometry thread.)
 */
void RegisterSignals(units::hertz_t rate,
                     std::initializer_list<ctre::phoenix6::BaseStatusSignal*> signals);
/** Refreshes every registered signal. Call once at the start of each robot loop. */
void RefreshAll();
std::size_t RegisteredSignalCount();
/** Forgets every registered signal, watched device and alert (between test robots). */
void ClearRegisteredSignals();

/** A watched device counts as hot above this temperature, and cool again below kCoolC. */
inline constexpr double kHotC = 70.0;
inline constexpr double kCoolC = 65.0;

/** Alerts while {@code device} has not been heard from on its CAN bus (Phoenix's IsConnected). */
void WatchDevice(ctre::phoenix6::hardware::ParentDevice& device, std::string name);
/** Alerts while {@code temperature} reads above kHotC (registered here at 4 Hz). */
void WatchTemperature(ctre::phoenix6::StatusSignal<units::celsius_t>& temperature,
                      std::string name);
/** Checks the watched devices. Call once per loop; the checks run at 5 Hz. */
void UpdateDeviceAlerts();

int DisconnectedDeviceCount();
int HotDeviceCount();
/** Devices whose configuration could not be applied since boot. */
std::size_t ConfigFailureCount();

}  // namespace phoenix_util
